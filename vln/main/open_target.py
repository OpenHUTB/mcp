"""Open vocabulary task parsing and candidate verification."""

import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import math
from time import monotonic

import cv2
import numpy as np
from openai import OpenAI, OpenAIError

from language import MIN_STANDOFF_M, MODEL, api_key, base_url


PROFILES = {
    "pier": ("pier", "窄栈桥", ("狭长", "与岸相连", "伸向水面")),
    "court": ("sports court", "绿色球场", ("绿色场地", "浅色标线")),
    "fountain": ("round fountain", "圆形喷泉", ("圆形水池", "喷水结构")),
}
VISION_MODEL = "qwen3-vl-plus"
# Match whole phrases only. Unknown constraints must still require review.
ATTRIBUTE_ALIASES = {
    "round": "圆形", "circular": "圆形", "round basin": "圆形水池", "circular basin": "圆形水池",
    "green": "绿色", "green surface": "绿色场地", "green court": "绿色场地",
    "light-colored lines": "浅色标线", "light-colored markings": "浅色标线",
    "light-colored boundary lines": "浅色边线", "light boundary lines": "浅色边线",
    "带浅色边线": "浅色边线", "带浅色标线": "浅色标线",
}
COURT_TYPES = {
    "soccer": ("soccer field", "足球场", ("足球", "soccer", "football")),
    "basketball": ("basketball court", "篮球场", ("篮球", "basketball")),
}


@dataclass(frozen=True)
class Target:
    profile: str
    prompt: str
    name: str
    attributes: tuple[str, ...]
    standoff_m: float
    preset: bool
    court_kind: str | None = None


def court_kind(description):
    text = description.casefold()
    kinds = [kind for kind, (_, _, terms) in COURT_TYPES.items() if any(term in text for term in terms)]
    return kinds[0] if len(kinds) == 1 else None


def request(model, messages, timeout=12):
    try:
        with OpenAI(api_key=api_key(), base_url=base_url(), timeout=timeout, max_retries=0) as client:
            reply = client.chat.completions.create(
                model=model, messages=messages, response_format={"type": "json_object"},
                extra_body={"enable_thinking": False}, max_completion_tokens=350,
            )
    except OpenAIError as error:
        code = getattr(error, "status_code", None)
        raise RuntimeError(f"百炼请求失败（{code or type(error).__name__}）。") from None
    if not reply.choices or reply.choices[0].finish_reason != "stop":
        raise ValueError("百炼没有完整返回 JSON。")
    data = json.loads(reply.choices[0].message.content or "")
    if not isinstance(data, dict):
        raise ValueError("百炼返回值不是 JSON 对象。")
    return data


def load_target(instruction, profile, standoff):
    if not instruction.strip() or len(instruction) > 1000:
        raise ValueError("请输入 1 到 1000 字的单地标任务。")
    if profile is not None:
        prompt, name, attributes = PROFILES[profile]
        kind = court_kind(instruction) if profile == "court" else None
        if kind is not None:
            prompt, name, _ = COURT_TYPES[kind]
            attributes = ("绿色",) if "绿" in instruction else ()
        return Target(profile, prompt, name, attributes, standoff or 30.0, True, kind)
    system = (
        "把用户给出的无人机自然语言单目标搜索指令抽取成 JSON。"
        "键为 profile、prompt、name、attributes、standoff_m、clarify。"
        "profile 为 pier、court、fountain 或 other，prompt 只写 YOLOE 用的英文目标类别，"
        "未指定球类的球场用 sports court，颜色和标线等要求放在 attributes 中，"
        "name 是简短中文名，attributes 是用户明确要求的可见特征数组，每个特征用独立的中文短语，"
        "standoff_m 是目标表面悬停距离（米）或 null，clarify 为 null 或一句澄清问题。"
        "不要补充用户没说的特征。遇到多个目标、否定或额外飞行动作，填写 clarify。"
    )
    data = request(MODEL, [{"role": "system", "content": system},
                           {"role": "user", "content": instruction}], timeout=20)
    if data.get("clarify"):
        raise ValueError("请给出一个具体、可见的目标及悬停要求。")
    prompt, name, attributes = data.get("prompt"), data.get("name"), data.get("attributes")
    profile = data.get("profile")
    distance = standoff if standoff is not None else data.get("standoff_m")
    if (profile not in (*PROFILES, "other")
            or not isinstance(prompt, str) or not 0 < len(prompt.strip()) <= 80
            or not isinstance(name, str) or not 0 < len(name.strip()) <= 80
            or not isinstance(attributes, list) or len(attributes) > 8
            or any(not isinstance(item, str) or not 0 < len(item.strip()) <= 80 for item in attributes)
            or (distance is not None and (type(distance) not in (int, float)
                or not math.isfinite(distance) or distance < MIN_STANDOFF_M))):
        raise ValueError("指令解析结果无效，请指定单个可见地标。")
    prompt = prompt.strip()
    if profile == "fountain" and prompt.lower() in ("fountain", "water fountain"):
        prompt = PROFILES["fountain"][0]
    name = name.strip()
    kind = court_kind(f"{name} {prompt}") if profile in ("court", "other") else None
    if kind is None and profile == "court":
        kind = court_kind(instruction)
    if kind is not None:
        profile = "court"
        if court_kind(prompt) != kind:
            prompt = COURT_TYPES[kind][0]
    features = tuple(ATTRIBUTE_ALIASES.get(item.strip().casefold(), item.strip()) for item in attributes)
    return Target(profile, prompt, name, features, distance or 30.0, False, kind)


def local_evidence(view, mask, target):
    if mask is None:
        if getattr(view, "source", None) == "town10hd":
            x1, y1, x2, y2 = view.box
            if min(x2 - x1, y2 - y1) < 24:
                return "unreadable"
            if target.profile == "fountain" and not target.attributes and view.confidence >= 0.55:
                return "match"
            return "review"
        return "unreadable"
    x1, y1, x2, y2 = view.box
    height, width = mask.shape
    x1, x2 = np.clip((x1, x2), 0, width)
    y1, y2 = np.clip((y1, y2), 0, height)
    region = mask[y1:y2, x1:x2] > 0
    if min(region.shape) < 24 or region.sum() < 350:
        return "unreadable"
    hsv = cv2.cvtColor(view.image[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    if target.profile == "pier":
        if any(not any(token in item for token in ("狭", "窄", "长", "岸", "水"))
               for item in target.attributes):
            return "review"
        rows, columns = np.nonzero(region)
        samples = np.column_stack((columns + x1, rows + y1)).astype(np.float32)
        center, vectors = cv2.PCACompute(samples, mean=None)
        axis = vectors[0]
        long = (samples - center) @ axis
        sides = (samples - center) @ vectors[1]
        length, breadth = float(np.ptp(long)), float(np.ptp(sides))
        if length < 2.5 * max(breadth, 1) or view.confidence < 0.48:
            return "review"
        hsv_scene = cv2.cvtColor(view.image, cv2.COLOR_BGR2HSV)
        radius = round(np.clip(breadth * 0.45, 5, 20))
        water_fractions = []
        for end in (long.min() - radius * 1.4, long.max() + radius * 1.4):
            px, py = map(round, center[0] + axis * end)
            if not radius <= px < width - radius or not radius <= py < height - radius:
                return "review"
            patch = hsv_scene[py-radius:py+radius+1, px-radius:px+radius+1]
            water = (patch[:, :, 0] >= 76) & (patch[:, :, 0] <= 128) & (patch[:, :, 1] >= 36)
            water_fractions.append(float(water.mean()))
        return "match" if max(water_fractions) >= 0.65 and min(water_fractions) <= 0.2 else "review"
    if target.profile == "fountain":
        if any(not any(token in item for token in ("圆", "水池", "喷水"))
               for item in target.attributes):
            return "review"
        contours, _ = cv2.findContours(region.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contour = max(contours, key=cv2.contourArea)
        perimeter = cv2.arcLength(contour, True)
        circularity = 4 * math.pi * cv2.contourArea(contour) / max(perimeter ** 2, 1)
        water = (hsv[:, :, 0] >= 74) & (hsv[:, :, 0] <= 128) & (hsv[:, :, 1] >= 30) & region
        middle = hsv[hsv.shape[0]//3:hsv.shape[0]*2//3, hsv.shape[1]//3:hsv.shape[1]*2//3]
        pale_center = (middle[:, :, 1] <= 55) & (middle[:, :, 2] >= 168)
        if (view.confidence >= 0.58 and circularity >= 0.74
                and np.count_nonzero(water) / np.count_nonzero(region) >= 0.30
                and 0.08 < pale_center.mean() < 0.55):
            return "match"
        return "review"
    if target.profile != "court" or target.court_kind is not None:
        return "review"
    if any(not any(token in attribute for token in ("绿", "线", "矩形", "长方"))
           for attribute in target.attributes):
        return "review"
    green = (hsv[:, :, 0] >= 30) & (hsv[:, :, 0] <= 98) & (hsv[:, :, 1] >= 40)
    green_fraction = np.count_nonzero(green & region) / np.count_nonzero(region)
    light = (hsv[:, :, 1] <= 72) & (hsv[:, :, 2] >= 168) & region
    lines = cv2.HoughLinesP(light.astype(np.uint8) * 255, 1, np.pi / 180, 15,
                           minLineLength=max(10, min(region.shape) // 4), maxLineGap=7)
    if lines is not None and view.confidence >= 0.45 and green_fraction >= 0.38:
        angles = [math.atan2(yb - ya, xb - xa) % math.pi for xa, ya, xb, yb in lines[:, 0]]
        if any(abs(math.sin(a - b)) >= 0.55 for a in angles for b in angles):
            return "match"
    return "review"


def visible_mapped_court(view, known_court, attributes):
    if view.source != "town10hd" or view.confidence < 0.35:
        return False
    if any(value not in ("绿色", "绿色场地", "浅色边线", "浅色标线") for value in attributes):
        return False
    offset = view.point - known_court
    if np.linalg.norm(offset[:2]) > 9 or abs(offset[2]) > 5:
        return False
    height, width = view.image.shape[:2]
    x1, y1, x2, y2 = view.box
    crop = view.image[max(0, y1):min(height, y2), max(0, x1):min(width, x2)]
    if min(crop.shape[:2]) < 72:
        return False
    scale = 400 / max(crop.shape[:2])
    scaled_height, scaled_width = (round(size * scale) for size in crop.shape[:2])
    image = cv2.resize(crop, (scaled_width, scaled_height), interpolation=cv2.INTER_AREA)
    interior = image[round(scaled_height * .20):round(scaled_height * .92),
                     round(scaled_width * .13):round(scaled_width * .87)]
    hsv = cv2.cvtColor(interior, cv2.COLOR_BGR2HSV)
    green = (hsv[:, :, 0] >= 30) & (hsv[:, :, 0] <= 100) & (hsv[:, :, 1] >= 8)
    if green.mean() < .45:
        return False
    gray = cv2.cvtColor(interior, cv2.COLOR_BGR2GRAY)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
    pale = (cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel) >= 18) & (gray >= 138)
    if not .008 <= pale.mean() <= .22:
        return False
    lines = cv2.HoughLinesP(pale.astype(np.uint8) * 255, 1, np.pi / 180, 24,
                           minLineLength=max(32, round(min(interior.shape[:2]) * .27)), maxLineGap=8)
    if lines is None:
        return False
    vectors = lines[:, 0, 2:] - lines[:, 0, :2]
    length = np.linalg.norm(vectors, axis=1)
    middle = (lines[:, 0, :2] + lines[:, 0, 2:]) / 2 / np.asarray(interior.shape[1::-1])
    central = (length >= min(interior.shape[:2]) * .45) & ((middle > .25) & (middle < .75)).all(axis=1)
    directions = np.arctan2(vectors[:, 1], vectors[:, 0])
    return bool((np.abs(np.sin(directions[central, None] - directions)) >= .70).any())


def image_url(image):
    ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise ValueError("候选图无法编码。")
    return "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")


def cloud_review(scene, crop, target):
    sport_evidence = {
        "soccer": "足球场需看清足球球门或足球专属标线（如罚球区和球门区）；只有草坪和普通边线时返回 uncertain。",
        "basketball": "篮球场需看清篮架或篮球专属标线（如罚球区和三分弧）；只有地面和普通边线时返回 uncertain。",
    }.get(target.court_kind, "")
    data = request(VISION_MODEL, [{"role": "user", "content": [
        {"type": "image_url", "image_url": {"url": image_url(scene)}},
        {"type": "image_url", "image_url": {"url": image_url(crop)}},
        {"type": "text", "text": (
            f"两图是同一个候选，第一张绿框标记目标，第二张是原始裁剪。"
            f"要找：{target.name}，要求：{json.dumps(target.attributes, ensure_ascii=False)}。"
            "逐项核对可见证据，仅返回 JSON {verdict, evidence}。"
            "verdict 为 match、reject 或 uncertain，evidence 为简短中文字符串。"
            "只有目标与可见要求均得到确认才使用 match。" + sport_evidence
        )},
    ]}], timeout=9)
    verdict, evidence = data.get("verdict"), data.get("evidence")
    if verdict not in ("match", "reject", "uncertain") or not isinstance(evidence, str) or not evidence.strip():
        raise ValueError("云端复核返回的字段无效。")
    return verdict, evidence[:240]


class CandidateReview:
    def __init__(self, target, directory, report, budget, review=cloud_review, *, known_court=None):
        self.target = target
        self.directory = directory
        self.report = report
        self.budget = budget
        self.review = review
        self.known_court = known_court
        self.pool = ThreadPoolExecutor(max_workers=1) if budget else None
        self.pending = None

    def collect(self):
        if self.pending is None or not self.pending[0].done():
            return
        future, record = self.pending
        self.pending = None
        try:
            verdict, evidence = future.result()
        except Exception as error:
            verdict, evidence = "unavailable", str(error)[:240]
        if monotonic() > record["frame_monotonic"] + 12:
            verdict, evidence = "unavailable", "候选复核结果已过期。"
        record.update(verdict=verdict, evidence=evidence)
        print(f"候选 {record['id']} 云端复核：{verdict}。", flush=True)

    def accept(self, view, mask, frame_time):
        self.collect()
        if monotonic() - frame_time > 2.5:
            return False
        if self.known_court is not None and visible_mapped_court(view, self.known_court, self.target.attributes):
            print("本地确认篮球场：检测、清晰标线和测深位置一致。", flush=True)
            return "mapped_basketball_visual"
        for record in self.report:
            if np.linalg.norm(view.point - record["point_ned_m"]) <= 5.0:
                if record["verdict"] == "match":
                    return "cloud"
                return False
        evidence = local_evidence(view, mask, self.target)
        if evidence == "match":
            return "local"
        if evidence == "unreadable" or self.pending is not None or len(self.report) >= self.budget:
            return False
        scene = view.image.copy()
        x1, y1, x2, y2 = view.box
        cv2.rectangle(scene, (x1, y1), (x2, y2), (52, 235, 80), 3)
        height, width = view.image.shape[:2]
        crop = view.image[max(0, y1):min(height, y2), max(0, x1):min(width, x2)].copy()
        number = len(self.report) + 1
        path = self.directory / f"candidate_{number:02d}.png"
        ok, png = cv2.imencode(".png", scene)
        if ok:
            path.write_bytes(png.tobytes())
        record = {"id": number, "point_ned_m": view.point.tolist(),
                  "frame_monotonic": frame_time, "verdict": "pending", "image": path.name,
                  "source": getattr(view, "source", "yoloe")}
        self.report.append(record)
        self.pending = self.pool.submit(self.review, scene, crop, self.target), record
        return False

    def close(self):
        self.collect()
        if self.pending is not None:
            self.pending[1].update(verdict="unavailable", evidence="任务结束时复核尚未完成。")
        if self.pool is not None:
            self.pool.shutdown(wait=False, cancel_futures=True)
