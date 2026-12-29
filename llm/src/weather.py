"""天气与极端天气预设库（HUTB / CARLA 0.9.16）。

本模块只负责"算参数"，不 import carla，方便离线单测：

- ``list_presets()`` / ``format_catalog()``  天气目录
- ``build(preset, intensity=...)``           预设 + 强度缩放 + 参数覆盖 -> 参数字典
- ``random_extreme(seed=...)``               从极端天气里随机抽一个
- ``blend(a, b, t)``                         两套天气之间插值（平滑过渡用）
- ``to_carla(params, carla_module)``         参数字典 -> carla.WeatherParameters
- ``from_carla(weather)``                     carla.WeatherParameters -> 参数字典
- ``describe(preset, params)``               中文摘要（给对话和日志用）

约定：参数字典的键与 ``carla.WeatherParameters`` 字段同名，值均为浮点数，
范围见 ``FIELD_RANGES``。超出范围的值在 ``build`` 里统一 clamp。
"""

from __future__ import annotations

import math
import random
from typing import Any, Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# 字段定义
# ---------------------------------------------------------------------------

#: 与 carla.WeatherParameters 同名的 14 个天气字段及其合法范围
FIELD_RANGES: Dict[str, Tuple[float, float]] = {
    "cloudiness": (0.0, 100.0),
    "precipitation": (0.0, 100.0),
    "precipitation_deposits": (0.0, 100.0),
    "wind_intensity": (0.0, 100.0),
    "sun_azimuth_angle": (0.0, 360.0),
    "sun_altitude_angle": (-90.0, 90.0),
    "fog_density": (0.0, 100.0),
    "fog_distance": (0.0, 1000.0),
    "fog_falloff": (0.0, 5.0),
    "wetness": (0.0, 100.0),
    "scattering_intensity": (0.0, 5.0),
    "mie_scattering_scale": (0.0, 1.0),
    "rayleigh_scattering_scale": (0.0, 1.0),
    "dust_storm": (0.0, 100.0),
}

#: 中性基准（晴朗正午），所有预设都在它之上覆盖
BASE_PARAMS: Dict[str, float] = {
    "cloudiness": 5.0,
    "precipitation": 0.0,
    "precipitation_deposits": 0.0,
    "wind_intensity": 5.0,
    "sun_azimuth_angle": 0.0,
    "sun_altitude_angle": 70.0,
    "fog_density": 0.0,
    "fog_distance": 0.0,
    "fog_falloff": 1.0,
    "wetness": 0.0,
    "scattering_intensity": 1.0,
    "mie_scattering_scale": 0.03,
    "rayleigh_scattering_scale": 0.0331,
    "dust_storm": 0.0,
}

#: 强度缩放时按比例放大的字段（只放大预设里本来就非 0 的项）
_SCALE_FIELDS = (
    "cloudiness",
    "precipitation",
    "precipitation_deposits",
    "wind_intensity",
    "fog_density",
    "wetness",
    "dust_storm",
)

#: 这些类别的天气，强度越高太阳越低（压暗环境）
_DARKEN_CATEGORIES = ("rain", "snow", "fog", "dust", "wind")

SEVERITY_LABELS = {1: "常规", 2: "强", 3: "极端"}


class WeatherError(ValueError):
    """未知预设、非法参数等。"""


# ---------------------------------------------------------------------------
# 预设表
# ---------------------------------------------------------------------------

# 每个预设：中文名、类别、强度等级（1 常规 / 2 强 / 3 极端）、说明、参数
PRESETS: Dict[str, Dict[str, Any]] = {
    # ---------- 常规 ----------
    "clear": {
        "label": "晴天", "category": "clear", "severity": 1,
        "desc": "晴朗正午，能见度最好，作为对照基线",
        # 与旧版 main_ai.py 快捷天气预设保持一致，避免更新后默认观感漂移。
        "params": {"cloudiness": 0.0, "wind_intensity": 10.0,
                   "sun_altitude_angle": 75.0},
    },
    "cloudy": {
        "label": "多云", "category": "cloud", "severity": 1,
        "desc": "云量中等，光照略降，无降水",
        "params": {"cloudiness": 55.0, "sun_altitude_angle": 55.0,
                   "scattering_intensity": 1.1},
    },
    "overcast": {
        "label": "阴天", "category": "cloud", "severity": 1,
        "desc": "厚云压顶，画面偏灰，光照柔和",
        "params": {"cloudiness": 95.0, "sun_altitude_angle": 40.0,
                   "wind_intensity": 15.0, "scattering_intensity": 1.2},
    },
    "light_rain": {
        "label": "小雨", "category": "rain", "severity": 1,
        "desc": "小雨、路面初湿，对感知影响小",
        "params": {"cloudiness": 70.0, "precipitation": 25.0,
                   "precipitation_deposits": 20.0, "wind_intensity": 15.0,
                   "sun_altitude_angle": 35.0, "wetness": 25.0,
                   "fog_density": 5.0, "fog_distance": 150.0},
    },
    "rain": {
        "label": "中雨", "category": "rain", "severity": 2,
        "desc": "持续降雨，路面反光、雨刷级别可见",
        "params": {"cloudiness": 100.0, "precipitation": 80.0,
                   "precipitation_deposits": 50.0, "wind_intensity": 30.0,
                   "sun_altitude_angle": 15.0, "wetness": 60.0,
                   "fog_density": 10.0, "fog_distance": 100.0},
    },
    "light_fog": {
        "label": "薄雾", "category": "fog", "severity": 1,
        "desc": "轻雾，远景轻微发白，能见度约 80 m",
        "params": {"cloudiness": 50.0, "sun_altitude_angle": 45.0,
                   "wetness": 10.0, "fog_density": 25.0,
                   "fog_distance": 80.0, "fog_falloff": 2.0},
    },
    "fog": {
        "label": "雾天", "category": "fog", "severity": 2,
        "desc": "浓雾，雾效距离约 50 m，车道线开始模糊",
        "params": {"cloudiness": 80.0, "wind_intensity": 5.0,
                   "sun_altitude_angle": 30.0, "wetness": 20.0,
                   "fog_density": 90.0, "fog_distance": 50.0},
    },
    "snow": {
        "label": "小雪", "category": "snow", "severity": 2,
        "desc": "降雪与路面积雪外观，路面更湿滑；不直接改变轮胎摩擦",
        "params": {"cloudiness": 80.0, "precipitation": 60.0,
                   "precipitation_deposits": 80.0, "wind_intensity": 20.0,
                   "sun_altitude_angle": 10.0, "wetness": 30.0,
                   "fog_density": 20.0, "fog_distance": 200.0},
    },
    "strong_wind": {
        "label": "大风", "category": "wind", "severity": 2,
        "desc": "强侧风，树木与雨雪粒子横飞",
        "params": {"cloudiness": 45.0, "wind_intensity": 90.0,
                   "sun_altitude_angle": 50.0},
    },
    "wet_road": {
        "label": "雨后湿滑路面", "category": "road", "severity": 1,
        "desc": "雨停但路面潮湿、积水和反光明显；仅模拟湿滑视觉，不改变轮胎摩擦",
        "params": {"cloudiness": 60.0, "precipitation": 0.0,
                   "precipitation_deposits": 60.0, "wetness": 90.0,
                   "sun_altitude_angle": 30.0, "fog_density": 5.0,
                   "fog_distance": 200.0},
    },
    # ---------- 弱光 ----------
    "dawn": {
        "label": "清晨", "category": "light", "severity": 1,
        "desc": "低角度晨光，长阴影",
        "params": {"cloudiness": 40.0, "sun_azimuth_angle": 90.0,
                   "sun_altitude_angle": 8.0, "fog_density": 5.0,
                   "fog_distance": 100.0},
    },
    "dusk": {
        "label": "黄昏", "category": "light", "severity": 1,
        "desc": "低角度夕照，逆光风险高",
        "params": {"cloudiness": 50.0, "sun_azimuth_angle": 270.0,
                   "sun_altitude_angle": 6.0, "fog_density": 5.0,
                   "fog_distance": 100.0},
    },
    "night": {
        "label": "夜晚", "category": "light", "severity": 2,
        "desc": "无自然光，仅车灯与路灯照明",
        "params": {"cloudiness": 20.0, "sun_altitude_angle": -90.0},
    },
    # ---------- 极端 ----------
    "heavy_rain": {
        "label": "暴雨", "category": "rain", "severity": 3,
        "desc": "短时强降水，能见度约 60 m，路面积水严重",
        "params": {"cloudiness": 100.0, "precipitation": 100.0,
                   "precipitation_deposits": 85.0, "wind_intensity": 70.0,
                   "sun_altitude_angle": 5.0, "wetness": 95.0,
                   "fog_density": 25.0, "fog_distance": 60.0,
                   "fog_falloff": 1.5, "scattering_intensity": 0.8},
    },
    "thunderstorm": {
        "label": "雷暴", "category": "rain", "severity": 3,
        "desc": "暴风骤雨、天光压暗，模拟恶劣天气接管场景",
        "params": {"cloudiness": 100.0, "precipitation": 95.0,
                   "precipitation_deposits": 90.0, "wind_intensity": 90.0,
                   "sun_altitude_angle": -5.0, "wetness": 100.0,
                   "fog_density": 35.0, "fog_distance": 50.0,
                   "fog_falloff": 1.2, "scattering_intensity": 0.6},
    },
    "dense_fog": {
        "label": "浓雾/团雾", "category": "fog", "severity": 3,
        "desc": "能见度 20 m 级团雾，激光雷达与相机同时退化",
        "params": {"cloudiness": 90.0, "sun_altitude_angle": 15.0,
                   "wetness": 30.0, "wind_intensity": 3.0,
                   "fog_density": 95.0, "fog_distance": 20.0,
                   "fog_falloff": 1.2},
    },
    "heavy_snow": {
        "label": "大雪", "category": "snow", "severity": 3,
        "desc": "持续大雪，积雪快速累积，车道线被覆盖",
        "params": {"cloudiness": 100.0, "precipitation": 80.0,
                   "precipitation_deposits": 90.0, "wind_intensity": 45.0,
                   "sun_altitude_angle": 5.0, "wetness": 40.0,
                   "fog_density": 25.0, "fog_distance": 90.0},
    },
    "blizzard": {
        "label": "暴风雪", "category": "snow", "severity": 3,
        "desc": "风吹雪、白雾弥漫，能见度 40 m 以内",
        "params": {"cloudiness": 100.0, "precipitation": 100.0,
                   "precipitation_deposits": 100.0, "wind_intensity": 95.0,
                   "sun_altitude_angle": -10.0, "wetness": 40.0,
                   "fog_density": 45.0, "fog_distance": 40.0,
                   "fog_falloff": 1.2},
    },
    "dust_storm": {
        "label": "沙尘暴", "category": "dust", "severity": 3,
        "desc": "强沙尘、黄褐色天空，能见度 60 m 级",
        "params": {"cloudiness": 60.0, "wind_intensity": 90.0,
                   "sun_altitude_angle": 20.0, "wetness": 0.0,
                   "fog_density": 55.0, "fog_distance": 60.0,
                   "fog_falloff": 1.2, "dust_storm": 100.0,
                   "scattering_intensity": 0.5},
    },
    "icing": {
        "label": "路面结冰", "category": "road", "severity": 3,
        "desc": "低温高湿、降水沉积与湿滑反光的结冰外观；不自动改变车辆附着系数",
        "params": {"cloudiness": 90.0, "precipitation": 20.0,
                   "precipitation_deposits": 100.0, "wind_intensity": 20.0,
                   "sun_altitude_angle": 5.0, "wetness": 100.0,
                   "fog_density": 20.0, "fog_distance": 100.0},
    },
    "hurricane": {
        "label": "台风", "category": "wind", "severity": 3,
        "desc": "极端风雨，风场与降水均拉满，用于极限鲁棒性测试",
        "params": {"cloudiness": 100.0, "precipitation": 100.0,
                   "precipitation_deposits": 90.0, "wind_intensity": 100.0,
                   "sun_altitude_angle": 0.0, "wetness": 100.0,
                   "fog_density": 30.0, "fog_distance": 80.0},
    },
}

#: 中文与常用口语映射到预设键
_ALIASES: Dict[str, str] = {
    "晴天": "clear", "晴朗": "clear", "sunny": "clear",
    "多云": "cloudy", "cloud": "cloudy",
    "阴天": "overcast", "阴": "overcast",
    "小雨": "light_rain", "毛毛雨": "light_rain", "drizzle": "light_rain",
    "中雨": "rain", "雨天": "rain", "下雨": "rain", "rainy": "rain",
    "薄雾": "light_fog", "轻雾": "light_fog", "mist": "light_fog",
    "雾": "fog", "雾天": "fog", "大雾": "dense_fog", "浓雾": "dense_fog",
    "团雾": "dense_fog", "foggy": "dense_fog",
    "小雪": "snow", "下雪": "snow", "雪天": "snow", "snowy": "snow",
    "大雪": "heavy_snow",
    "大风": "strong_wind", "强风": "strong_wind", "windy": "strong_wind",
    "湿滑": "wet_road", "积水": "wet_road", "雨后": "wet_road",
    "清晨": "dawn", "黎明": "dawn", "早晨": "dawn",
    "黄昏": "dusk", "傍晚": "dusk", "日落": "dusk",
    "夜晚": "night", "夜间": "night", "晚上": "night", "night_mode": "night",
    "暴雨": "heavy_rain", "大雨": "heavy_rain", "强降雨": "heavy_rain",
    "storm_rain": "heavy_rain", "rainstorm": "heavy_rain",
    "雷暴": "thunderstorm", "打雷": "thunderstorm", "雷雨": "thunderstorm",
    "暴风雪": "blizzard", "风吹雪": "blizzard", "snowstorm": "blizzard",
    "沙尘暴": "dust_storm", "沙尘": "dust_storm", "sandstorm": "dust_storm",
    "结冰": "icing", "冰面": "icing", "冻雨": "icing", "ice": "icing",
    "台风": "hurricane", "飓风": "hurricane", "极端风雨": "hurricane",
}

#: 随机极端天气的候选（勾选 severity == 3 的全部预设）
EXTREME_PRESETS: List[str] = [k for k, v in PRESETS.items() if v["severity"] >= 3]


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------

def _clamp(field: str, value: float) -> float:
    lo, hi = FIELD_RANGES[field]
    return max(lo, min(hi, float(value)))


def _normalize_name(preset: str) -> str:
    name = str(preset or "").strip()
    key = name.lower().replace("-", "_").replace(" ", "_")
    if key in PRESETS:
        return key
    if name in _ALIASES:
        return _ALIASES[name]
    if key in _ALIASES:
        return _ALIASES[key]
    for k, v in PRESETS.items():
        if v["label"] == name:
            return k
    return ""


def resolve_name(preset: str) -> str:
    """把中文/别名/大小写变体解析成预设键，未知返回空串。"""
    return _normalize_name(preset)


def _clamp_all(params: Dict[str, float]) -> Dict[str, float]:
    return {k: round(_clamp(k, params.get(k, BASE_PARAMS[k])), 3) for k in FIELD_RANGES}


def _apply_intensity(params: Dict[str, float], category: str, intensity: float) -> None:
    """就地按强度缩放参数。intensity=1 表示预设原值。"""
    intensity = max(0.2, min(2.0, float(intensity)))
    if abs(intensity - 1.0) < 1e-6:
        return

    for field in _SCALE_FIELDS:
        if params.get(field, 0.0) > 0.0:
            params[field] = params[field] * intensity

    # 雾越浓能见度越短：fog_distance 与强度反向
    if params.get("fog_density", 0.0) > 0.0 and params.get("fog_distance", 0.0) > 0.0:
        params["fog_distance"] = params["fog_distance"] / intensity

    # 恶劣天气越强，天光越暗
    if category in _DARKEN_CATEGORIES:
        params["sun_altitude_angle"] = params.get("sun_altitude_angle", 70.0) - (intensity - 1.0) * 15.0


def _apply_overrides(params: Dict[str, float], overrides: Optional[Dict[str, Any]]) -> None:
    if not overrides:
        return
    alias = {
        "rain": "precipitation",
        "snow": "precipitation",
        "fog": "fog_density",
        "visibility": "fog_distance",
        "wind": "wind_intensity",
        "cloud": "cloudiness",
        "water": "wetness",
        "sun_alt": "sun_altitude_angle",
        "sun_az": "sun_azimuth_angle",
        "sand": "dust_storm",
    }
    for k, v in overrides.items():
        key = alias.get(str(k), str(k))
        if key in FIELD_RANGES and v is not None:
            try:
                params[key] = float(v)
            except (TypeError, ValueError) as exc:
                raise WeatherError(f"天气字段 {key} 必须是数字，收到 {v!r}") from exc


#: 强度倍率允许范围
INTENSITY_MIN = 0.2
INTENSITY_MAX = 2.0


def normalize_intensity(value: Any) -> Tuple[float, float]:
    """把外部传入的强度转成浮点数并限制到允许范围。

    Returns:
        ``(effective_value, requested_value)``；非法输入抛 ``WeatherError``。
    """
    try:
        requested = float(value)
    except (TypeError, ValueError) as exc:
        raise WeatherError(f"intensity 必须是数字，收到 {value!r}") from exc
    if not math.isfinite(requested):
        raise WeatherError(f"intensity 必须是有限数值，收到 {value!r}")
    effective = max(INTENSITY_MIN, min(INTENSITY_MAX, requested))
    return effective, requested


def clamp_transition(value: Any, maximum: float = 30.0) -> float:
    """校验并限制天气过渡秒数。"""
    try:
        seconds = float(value or 0.0)
    except (TypeError, ValueError) as exc:
        raise WeatherError(f"transition 必须是数字，收到 {value!r}") from exc
    if not math.isfinite(seconds):
        raise WeatherError(f"transition 必须是有限数值，收到 {value!r}")
    return max(0.0, min(maximum, seconds))


def merge_overrides(params: Dict[str, float],
                    overrides: Optional[Dict[str, Any]]) -> Dict[str, float]:
    """在已有参数字典上覆盖显式字段，支持 rain/fog 等短名。"""
    _apply_overrides(params, overrides)
    return params


def patch_params(current: Dict[str, float],
                 overrides: Optional[Dict[str, Any]] = None,
                 intensity: Any = 1.0,
                 category: str = "custom") -> Dict[str, float]:
    """在“当前天气参数”上做增量调整，而不是先重置到某个预设。"""
    params = _clamp_all(dict(current or {}))
    effective_intensity, _ = normalize_intensity(intensity)
    if abs(effective_intensity - 1.0) > 1e-6:
        _apply_intensity(params, category, effective_intensity)
    merge_overrides(params, overrides)
    return _clamp_all(params)


# ---------------------------------------------------------------------------
# 对外 API
# ---------------------------------------------------------------------------

def build(preset: str = "clear", intensity: float = 1.0,
          overrides: Optional[Dict[str, Any]] = None,
          jitter: float = 0.0, seed: Optional[int] = None) -> Tuple[str, Dict[str, float]]:
    """生成一套天气参数。

    Args:
        preset: 预设键或中文别名（见 PRESETS）。
        intensity: 强度倍率 0.2~2.0，1.0 为预设原值。
        overrides: 直接覆盖字段，如 {"precipitation": 100, "wind_intensity": 80}；
                   也支持短名 rain/fog/visibility/wind/cloud/water/sand。
        jitter: 随机扰动比例（0.1 = ±10%），用于批量生成不同强度的同类天气。
        seed: 随机种子，保证可复现。

    Returns:
        (预设键, 参数字典)
    """
    key = _normalize_name(preset)
    if not key:
        raise WeatherError(f"未知天气预设: {preset}；可用预设见 list_presets()")

    effective_intensity, _ = normalize_intensity(intensity)
    params = dict(BASE_PARAMS)
    params.update(PRESETS[key]["params"])
    _apply_intensity(params, PRESETS[key]["category"], effective_intensity)
    merge_overrides(params, overrides)

    try:
        jitter_value = float(jitter or 0.0)
    except (TypeError, ValueError) as exc:
        raise WeatherError(f"jitter 必须是数字，收到 {jitter!r}") from exc
    if not math.isfinite(jitter_value):
        raise WeatherError(f"jitter 必须是有限数值，收到 {jitter!r}")

    if jitter_value > 0:
        rng = random.Random(seed)
        for field in FIELD_RANGES:
            base = params.get(field, BASE_PARAMS[field])
            if base == 0:
                continue
            params[field] = base * (1.0 + rng.uniform(-jitter_value, jitter_value))

    return key, _clamp_all(params)


def random_extreme(seed: Optional[int] = None,
                   intensity_range: Tuple[float, float] = (1.0, 1.4),
                   candidates: Optional[List[str]] = None) -> Tuple[str, Dict[str, float]]:
    """从极端天气里随机抽一套参数。"""
    pool = [k for k in (candidates or EXTREME_PRESETS) if k in PRESETS]
    if not pool:
        pool = list(EXTREME_PRESETS)
    rng = random.Random(seed)
    key = rng.choice(pool)
    lo, hi = intensity_range
    intensity = rng.uniform(lo, hi)
    return build(key, intensity=intensity, seed=seed)


def blend(a: Dict[str, float], b: Dict[str, float], t: float) -> Dict[str, float]:
    """两套天气参数线性插值，t=0 取 a，t=1 取 b。"""
    t = max(0.0, min(1.0, float(t)))
    out: Dict[str, float] = {}
    for field in FIELD_RANGES:
        av = float(a.get(field, BASE_PARAMS[field]))
        bv = float(b.get(field, BASE_PARAMS[field]))
        out[field] = round(av + (bv - av) * t, 3)
    return out


def from_carla(weather: Any) -> Dict[str, float]:
    """读取 carla.WeatherParameters 当前值（缺失字段回落到基准值）。"""
    out = {}
    for field in FIELD_RANGES:
        try:
            out[field] = float(getattr(weather, field))
        except Exception:
            out[field] = BASE_PARAMS[field]
    return out


def to_carla(params: Dict[str, float], carla_module: Any) -> Any:
    """参数字典 -> carla.WeatherParameters；旧版本不支持的字段自动跳过。"""
    weather = carla_module.WeatherParameters()
    for field, value in params.items():
        if field not in FIELD_RANGES:
            continue
        try:
            setattr(weather, field, float(value))
        except Exception:
            continue
    return weather


def list_presets(include_non_extreme: bool = True) -> List[Dict[str, Any]]:
    """返回预设目录（按等级、名称排序），供工具与文档使用。"""
    items = []
    for key, meta in PRESETS.items():
        if not include_non_extreme and meta["severity"] < 3:
            continue
        items.append({
            "name": key,
            "label": meta["label"],
            "category": meta["category"],
            "severity": meta["severity"],
            "severity_label": SEVERITY_LABELS[meta["severity"]],
            "desc": meta["desc"],
            "extreme": meta["severity"] >= 3,
            "params": dict(BASE_PARAMS, **meta["params"]),
        })
    return items


def format_catalog(include_non_extreme: bool = True) -> str:
    """给对话用的预设清单文本。"""
    rows = ["可用天气预设："]
    for item in list_presets(include_non_extreme=include_non_extreme):
        mark = "🔥" if item["extreme"] else "•"
        rows.append(f"{mark} {item['name']}（{item['label']}，{item['severity_label']}）：{item['desc']}")
    rows.append("")
    rows.append("提示：任何预设都可以用 intensity 加倍（0.2~2.0），例如暴雨 intensity=1.5 就是特大暴雨。")
    return "\n".join(rows)


def visibility_text(params: Dict[str, float], detailed: bool = False) -> str:
    """解释 CARLA 雾参数，避免把无雾时的 fog_distance=0 误报成零能见度。

    CARLA 的 fog_distance 更接近“雾开始生效的距离”，并非气象学能见度测量值。
    """
    density = float(params.get("fog_density", 0.0) or 0.0)
    distance = float(params.get("fog_distance", 0.0) or 0.0)

    if density <= 0.0:
        return "无明显雾，视野不受雾参数限制" if detailed else "良好"
    if distance > 0.0:
        if detailed:
            return (f"雾浓度 {density:.0f}%，雾效起始距离约 {distance:.0f} m"
                    "（非气象学能见度）")
        return f"雾效起始约 {distance:.0f} m"
    if detailed:
        return f"雾浓度 {density:.0f}%，未配置有效的雾效起始距离"
    return "有雾"


def describe(preset: str, params: Dict[str, float]) -> str:
    """中文一句话摘要，带关键指标。"""
    key = _normalize_name(preset)
    meta = PRESETS.get(key, {})
    label = meta.get("label", preset)
    parts = [
        f"云量 {params['cloudiness']:.0f}%",
        f"降水 {params['precipitation']:.0f}%",
        f"风力 {params['wind_intensity']:.0f}%",
        f"雾效 {visibility_text(params)}",
        f"路面湿度 {params['wetness']:.0f}%",
    ]
    if params.get("dust_storm", 0) > 0:
        parts.append(f"沙尘 {params['dust_storm']:.0f}%")
    if params["sun_altitude_angle"] < 0:
        parts.append("无自然光")
    return f"{label}：" + "，".join(parts)


def nearest_preset(params: Dict[str, float]) -> Tuple[str, str, float]:
    """找与当前参数最接近的预设。

    Returns:
        (预设键, 中文名, 归一化距离)；距离越小越像，>0.35 基本可以认为不是标准预设。
    """
    best_key, best_score = "", float("inf")
    for key, meta in PRESETS.items():
        ref = _clamp_all(dict(BASE_PARAMS, **meta["params"]))
        score = 0.0
        for field, (lo, hi) in FIELD_RANGES.items():
            span = max(1.0, hi - lo)
            score += ((params.get(field, ref[field]) - ref[field]) / span) ** 2
        if score < best_score:
            best_key, best_score = key, score
    meta = PRESETS.get(best_key, {})
    return best_key, meta.get("label", best_key), round(best_score ** 0.5, 3)


def diff_summary(before: Dict[str, float], after: Dict[str, float]) -> str:
    """列出变化最大的几个字段，用于"天气已变更"提示。"""
    changes = []
    for field in FIELD_RANGES:
        d = after.get(field, 0.0) - before.get(field, 0.0)
        if abs(d) >= 1.0:
            changes.append(f"{field} {before.get(field, 0):.0f}→{after.get(field, 0):.0f}")
    return "；".join(changes[:6]) if changes else "参数基本未变"
