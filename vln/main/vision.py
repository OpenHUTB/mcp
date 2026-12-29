"""Detect the requested landmark and estimate its range from AirSim RGB-D."""

import math
from contextlib import closing, contextmanager
from dataclasses import dataclass, replace
from time import monotonic, sleep

import airsim
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from camera import CameraFeed, UltralyticsDetector, aim_camera
from flight import CAMERA, VEHICLE, NavigationStopped, airsim_xyz


WINDOW_TITLE = "CarlaAir YOLO | Esc to close"
FONT_PATH = r"C:\Windows\Fonts\msyh.ttc"


def draw_box(canvas, overlay, box, label, color, font):
    overlay.rectangle(box, outline=color, width=3)
    _, _, width, height = overlay.textbbox((0, 0), label, font=font, anchor="lt")
    x = max(0, min(box[0], canvas.width - width - 12))
    y = max(0, box[1] - height - 10)
    overlay.rectangle((x, y, x + width + 12, y + height + 10), fill=(19, 24, 31))
    overlay.text((x + 6, y + 5), label, fill="white", font=font, anchor="lt")


class Preview:
    def __init__(self, name):
        self.name = name
        self.status = "正在连接相机"
        self.font = ImageFont.truetype(FONT_PATH, 22)
        cv2.namedWindow(WINDOW_TITLE, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW_TITLE, 960, 720)
        self.show(np.zeros((720, 960, 3), dtype=np.uint8), (), {})

    def poll(self):
        key = cv2.waitKey(20) & 0xFF
        try:
            visible = cv2.getWindowProperty(WINDOW_TITLE, cv2.WND_PROP_VISIBLE) > 0
        except cv2.error:  # Win32 can remove the window before querying its state.
            visible = False
        if key == 27 or not visible:
            raise NavigationStopped("cancelled", "已关闭检测窗口，停止导航。")

    def show(self, frame, boxes, names):
        canvas = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        overlay = ImageDraw.Draw(canvas)
        for detection in boxes:
            label = names[int(detection[-1])]
            color = (62, 224, 143) if label == self.name else (104, 172, 255)
            draw_box(canvas, overlay, tuple(map(round, detection[:4])),
                     f"{label} {detection[-2]:.2f}", color, self.font)
        overlay.rectangle((0, canvas.height - 34, canvas.width, canvas.height), fill=(19, 24, 31))
        overlay.text((10, canvas.height - 30), f"目标 {self.name}  |  {self.status}",
                     fill="white", font=self.font, anchor="lt")
        cv2.imshow(WINDOW_TITLE, cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR))

    def close(self):
        cv2.destroyAllWindows()


class HeadlessPreview:
    def __init__(self, name):
        self.name = name
        self.status = ""

    def poll(self):
        sleep(0.01)

    def show(self, frame, boxes, names):
        pass

    def close(self):
        pass


@dataclass
class TargetView:
    image: np.ndarray
    box: tuple
    confidence: float
    range_m: float | None
    point: np.ndarray | None
    direction: np.ndarray
    source: str = "yoloe"
    confirmation: str | None = None

    def save(self, path, name):
        canvas = Image.fromarray(cv2.cvtColor(self.image, cv2.COLOR_BGR2RGB))
        overlay = ImageDraw.Draw(canvas)
        font = ImageFont.truetype(FONT_PATH, 22)
        distance = f" · {self.range_m:.1f} m" if self.range_m is not None else ""
        label = f"{name} · {self.confidence:.2f}{distance}"
        draw_box(canvas, overlay, self.box, label, (62, 224, 143), font)
        canvas.save(path)


def box_ray(box, rgb_shape, fov):
    height, width = rgb_shape[:2]
    x1, y1, x2, y2 = box
    focal = width / (2 * math.tan(math.radians(fov) / 2))
    ray = np.array([1, (x1 + x2 - width + 1) / (2 * focal), (y1 + y2 - height + 1) / (2 * focal)])
    return ray / np.linalg.norm(ray)


def range_to_mask(depth, mask, rgb_shape, fov):
    height, width = depth.shape
    inside = cv2.resize(mask.astype(np.uint8), (width, height), interpolation=cv2.INTER_NEAREST)
    interior = cv2.erode(inside, np.ones((3, 3), np.uint8))
    valid = (interior > 0) & np.isfinite(depth) & (depth >= 0.5) & (depth <= 250)
    if np.count_nonzero(valid) < max(9, 0.3 * np.count_nonzero(interior)):
        return None, None
    distance = float(np.median(depth[valid]))
    rows, columns = np.nonzero(valid & (np.abs(depth - distance) <= max(1, distance * 0.08)))
    if not rows.size:
        return None, None
    y = float(np.median(rows)) * rgb_shape[0] / height
    x = float(np.median(columns)) * rgb_shape[1] / width
    return distance, box_ray((x, y, x, y), rgb_shape, fov)


def range_to_box(depth, box, rgb_shape, fov):
    height, width = rgb_shape[:2]
    depth_height, depth_width = depth.shape
    x1, y1, x2, y2 = box
    u, v = (x1 + x2) / 2, (y1 + y2) / 2
    dx, dy = max(1, (x2 - x1) * 0.16), max(1, (y2 - y1) * 0.16)
    cx, cy = (width - 1) / 2, (height - 1) / 2
    # AirSim's capture modes may have different aspect ratios. With a common
    # horizontal FOV their pixel scales differ by the image widths on both axes.
    scale = depth_width / width
    pu = (depth_width - 1) / 2 + (u - cx) * scale
    pv = (depth_height - 1) / 2 + (v - cy) * scale
    if not (0 <= pu < depth_width and 0 <= pv < depth_height):
        return None, None
    left = max(0, math.floor(pu - dx * scale))
    right = min(depth_width, math.ceil(pu + dx * scale) + 1)
    top = max(0, math.floor(pv - dy * scale))
    bottom = min(depth_height, math.ceil(pv + dy * scale) + 1)
    region = depth[top:bottom, left:right]
    valid = region[np.isfinite(region) & (region > 0.5) & (region < 250)]
    if valid.size < max(3, region.size * 0.3):
        return None, None
    return float(np.median(valid)), box_ray(box, rgb_shape, fov)


def world_ray(ray, orientation):
    vector = np.array([orientation.x_val, orientation.y_val, orientation.z_val])
    twice_cross = 2 * np.cross(vector, ray)
    return ray + orientation.w_val * twice_cross + np.cross(vector, twice_cross)


def overlap(first, second):
    width = max(0, min(first[2], second[2]) - max(first[0], second[0]))
    height = max(0, min(first[3], second[3]) - max(first[1], second[1]))
    common = width * height
    area = (first[2] - first[0]) * (first[3] - first[1]) + (second[2] - second[0]) * (second[3] - second[1])
    return common / max(1, area - common)


def projects_into_boxes(point, frame, boxes, fov):
    camera = frame.rgb
    relative = world_ray(point - airsim_xyz(camera.camera_position), camera.camera_orientation.conjugate())
    if relative[0] <= 0:
        return False
    height, width = frame.image.shape[:2]
    focal = width / (2 * math.tan(math.radians(fov) / 2))
    x, y = np.array([(width - 1) / 2, (height - 1) / 2]) + focal * relative[1:] / relative[0]
    for left, top, right, bottom, *_ in boxes:
        x_margin = max(3, (right - left) * 0.15)
        y_margin = max(3, (bottom - top) * 0.15)
        if left - x_margin <= x <= right + x_margin and top - y_margin <= y <= bottom + y_margin:
            return True
    return False


class TargetWatch:
    """Poll confirmations during movement and finish the last one after stopping."""

    def __init__(self, vision, expected=None):
        self.vision = vision
        self.expected = expected
        self.started = monotonic()
        self.pending = None
        self.last_direction = None
        self.last_visible = None
        self.last_checked_frame = self.started

    def _poll(self):
        self.vision.show_live()
        try:
            direction = next(self.pending)
            if direction is not None:
                self.last_direction = direction
        except StopIteration as finished:
            self.pending = None
            return finished.value
        return None

    def __call__(self):
        if self.pending is None:
            self.pending = self.vision.confirmation(self.expected, moving=True, after=self.started,
                                                    recovery=self.expected is not None)
        view = self._poll()
        if self.expected is not None:
            _, detection = self.vision.feed.latest()
            if detection is not None and detection.frame.started > self.last_checked_frame:
                self.last_checked_frame = detection.frame.started
                boxes = self.vision.target_boxes(detection, self.vision.tracking_confidence)
                if projects_into_boxes(self.expected, detection.frame, boxes, self.vision.fov):
                    self.last_visible = detection.frame.started
        if view is not None and view.point is not None:
            self.started = monotonic()
            return view
        return None

    def finish(self):
        while self.pending is not None:
            view = self._poll()
            if view is not None:
                return view
        return None

    def close(self):
        if self.pending is not None:
            self.pending.close()


class Vision:
    def __init__(self, client, model, name, device, confidence, *,
                 detector=None, headless=False, check_cancel=None, accept_candidate=None):
        self.client = client
        self.names = model.names
        self.class_ids = {label: index for index, label in self.names.items()}
        if name not in self.class_ids:
            raise ValueError(f"当前 YOLO 权重中没有类别「{name}」。")
        self.class_id = self.class_ids[name]
        self.confidence = confidence
        self.tracking_confidence = min(confidence, max(0.12, confidence * 0.65))
        self.recovery_confidence = min(self.tracking_confidence, max(0.12, confidence * 0.5))
        info = client.simGetCameraInfo(CAMERA, vehicle_name=VEHICLE)
        self.fov = info.fov
        if not 0 < self.fov < 180:
            raise RuntimeError(f"相机返回无效视场角 {self.fov}。")
        aircraft = client.simGetVehiclePose(vehicle_name=VEHICLE)
        world_to_body = aircraft.orientation.conjugate()
        offset = world_ray(airsim_xyz(info.pose.position) - airsim_xyz(aircraft.position), world_to_body)
        self.mount = airsim.Pose(airsim.Vector3r(*map(float, offset)), world_to_body * info.pose.orientation)
        self.preview = HeadlessPreview(name) if headless else Preview(name)
        self.feed = CameraFeed(detector or UltralyticsDetector(model, device, self.recovery_confidence))
        self.check_cancel = check_cancel
        self.accept_candidate = accept_candidate
        self.displayed = None
        self.displayed_boxes = ()
        self.displayed_status = None

    def set_target(self, name):
        self.class_id = self.class_ids[name]
        self.preview.name = name
        self.displayed_status = None

    def close(self):
        self.preview.close()
        self.feed.close()

    def restore_camera(self):
        self.client.simSetCameraPose(CAMERA, self.mount, vehicle_name=VEHICLE)

    def aim(self, direction, yaw_offset=0, pitch_offset=0):
        aircraft = self.client.simGetVehiclePose(vehicle_name=VEHICLE)
        aim_camera(self.client, self.mount.position, aircraft, direction, yaw_offset, pitch_offset)

    @contextmanager
    def stabilize_camera(self, point):
        def update(target):
            self.feed.set_camera_target(target, self.mount.position)

        update(point)
        try:
            yield update
        finally:
            update(None)

    def show_live(self):
        if self.check_cancel is not None:
            self.check_cancel()
        self.preview.poll()
        frame, detection = self.feed.latest()
        if frame is None:
            return
        boxes = ()
        if (detection is not None and frame.started - detection.frame.started <= 0.2
                and (self.displayed is None or detection.frame.started >= self.displayed.started)):
            frame = detection.frame
            boxes = [box for box in detection.boxes if box[-2] >= self.confidence]
        if (frame is not self.displayed or boxes != self.displayed_boxes
                or self.preview.status != self.displayed_status):
            self.preview.show(frame.image, boxes, self.names)
            self.displayed = frame
            self.displayed_boxes = boxes
            self.displayed_status = self.preview.status

    def target_boxes(self, detection, confidence):
        return [box for box in detection.boxes if int(box[-1]) == self.class_id and box[-2] >= confidence]

    def locate(self, detection, boxes, expected, previous=None, recovery=False):
        frame = detection.frame.image
        rgb, distance = detection.frame.rgb, detection.frame.depth
        depth = np.asarray(distance.image_data_float, dtype=np.float32).reshape(distance.height, distance.width)
        camera_origin = airsim_xyz(distance.camera_position)
        candidates = []
        indices = {id(box): index for index, box in enumerate(detection.boxes)}
        for raw_box in boxes:
            box = tuple(map(round, raw_box[:4]))
            direction = world_ray(box_ray(box, frame.shape, self.fov), rgb.camera_orientation)
            measured, ray = range_to_box(depth, box, frame.shape, self.fov)
            mask = None
            source = "yoloe"
            index = indices[id(raw_box)]
            if detection.specialist_start is not None and index >= detection.specialist_start:
                source = "town10hd"
            if detection.masks is not None:
                mask = detection.masks[index]
                if mask is not None:
                    measured, ray = range_to_mask(depth, mask, frame.shape, self.fov)
            point = None
            if measured is not None:
                point = camera_origin + world_ray(ray, distance.camera_orientation) * measured
            if previous is not None:
                earlier_frame, earlier_boxes = previous
                if point is None or not projects_into_boxes(point, earlier_frame, earlier_boxes, self.fov):
                    continue
            view = TargetView(frame, box, float(raw_box[-2]), measured, point, direction, source)
            if expected is None and self.accept_candidate is not None:
                if point is None:
                    continue
                confirmation = self.accept_candidate(view, mask, detection.frame.started)
                if not confirmation:
                    continue
                if isinstance(confirmation, str):
                    view = replace(view, confirmation=confirmation)
            candidates.append(view)
        if expected is None:
            return max(candidates, key=lambda item: item.confidence, default=None)
        # Keep the same landmark when two objects of the same class are visible.
        radius = min(12.0, max(3.0, float(np.linalg.norm(expected - camera_origin)) * 0.12))
        if recovery:
            radius = min(radius, 2.0)
        matched = [(float(np.linalg.norm(item.point - expected)), item) for item in candidates if item.point is not None]
        closest = min(matched, key=lambda pair: pair[0], default=None)
        return closest[1] if closest is not None and closest[0] <= radius else None

    def confirmation(self, expected=None, *, moving=False, after=None, recovery=False):
        # Stationary checks start after the camera adjustment. Moving checks use the action's start.
        if after is None:
            after = monotonic()
        while True:
            _, first = self.feed.latest()
            if first is not None and first.frame.started >= after:
                break
            yield
        confidence = self.confidence
        if expected is not None:
            confidence = self.recovery_confidence if recovery else self.tracking_confidence
        candidates = self.target_boxes(first, confidence)
        if not candidates:
            return None
        if expected is None and self.accept_candidate is None:
            candidates = [max(candidates, key=lambda item: item[-2])]
        ticket = self.feed.request_depth()
        try:
            if moving:
                ray = box_ray(candidates[0][:4], first.frame.image.shape, self.fov)
                yield world_ray(ray, first.frame.rgb.camera_orientation)
            while not ticket.done():
                yield
            second = ticket.result()
        finally:
            ticket.cancel()
        second_boxes = self.target_boxes(second, confidence)
        if expected is None and self.accept_candidate is not None:
            return self.locate(second, second_boxes, expected)
        if moving:
            # Image boxes shift during a turn even when the landmark stays put.
            return self.locate(second, second_boxes, expected, previous=(first.frame, candidates), recovery=recovery)
        matching = [box for box in second_boxes
                    if any(overlap(box[:4], candidate[:4]) >= 0.25 for candidate in candidates)]
        return self.locate(second, matching, expected, recovery=recovery) if matching else None

    def confirm(self, expected=None, *, recovery=False, deadline=None):
        with closing(self.confirmation(expected, recovery=recovery)) as pending:
            while deadline is None or monotonic() < deadline:
                self.show_live()
                if deadline is not None and monotonic() >= deadline:
                    break
                try:
                    next(pending)
                except StopIteration as finished:
                    return finished.value if deadline is None or monotonic() < deadline else None
        return None

    def confirm_with_grace(self, direction, expected, seconds):
        self.aim(direction)
        deadline = monotonic() + seconds
        view = self.confirm(expected, deadline=deadline)
        if view is not None:
            return view

        self.preview.status = f"短暂丢失目标 · 等待复核（最多 {seconds:g} 秒）"
        while monotonic() < deadline:
            view = self.confirm(expected, recovery=True, deadline=deadline)
            if view is not None:
                return view
        return None

    def watch_for_target(self, expected=None):
        return closing(TargetWatch(self, expected))

    def acquire_range(self, direction, expected=None):
        offsets = ((0, 0), (-12, 0), (12, 0), (0, -12), (0, 12))
        if expected is not None:
            offsets += ((-24, 0), (24, 0))
        attempts = [(yaw, pitch, False) for yaw, pitch in offsets]
        if expected is not None:
            attempts.extend((yaw, pitch, True) for yaw, pitch in ((0, 0), (12, -12), (-12, -12), (12, 0), (-12, 0)))
        for yaw, pitch, recovery in attempts:
            self.aim(direction, yaw_offset=yaw, pitch_offset=pitch)
            for _ in range(2 if recovery else 1):
                view = self.confirm(expected, recovery=recovery, deadline=monotonic() + 6)
                if view is not None and view.point is not None:
                    return view
        return None
