"""Capture and analyse the newest AirSim frames without blocking navigation."""

import math
from concurrent.futures import Future
from dataclasses import dataclass
from threading import Condition, Event, Lock, Thread
from time import monotonic

import airsim
import cv2
import numpy as np

from flight import AIRSIM_PORT, CAMERA, HOST, VEHICLE, airsim_xyz


CAPTURE_HZ = 10
DETECTION_HZ = 7


def aim_camera(client, mount_position, aircraft, direction, yaw_offset=0, pitch_offset=0):
    pitch = math.atan2(-direction[2], math.hypot(direction[0], direction[1])) + math.radians(pitch_offset)
    yaw = math.atan2(direction[1], direction[0]) + math.radians(yaw_offset)
    desired = airsim.to_quaternion(pitch, 0, yaw)
    relative = aircraft.orientation.conjugate() * desired
    client.simSetCameraPose(CAMERA, airsim.Pose(mount_position, relative), vehicle_name=VEHICLE)


@dataclass(frozen=True)
class Frame:
    started: float
    image: np.ndarray
    rgb: airsim.ImageResponse
    depth: airsim.ImageResponse | None


@dataclass(frozen=True)
class Detection:
    frame: Frame
    boxes: list
    masks: list | None = None
    specialist_start: int | None = None


class UltralyticsDetector:
    def __init__(self, model, device, confidence, *, segmentation=False, classes=None):
        self.model = model
        self.names = model.names
        self.device = device
        self.confidence = confidence
        self.segmentation = segmentation
        self.classes = classes

    def detect(self, frame):
        result = self.model.predict(
            frame.image, imgsz=640, conf=self.confidence, device=self.device,
            verbose=False, retina_masks=self.segmentation, classes=self.classes,
        )[0]
        masks = None
        if self.segmentation and frame.depth is not None and result.masks is not None:
            masks = list(result.masks.data.cpu().numpy().astype(np.uint8))
        return Detection(frame, result.boxes.data.cpu().tolist(), masks)


class LandmarkDetector:
    """Prefer Town10HD detections and use YOLOE for missed proposals and masks."""

    def __init__(self, open_detector, specialist, target_id, confidence, *, direct_score=None):
        self.open_detector = open_detector
        self.specialist = specialist
        self.target_id = target_id
        self.confidence = confidence
        self.direct_score = direct_score

    def detect(self, frame):
        fixed = self.specialist.detect(frame)
        boxes = [[*box[:-1], self.target_id] for box in fixed.boxes]
        strongest = max((box[-2] for box in boxes), default=0.0)
        enough_for_preview = frame.depth is None and strongest >= self.confidence
        enough_for_lock = self.direct_score is not None and strongest >= self.direct_score
        if enough_for_preview or enough_for_lock:
            return Detection(frame, boxes, specialist_start=0)
        base = self.open_detector.detect(frame)
        if not boxes:
            return base
        masks = None if base.masks is None else base.masks + [None] * len(boxes)
        return Detection(frame, base.boxes + boxes, masks, specialist_start=len(base.boxes))


class CameraFeed:
    def __init__(self, detector):
        self.detector = detector
        self.stopping = Event()
        self.changed = Condition()
        self.frame = None
        self.detection = None
        self.error = None
        self.depth_request = None
        self.depth_frame = None
        self.camera_lock = Lock()
        self.camera_target = None
        self.workers = [Thread(target=self._run, args=(job,), name=job.__name__, daemon=True)
                        for job in (self._capture, self._detect)]
        for worker in self.workers:
            worker.start()

    def _run(self, job):
        try:
            job()
        except Exception as error:
            with self.changed:
                self.error = error
                self.stopping.set()
                self.changed.notify_all()

    def _capture(self):
        client = airsim.MultirotorClient(HOST, AIRSIM_PORT, timeout_value=5)
        rgb_request = airsim.ImageRequest(CAMERA, airsim.ImageType.Scene, False, True)
        depth_request = airsim.ImageRequest(CAMERA, airsim.ImageType.DepthPerspective, True, False)
        try:
            while not self.stopping.is_set():
                with self.changed:
                    ticket, self.depth_request = self.depth_request, None
                with_depth = ticket is not None and not ticket.cancelled()
                start = monotonic()
                with self.camera_lock:
                    if self.camera_target is not None:
                        point, mount_position = self.camera_target
                        aircraft = client.simGetVehiclePose(vehicle_name=VEHICLE)
                        aim_camera(client, mount_position, aircraft, point - airsim_xyz(aircraft.position))
                requests = [rgb_request, depth_request] if with_depth else [rgb_request]
                images = client.simGetImages(requests, vehicle_name=VEHICLE)
                rgb = images[0]
                depth = images[1] if with_depth else None
                image = cv2.imdecode(np.frombuffer(rgb.image_data_uint8, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    raise RuntimeError("未获取到完整的无人机相机画面。")
                if depth is not None and (not depth.width or not depth.height):
                    raise RuntimeError("未获取到完整的无人机相机深度画面。")
                frame = Frame(start, image, rgb, depth)
                with self.changed:
                    self.frame = frame
                    if with_depth and not ticket.cancelled():
                        self.depth_frame = frame, ticket
                    self.changed.notify_all()
                self.stopping.wait(max(0.0, start + 1 / CAPTURE_HZ - monotonic()))
        finally:
            client.client.close()

    def _detect(self):
        last_start = -float("inf")
        while not self.stopping.is_set():
            with self.changed:
                self.changed.wait_for(lambda: self.stopping.is_set() or self.depth_frame is not None
                                      or (self.frame is not None and self.frame.started > last_start))
                if self.stopping.is_set():
                    return
                ticket = None
                if self.depth_frame is not None:
                    frame, ticket = self.depth_frame
                    self.depth_frame = None
                else:
                    frame = self.frame
            if ticket is not None and not ticket.set_running_or_notify_cancel():
                continue
            last_start = frame.started
            start = monotonic()
            detection = self.detector.detect(frame)
            with self.changed:
                self.detection = detection
            if ticket is not None:
                ticket.set_result(detection)
            self.stopping.wait(max(0.0, start + 1 / DETECTION_HZ - monotonic()))

    def request_depth(self):
        ticket = Future()
        with self.changed:
            self.depth_request = ticket
        return ticket

    def set_camera_target(self, point, mount_position):
        with self.camera_lock:
            self.camera_target = None if point is None else (point.copy(), mount_position)

    def latest(self):
        with self.changed:
            if self.error is not None:
                raise RuntimeError(f"相机或识别任务已停止。{self.error}") from self.error
            return self.frame, self.detection

    def close(self):
        with self.changed:
            self.stopping.set()
            self.changed.notify_all()
        for worker in self.workers:
            worker.join()
