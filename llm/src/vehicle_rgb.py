"""Single RGB exposure on an existing vehicle, without owning the world clock."""
import json
import re
from collections import deque
from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
from threading import Condition
from typing import Any, Literal
from uuid import uuid4

from .bounding_box_export import FrameImage

OUTPUT = Path(__file__).resolve().parents[1] / "output"
View = Literal["front", "rear", "left", "right"]
YAW = {"front": 0, "rear": 180, "left": -90, "right": 90}


def quick_rgb_args(text: str) -> dict | None:
    """Keep the local shortcut narrow so custom parameters reach the model."""
    match = re.fullmatch(
        r"(?:请)?(?:采集|拍摄|抓拍)\s*车辆\s*(?:ID)?\s*(\d+)\s*"
        r"(前视|后视|左视|右视)?\s*RGB(?:图像|照片)?"
        r"(?:\s*(\d+)\s*[x×*]\s*(\d+))?[。！]?", text, re.I)
    if not match:
        return None
    actor, view, width, height = match.groups()
    views = {"前视": "front", "后视": "rear", "左视": "left", "右视": "right"}
    args = {"vehicle_id": int(actor), "view": views.get(view, "front")}
    if width:
        args.update(width=int(width), height=int(height))
    return args


def _pose(transform: Any) -> dict:
    loc, rot = transform.location, transform.rotation
    return dict(x=loc.x, y=loc.y, z=loc.z, pitch=rot.pitch, yaw=rot.yaw,
                roll=rot.roll)


def _expose(world: Any, actor: Any, mount: Any, width: int, height: int,
            fov: float, timeout: float) -> tuple:
    blueprint = world.get_blueprint_library().find("sensor.camera.rgb")
    for key, value in (("image_size_x", width), ("image_size_y", height),
                       ("fov", fov)):
        blueprint.set_attribute(key, str(value))

    # GPU images can lag world ticks. Keep only a short history and accept
    # either callback order, without changing settings or driving sync ticks.
    ready = Condition()
    snapshots = deque(maxlen=64)
    images = deque(maxlen=2)

    def receive(buffer: deque, item: Any) -> None:
        with ready:
            buffer.append(item)
            ready.notify()

    def matched() -> tuple | None:
        return next(((s, i) for i in images for s in snapshots
                     if s.frame == i.frame), None)

    with ExitStack() as cleanup:
        tick_id = world.on_tick(lambda s: receive(snapshots, s))
        cleanup.callback(world.remove_on_tick, tick_id)
        camera = world.spawn_actor(blueprint, mount, attach_to=actor)

        def destroy() -> None:
            if camera.destroy() is False and camera.is_alive:
                raise RuntimeError(f"无法销毁 RGB 相机 {camera.id}")

        cleanup.callback(destroy)
        cleanup.callback(camera.stop)
        camera.listen(lambda i: receive(images, i))
        with ready:
            pair = ready.wait_for(matched, timeout)
        if not actor.is_alive:
            raise RuntimeError("目标车辆已消失")
        if not pair:
            raise TimeoutError("等待同帧 RGB 和世界快照超时，请确认仿真正在推进")
        snapshot, image = pair
        vehicle = snapshot.find(actor.id)
        if vehicle is None:
            raise RuntimeError("采集帧中找不到目标车辆")
        if ((image.width, image.height) != (width, height)
                or not image.raw_data or len(image.raw_data) != width * height * 4):
            raise ValueError("RGB 图像为空或尺寸不匹配")
        return image, vehicle.get_transform()


def capture(world: Any, sdk: Any, vehicle_id: int, view: View, width: int,
            height: int, fov: float, timeout: float, x: float, y: float,
            z: float, pitch: float, yaw: float | None, roll: float) -> dict:
    actor = world.get_actor(vehicle_id)
    if not actor or not actor.is_alive or not actor.type_id.startswith("vehicle."):
        raise ValueError("车辆 ID 无效，请先用 list_actors 查询车辆")
    mount = sdk.Transform(
        sdk.Location(x=x, y=y, z=z),
        sdk.Rotation(pitch=pitch, yaw=YAW[view] if yaw is None else yaw, roll=roll))
    image, vehicle_pose = _expose(world, actor, mount, width, height, fov, timeout)
    frame = FrameImage.from_carla_image(image)
    png = replace(frame, rgba=frame.rgba[:, :, :3]).png_bytes()
    stem = f"rgb_{vehicle_id}_{frame.frame_id}_{uuid4().hex}"
    metadata = dict(frame_id=frame.frame_id, timestamp=image.timestamp,
                    vehicle_id=vehicle_id, vehicle_type=actor.type_id,
                    vehicle_pose=_pose(vehicle_pose), camera_pose=_pose(frame.transform),
                    mount=_pose(mount), width=width, height=height, fov=frame.fov,
                    sensor="sensor.camera.rgb", image=stem + ".png")
    payload = json.dumps(metadata, indent=2, allow_nan=False).encode()
    if OUTPUT.resolve() != OUTPUT:
        raise ValueError("output 目录不能重定向")
    OUTPUT.mkdir(exist_ok=True)
    with ExitStack() as rollback:
        for suffix, content in ((".png", png), (".json", payload)):
            path = OUTPUT / (stem + suffix)
            with path.open("xb") as stream:
                rollback.callback(path.unlink, missing_ok=True)
                stream.write(content)
        rollback.pop_all()
    return dict(frame_id=frame.frame_id, vehicle_id=vehicle_id,
                png=f"/download/{stem}.png", json=f"/download/{stem}.json")
