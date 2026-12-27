"""Single-frame CARLA/HUTB runtime capture shared by CLI and MCP."""
from __future__ import annotations

import math
import queue
import time
import zipfile
from contextlib import ExitStack
from pathlib import Path
from threading import Lock
from typing import Any

MCP_WORK_ROOT = Path(__file__).resolve().parents[1] / "work"
_mcp_capture_lock = Lock()


def capture_live_vehicle_bbox_frame(out_dir: str, mode: str = "acceptance") -> dict:
    """Capture one runtime frame on 127.0.0.1:2000 into a new llm/work subdirectory."""
    if mode != "acceptance":
        raise ValueError("只支持 acceptance 模式，采集使用本次创建的相机")
    if MCP_WORK_ROOT.resolve() != MCP_WORK_ROOT:
        raise ValueError("llm/work 不能重定向到其他目录")
    path = (MCP_WORK_ROOT / out_dir).resolve()
    if path == MCP_WORK_ROOT or not path.is_relative_to(MCP_WORK_ROOT):
        raise ValueError("out_dir 必须是 llm/work 下的新子目录")
    if not _mcp_capture_lock.acquire(blocking=False):
        raise RuntimeError("已有 MCP 单帧采集正在运行")
    try:
        path.mkdir(parents=True, exist_ok=False)
        return capture_live_frame(out_dir=str(path))
    finally:
        _mcp_capture_lock.release()


def spawn_target_vehicle(world: Any, carla: Any) -> Any:
    blueprints = list(world.get_blueprint_library().filter("vehicle.*"))
    spawn_points = list(world.get_map().get_spawn_points())
    if not blueprints or not spawn_points:
        raise RuntimeError("当前默认地图没有可用车辆蓝图或 spawn point")
    blueprint = blueprints[0]
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", "issue157_acceptance_target")
    for spawn_point in spawn_points:
        target = world.try_spawn_actor(blueprint, spawn_point)
        if target is not None:
            return target
    raise RuntimeError("无法创建独立验收目标车辆")


def fixed_camera_transform(target: Any, carla: Any) -> Any:
    target_tf = target.get_transform()
    yaw = math.radians(float(target_tf.rotation.yaw))
    distance = 12.0
    location = carla.Location(
        x=target_tf.location.x - distance * math.cos(yaw),
        y=target_tf.location.y - distance * math.sin(yaw),
        z=target_tf.location.z + 4.0,
    )
    pitch = math.degrees(math.atan2(-2.5, distance))
    return carla.Transform(location, carla.Rotation(
        pitch=pitch, yaw=float(target_tf.rotation.yaw), roll=0.0))


def capture_matching_frame(world: Any, image_queue: Any, *, max_ticks: int = 8,
                           wait_per_tick: float = 1.0) -> tuple[Any, Any]:
    snapshots, images = {}, {}
    for _ in range(max_ticks):
        tick_frame = int(world.tick())
        snapshot = world.get_snapshot()
        snapshots[int(snapshot.frame)] = snapshot
        if int(snapshot.frame) != tick_frame:
            raise RuntimeError("world.tick() 与 WorldSnapshot 帧号不一致")
        deadline = time.monotonic() + wait_per_tick
        while time.monotonic() < deadline:
            try:
                image = image_queue.get(timeout=min(0.1, max(0.01, deadline - time.monotonic())))
            except queue.Empty:
                continue
            images[int(image.frame)] = image
            common = sorted(set(snapshots).intersection(images))
            if common:
                frame_id = common[-1]
                return snapshots[frame_id], images[frame_id]
    raise RuntimeError(
        "GPU camera image 未在有限同步 tick 内匹配 WorldSnapshot；"
        "snapshot_frames=%s image_frames=%s" % (sorted(snapshots), sorted(images)))


def capture_live_frame(*, out_dir: str, host: str = "127.0.0.1", port: int = 2000,
                       timeout: float = 20.0) -> dict:
    """Capture one runtime frame using a temporary vehicle and camera."""
    try:
        import carla
    except ImportError as exc:
        raise RuntimeError("真实验收需要 CARLA/HUTB Python wheel（模块名 carla）") from exc

    from .bounding_box_export import export_live_snapshot, package_annotations, validate_work_paths

    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    zip_path = out / "training_annotations.zip"
    validate_work_paths(str(out), str(zip_path))
    client = carla.Client(host, port)
    client.set_timeout(timeout)
    world = client.get_world()
    original_settings = world.get_settings()
    with ExitStack() as cleanup:
        target = spawn_target_vehicle(world, carla)
        cleanup.callback(target.destroy)

        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        cleanup.callback(world.apply_settings, original_settings)
        world.apply_settings(settings)

        bp = world.get_blueprint_library().find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "1280")
        bp.set_attribute("image_size_y", "720")
        bp.set_attribute("fov", "90")
        camera = world.spawn_actor(bp, fixed_camera_transform(target, carla))
        cleanup.callback(camera.destroy)
        cleanup.callback(camera.stop)
        images = queue.Queue()
        camera.listen(images.put)
        snapshot, image = capture_matching_frame(world, images, max_ticks=8,
                                                 wait_per_tick=min(1.0, timeout))
        if int(image.frame) != int(snapshot.frame):
            raise RuntimeError("camera Image 与 WorldSnapshot 帧号不一致")
        if not hasattr(image, "fov") or not hasattr(image, "transform"):
            raise RuntimeError("真实 camera Image 缺少同帧字段: fov/transform")
        payload = export_live_snapshot(world, camera, image, str(out), snapshot=snapshot)
        valid = [obj for obj in payload["objects"] if obj.get("status") == "ok"
                 and len(obj.get("bbox_2d", [])) == 4]
        if (payload.get("source") != {"kind": "runtime", "synthetic": False}
                or not any(obj["actor_id"] == target.id for obj in valid)):
            raise RuntimeError("runtime 来源或有效车辆框校验失败")
        package_annotations(str(out), str(zip_path))
        required = [out / payload["image"]["raw_file"], out / payload["image"]["preview_file"],
                    out / ("frame_%08d.json" % int(snapshot.frame)), zip_path]
        if any(not p.is_file() or p.stat().st_size == 0 for p in required):
            raise RuntimeError("导出文件存在性/非空校验失败")
        with zipfile.ZipFile(zip_path) as archive:
            names = set(archive.namelist())
        expected = {payload["image"]["raw_file"], "frame_%08d.json" % int(snapshot.frame), "manifest.json"}
        if not expected.issubset(names) or payload["image"]["preview_file"] in names:
            raise RuntimeError("训练 ZIP 内容不符合原图+JSON协议")
        return {"runtime_source": True, "mode": "acceptance", "frame_id": int(snapshot.frame),
                "map": world.get_map().name, "target_actor_id": int(target.id),
                "camera_actor_id": int(camera.id),
                "valid_vehicle_boxes": len(valid), "raw_png": str(required[0]),
                "preview_png": str(required[1]), "json": str(required[2]), "zip": str(zip_path)}
