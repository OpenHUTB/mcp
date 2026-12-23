"""Read-only navigation diagnostics. Run inside the configured worker interpreter."""
import argparse
import json
import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
RGB_SIZE = (1280, 960)


def camera_profile(path):
    """Validate the file used to launch AIR, independently of the live camera."""
    try:
        config = json.loads(path.read_text(encoding="utf-8-sig"))
        drone = config["Vehicles"]["SimpleFlight"]
        captures = drone["Cameras"]["0"]["CaptureSettings"]
        return (config["SimMode"] == "Multirotor" and config.get("ApiServerPort", 41451) == 41451
                and drone["VehicleType"] == "SimpleFlight" and drone.get("AutoCreate", True) is True
                and any(c["ImageType"] == 0 and (c["Width"], c["Height"]) == RGB_SIZE for c in captures))
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return False


def catalog():
    from map_places import catalog_places, labels, place_reference
    places = catalog_places("Town10HD")
    seen = set()
    for place in places:
        ref = place_reference(place)
        if ref["id"] in seen or not all(isinstance(label, str) and label for label in labels(place)):
            raise ValueError("invalid catalog entry")
        seen.add(ref["id"])
    if not seen:
        raise ValueError("empty catalog")
    return f"Town10HD · {len(seen)} 个地点"


def verify_models(folder):
    import download_models
    checked = []
    for name in download_models.MODELS:
        path = folder / name
        if name == download_models.SPECIALIST and not path.exists():
            continue
        try:
            download_models.ensure(path, check=True)
        except (OSError, ValueError) as error:
            raise RuntimeError(f"{name} 缺失或校验失败，请核对 VLN_MODELS_DIR 和模型版本。") from error
        checked.append(name)
    detail = "YOLOE、MobileCLIP"
    if download_models.SPECIALIST in checked:
        return detail + "、Town10HD 专项权重 SHA-256 通过"
    return detail + " SHA-256 通过，未安装可选专项权重"


def camera_sample(client):
    import airsim
    import cv2
    import numpy as np
    from flight import CAMERA, VEHICLE

    info = client.simGetCameraInfo(CAMERA, vehicle_name=VEHICLE)
    if not 0 < info.fov < 180:
        raise RuntimeError("相机 0 视场角无效，请重新启动无人机模式。")
    rgb, depth = client.simGetImages([
        airsim.ImageRequest(CAMERA, airsim.ImageType.Scene, False, True),
        airsim.ImageRequest(CAMERA, airsim.ImageType.DepthPerspective, True, False),
    ], vehicle_name=VEHICLE)
    if (rgb.width, rgb.height) != RGB_SIZE:
        raise RuntimeError(f"相机 0 实际为 {rgb.width} × {rgb.height}，请用无人机模式加载 1280 × 960 导航配置。")
    image = cv2.imdecode(np.frombuffer(rgb.image_data_uint8, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (rgb.height, rgb.width):
        raise RuntimeError("相机 0 的 RGB 图像无法完整解码。")
    values = np.asarray(depth.image_data_float, dtype=np.float32)
    if (depth.width <= 0 or depth.height <= 0 or values.size != depth.width * depth.height
            or not np.any(np.isfinite(values) & (values > 0))):
        raise RuntimeError("相机 0 未返回有效的 DepthPerspective 深度图。")
    return f"RGB {rgb.width} × {rgb.height}，深度 {depth.width} × {depth.height}，视场角 {info.fov:g}°"


def probe(mode, device, use_map):
    checks = []

    def record(name, detail, ok=True):
        checks.append({"name": name, "ok": ok, "detail": detail})

    visual = mode == "open"
    if sys.version_info < (3, 10):
        record("Python", "请使用 Python 3.10 和配套的 CARLA 客户端。", False)
        return checks
    record("Python", sys.version.split()[0])
    try:
        import main  # noqa: F401
        import open_mission  # noqa: F401
        from flight import Flight
    except Exception as exc:
        missing = getattr(exc, "name", None) or type(exc).__name__
        record("基础依赖", f"导航依赖导入失败（{missing}），请检查 VLN_PYTHON 和 VLN_PYTHONPATH。", False)
        return checks
    record("基础依赖", "已导入飞行和导航模块")
    if use_map:
        try:
            record("地点目录", catalog())
        except Exception:
            record("地点目录", "请检查 map_data/Town10HD.json 的地图、地点和坐标。", False)
    if visual:
        os.environ["YOLO_CONFIG_DIR"] = str(ROOT / "MainLOG" / ".ultralytics")
        os.environ["YOLO_OFFLINE"] = "true"
        try:
            import torch
            import clip  # noqa: F401
            import torchvision  # noqa: F401
            from ultralytics import YOLO, YOLOE  # noqa: F401
            cuda = torch.cuda.is_available()
            if device == "cuda" and not cuda:
                record("视觉依赖", "CUDA 不可用，请改用 auto 或 cpu。", False)
            else:
                record("视觉依赖", "导入通过 · " + ("CUDA" if cuda and device != "cpu" else "CPU"))
        except Exception as exc:
            missing = getattr(exc, "name", None) or type(exc).__name__
            record("视觉依赖", f"导入失败（{missing}），请在 VLN 环境检查 torch、torchvision、CLIP 和 Ultralytics。", False)
        try:
            record("模型", verify_models(Path(os.getenv("VLN_MODELS_DIR") or ROOT / "Models")))
        except RuntimeError as exc:
            record("模型", str(exc), False)

    port = int(os.getenv("VLN_CARLA_PORT", "2000"))
    try:
        # Flight.__init__ only reads the world and calibrates the vehicle pose.
        # Never call acquire(), change the camera pose or issue flight commands here.
        flight = Flight(port, rpc_timeout=5)
        if not all(math.isfinite(v) for v in flight.origin):
            raise RuntimeError("无人机位姿无效，请检查仿真器状态。")
    except Exception as exc:
        detail = str(exc) if isinstance(exc, RuntimeError) else type(exc).__name__
        record("仿真器", f"{detail[:180]} 请检查 Town10HD AIR（CARLA {port}，AirSim 41451）。", False)
        return checks
    record("仿真器", f"Town10HD 异步 · CARLA {port} · SimpleFlight 41451")
    if visual:
        try:
            record("相机 0", camera_sample(flight.client))
        except RuntimeError as exc:
            record("相机 0", str(exc)[:180], False)
        except Exception:
            record("相机 0", "无法获取 RGB 和深度图，请检查 AIR 相机配置。", False)
    return checks


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("map_only", "open"), required=True)
    parser.add_argument("--device", choices=("auto", "cpu", "cuda"), default="auto")
    parser.add_argument("--no-map", action="store_true")
    args = parser.parse_args()
    sys.path.insert(1, str(ROOT))
    results = probe(args.mode, args.device, not args.no_map)
    # Native CARLA code can write to stdout even after the Python output.
    print("VLN_CHECK " + json.dumps(results, ensure_ascii=False), flush=True)
