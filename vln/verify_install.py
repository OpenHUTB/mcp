"""Offline smoke tests run by install.py inside the worker."""
from pathlib import Path
import os
import sys

ROOT = Path(__file__).resolve().parent


def main(profile):
    sys.path.insert(0, str(ROOT / "Main"))
    import carla, airsim, cv2, numpy, openai, open_mission
    from mcp.server.mcpserver import MCPServer
    from PIL import Image
    from readiness import camera_profile, catalog
    if not hasattr(cv2, "ximgproc"):
        raise SystemExit("OpenCV contrib missing")
    if not camera_profile(ROOT / "settings-vln-camera.json"):
        raise SystemExit("Invalid settings-vln-camera.json")
    for name in ("建筑门牌图", "地名详图"):
        with Image.open(ROOT / f"map_data/Town10HD_澄湾城区{name}.png") as image:
            image.verify()
    print(catalog(), "OpenCV", cv2.__version__)
    if profile == "map":
        return
    (ROOT / "MainLOG/.ultralytics").mkdir(parents=True, exist_ok=True)
    os.environ["YOLO_CONFIG_DIR"] = str(ROOT / "MainLOG/.ultralytics")
    os.environ["YOLO_OFFLINE"] = "true"
    import torch, torchvision, clip
    from ultralytics import YOLO, YOLOE
    print("PyTorch", torch.__version__, "TorchVision", torchvision.__version__, "CUDA", torch.version.cuda)
    if profile == "gpu" and not torch.cuda.is_available():
        raise SystemExit("CUDA 不可用，请检查 NVIDIA 驱动，或选择 CPU 版。")
    if profile == "cpu" and torch.version.cuda:
        raise SystemExit("需要 CPU 版 PyTorch。")
    device = "cuda" if profile == "gpu" else "cpu"
    boxes = torch.tensor([[0., 0., 1., 1.]], device=device)
    torchvision.ops.nms(boxes, torch.ones(1, device=device), 0.5).cpu()


if __name__ == "__main__":
    main(sys.argv[1])
