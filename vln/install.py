"""Windows bootstrap for the isolated VLN worker. Run with py -3.10 install.py."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def wheel(folder):
    matches = list((folder / "PythonAPI/carla/dist").glob("hutb-*-cp310-cp310-win_amd64.whl"))
    if len(matches) != 1:
        raise SystemExit(f"Expected one HUTB cp310 wheel in {folder}/PythonAPI/carla/dist. Specify --hutb.")
    return matches[0]


def run(*args):
    subprocess.run([str(a) for a in args], cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hutb", type=Path, default=ROOT.parent / "hutb")
    parser.add_argument("--check", action="store_true", help="Only check imports and resources")
    parser.add_argument("--skip-models", action="store_true", help="Skip visual weights for map_only")
    parser.add_argument("--torch-index-url", help="Optional PyTorch package index, e.g. for CUDA")
    parser.add_argument("--venv", type=Path, default=ROOT / ".venv")
    args = parser.parse_args()
    python = args.venv.resolve() / "Scripts/python.exe"
    if not args.check:
        if sys.version_info[:2] != (3, 10) or os.name != "nt" or sys.maxsize <= 2**32:
            raise SystemExit("Use Windows x64 Python 3.10.")
        client = wheel(args.hutb.resolve())
        if not python.exists():
            run(sys.executable, "-m", "venv", python.parent.parent)
        cfg = python.parent.parent / "pyvenv.cfg"
        if not cfg.exists() or "include-system-site-packages = false" not in cfg.read_text(encoding="utf-8").lower():
            raise SystemExit("Please use an isolated venv without system packages.")
        run(python, "-c", "import sys; assert sys.version_info[:2] == (3,10)")
        pip = [python, "-m", "pip", "install"]
        run(*pip, "--upgrade", "pip", "wheel", "setuptools<81")
        if args.torch_index_url:
            run(*pip, "torch>=2.5,<3", "torchvision>=0.20,<1", "--index-url", args.torch_index_url)
        run(*pip, "-r", "requirements.txt", client)
        run(python, "-m", "pip", "check")
    if not python.exists():
        raise SystemExit(f"Missing worker interpreter: {python}")
    run(python, "-X", "utf8", "-c",
        "import sys, airsim, carla, cv2, numpy, openai, torch, torchvision, clip;"
        "from ultralytics import YOLO, YOLOE; from mcp.server.mcpserver import MCPServer;"
        "print(sys.executable, carla.__file__, airsim.__file__, 'CUDA:', torch.cuda.is_available())")
    for filename in ("settings-vln-camera.json", "map_data/Town10HD.json",
                     "map_data/Town10HD_澄湾城区建筑门牌图.png", "map_data/Town10HD_澄湾城区地名详图.png"):
        if not (ROOT / filename).is_file():
            raise SystemExit(f"Missing {filename}")
    if not args.skip_models:
        run(python, "-X", "utf8", "download_models.py", *(["--check"] if args.check else []))
    print("VLN environment OK")


if __name__ == "__main__":
    main()
