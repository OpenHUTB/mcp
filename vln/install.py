"""Install or check the isolated Windows VLN worker with Python 3.10 x64."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import vision_wheel

ROOT = Path(__file__).resolve().parent
CPU = ("torch==2.14.1", "torchvision==0.29.2")
GPU = ("torch==2.8.0+cu128", "torchvision==0.23.0+cu128")
CUDA_INDEX = "https://download.pytorch.org/whl/cu128"
CONTRIB = "opencv-contrib-python==4.11.0.86"
OTHER_CV = {"opencv-python", "opencv-python-headless", "opencv-contrib-python-headless"}


def wheel(folder):
    matches = list((folder / "PythonAPI/carla/dist").glob("hutb-*-cp310-cp310-win_amd64.whl"))
    if len(matches) != 1:
        raise ValueError(f"需要唯一的 HUTB cp310 Windows 客户端。请先准备 {folder} 或指定 --hutb。")
    return matches[0]


def run(*args):
    subprocess.run(args, cwd=ROOT, check=True)


def installed(python):
    code = ("import importlib.metadata as m,json;"
            "print(json.dumps({d.name.lower():d.version for d in m.distributions() if d.name}))")
    return json.loads(subprocess.check_output([python, "-c", code], cwd=ROOT))


def ensure_worker(folder, check):
    python = folder / "Scripts/python.exe"
    if check:
        if not python.is_file():
            raise ValueError(f"未找到 {python}，请先安装导航环境。")
        return python
    if folder in {(ROOT.parent / ".venv").resolve(), Path(sys.base_prefix).resolve()}:
        raise ValueError("不能修改 MCP 网页环境或系统 Python。")
    cfg = folder / "pyvenv.cfg"
    if folder.exists() and any(folder.iterdir()):
        if not cfg.is_file() or "include-system-site-packages = false" not in cfg.read_text().lower():
            raise ValueError("请选择独立的 venv，不能修改系统 Python 或共享环境。")
    if not python.is_file():
        run(sys.executable, "-m", "venv", folder)
    run(python, "-I", "-c", "import sys,pathlib; valid = (sys.prefix != sys.base_prefix and "
        "pathlib.Path(sys.prefix).resolve() == pathlib.Path(sys.argv[1]) and "
        "sys.version_info[:2] == (3,10) and sys.maxsize > 2**32); "
        "sys.exit(0 if valid else 'Expected isolated Windows x64 Python 3.10')", folder)
    if subprocess.run([python, "-m", "pip", "--version"], stdout=subprocess.DEVNULL).returncode:
        run(python, "-m", "ensurepip", "--upgrade")
    return python


def select_profile(args, marker, packages):
    saved = {}
    if marker.is_file():
        try:
            saved = json.loads(marker.read_text(encoding="utf-8"))
        except ValueError:
            pass
    if not isinstance(saved, dict) or saved.get("profile") not in ("map", "cpu", "gpu"):
        saved = {}
    profile = args.profile
    if args.repair and not profile and saved.get("custom_index") and not args.torch_index_url:
        raise ValueError("此前使用了自定义 PyTorch 源，请在 --repair 后补充 --torch-index-url。")
    if not profile and args.torch_index_url:
        profile = "cpu" if args.torch_index_url.rstrip("/").endswith("/cpu") else "gpu"
    if not profile and (args.check or args.repair):
        profile = saved.get("profile")
        if not profile:
            profile = "gpu" if "+cu" in packages.get("torch", "") else "cpu"
            if "torch" not in packages and "ultralytics" not in packages and "torchvision" not in packages:
                profile = "map"
    profile = profile or "cpu"
    skip = args.skip_models or (not args.profile and not args.torch_index_url
                               and (args.repair or args.check) and saved.get("skip_models", False))
    return profile, bool(skip)


def install_packages(python, client, profile, index, repair):
    pip = [python, "-m", "pip"]
    install = [*pip, "install"]
    run(*install, "--upgrade", "pip", "wheel", "setuptools<81")
    packages = installed(python)
    with tempfile.TemporaryDirectory() as tmp:
        extra = []
        if profile != "map":
            if packages.get("ultralytics") != vision_wheel.LOCAL or repair:
                extra.append(vision_wheel.build(python, tmp))
            if index:
                run(*install, "--upgrade", "torch>=2.5,<3", "torchvision>=0.20,<1",
                    "--index-url", index)
            elif profile == "gpu":
                run(*install, *GPU, "--index-url", CUDA_INDEX)
            else:
                extra.extend(CPU)
        # Uninstalling a second cv2 distribution also removes shared files.
        others = sorted(OTHER_CV.intersection(packages))
        if others and profile == "map" and "ultralytics" in packages:
            raise ValueError("已有旧版视觉环境，请用选项 5 修复视觉环境，或用新的 --venv 安装地图版。")
        if others:
            run(*pip, "uninstall", "-y", *others)
        if others or (repair and "opencv-contrib-python" in packages):
            run(*install, "--force-reinstall", "--no-deps", CONTRIB)
        req = "requirements-map.txt" if profile == "map" else "requirements.txt"
        run(*install, "-r", req, client, *extra)


def verify(python, profile, skip, args):
    run(python, "-m", "pip", "check")
    packages = installed(python)
    if OTHER_CV.intersection(packages):
        raise ValueError("检测到多个 cv2 提供方，请运行安装器修复。")
    run(python, "-B", "-X", "utf8", "verify_install.py", profile)
    if profile != "map" and not skip:
        flags = ["--check"] if args.check else ["--repair"] if args.repair else []
        if args.source_dir:
            flags.extend(["--source-dir", args.source_dir.resolve()])
        run(python, "-X", "utf8", "download_models.py", *flags)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hutb", type=Path, default=ROOT.parent / "hutb")
    parser.add_argument("--venv", type=Path, default=ROOT / ".venv")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", action="store_true", help="Offline check only")
    action.add_argument("--repair", action="store_true", help="Restore dependencies and damaged models")
    action.add_argument("--menu", action="store_true")
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument("--profile", choices=["map", "cpu", "gpu"])
    choice.add_argument("--map-only", dest="profile", action="store_const", const="map")
    parser.add_argument("--skip-models", action="store_true", help="Install vision packages without weights")
    parser.add_argument("--source-dir", type=Path, help="Local directory containing model files")
    parser.add_argument("--torch-index-url", help="Override PyTorch package index")
    args = parser.parse_args()
    if not args.check:
        for key in ("PIP_TARGET", "PIP_PREFIX", "PIP_USER", "PYTHONHOME", "PYTHONPATH"):
            os.environ.pop(key, None)
    if args.menu:
        print("1  地图直达（轻量，无视觉依赖）\n2  地图 + CPU 视觉导航\n3  地图 + NVIDIA GPU 视觉导航（CUDA 12.8）"
              "\n4  检查已有环境（离线）\n5  修复已有环境及模型\n0  退出"
              "\n视觉模型 MobileCLIP2-B 限非商业科研，请先阅读 vln/THIRD_PARTY_NOTICES.md。")
        answer = input("请选择 [0-5]：").strip()
        if answer == "0":
            return
        if answer not in ("1", "2", "3", "4", "5"):
            parser.error("无效选项")
        args.profile = {"1": "map", "2": "cpu", "3": "gpu"}.get(answer)
        args.check, args.repair = answer == "4", answer == "5"
    if args.profile == "map" and args.torch_index_url:
        parser.error("地图版不需要 PyTorch 源")
    if sys.version_info[:2] != (3, 10) or os.name != "nt" or sys.maxsize <= 2**32:
        parser.error("请使用 Windows x64 Python 3.10。")
    folder = args.venv.resolve()
    marker = folder / "vln-install.json"
    client = None if args.check else wheel(args.hutb.resolve())
    if args.repair and not args.profile and not (folder / "pyvenv.cfg").exists():
        raise ValueError("没有可修复的环境，请先选择安装类型。")
    print("VLN_PROGRESS 正在检查独立 Python 环境", flush=True)
    python = ensure_worker(folder, args.check)
    packages = installed(python)
    profile, skip = select_profile(args, marker, packages)
    print(f"VLN [{profile}] {python}", flush=True)
    if not args.check:
        print("VLN_PROGRESS 准备软件包与 HUTB 客户端", flush=True)
        install_packages(python, client, profile, args.torch_index_url, args.repair)
    print("VLN_PROGRESS 正在验证运行环境与模型", flush=True)
    verify(python, profile, skip, args)
    if not args.check and not (profile == "map" and "torch" in packages):
        config = dict(profile=profile, skip_models=skip, custom_index=bool(args.torch_index_url))
        marker.write_text(json.dumps(config), encoding="utf-8")
    print(f"VLN [{profile}] 检查通过。可刷新 MCP 网页，在无人机操作中使用。")


if __name__ == "__main__":
    try:
        from main.runlog import maintenance
        with maintenance():
            main()
    except subprocess.CalledProcessError as error:
        print(f"VLN 检查或安装失败（退出码 {error.returncode}）。请查看上方错误。"
              "缺少依赖或权重损坏时，请在安装菜单选择 5 修复。", file=sys.stderr)
        sys.exit(1)
    except (OSError, ValueError) as error:
        print(f"VLN 未通过：{error}", file=sys.stderr)
        sys.exit(1)
