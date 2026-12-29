"""Local-only installer. Never accept command lines, paths or package sources from HTTP."""
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
from threading import Lock, Thread

ROOT = Path(__file__).resolve().parents[2]
VLN = ROOT / "vln"
_LOCK = Lock()
_JOB = {"state": "idle", "message": ""}
ACTIONS = {"map": ["--profile", "map"], "cpu": ["--profile", "cpu"],
           "gpu": ["--profile", "gpu"], "repair": ["--repair"], "check": ["--check"]}


def device_info():
    """Conservative preflight for the bundled cu128 build. Verify torch after install."""
    try:
        def smi(*args):
            return subprocess.check_output(
                ["nvidia-smi", *args], timeout=4, stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).decode("utf8", "replace")
        names = smi("--query-gpu=name", "--format=csv,noheader").strip().splitlines()
        if not names or "NVIDIA" not in names[0].upper():
            return "", False
        device = names[0].strip()[:120]
        text = smi()
        version = re.search(r"CUDA(?: UMD)? Version:\s*(\d+)\.(\d+)", text)
        return device, bool(version and tuple(map(int, version.groups())) >= (12, 8))
    except (OSError, subprocess.SubprocessError):
        return "", False


def snapshot():
    folder = VLN / ".venv"
    try:
        profile = json.loads((folder / "vln-install.json").read_text(encoding="utf8")).get("profile")
    except (OSError, ValueError, AttributeError):
        profile = None
    with _LOCK:
        job = _JOB.copy()
    # Avoid probing the driver on every poll during long installs.
    device, ready = ("", False) if job["state"] == "running" else device_info()
    client = list((ROOT / "hutb/PythonAPI/carla/dist").glob("hutb-*-cp310-cp310-win_amd64.whl"))
    has_env = (folder / "Scripts/python.exe").is_file()
    return dict(job, installed=profile if has_env and profile in ("map", "cpu", "gpu") else None,
                recommended="gpu" if ready else "cpu", device=device, git=bool(shutil.which("git")),
                external=bool(os.getenv("VLN_PYTHON") or os.getenv("VLN_MODELS_DIR")),
                client=len(client) == 1)


def _progress(line):
    if line.startswith("VLN_PROGRESS "):
        return line.removeprefix("VLN_PROGRESS ").strip()[:120]
    if line.startswith("OK "):
        return "校验完成 · " + line[3:].strip()[:70]
    if line.startswith(("Downloading ", "Collecting ", "Using cached ")):
        words = line.split()
        if len(words) < 2:
            return ""
        package = words[2] if line.startswith("Using cached ") and len(words) > 2 else words[1]
        if package and package[0].isalnum() and not any(c in package for c in "/\\:@"):
            return "准备依赖 · " + package[:65]
    if line.startswith("Installing collected"):
        return "正在安装依赖，请勿关闭服务"
    return ""


def _run(action):
    state = "failed"
    message = "安装程序未通过检查。可查看 logs/vln-setup.log 定位原因。"
    try:
        log_path = ROOT / "logs/vln-setup.log"
        log_path.parent.mkdir(exist_ok=True)
        env = dict(os.environ, PYTHONNOUSERSITE="1", PYTHONUTF8="1", PIP_NO_INPUT="1",
                   PIP_DISABLE_PIP_VERSION_CHECK="1", PIP_PROGRESS_BAR="off")
        for key in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV"):
            env.pop(key, None)
        command = [sys.executable, "-X", "utf8", "-u", str(VLN / "install.py"), *ACTIONS[action]]
        with log_path.open("w", encoding="utf8") as log, subprocess.Popen(
                command, cwd=VLN, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, encoding="utf8", errors="replace",
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)) as proc:
            for line in proc.stdout:
                log.write(line)
                log.flush()
                progress = _progress(line)
                if progress:
                    with _LOCK:
                        _JOB["message"] = progress
                        if progress.startswith("准备软件包"):
                            _JOB["stage"] = 1
                        elif progress.startswith("正在验证"):
                            _JOB["stage"] = 2
                        elif progress.startswith(("获取 ", "校验完成")):
                            _JOB["stage"] = 3
                if "CUDA 不可用" in line or "当前 PyTorch 不是 CUDA" in line:
                    message = "显卡加速验证失败，请检查 NVIDIA 驱动或改用电脑处理器。"
                elif "No space left on device" in line or "WinError 112" in line:
                    message = "磁盘空间不足，请释放空间后重试。"
                elif line.startswith("VLN 未通过："):
                    message = line.strip()[:250]
            if proc.wait() == 0:
                state, message = "done", "环境校验通过。切换到无人机模式后可检查相机并开始导航。"
    except OSError as exc:
        message = f"无法启动安装或写入日志，请检查目录权限（{exc.errno}）。"
    finally:
        with _LOCK:
            _JOB.update(state=state, message=message)


def start(action):
    if action not in ACTIONS:
        raise ValueError("未知操作。")
    if os.name != "nt" or sys.version_info[:2] != (3, 10) or sys.maxsize <= 2**32:
        raise ValueError("网页安装需要 Windows x64 Python 3.10。")
    if os.getenv("VLN_PYTHON") or os.getenv("VLN_MODELS_DIR"):
        raise ValueError("正在复用外部环境或模型，请使用对应目录的命令行工具维护。")
    if action in ("cpu", "gpu") and not shutil.which("git"):
        raise ValueError("安装视觉版前请安装 Git，并重启网页服务。")
    with _LOCK:
        if _JOB["state"] == "running":
            raise ValueError("已有安装任务正在运行。")
        _JOB.update(state="running", action=action, message="正在准备独立环境…", stage=0)
        Thread(target=_run, args=(action,), daemon=True).start()
    return snapshot()
