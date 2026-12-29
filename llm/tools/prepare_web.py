"""Bootstrap the Windows web environment without installing the navigation stack."""
from importlib.metadata import distributions
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
PROBE = (
    "import carla, airsim, fastapi, uvicorn, aiohttp, fastmcp, loguru, dotenv, markdown_it, "
    "multipart, lxml, scenariogeneration, pandas, cv2; from pydantic import TypeAdapter; "
    "import inspect; assert 'lifespan' in inspect.signature(fastmcp.FastMCP).parameters"
)


def main():
    if sys.version_info[:2] != (3, 10) or sys.maxsize <= 2**32:
        raise SystemExit("Web setup requires Windows x64 Python 3.10.")
    packages = {dist.name.lower() for dist in distributions() if dist.name}
    providers = packages & {"opencv-python", "opencv-contrib-python",
                            "opencv-python-headless", "opencv-contrib-python-headless"}
    if providers - {"opencv-contrib-python"}:
        print("Warning: this environment has other OpenCV providers:", ", ".join(sorted(providers)),
              "\nUse a clean project .venv for the MCP web service. See README.md.", file=sys.stderr)
    probe = [sys.executable, "-c", PROBE]
    if subprocess.run(probe, stderr=subprocess.DEVNULL).returncode == 0:
        return
    if providers - {"opencv-contrib-python"}:
        raise SystemExit("Refusing to install a second cv2 provider into an existing environment.")
    dist = ROOT / "hutb/PythonAPI/carla/dist"
    wheels = list(dist.glob("hutb-*-cp310-cp310-win_amd64.whl"))
    if len(wheels) != 1:
        raise SystemExit(f"Expected exactly one HUTB cp310 Windows x64 wheel in {dist}.")
    pip = [sys.executable, "-m", "pip", "install"]
    subprocess.run([*pip, "--upgrade", "pip", "wheel", "setuptools<81"], check=True)
    subprocess.run([*pip, "-r", ROOT / "llm/requirements.txt", wheels[0]], check=True)
    subprocess.run([sys.executable, "-m", "pip", "check"], check=True)
    subprocess.run(probe, check=True)


if __name__ == "__main__":
    main()
