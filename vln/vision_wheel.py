"""Build a local Ultralytics wheel using HUTB's single cv2 provider."""
import hashlib
from pathlib import Path
import subprocess

VERSION = "8.4.115"
LOCAL = VERSION + "+hutb.1"
SHA256 = "4ee2767a88fb9d67baa102a669faaee1a66e832d21d3180469f29a935a95939c"


def update_metadata(data):
    for old, new in (
        (f"Version: {VERSION}", f"Version: {LOCAL}"),
        ("Requires-Dist: opencv-python!=", "Requires-Dist: opencv-contrib-python!="),
    ):
        if data.count(old.encode()) != 1:
            raise ValueError(f"Unexpected Ultralytics metadata: {old}")
        data = data.replace(old.encode(), new.encode())
    return data


def build(python, directory):
    dest = Path(directory)
    subprocess.run([python, "-m", "pip", "download", "--no-deps", "--only-binary=:all:",
                    "-d", dest, f"ultralytics=={VERSION}"], check=True)
    wheel = dest / f"ultralytics-{VERSION}-py3-none-any.whl"
    if hashlib.sha256(wheel.read_bytes()).hexdigest() != SHA256:
        raise ValueError("Unexpected Ultralytics wheel SHA-256")
    subprocess.run([python, "-m", "wheel", "unpack", "-d", dest, wheel], check=True)
    folder = dest / f"ultralytics-{VERSION}"
    info = folder / f"ultralytics-{VERSION}.dist-info"
    metadata = info / "METADATA"
    metadata.write_bytes(update_metadata(metadata.read_bytes()))
    info.rename(folder / f"ultralytics-{LOCAL}.dist-info")
    subprocess.run([python, "-m", "wheel", "pack", folder, "-d", dest], check=True)
    return dest / f"ultralytics-{LOCAL}-py3-none-any.whl"
