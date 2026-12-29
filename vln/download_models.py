"""Fetch pinned VLN assets without installing the vision stack."""
import argparse
import hashlib
import os
from pathlib import Path
import tempfile
from urllib.request import urlopen

OFFICIAL = "https://github.com/ultralytics/assets/releases/download/v8.4.0/"
RELEASE = "https://github.com/MASPV/MCP-VLN/releases/download/town10hd-v1/"
SPECIALIST = "town10hd-yolo26n-14class.pt"
MODELS = {
    "yoloe-26s-seg.pt": (OFFICIAL, "48f24206bc8680d60cbbfa296b0140da849669b9515058b72f5a945142df0654"),
    "mobileclip2_b.ts": (OFFICIAL, "35d7f213e4d75f38514e4656ad3cb91158bd33e3805d8ac349f23b186f66982f"),
    SPECIALIST: (RELEASE, "01fee65912c515f4f55974e96eb5206076fae5abc8cbbc54e47dc228fd141cc7"),
}
# Original training checkpoint has the same tensors but includes local path metadata.
LOCAL_SHA = "3cf94d1652193ae41052b4989b1d62b85568cf12884875e8cf9e4f5bc05f404a"


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def ensure(path, check=False, repair=False, source=None):
    base, expected = MODELS[path.name]
    valid = {expected}
    if path.name == SPECIALIST:
        valid.add(LOCAL_SHA)
    if path.is_file():
        if digest(path) in valid:
            return
        if not repair or check:
            raise ValueError("SHA-256 mismatch (use --repair to replace)")
    if check:
        raise FileNotFoundError("missing")
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, suffix=".part") as f:
        tmp = Path(f.name)
    try:
        with (source / path.name).open("rb") if source else urlopen(base + path.name, timeout=90) as stream:
            with tmp.open("wb") as output:
                total = (source / path.name).stat().st_size if source else int(getattr(stream, "headers", {}).get("Content-Length", 0) or 0)
                done = 0
                while chunk := stream.read(1024 * 1024):
                    output.write(chunk)
                    done += len(chunk)
                    amount = f"{done * 100 // total}%" if total else f"{done // (1024 * 1024)} MiB"
                    print(f"VLN_PROGRESS 获取 {path.name} · {amount}", flush=True)
        if digest(tmp) not in (valid if source else {expected}):
            raise ValueError("SHA-256 mismatch, discarded transfer")
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", type=Path, default=os.getenv("VLN_MODELS_DIR") or Path(__file__).parent / "Models")
    parser.add_argument("--source-dir", type=Path, help="Copy from an offline directory")
    parser.add_argument("--check", action="store_true", help="Only verify files")
    parser.add_argument("--repair", action="store_true", help="Replace damaged files after verification")
    parser.add_argument("--no-specialist", action="store_true")
    args = parser.parse_args()
    if not args.check:
        print(
            "Visual models: MobileCLIP2-B is for non-commercial research only "
            "under Apple's model terms. See THIRD_PARTY_NOTICES.md for Apple and "
            "Ultralytics terms. For map-only use: install.py --map-only",
            flush=True,
        )
    failed = False
    for name in MODELS:
        if name == SPECIALIST and args.no_specialist:
            continue
        try:
            ensure(args.dir / name, args.check, args.repair, args.source_dir)
            print("OK", name)
        except (OSError, ValueError) as exc:
            print("ERROR", name, exc)
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
