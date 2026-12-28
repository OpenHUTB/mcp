"""RenderOffScreen acceptance wrapper for the shared live capture module."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Issue #157 live CARLA/HUTB bbox acceptance")
    parser.add_argument("--out-dir", default=str(Path(__file__).resolve().parents[1] / "work" / "live_bbox_acceptance"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=20.0)
    return parser.parse_args()


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from src.live_bbox_capture import capture_live_frame
    args = _parse_args()
    print(json.dumps(capture_live_frame(out_dir=args.out_dir, host=args.host,
                                        port=args.port, timeout=args.timeout),
                     ensure_ascii=False, indent=2))
