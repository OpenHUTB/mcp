"""Minimal FastMCP app for offline protocol/integration verification.

It shares the production implementations with ``main_ai.py`` but does not
import CARLA, AirSim, or the web assistant.  This makes a real FastMCP Client
test deterministic and simulator-free.
"""
from __future__ import annotations

import json
from typing import Optional

from .bounding_box_export import export_fixture_frame, package_annotations, validate_work_paths
from .live_bbox_capture import capture_live_vehicle_bbox_frame

try:
    from fastmcp import FastMCP
except ImportError:  # documented test-environment signal; no fake server
    FastMCP = None


def create_app():
    if FastMCP is None:
        raise RuntimeError("fastmcp is required for the real offline integration test")
    app = FastMCP("bounding-box-export-offline")

    @app.tool()
    def export_vehicle_bbox_frame(out_dir: str, fixture_path: str, frame_id: int,
                                  max_distance: Optional[float] = None) -> str:
        validate_work_paths(out_dir, fixture_path)
        return json.dumps(export_fixture_frame(out_dir, fixture_path, frame_id=frame_id,
                                               max_distance=max_distance), ensure_ascii=False)

    @app.tool()
    def package_vehicle_annotations(out_dir: str, zip_path: str) -> str:
        validate_work_paths(out_dir, zip_path)
        return package_annotations(out_dir, zip_path)

    app.tool()(capture_live_vehicle_bbox_frame)

    return app
