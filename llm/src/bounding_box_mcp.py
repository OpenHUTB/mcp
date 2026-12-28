"""Small MCP-shaped adapter kept independent from the heavyweight assistant."""
from __future__ import annotations

import json
from typing import Any, Mapping

from .bounding_box_export import export_fixture_frame, package_annotations, validate_work_paths


def call_tool(name: str, arguments: Mapping[str, Any]) -> dict:
    """Mock-client compatible dispatch used by offline regression tests."""
    if name == "export_vehicle_bbox_frame":
        validate_work_paths(arguments["out_dir"], arguments["fixture_path"])
        data = export_fixture_frame(arguments["out_dir"], arguments["fixture_path"],
                                    frame_id=int(arguments["frame_id"]),
                                    max_distance=arguments.get("max_distance"))
    elif name == "package_vehicle_annotations":
        validate_work_paths(arguments["out_dir"], arguments["zip_path"])
        data = package_annotations(arguments["out_dir"], arguments["zip_path"])
    else:
        return {"success": False, "error": f"unknown tool: {name}"}
    return {"success": True, "data": data}


def tool_result_json(name: str, arguments: Mapping[str, Any]) -> str:
    return json.dumps(call_tool(name, arguments), ensure_ascii=False)
