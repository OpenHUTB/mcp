"""Exercise the real /tool handler without starting the web or CARLA servers."""
import ast
import json
import os
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock


def load_tool_handler():
    # main_ai eagerly imports the SDKs for every simulator. Load the two
    # production handlers and their standard-library imports in isolation.
    path = Path(__file__).parents[1] / "main_ai.py"
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    assistant = next(node for node in tree.body
                     if isinstance(node, ast.ClassDef) and node.name == "FastMCPGitHubAssistant")
    direct = next(node for node in assistant.body
                  if isinstance(node, ast.AsyncFunctionDef) and node.name == "run_tool_direct")
    endpoint = next(node for node in tree.body
                    if isinstance(node, ast.AsyncFunctionDef) and node.name == "run_tool")
    endpoint.decorator_list = []
    stdlib_imports = [node for node in tree.body if isinstance(node, ast.Import)
                      and all(alias.name in {"asyncio", "html", "json", "os"} for alias in node.names)]
    namespace = {
        "Form": lambda value: value,
        "vln": SimpleNamespace(TOOLS={}),
        "app_logger": SimpleNamespace(error=lambda *args: None),
        "carla_client": SimpleNamespace(world=None, connect=AsyncMock(return_value=False)),
        "air_client": SimpleNamespace(last_image=None),
        "os": os,
        "json": json,
    }
    exec(compile(ast.Module(body=[*stdlib_imports, direct, endpoint], type_ignores=[]),
                 str(path), "exec"), namespace)
    return namespace


class BBoxWebToolTests(unittest.IsolatedAsyncioTestCase):
    async def call_tool(self, name, result):
        namespace = load_tool_handler()
        assistant = SimpleNamespace(execute_fastmcp_tool_call=AsyncMock(return_value=result))
        namespace["assistant"] = assistant
        assistant.run_tool_direct = namespace["run_tool_direct"].__get__(assistant)
        return await namespace["run_tool"](name, "{}")

    async def test_live_export_result_displays_all_paths(self):
        data = {"json": "frame.json", "preview_png": "frame.preview.png", "zip": "labels.zip",
                "map": "<test>"}
        result = await self.call_tool("capture_live_vehicle_bbox_frame", {"success": True, "data": data})
        self.assertTrue(result["success"])
        for path in ("frame.json", "frame.preview.png", "labels.zip"):
            self.assertIn(path, result["message"])
        self.assertIn("&lt;test&gt;", result["message"])

    async def test_legacy_text_reply_is_unchanged(self):
        result = await self.call_tool("connect_carla", {"success": True, "data": "连接成功"})
        self.assertEqual(result["message"], "连接成功")
        self.assertTrue(result["success"])

    async def test_export_error_is_reported(self):
        result = await self.call_tool("export_vehicle_bbox_frame", {"success": False, "error": "路径错误"})
        self.assertEqual(result["message"], "路径错误")
        self.assertFalse(result["success"])


if __name__ == "__main__":
    unittest.main()
