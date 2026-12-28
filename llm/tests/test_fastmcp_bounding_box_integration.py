"""Real FastMCP Client integration test; skipped only when dependency is absent."""
import json
import socket
import subprocess
import time
import os
import tempfile
import unittest
import zipfile
import sys
from pathlib import Path

import numpy as np

try:
    from fastmcp import Client
    FASTMCP_AVAILABLE = True
except ImportError:
    FASTMCP_AVAILABLE = False


@unittest.skipUnless(FASTMCP_AVAILABLE, "fastmcp is not installed in this environment")
class FastMCPBoundingBoxIntegration(unittest.IsolatedAsyncioTestCase):
    async def test_discover_call_and_download_tools(self):
        with tempfile.TemporaryDirectory() as d:
            fixture = os.path.join(d, "fixture.json")
            corners = [[10 + sx, sy, 1 + sz] for sx, sy, sz in [(-1,-1,-1), (-1,1,-1), (1,1,-1), (1,-1,-1), (-1,-1,1), (-1,1,1), (1,1,1), (1,-1,1)]]
            with open(fixture, "w", encoding="utf-8") as h:
                json.dump({"fixture": "synthetic-bounding-box-v1", "frame_id": 7, "width": 32, "height": 24,
                           "image_rgba": np.zeros((24, 32, 4), dtype=np.uint8).tolist(),
                           "camera": {"fov": 90, "location": [0, 0, 0], "world_to_camera": np.eye(4).tolist()},
                           "actors": [{"id": 9, "frame_id": 7, "location": [0, 0, 0], "extent": [1, 1, 1], "vertices": corners}]}, h)
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", 0))
                port = probe.getsockname()[1]
            server = subprocess.Popen(
                [sys.executable, str(Path(__file__).parents[1] / "tools" / "bounding_box_fastmcp_stdio.py"), "--http", str(port)],
                cwd=str(Path(__file__).parents[1]), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                deadline = time.time() + 15
                while time.time() < deadline:
                    try:
                        with socket.create_connection(("127.0.0.1", port), timeout=0.2): break
                    except OSError:
                        if server.poll() is not None: self.fail("FastMCP HTTP server exited early")
                        time.sleep(0.1)
                else: self.fail("FastMCP HTTP server did not start")
                async with Client(f"http://127.0.0.1:{port}/mcp", timeout=10) as client:
                    tools = await client.list_tools()
                    names = {getattr(tool, "name", None) for tool in tools}
                    self.assertTrue({"export_vehicle_bbox_frame", "package_vehicle_annotations",
                                     "capture_live_vehicle_bbox_frame"} <= names)
                    live_tool = next(tool for tool in tools if tool.name == "capture_live_vehicle_bbox_frame")
                    self.assertEqual(set(live_tool.input_schema["properties"]), {"out_dir", "mode"})
                    for args in ({"out_dir": "discarded", "mode": "existing"},
                                 {"out_dir": "../outside", "mode": "acceptance"}):
                        rejected = await client.call_tool("capture_live_vehicle_bbox_frame", args,
                                                          raise_on_error=False)
                        self.assertTrue(rejected.is_error)
                        self.assertIn("acceptance" if args["mode"] == "existing" else "llm/work",
                                      rejected.content[0].text)
                    exported = await client.call_tool("export_vehicle_bbox_frame", {"out_dir": d, "fixture_path": fixture, "frame_id": 7})
                    self.assertFalse(getattr(exported, "is_error", False))
                    outside = Path(d) / "other-output"
                    rejected = await client.call_tool(
                        "export_vehicle_bbox_frame",
                        {"out_dir": str(outside), "fixture_path": fixture,
                         "frame_id": 7}, raise_on_error=False,
                    )
                    self.assertTrue(rejected.is_error, "fixture outside the output directory was read")
                    self.assertIn("指定工作目录", rejected.content[0].text)
                    self.assertFalse(outside.exists())
                    rejected = await client.call_tool(
                        "package_vehicle_annotations",
                        {"out_dir": d, "zip_path": str(Path(d) / ".." / Path(d).name) + ".zip"},
                        raise_on_error=False,
                    )
                    self.assertTrue(rejected.is_error)
                    self.assertIn("指定工作目录", rejected.content[0].text)
                    zipped = await client.call_tool("package_vehicle_annotations", {"out_dir": d, "zip_path": os.path.join(d, "download.zip")})
                    self.assertFalse(getattr(zipped, "is_error", False))
                    with zipfile.ZipFile(os.path.join(d, "download.zip")) as archive:
                        self.assertIn("frame_00000007.rgb.png", archive.namelist())
                        self.assertIn("frame_00000007.json", archive.namelist())
            finally:
                server.terminate()
                try: server.wait(timeout=5)
                except subprocess.TimeoutExpired: server.kill()


if __name__ == "__main__":
    unittest.main()
