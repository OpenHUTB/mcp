"""Release acceptance, no simulator or package download required."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import main_ai as app
from src import sim_process, vln_bridge as bridge, vln_setup
from starlette.requests import Request


def request(origin=None, host="127.0.0.1", peer="127.0.0.1", native=False):
    headers = [(b"host", host.encode()), (b"content-type", b"application/json")]
    if origin:
        headers.append((b"origin", origin.encode()))
    if native:
        headers.append((b"x-mcp-client", b"1"))
    return Request(dict(type="http", method="POST", path="/tool", scheme="http",
                        server=("127.0.0.1", 80), client=(peer, 4422), headers=headers, query_string=b""))


class ReleaseTests(unittest.IsolatedAsyncioTestCase):
    async def test_origin_and_native_client(self):
        call = AsyncMock(return_value="accepted")
        for req in (request(), request("https://unrelated.test"), request("http://other.test", "other.test")):
            self.assertEqual((await bridge.web_access(req, call)).status_code, 403)
        call.assert_not_awaited()
        for req in (request("http://127.0.0.1"), request(native=True)):
            self.assertEqual(await bridge.web_access(req, call), "accepted")

    def test_setup_is_local_only(self):
        for req in (request(native=True), request("http://127.0.0.1", peer="192.0.2.1")):
            with self.assertRaises(bridge.HTTPException) as caught:
                bridge.setup(req, "map")
            self.assertEqual(caught.exception.status_code, 403)

    def test_invalid_installer_action_never_launches(self):
        with patch.object(vln_setup, "Thread") as thread, self.assertRaises(ValueError):
            vln_setup.start("unknown")
        thread.assert_not_called()

    def test_no_duplicate_install(self):
        with patch.dict(vln_setup._JOB, state="running"), patch.object(vln_setup, "Thread") as thread:
            with self.assertRaises(ValueError):
                vln_setup.start("map")
            thread.assert_not_called()

    async def test_connection_failure_cannot_reuse_a_stale_world(self):
        with patch.object(app.carla_client, "connect", AsyncMock(return_value=False)), patch.object(
                app.carla_client, "world", object()):
            self.assertTrue((await app.connect_carla_impl()).startswith("❌"))

    def test_homepage_without_chat_asset(self):
        with patch.object(bridge, "CHAT_SCRIPT", Path("missing-chat-script.js")):
            page = app.get_web_interface()
            self.assertNotIn("__DRONE_CHAT_URL__", page)
            self.assertIn('aria-label="无人机导航" hidden', page)

    def test_ports_fallback(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(sim_process, "check_ports", side_effect=[OSError(), None]):
            self.assertEqual(sim_process.service_ports(), (3317, 3318))
        with patch.dict(os.environ, MCP_WEB_PORT="4333", MCP_SSE_PORT="4333"), self.assertRaises(ValueError):
            sim_process.service_ports()

    def test_shipping_only(self):
        with tempfile.TemporaryDirectory() as temp, patch.object(sim_process, "ROOT", Path(temp)):
            exe = Path(temp) / "hutb/CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe"
            exe.parent.mkdir(parents=True)
            exe.touch()
            self.assertEqual(sim_process.launch_info()[:2], (str(exe), True))

    @unittest.skipUnless(bridge.tasks, "VLN disabled")
    async def test_bbox_capture_cannot_change_clock_during_flight(self):
        with patch.object(bridge, "active", return_value="flying"), patch.object(app, "_capture_bbox") as capture:
            self.assertIn("VLN", await app.capture_live_vehicle_bbox_frame("trial"))
            capture.assert_not_called()

    @unittest.skipUnless(bridge.tasks, "VLN disabled")
    async def test_missing_worker_reports_structured_mcp_error(self):
        with patch.object(bridge, "PYTHON", Path("missing-worker.exe")):
            result = await bridge.mcp_adapter(bridge.start_vln_task)("喷泉")
            self.assertFalse(result["success"])
            self.assertIn("install_vln.bat", result["error"])


if __name__ == "__main__":
    unittest.main()
