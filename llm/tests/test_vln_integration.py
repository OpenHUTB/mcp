"""Integration tests run with the MCP web interpreter, without a simulator."""
import asyncio
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import AsyncMock, MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import main_ai as app


class IntegrationTests(unittest.IsolatedAsyncioTestCase):
    @unittest.skipUnless(app.vln.enabled, "VLN disabled")
    def test_builtin_maps_without_worker_or_simulator(self):
        bridge = app.vln
        self.assertIsNotNone(bridge.tasks, bridge.disabled_reason)
        with TemporaryDirectory() as temp, patch.multiple(
            bridge, PYTHON=Path(temp) / "missing.exe", MODELS=Path(temp) / "Models"
        ), patch.object(bridge, "available", return_value=False), patch.object(
            bridge.tasks, "check", side_effect=AssertionError("worker not installed")
        ):
            self.assertIn('id="navSetup"', app.get_web_interface())
            self.assertIn('id="navMap"', app.get_web_interface())
            result = bridge.state("map_only")
            self.assertFalse(result["navigation_ready"])
            self.assertIn("vln/install.py", result["error"])
            self.assertFalse(bridge.camera_profile_available())
            catalog = json.loads(Path(bridge.places().path).read_text(encoding="utf8"))
            self.assertIn("T10-P11", {item["id"] for item in catalog["places"]})
            with patch.object(bridge.vln_maps, "resolve", side_effect=TimeoutError):
                with self.assertRaises(bridge.HTTPException) as failure:
                    bridge.map_image("places")
                self.assertEqual(failure.exception.status_code, 503)
                self.assertTrue(Path(bridge.places().path).is_file())
            png = b"\x89PNG\r\n\x1a\n"
            folder = Path(temp) / "map_data"
            for kind, (name, _, _) in bridge.vln_maps.IMAGES.items():
                entry = (name, len(png), sha256(png).hexdigest())
                with (patch.object(bridge, "VLN", Path(temp)),
                      patch.dict(bridge.vln_maps.IMAGES, {kind: entry}),
                      patch.object(bridge.vln_maps, "urlopen", return_value=BytesIO(png)) as fetch):
                    image = Path(bridge.map_image(kind).path)
                    self.assertEqual(image, folder / "cache" / name)
                    self.assertEqual(image.read_bytes(), png)
                    self.assertEqual(bridge.map_image(kind).path, image)
                    fetch.assert_called_once()

    @unittest.skipUnless(app.vln.enabled, "VLN disabled")
    def test_map_install_offers_upgrade_even_with_cached_weights(self):
        bridge = app.vln
        with TemporaryDirectory() as temp:
            root = Path(temp)
            worker = root / "Scripts/python.exe"
            worker.parent.mkdir()
            worker.write_bytes(b"test")
            (root / "vln-install.json").write_text('{"profile": "map"}')
            for name in ("yoloe-26s-seg.pt", "mobileclip2_b.ts"):
                (root / name).write_bytes(b"cached")
            with patch.multiple(bridge, PYTHON=worker, MODELS=root):
                self.assertEqual(bridge.setup_error(), "")
                self.assertIn("install_vln.bat", bridge.setup_error(True))
                self.assertIn(bridge.chat_script_url(), app.get_web_interface())
                script = Path(bridge.drone_chat().path).read_text(encoding="utf-8")
                self.assertIn("install_vln.bat", script)

    async def test_web_and_mcp_expose_the_same_extension(self):
        tools = {t.name for t in await app.mcp.list_tools()}
        chat = {t["function"]["name"] for t in app.assistant.tools}
        expected = {"start_vln_task", "get_vln_task_status", "cancel_vln_task"}
        self.assertIn("switch_sim_mode", tools)
        self.assertEqual(tools & expected, expected if app.vln.tasks else set())
        self.assertEqual(chat & expected, tools & expected)
        html = app.get_web_interface()
        self.assertNotIn("navAir", html)
        self.assertEqual('aria-label="无人机导航" hidden' in html, app.vln.tasks is None)
        self.assertNotIn("__AIR_DESCRIPTION__", html)

    async def test_one_air_entry_and_standard_fallback(self):
        for mode, ready in (("air", True), ("air", False), ("car", True)):
            with (self.subTest(mode=mode, ready=ready),
                  patch.object(app.vln, "tasks", None),
                  patch.object(app.vln, "camera_profile_available", return_value=ready),
                  patch.object(app.vln, "CARLA_PORT", 3200),
                  patch.object(app.vln, "ports_free", return_value=True),
                  patch.object(app, "carla_client", MagicMock(prepare_restart=AsyncMock())),
                  patch.object(app, "air_client", MagicMock(connect=AsyncMock(return_value="OK"))),
                  patch.object(app, "_current_map_name", return_value="Town03"),
                  patch.object(app.sim_process, "launch_info", return_value=("sim.exe", False, ".")),
                  patch.object(app.sim_process, "stop_owned") as kill,
                  patch.object(app, "_port_open", return_value=False),
                  patch.object(app, "_wait_port", return_value=True),
                  patch.object(app, "ensure_airsim_settings", return_value=("ok", "")) as settings,
                  patch.object(app.carla, "Client", MagicMock()),
                  patch.object(app.subprocess, "CREATE_NEW_PROCESS_GROUP", 0, create=True),
                  patch.object(app.sim_process, "launch") as launch,
                  patch.object(asyncio, "sleep", AsyncMock())):
                result = await app.switch_sim_mode_impl(mode)
                self.assertTrue(result.startswith("✅"), result)
                kill.assert_called_once()
                args = launch.call_args.args[0]
                if mode == "air" and ready:
                    self.assertIn("Town10HD?GAME=AIR", args)
                    self.assertIn("-carla-rpc-port=3200", args)
                    self.assertEqual(args[args.index("--settings")+1], str(app.vln.CAMERA))
                    settings.assert_not_called()
                else:
                    self.assertIn("Town03?GAME=" + ("CARLA" if mode == "car" else "AIR"), args)
                    self.assertIn("-carla-rpc-port=2000", args)
                    self.assertNotIn("--settings", args)

    async def test_external_simulator_is_left_connected(self):
        with (patch.object(app.vln, "tasks", None),
              patch.object(app.sim_process, "launch_info", return_value=("sim.exe", False, ".")),
              patch.object(app, "_current_map_name", return_value="Town10HD"),
              patch.object(app, "_port_open", return_value=True),
              patch.object(app.sim_process, "check_owned", return_value=False),
              patch.object(app.carla_client, "prepare_restart", AsyncMock()) as release,
              patch.object(app.sim_process, "stop_owned") as stop):
            result = await app.switch_sim_mode_impl("car")
            self.assertIn("外部仿真器", result)
            release.assert_not_awaited()
            stop.assert_not_called()

    @unittest.skipUnless(app.vln.tasks, "VLN extension disabled")
    async def test_active_navigation_blocks_restarts_and_flight(self):
        from vln.main import runlog
        with (TemporaryDirectory() as root, patch.object(runlog, "RUNS", Path(root)),
              patch.object(runlog, "CONTROL_DIR", Path(root)),
              patch.object(app.sim_process, "stop_owned") as kill,
              patch.object(app.air_client, "_run", side_effect=AssertionError)):
            runlog.save_json(Path(root) / ".current.json",
                             runlog.worker_record(runlog.new_run_id(), os.getpid()))
            reply = await app.run_tool("switch_sim_mode", '{"mode":"air"}')
            self.assertFalse(reply["success"])
            self.assertIn("VLN", reply["message"])
            kill.assert_not_called()
            self.assertFalse(await app.carla_client._ensure_map("Town03"))
            self.assertFalse(await app.carla_client.load_world("Town03"))
            self.assertIn("VLN", await app.air_client.land())
            self.assertIn("VLN", await app.cleanup_scene_impl())
            self.assertIn("没有", await app.air_client.stop_cruise())


if __name__ == "__main__":
    unittest.main()
