"""Offline checks. Run from the repository root with the web service Python."""
import os
import asyncio
from types import SimpleNamespace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src import vln_bridge as bridge


class ChatAssetTests(unittest.TestCase):
    def test_script_url_tracks_content_and_requires_revalidation(self):
        with TemporaryDirectory() as directory:
            script = Path(directory) / "drone_chat.js"
            with patch.object(bridge, "CHAT_SCRIPT", script):
                script.write_bytes(b"old")
                previous = bridge.chat_script_url()
                self.assertEqual(previous, bridge.chat_script_url())
                script.write_bytes(b"new")
                self.assertNotEqual(previous, bridge.chat_script_url())
                self.assertEqual(bridge.drone_chat().headers["cache-control"], "no-cache")


@unittest.skipUnless(bridge.enabled, "VLN disabled")
class NavigationTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        from vln.main import runlog
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.tid = runlog.new_run_id()
        self.directory = self.root / self.tid
        self.directory.mkdir()
        self.save = runlog.save_json
        self.record = runlog.worker_record
        for change in (
            patch.object(runlog, "RUNS", self.root),
            patch.object(runlog, "CONTROL_DIR", self.root),
            patch.object(bridge, "tasks", bridge.Tasks()),
            patch.object(bridge, "PYTHON", Path(sys.executable)),
            patch.object(bridge, "available", return_value=True),
        ):
            change.start()
            self.addCleanup(change.stop)

    async def test_foreign_job_is_visible_and_only_cancelled_on_request(self):
        self.save(self.root / ".current.json", self.record(self.tid, os.getpid()))
        self.save(self.directory / "status.json", {"phase": "searching", "visited": 7})
        async with bridge.lifespan(None):
            self.assertEqual(bridge.state()["active"], self.tid)
            status = await bridge.invoke("get_vln_task_status", {"task_id": self.tid})
            self.assertEqual(status["visited"], 7)
            with patch.object(bridge.tasks, "start", side_effect=AssertionError):
                busy = await bridge.start_vln_task("前往文化中心", navigation_mode="map_only")
                self.assertEqual(busy["active_task_id"], self.tid)
        self.assertFalse((self.directory / "cancel.request").exists())
        self.assertTrue((await bridge.cancel_vln_task(self.tid))["requested"])
        self.assertTrue((self.directory / "cancel.request").exists())

    async def test_result_and_artifact_allowlist(self):
        self.save(self.root / ".current.json", self.record(self.tid, os.getpid()))
        self.save(self.directory / "result.json", {"status": "arrived", "final_standoff_m": 30.05})
        self.assertEqual(bridge.active(), self.tid)  # hold until the worker exits
        self.assertFalse((await bridge.cancel_vln_task(self.tid))["requested"])
        status = await bridge.get_vln_task_status(self.tid)
        self.assertEqual(status["final_standoff_m"], 30.05)
        self.assertIn("result_url", status)
        self.assertNotIn("image_url", status)
        self.assertEqual(bridge.artifact(self.tid, "result.json").path, self.directory / "result.json")
        (self.directory / "worker.log").touch()
        for tid, name in [(self.tid, "worker.log"), ("..", "result.json")]:
            with self.assertRaises(bridge.HTTPException):
                bridge.artifact(tid, name)

    async def test_block_manual_flight_and_scene_reload(self):
        self.save(self.root / ".current.json", self.record(self.tid, os.getpid()))

        async def unexpected():
            self.fail("flight must remain under VLN control")

        self.assertFalse(await bridge.manual_control(boolean=True)(unexpected)())
        self.assertIn("VLN", await bridge.manual_control(unexpected)())

    async def test_manual_and_vln_exclude_each_other_across_tasks(self):
        @bridge.manual_control
        async def inner():
            return "OK"

        @bridge.manual_control
        async def outer():
            self.assertEqual(await inner(), "OK")
            self.assertIn("❌", await asyncio.create_task(inner()))
            with self.assertRaises(bridge.ControlBusy):
                await bridge.start_vln_task("文化中心", navigation_mode="map_only")
            raise RuntimeError("simulation failed")

        with self.assertRaises(RuntimeError):
            await outer()
        self.assertEqual(await inner(), "OK")

    async def test_cruise_holds_lock_until_background_cleanup(self):
        event = asyncio.Event()
        client = SimpleNamespace(cruise_task=None)

        @bridge.manual_control(cruise=True)
        async def cruise(owner):
            owner.cruise_task = asyncio.create_task(event.wait())

        await cruise(client)
        with self.assertRaises(bridge.ControlBusy):
            await bridge.start_vln_task("文化中心", navigation_mode="map_only")
        event.set()
        await client.cruise_task
        await asyncio.sleep(0)
        with bridge.dispatch_lock():
            pass

    async def test_validate_before_launch(self):
        base = dict(instruction="文化中心", navigation_mode="map_only")
        for override in ({"navigation_mode":"invalid"}, {"target_profile":"court"},
                         {"standoff_m":1}, {"cloud_budget":101}, {"device":"shell"}):
            with self.assertRaises(ValueError):
                await bridge.invoke("start_vln_task", {**base, **override})

    async def test_unconfigured_or_disconnected(self):
        with patch.object(bridge, "tasks", None):
            self.assertIn("vln", bridge.setup_error())
            self.assertIsNone(bridge.active())
        with patch.object(bridge, "available", return_value=False):
            with self.assertRaisesRegex(ValueError, "41451"):
                await bridge.start_vln_task("文化中心", navigation_mode="map_only")

    async def test_only_known_map_images_and_redirect(self):
        self.assertEqual(bridge.console().headers["location"], "/#drone-controls")
        with patch.object(bridge, "VLN", self.root), patch.object(bridge, "MODELS", self.root / "Models"):
            folder = self.root / "map_data"
            folder.mkdir()
            for kind, (name, _, _) in bridge.vln_maps.IMAGES.items():
                with patch.object(bridge.vln_maps, "resolve", return_value=folder / name) as fetch:
                    self.assertEqual(bridge.map_image(kind).path, folder / name)
                    fetch.assert_called_once_with(kind, folder, folder)
            with self.assertRaises(bridge.HTTPException):
                bridge.map_image("../.env")

    @unittest.skipUnless(os.name == "nt", "Windows DPAPI")
    async def test_private_key_roundtrip_in_isolated_directory(self):
        import secrets
        from vln.main import language
        from unittest.mock import AsyncMock
        from starlette.requests import Request
        key = "sk-" + secrets.token_hex(16)
        req = Request({"type":"http", "method":"POST", "path":"/vln/qwen-key",
                       "scheme":"http", "client":("127.0.0.1", 12345), "query_string":b"",
                       "headers":[(b"host",b"127.0.0.1:3000"), (b"origin",b"http://127.0.0.1:3000"),
                                  (b"content-type",b"application/json")]})
        req.json = AsyncMock(return_value={"key":key})
        with patch.dict(os.environ, LOCALAPPDATA=str(self.root), DASHSCOPE_API_KEY=""):
            result = await bridge.set_qwen_key(req)
            self.assertEqual(result, {"saved": True})
            self.assertEqual(language.api_key(), key)
            self.assertNotIn(key, bridge.qwen_credentials.path().read_text())
            for changes in ({"client":("192.0.2.1", 12345)}, {"headers":[(b"host",b"127.0.0.1:3000"),
                            (b"origin",b"http://elsewhere.test"),(b"content-type",b"application/json")]}):
                with self.assertRaises(bridge.HTTPException) as blocked:
                    await bridge.set_qwen_key(Request({**req.scope, **changes}))
                self.assertEqual(blocked.exception.status_code,403)

    async def test_both_navigation_modes_disable_preview(self):
        from unittest.mock import MagicMock
        for mode in ("map_only","open"):
            with (patch("subprocess.Popen", return_value=MagicMock(pid=-1)) as launch,
                  patch.object(bridge.Tasks, "_supervise", lambda *args: None),
                  patch.object(bridge.Tasks, "check", return_value={"ready": True})):
                bridge.Tasks().start("文澜喷泉", navigation_mode=mode)
                args = launch.call_args.args[0]
                self.assertIn("--no-preview", args)
                self.assertEqual(args[args.index("--mode")+1], mode)


if __name__ == "__main__":
    unittest.main()
