"""Exercise the production FastMCP and web entry points without a simulator."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
from fastmcp import Client

try:
    import carla
except ImportError:
    sys.modules["carla"] = Mock()
    try:
        import main_ai
    finally:
        del sys.modules["carla"]
else:
    import main_ai

from src import vehicle_rgb as rgb


def pose(x):
    return SimpleNamespace(location=SimpleNamespace(x=x, y=0, z=2),
                           rotation=SimpleNamespace(pitch=0, yaw=0, roll=0))


class VehicleRGBTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.world = Mock()
        for target in (patch.object(rgb, "OUTPUT", self.root),
                       patch.object(main_ai.carla_client, "world", self.world)):
            target.start()
            self.addCleanup(target.stop)
        self.actor = self.world.get_actor.return_value
        self.actor.type_id = "vehicle.test"
        self.camera = self.world.spawn_actor.return_value
        self.world.on_tick.return_value = 42
        self.image = SimpleNamespace(frame=8, width=64, height=32, fov=90,
                                     transform=pose(9), timestamp=1.25,
                                     raw_data=bytes([1, 2, 3, 255]) * 64 * 32)
        self.snapshot = Mock(frame=8)
        self.snapshot.find.return_value.get_transform.return_value = pose(7)
        self.camera.listen.side_effect = self.deliver
        self.args = dict(vehicle_id=5, width=64, height=32, timeout=0.1)

    def deliver(self, callback):
        tick = self.world.on_tick.call_args.args[0]
        tick(self.snapshot)
        tick(Mock(frame=9))
        callback(self.image)

    def cleaned(self):
        self.camera.stop.assert_called_once()
        self.camera.destroy.assert_called_once()
        self.world.remove_on_tick.assert_called_once_with(42)
        self.world.tick.assert_not_called()
        self.world.apply_settings.assert_not_called()
        self.actor.destroy.assert_not_called()

    async def test_mcp_frame_and_color(self):
        async with Client(main_ai.mcp) as client:
            names = {t.name for t in await client.list_tools()}
            self.assertTrue({"capture_vehicle_rgb", "capture_drone_image",
                             "start_recording", "capture_live_vehicle_bbox_frame"} <= names)
            result = await client.call_tool("capture_vehicle_rgb", self.args)
        data = result.data
        self.cleaned()
        meta = json.loads((self.root / Path(data["json"]).name).read_bytes())
        self.assertEqual(meta["frame_id"], 8)
        self.assertEqual(meta["vehicle_pose"]["x"], 7)
        self.assertEqual(meta["camera_pose"]["x"], 9)
        pixels = cv2.imread(str(self.root / Path(data["png"]).name), -1)
        self.assertEqual(pixels.shape, (32, 64, 3))
        self.assertEqual(pixels[0, 0].tolist(), [1, 2, 3])

    async def test_invalid_parameters(self):
        for params in (dict(vehicle_id=0), dict(width=True), dict(height=9000),
                       dict(fov=float("nan")), dict(timeout=-1), dict(view="bad"),
                       dict(x=float("inf")), dict(filename="../test")):
            with self.subTest(params=params), self.assertRaises((ValueError, TypeError)):
                await main_ai.capture_vehicle_rgb(**(self.args | params))
        self.world.spawn_actor.assert_not_called()

    async def test_missing_or_wrong_actor(self):
        self.actor.type_id = "walker.test"
        for actor in (self.actor, None):
            self.world.get_actor.return_value = actor
            with self.assertRaises(ValueError):
                await main_ai.capture_vehicle_rgb(**self.args)
        self.world.spawn_actor.assert_not_called()

    async def failure(self, error):
        with self.assertRaises(error):
            await main_ai.capture_vehicle_rgb(**self.args)
        self.cleaned()
        self.assertFalse(list(self.root.iterdir()))

    async def test_timeout(self):
        self.image.frame = 11
        await self.failure(TimeoutError)

    async def test_empty(self):
        self.image.raw_data = b""
        await self.failure(ValueError)

    async def test_disappeared(self):
        self.snapshot.find.return_value = None
        await self.failure(RuntimeError)

    async def test_stop_error_still_destroys(self):
        self.camera.stop.side_effect = RuntimeError("stop")
        await self.failure(RuntimeError)

    async def test_listen_error(self):
        self.camera.listen.side_effect = RuntimeError("listen")
        await self.failure(RuntimeError)

    async def test_reject_redirected_output(self):
        with patch.object(rgb, "OUTPUT", self.root / "sub" / ".."):
            with self.assertRaises(ValueError):
                await main_ai.capture_vehicle_rgb(**self.args)
        self.assertFalse(list(self.root.iterdir()))

    async def test_web(self):
        response = await main_ai.assistant.chat("采集车辆ID 5 后视 RGB 64x32")
        self.assertIn('href="/download/', response["message"])
        self.assertIn('.json"', response["message"])
        self.assertIn('.png"', response["message"])
        self.assertEqual(self.world.spawn_actor.call_args.kwargs["attach_to"],
                         self.actor)
        self.cleaned()

    async def test_destroy_reports_failure(self):
        self.camera.destroy.return_value = False
        await self.failure(RuntimeError)

    async def test_rollback_preserves_existing_metadata(self):
        existing = self.root / "rgb_5_8_fixed.json"
        existing.write_bytes(b"keep")
        with patch.object(rgb, "uuid4", return_value=Mock(hex="fixed")):
            with self.assertRaises(FileExistsError):
                await main_ai.capture_vehicle_rgb(**self.args)
        self.cleaned()
        self.assertEqual(list(self.root.iterdir()), [existing])
        self.assertEqual(existing.read_bytes(), b"keep")

    async def test_download_only_direct_files(self):
        file = self.root / "legacy.xosc"
        file.touch()
        self.assertEqual((await main_ai.download_file(file.name)).path, file)
        for name in (str(file), "../" + self.root.name + "/legacy.xosc",
                     "sub\\..\\legacy.xosc", "legacy.xosc:stream", ".."):
            self.assertIn("error", await main_ai.download_file(name))

    async def test_invalid_web_input_does_not_echo_html(self):
        result = await main_ai.run_tool(
            "capture_vehicle_rgb", '{"vehicle_id":"<b>invalid</b>"}')
        self.assertFalse(result["success"])
        self.assertNotIn("<b>", result["message"])

    async def test_invalid_mcp_parameters(self):
        async with Client(main_ai.mcp) as client:
            for arg in ({"vehicle_id": True}, {"vehicle_id": 5, "out_dir": ".."}):
                result = await client.call_tool(
                    "capture_vehicle_rgb", arg, raise_on_error=False)
                self.assertTrue(result.is_error)
        self.world.spawn_actor.assert_not_called()

    async def test_model_cannot_drop_downloads(self):
        call = {"id": "rgb", "type": "function", "function": {
            "name": "capture_vehicle_rgb", "arguments": json.dumps(self.args)}}
        replies = [{"choices": [{"message": msg}]} for msg in
                   ({"tool_calls": [call]}, {"content": "已完成"})]
        with patch.object(main_ai.assistant, "call_deepseek_with_tools",
                          side_effect=replies):
            response = await main_ai.assistant.chat("给 5 号车拍一张 RGB 图片")
        self.assertEqual(response["message"].count('href="/download/'), 2)

    async def test_recheck_directory_after_waiting(self):
        def redirect(callback):
            self.deliver(callback)
            rgb.OUTPUT = self.root / "alias" / ".."

        self.camera.listen.side_effect = redirect
        await self.failure(ValueError)

    async def test_drone_dispatch_unchanged(self):
        with patch.object(main_ai.air_client, "capture", return_value="air.png") as fn:
            response = await main_ai.run_tool("capture_drone_image", '{"camera":"2"}')
        fn.assert_awaited_once_with("2", "")
        self.assertEqual(response["message"], "air.png")
        self.world.spawn_actor.assert_not_called()
