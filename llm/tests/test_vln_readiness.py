"""Checks use the worker interpreter, never the Web Python's simulator imports."""
import asyncio
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src import vln_bridge as bridge


@unittest.skipUnless(bridge.enabled, "VLN disabled")
class ReadinessTests(unittest.IsolatedAsyncioTestCase):
    def test_probe_uses_worker_interpreter_and_env(self):
        tasks = bridge.Tasks("worker-python", {"VLN_CARLA_PORT": "3200"})
        result = subprocess.CompletedProcess([], 1)
        with patch.object(subprocess, "run", return_value=result) as run:
            tasks.check("map_only")
        argv = run.call_args.args[0]
        self.assertEqual(argv[0], "worker-python")
        self.assertEqual(Path(argv[4]), bridge.VLN / "main" / "readiness.py")
        self.assertEqual(run.call_args.kwargs["env"], tasks.env)
        self.assertEqual(run.call_args.kwargs["cwd"], bridge.VLN)

    def setUp(self):
        from vln.main import runlog
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.tasks = bridge.Tasks(sys.executable, os.environ.copy())
        for change in (patch.multiple(runlog, RUNS=self.root, CONTROL_DIR=self.root),
                       patch.multiple(bridge, tasks=self.tasks, PYTHON=Path(sys.executable))):
            change.start()
            self.addCleanup(change.stop)

    def test_empty_interpreter_and_models_do_not_mean_ready(self):
        exe = self.root / "python.exe"
        exe.touch()
        for name in ("yoloe-26s-seg.pt", "mobileclip2_b.ts"):
            (self.root / name).touch()
        with patch.multiple(bridge, PYTHON=exe, MODELS=self.root):
            self.assertFalse(bridge.state()["navigation_ready"])
            self.assertTrue(bridge.setup_error())
        with patch.object(bridge, "MODELS", self.root):
            self.assertTrue(bridge.setup_error(True))
            self.assertFalse(bridge.setup_error(False))

    def test_bad_camera_template_is_not_a_launch_profile(self):
        bad = self.root / "camera.json"
        bad.write_text('{"SimMode":"Car"}')
        with patch.object(bridge, "CAMERA", bad):
            self.assertFalse(bridge.camera_profile_available())

    def test_timeout_and_invalid_probe_output_fail_closed(self):
        with patch("subprocess.run", side_effect=subprocess.TimeoutExpired("probe", 2)):
            self.assertIn("超时", self.tasks.check("map_only")["error"])
        with patch("subprocess.run", return_value=subprocess.CompletedProcess([], 0, "garbage")):
            self.assertFalse(self.tasks.check("open")["ready"])

    async def test_failed_preflight_never_queues_a_flight(self):
        result = {"ready": False, "error": "当前地图为 Town03", "checks": []}
        with (patch.object(bridge, "available", return_value=True),
              patch.object(self.tasks, "check", return_value=result),
              patch("subprocess.Popen") as launch):
            with self.assertRaisesRegex(ValueError, "Town03"):
                await bridge.start_vln_task("文化中心正门", navigation_mode="map_only")
            launch.assert_not_called()
            self.assertFalse(any(p.is_dir() for p in self.root.iterdir()))

    async def test_abandoned_check_does_not_start_a_flight(self):
        from threading import Event
        entered, resume = Event(), Event()

        def probe(*args, **kwargs):
            entered.set()
            resume.wait(3)
            return {"ready": True, "checks": [], "error": ""}

        with (patch.object(bridge, "available", return_value=True),
              patch.object(self.tasks, "check", side_effect=probe),
              patch("subprocess.Popen") as launch):
            future = asyncio.create_task(bridge.start_vln_task("文化中心", navigation_mode="map_only"))
            try:
                self.assertTrue(await asyncio.to_thread(entered.wait, 2))
                future.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await future
            finally:
                resume.set()
            for _ in range(50):
                try:
                    with bridge.dispatch_lock():
                        break
                except bridge.ControlBusy:
                    await asyncio.sleep(.01)
            launch.assert_not_called()


if __name__ == "__main__":
    unittest.main()
