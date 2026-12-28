import hashlib
import os
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from main import runlog, task_api
import download_models as models


class DistributionTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        metadata = patch.multiple(runlog, RUNS=self.root, CONTROL_DIR=self.root)
        metadata.start()
        self.addCleanup(metadata.stop)

    def test_manual_lock_blocks_submission_and_releases(self):
        with (patch("subprocess.Popen", return_value=Mock(pid=os.getpid())) as launch,
              patch.object(task_api.Tasks, "_supervise", lambda *args: None),
              patch.object(task_api.Tasks, "check", return_value={"ready": True})):
            with task_api.dispatch_lock(), self.assertRaises(task_api.ControlBusy):
                task_api.Tasks().start("文化中心", navigation_mode="map_only")
            launch.assert_not_called()
            first = task_api.Tasks().start("文化中心", navigation_mode="map_only")
            second = task_api.Tasks().start("喷泉")
            self.assertEqual(second["active_task_id"], first["task_id"])
            launch.assert_called_once()
            self.assertIsNone(task_api.Tasks().current_id())

    def test_worker_reservation_covers_handoff(self):
        task_id = runlog.new_run_id()
        pending = self.root / "pending.json"
        runlog.save_json(pending, runlog.worker_record(task_id, os.getpid()))
        with self.assertRaises(runlog.ControlBusy), runlog.flight_lock():
            self.fail("CLI entered before the worker")
        with runlog.flight_lock(task_id):
            self.assertFalse(pending.exists())
        runlog.save_json(pending, {"task_id": task_id, "pid": -1})
        with runlog.flight_lock():
            self.assertFalse(pending.exists())

    def test_distinct_process_and_log_directory(self):
        command = [sys.executable, "-B", "-c", """
from main import runlog
from pathlib import Path
import sys
runlog.CONTROL_DIR = Path(sys.argv[1])
runlog.RUNS = runlog.CONTROL_DIR / "other"
try:
    with runlog.flight_lock():
        pass
except runlog.ControlBusy:
    sys.exit(3)
""", str(self.root)]
        with task_api.dispatch_lock():
            self.assertEqual(subprocess.run(command, timeout=10).returncode, 3)
        self.assertEqual(subprocess.run(command, timeout=10).returncode, 0)

    def test_dead_worker_does_not_block(self):
        runlog.save_json(self.root / ".current.json", runlog.worker_record(runlog.new_run_id(), os.getpid()))
        with patch.object(runlog, "process_started", return_value=None):
            self.assertIsNone(task_api.shared_id())

    def test_offline_verification_and_atomic_repair(self):
        name = "test.pt"
        path = self.root / "Models" / name
        source = self.root / name
        with patch.dict(models.MODELS, {name: ("", hashlib.sha256(b"correct").hexdigest())}):
            source.write_bytes(b"correct")
            models.ensure(path, source=self.root)
            models.ensure(path, check=True)
            path.write_bytes(b"original")
            with self.assertRaises(ValueError):
                models.ensure(path, source=self.root)
            source.write_bytes(b"corrupt")
            with self.assertRaises(ValueError):
                models.ensure(path, repair=True, source=self.root)
            self.assertEqual(path.read_bytes(), b"original")
            self.assertFalse(list(path.parent.glob("*.part")))
            source.write_bytes(b"correct")
            models.ensure(path, repair=True, source=self.root)
            self.assertEqual(path.read_bytes(), b"correct")
