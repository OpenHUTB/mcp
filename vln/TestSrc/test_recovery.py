import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from Main import runlog, task_api


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        change = patch.multiple(runlog, RUNS=self.root, CONTROL_DIR=self.root)
        change.start()
        self.addCleanup(change.stop)
        self.tid = runlog.new_run_id()
        self.directory = runlog.run_path(self.tid)
        self.directory.mkdir()
        self.tasks = task_api.Tasks()

    def test_reused_pid_does_not_block(self):
        stale = dict(runlog.worker_record(self.tid, os.getpid()), started="old")
        runlog.save_json(self.root / ".current.json", stale)
        runlog.save_json(self.root / "pending.json", stale)
        self.assertIsNone(task_api.shared_id())
        with runlog.flight_lock():
            self.assertFalse((self.root / "pending.json").exists())

    def test_damaged_pending_and_abandoned_progress(self):
        (self.root / "pending.json").write_text("{")
        with runlog.flight_lock():
            pass
        runlog.save_json(self.directory / "status.json", {"phase": "searching"})
        self.assertEqual(self.tasks.status(self.tid)["status"], "worker_exited")

    def test_result_takes_precedence_over_invalid_progress(self):
        (self.directory / "status.json").write_text("{")
        runlog.save_json(self.directory / "result.json", {"status": "arrived"})
        self.assertEqual(self.tasks.status(self.tid)["status"], "arrived")
        for damaged in ("{", "[]", "{}", "null"):
            (self.directory / "result.json").write_text(damaged)
            result = self.tasks.status(self.tid)
            self.assertEqual(result["phase"], "finished")
            self.assertEqual(result["status"], "invalid_result")

    def test_live_worker_recovers_without_local_marker(self):
        record = runlog.worker_record(self.tid, os.getpid())
        runlog.save_json(self.root / "pending.json", record)
        with runlog.flight_lock(self.tid):
            (self.root / ".current.json").write_text("{")
            (self.directory / "status.json").write_text("null")
            self.assertEqual(task_api.shared_id(), self.tid)
            self.assertEqual(self.tasks.status(self.tid)["phase"], "recovering")
            self.assertTrue(self.tasks.cancel(self.tid)["requested"])
            self.assertTrue((self.directory / "cancel.request").exists())
        self.assertIsNone(task_api.shared_id())
