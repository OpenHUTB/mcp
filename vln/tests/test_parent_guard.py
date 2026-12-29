"""Exercise parent supervision with an isolated child, without opening AirSim."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep
import unittest
from unittest.mock import Mock, patch

from main import runlog, task_api


class ParentGuardTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for change in (patch.multiple(runlog, RUNS=self.root, CONTROL_DIR=self.root),
                       patch.multiple(task_api, ROOT=self.root, POLL_INTERVAL=.02, CANCEL_TIMEOUT=.25)):
            change.start()
            self.addCleanup(change.stop)
        self.tasks = task_api.Tasks()

    def launch(self, body):
        script = self.root / "main.py"
        script.write_text(f"""
import os, sys, time
from pathlib import Path
sys.path.insert(0, {str(Path(runlog.__file__).parent)!r})
import runlog
runlog.RUNS = runlog.CONTROL_DIR = Path(__file__).parent
tid = sys.argv[sys.argv.index('--run-id') + 1]
path = runlog.run_path(tid)
with runlog.flight_lock(tid):
    runlog.save_json(path / 'ready.json', dict(pid=os.getpid(), prefix=sys.prefix))
    {body}
""", encoding="utf8")
        with patch.object(self.tasks, "check", return_value={"ready": True}):
            tid = self.tasks.start("test")["task_id"]
        worker = self.tasks.active[1]
        def cleanup():
            if worker.poll() is None:
                worker.kill()
            worker.wait(timeout=4)
        self.addCleanup(cleanup)
        ready = self.wait_record(tid, "ready.json")
        self.assertEqual(ready["pid"], worker.pid)
        self.assertEqual(Path(ready["prefix"]), Path(sys.prefix))
        return tid

    def wait_record(self, tid, name):
        deadline = monotonic() + 5
        while monotonic() < deadline:
            report = runlog.read_record(self.root / tid / name)
            if report:
                return report
            sleep(.02)
        self.fail((self.root / tid / "worker.log").read_text(errors="replace"))

    def test_stalled_worker_without_heartbeat_cancelled_by_another_service(self):
        tid = self.launch("time.sleep(12)")
        self.assertFalse(self.tasks.status(tid)["heartbeat_stale"])
        os.utime(self.root / tid / "status.json", (1, 1))
        self.assertTrue(self.tasks.status(tid)["heartbeat_stale"])
        self.assertTrue(task_api.Tasks().cancel(tid)["requested"])
        result = self.wait_record(tid, "result.json")
        self.assertEqual(result["status"], "cancel_timeout")
        self.assertFalse(self.tasks.status(tid)["hover_stable"])
        self.assertIsNotNone(self.tasks.active[1].poll())
        self.assertIsNone(task_api.shared_id())
        with runlog.flight_lock():
            pass

    def test_cooperative_completion_keeps_result(self):
        tid = self.launch("""while not (path / 'cancel.request').exists():
        time.sleep(.01)
    runlog.save_json(path / 'result.json', dict(status='cancelled', hover_stable=True))""")
        self.tasks.cancel(tid)
        self.assertEqual(self.tasks.active[1].wait(timeout=4), 0)
        self.assertTrue(self.tasks.status(tid)["hover_stable"])
        self.assertEqual(self.tasks.status(tid)["status"], "cancelled")

    def test_superseded_handle_never_killed(self):
        worker = Mock()
        worker.poll.return_value = None
        replacement = Mock()
        self.tasks.active = ("old", replacement)
        (self.root / "cancel.request").touch()
        with patch.object(task_api, "CANCEL_TIMEOUT", 0):
            self.tasks._supervise("old", worker, self.root)
        worker.kill.assert_not_called()
        replacement.kill.assert_not_called()


if __name__ == "__main__":
    unittest.main()
