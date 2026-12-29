import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from main import runlog


class WorkerWatchTests(unittest.TestCase):
    def test_process_timeout_and_lock_recovery(self):
        with TemporaryDirectory() as tmp, patch.object(runlog, "CONTROL_DIR", Path(tmp)):
            code = """
import sys
from pathlib import Path
from threading import Event
from main import runlog
directory = Path(sys.argv[1])
runlog.CONTROL_DIR = directory
with runlog.flight_lock():
    (directory / 'cancel.request').touch()
    runlog._watch(directory, Event(), interval=.01, grace=.05)
"""
            proc = subprocess.run([sys.executable, "-c", code, tmp], timeout=5)
            self.assertEqual(proc.returncode, 124)
            report = json.loads((Path(tmp) / "result.json").read_text(encoding="utf8"))
            self.assertEqual(report["status"], "cancel_timeout")
            self.assertFalse(report["hover_stable"])
            with runlog.flight_lock():
                self.assertIsNotNone(runlog.heartbeat_age(Path(tmp)))

    def test_install_does_not_lock_manual_control(self):
        with TemporaryDirectory() as tmp, patch.multiple(
                runlog, CONTROL_DIR=Path(tmp), INSTALL_RECORD=Path(tmp) / "install.json"):
            with runlog.maintenance():
                self.assertTrue(runlog.installing())
                with runlog.flight_lock():
                    pass
                with self.assertRaises(runlog.ControlBusy), runlog.maintenance():
                    self.fail("second installer was accepted")
            self.assertFalse(runlog.installing())

    def test_disconnect_requests_cancel(self):
        with TemporaryDirectory() as temp, patch.object(runlog, "_probe_air", return_value=False):
            stop = Event()
            directory = Path(temp)
            def tick(_):
                if (directory / "cancel.request").exists():
                    stop.set()
            with patch.object(stop, "wait", side_effect=tick):
                runlog._watch(directory, stop)
            self.assertTrue((directory / "air_lost").is_file())

    def test_terminal_result_is_preserved(self):
        with TemporaryDirectory() as temp, patch.object(runlog.os, "_exit") as terminate:
            directory = Path(temp)
            (directory / "cancel.request").touch()
            (directory / "result.json").write_text("{}")
            runlog._watch(directory, Event(), grace=0)
            terminate.assert_not_called()


if __name__ == "__main__":
    unittest.main()
