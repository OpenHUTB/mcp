"""Exercise the actual stdio entry point with no simulator or remote requests."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Timer
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "llm"))


class StdioTests(unittest.TestCase):
    def test_handshake_list_and_call_are_json_only(self):
        for enabled in ("0", "1"):
            with self.subTest(enabled=enabled), tempfile.TemporaryDirectory() as root:
                requests = [
                    ("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                    "clientInfo": {"name": "test", "version": "1"}}),
                    ("notifications/initialized", {}),
                    ("tools/list", {}),
                ]
                if enabled == "1":
                    requests.append(("tools/call", {"name": "get_vln_task_status",
                                      "arguments": {"task_id": "20000101_000000_000000000000"}}))
                lines = []
                for index, (method, params) in enumerate(requests):
                    msg = {"jsonrpc": "2.0", "method": method, "params": params}
                    if not method.startswith("notifications/"):
                        msg["id"] = index
                    lines.append(json.dumps(msg))
                by_id = {}
                with subprocess.Popen(
                    [sys.executable, "-B", "-X", "utf8", str(ROOT / "llm/main_ai.py"), "mcp"],
                    cwd=root, env=dict(os.environ, VLN_ENABLED=enabled, DEEPSEEK_API_KEY=""),
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                    text=True, encoding="utf8",
                ) as process:
                    timer = Timer(30, process.kill)
                    timer.start()
                    try:
                        for line in lines:
                            process.stdin.write(line + "\n")
                            process.stdin.flush()
                            request = json.loads(line)
                            if "id" not in request:
                                continue
                            while request["id"] not in by_id:
                                response = json.loads(process.stdout.readline())
                                self.assertEqual(response["jsonrpc"], "2.0")
                                if "id" in response:
                                    by_id[response["id"]] = response["result"]
                        process.stdin.close()
                        self.assertEqual(process.wait(timeout=10), 0)
                        for line in process.stdout:
                            self.assertEqual(json.loads(line)["jsonrpc"], "2.0")
                    finally:
                        timer.cancel()
                        if process.poll() is None:
                            process.kill()
                self.assertIn("serverInfo", by_id[0])
                names = {tool["name"] for tool in by_id[2]["tools"]}
                self.assertEqual("get_vln_task_status" in names, len(requests) == 4)
                if len(requests) == 4:
                    self.assertFalse(by_id[3].get("isError"))
                    self.assertIn("unknown", json.dumps(by_id[3]))


class OwnershipTests(unittest.TestCase):
    def test_no_global_kill_in_launchers(self):
        self.assertNotIn("taskkill", (ROOT / "mcp.bat").read_text(encoding="utf8").lower())
        self.assertNotIn('"/IM"', (ROOT / "llm/main_ai.py").read_text(encoding="utf8"))

    def test_mismatch_never_terminates(self):
        from src import sim_process
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "CarlaUE4.exe"
            marker = Path(tmp) / "owner.json"
            for pid, actual_path, started in ((45, exe, 222), (45, exe.parent / "else.exe", 123)):
                marker.write_text(json.dumps({"pid": pid, "started": 123, "exe": str(exe)}))
                with (patch.object(sim_process, "MARKER", marker),
                      patch.object(sim_process, "registry_lock"),
                      patch.object(sim_process, "process_handle") as handle,
                      patch.object(sim_process, "identity", return_value=(actual_path, started)),
                      patch.object(sim_process, "terminate") as stop):
                    handle.return_value.__enter__.return_value = 1
                    self.assertFalse(sim_process.stop_owned(exe))
                    stop.assert_not_called()


if __name__ == "__main__":
    unittest.main()
