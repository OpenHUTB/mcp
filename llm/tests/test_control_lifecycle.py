"""Offline regressions for RPC ownership and switching a live simulator."""
import asyncio
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import AsyncMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import main_ai as app


class ControlLifecycle(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        if app.vln.tasks:
            from vln.main import runlog
            self.runlog = runlog
            for attr in ("RUNS", "CONTROL_DIR"):
                change = patch.object(runlog, attr, self.root, create=True)
                change.start()
                self.addCleanup(change.stop)

    async def test_timeout_and_cancellation_keep_lease_until_rpc_returns(self):
        @app.vln.manual_control
        async def next_command():
            return "ok"

        for cancel in (False, True):
            start, release = threading.Event(), threading.Event()

            def rpc():
                start.set()
                release.wait(5)

            @app.vln.manual_control
            async def slow():
                await app.air_client._run(rpc, timeout=5 if cancel else .1)

            task = asyncio.create_task(slow())
            try:
                self.assertTrue(await asyncio.to_thread(start.wait, 2))
                if cancel:
                    task.cancel()
                with self.assertRaises(asyncio.CancelledError if cancel else asyncio.TimeoutError):
                    await task
                self.assertIn("❌", await next_command())
                if app.vln.tasks:
                    with self.assertRaises(app.vln.ControlBusy):
                        with self.runlog.flight_lock():
                            self.fail("worker was able to start during RPC")
            finally:
                release.set()
            for _ in range(50):
                if await next_command() == "ok":
                    break
                await asyncio.sleep(.01)
            self.assertEqual(await next_command(), "ok")

    @unittest.skipUnless(app.vln.enabled, "VLN disabled")
    async def test_cli_blocks_manual_and_launch_across_checkouts(self):
        @app.vln.manual_control
        async def fly():
            return "incorrectly admitted"

        with self.runlog.flight_lock():
            with patch.object(self.runlog, "RUNS", self.root / "other"):
                self.assertIn("❌", await fly())
                with patch("subprocess.Popen", side_effect=AssertionError):
                    with self.assertRaises(app.vln.ControlBusy):
                        app.vln.Tasks().start("test")

    async def test_streaming_port_conflict_and_explicit_port(self):
        with patch.dict(app.os.environ, {"VLN_CARLA_PORT": ""}), \
             patch.object(app.vln, "ports_free", side_effect=[False, True]) as probe:
            self.assertEqual(app.vln.launch_port(2000, navigation=True), 3200)
            self.assertEqual(probe.call_count, 2)
        with patch.dict(app.os.environ, {"VLN_CARLA_PORT": "2000"}), \
             patch.object(app.vln, "ports_free", return_value=False):
            with self.assertRaisesRegex(ValueError, "2000"):
                app.vln.launch_port(2000, navigation=True)

    async def test_probe_checks_all_three_ports(self):
        import socket
        with socket.socket() as occupied:
            occupied.bind(("127.0.0.1", 0))
            port = occupied.getsockname()[1]
            self.assertFalse(app.vln.ports_free(port - 1))

    async def test_process_exit_stops_port_wait(self):
        with patch.object(app, "_port_open", return_value=False):
            process = Mock()
            process.poll.return_value = 3
            self.assertFalse(await asyncio.wait_for(app._wait_port(2000, 150, process), 1))

    async def test_release_before_restart(self):
        client = app.CarlaClient()
        client.client = Mock()
        tm = client.client.get_trafficmanager.return_value
        client.world = Mock()
        client._tm_used = True
        client.is_ticking = True
        client.tick_task = asyncio.create_task(asyncio.sleep(10))
        client.view_follow_task = asyncio.create_task(asyncio.sleep(10))
        client.scenario_tasks = [asyncio.create_task(asyncio.sleep(10))]
        pending = [client.tick_task, client.view_follow_task, *client.scenario_tasks]
        client.set_synchronous_mode = AsyncMock(return_value=True)
        await client.prepare_restart()
        self.assertTrue(all(t.done() for t in pending))
        tm.shut_down.assert_called_once()
        self.assertIsNone(client.client)
        self.assertIsNone(client.world)
        self.assertFalse(client.is_ticking)
        self.assertFalse(client._tm_used)

    async def test_cleanup_does_not_create_untracked_traffic_manager(self):
        client = app.CarlaClient()
        vehicle = Mock(type_id="vehicle.example", is_alive=True)
        client.actors = [vehicle]
        client.stop_tick_loop = AsyncMock()
        with patch.object(asyncio, "sleep", AsyncMock()):
            await client.cleanup()
        vehicle.set_autopilot.assert_not_called()
        vehicle.destroy.assert_called_once()

    async def test_autopilot_tool_registers_traffic_manager_for_restart(self):
        client = app.CarlaClient()
        vehicle = Mock(type_id="vehicle.example")
        client.world = Mock()
        client.world.get_actors.return_value = [vehicle]
        await client.setup_autopilot(True)
        vehicle.set_autopilot.assert_called_once_with(True)
        self.assertTrue(client._tm_used)

    async def test_failed_sync_does_not_start_tick(self):
        client = app.CarlaClient()
        client.set_synchronous_mode = AsyncMock(return_value=False)
        await client.start_tick_loop()
        self.assertFalse(client.is_ticking)
        self.assertIsNone(client.tick_task)


if __name__ == "__main__":
    unittest.main()
