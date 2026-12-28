"""Run directories and logs shared by the CLI and MCP server."""

import json
import os
import re
import sys
import subprocess
from time import monotonic, sleep, time
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from datetime import datetime
from pathlib import Path
from threading import Event, Lock, Thread
from uuid import uuid4


RUNS = Path(os.getenv("VLN_LOG_DIR") or Path(__file__).resolve().parents[1] / "MainLOG").resolve()


def new_run_id():
    return datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid4().hex[:12]


def run_path(run_id):
    if not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[a-f0-9]{12}", run_id):
        raise ValueError("任务 ID 格式不正确。")
    return RUNS / run_id


def save_json(path, data):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    tmp.replace(path)


class Tee:
    def __init__(self, console, file, lock):
        self.console = console
        self.file = file
        self.lock = lock
        self.encoding = getattr(console, "encoding", "utf-8")

    def write(self, message):
        with self.lock:
            self.file.write(message)
            self.file.flush()
            return self.console.write(message)

    def flush(self):
        with self.lock:
            self.file.flush()
            self.console.flush()

    def isatty(self):
        return self.console.isatty()


@contextmanager
def run_logging(directory):
    directory.mkdir(parents=True, exist_ok=True)
    lock = Lock()
    with (directory / "run.log").open("a", encoding="utf-8") as file:
        with redirect_stdout(Tee(sys.stdout, file, lock)), redirect_stderr(Tee(sys.stderr, file, lock)):
            yield


# All local entry points control the same 127.0.0.1:41451 SimpleFlight.
# Never use the checkout or log directory as the vehicle identity.
CONTROL_DIR = Path(os.environ.get("LOCALAPPDATA") or Path.home() / ".cache") / "OpenHUTB" / "SimpleFlight-41451"


class ControlBusy(ValueError):
    """Another controller owns the simulator or is handing off to a worker."""


def read_record(path):
    """Only accept complete JSON objects. Keep damaged files for diagnostics."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def process_started(pid):
    """Identity survives a supervisor restart, but not OS reuse of a PID."""
    if type(pid) is not int or not 0 < pid <= 0x7fffffff:
        return None
    try:
        if os.name == "nt":
            import _winapi
            import ctypes
            from ctypes import wintypes

            handle = _winapi.OpenProcess(0x100000 | 0x1000, False, pid)
            try:
                if _winapi.WaitForSingleObject(handle, 0) != _winapi.WAIT_TIMEOUT:
                    return None
                times = [wintypes.FILETIME() for _ in range(4)]
                if ctypes.windll.kernel32.GetProcessTimes(
                        wintypes.HANDLE(handle), *(ctypes.byref(t) for t in times)):
                    return str((times[0].dwHighDateTime << 32) | times[0].dwLowDateTime)
                return None
            finally:
                _winapi.CloseHandle(handle)
        if sys.platform.startswith("linux"):
            # Field 22, after the parenthesised command (which may contain spaces).
            fields = Path(f"/proc/{pid}/stat").read_bytes().rsplit(b") ", 1)[1].split()
            boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
            return None if fields[0] == b"Z" else boot + ":" + fields[19].decode()
        return subprocess.check_output(["ps", "-o", "lstart=", "-p", str(pid)],
                                       text=True, stderr=subprocess.DEVNULL).strip() or None
    except (OSError, ValueError, IndexError):
        return None
    except subprocess.CalledProcessError:
        return None


def worker_record(task_id, pid):
    return {"task_id": task_id, "pid": pid, "started": process_started(pid),
            "runs": str(RUNS.resolve())}


def live_record(record):
    try:
        run_path(record["task_id"])
    except (KeyError, TypeError, ValueError):
        return False
    return bool(record.get("started") and record["started"] == process_started(record.get("pid")))


@contextmanager
def flight_lock(run_id=None):
    """Exclusive CLI, worker and manual control, including the process startup gap."""
    CONTROL_DIR.mkdir(parents=True, exist_ok=True)
    with (CONTROL_DIR / "control.lock").open("a+b") as file:
        file.seek(0)
        deadline = monotonic() + 2
        while True:
            try:
                if os.name == "nt":
                    import msvcrt
                    msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl
                    fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except (BlockingIOError, PermissionError) as exc:
                # A worker may reach the lock while its parent writes metadata.
                if not run_id or monotonic() >= deadline:
                    raise ControlBusy("无人机或模拟器正在执行其他操作，请稍后重试。") from exc
                sleep(.02)

        pending = CONTROL_DIR / "pending.json"
        reservation = read_record(pending)
        # Windows virtualenv python.exe proxies a second interpreter.
        mine = (run_id is not None and reservation.get("task_id") == run_id
                and reservation.get("pid") in (os.getpid(), os.getppid())
                and reservation.get("runs") == str(RUNS.resolve()))
        if live_record(reservation):
            if not mine:
                raise ControlBusy("导航进程正在启动，请稍后重试。")
        elif run_id is not None:
            raise ControlBusy("导航启动记录失效，已阻止过期任务起飞。")
        pending.unlink(missing_ok=True)
        if run_id is None:
            yield
            return
        # Keep a second, worker-owned record so a restarted supervisor can
        # recover even if its own .current.json is missing or corrupt.
        active = CONTROL_DIR / "active.json"
        save_json(active, worker_record(run_id, os.getpid()))
        try:
            yield
        finally:
            active.unlink(missing_ok=True)


def heartbeat_age(directory):
    try:
        return round(max(0.0, time() - (directory / "heartbeat").stat().st_mtime), 1)
    except OSError:
        return None


def _probe_air():
    import socket
    try:
        with socket.create_connection(("127.0.0.1", 41451), timeout=0.5):
            return True
    except OSError:
        return False


def _watch(directory, stop, *, interval=2, grace=35):
    """Runs inside the worker holding the flight lock, never kills by a stored PID."""
    request = directory / "cancel.request"
    misses, deadline = 0, None
    while not stop.is_set():
        try:
            (directory / "heartbeat").touch()
            if request.exists():
                if deadline is None:
                    deadline = monotonic() + grace
                if monotonic() >= deadline and not stop.is_set():
                    if (directory / "result.json").exists():
                        return
                    # No concurrent flight RPC on a hung client. Never claim hover on timeout.
                    try:
                        save_json(directory / "result.json", {
                            "status": "cancel_timeout", "hover_stable": False,
                            "message": "取消超时，导航进程已中止。悬停未确认，请检查仿真器中无人机的状态。"})
                    finally:
                        os._exit(124)
            else:
                misses = 0 if _probe_air() else misses + 1
                if misses >= 3:
                    (directory / "air_lost").touch()
                    request.touch()
        except OSError:
            pass
        stop.wait(interval)


@contextmanager
def worker_watch(directory, supervised):
    stop = Event()
    if supervised:
        Thread(target=_watch, args=(directory, stop), daemon=True).start()
    try:
        yield
    finally:
        stop.set()


INSTALL_RECORD = Path(__file__).resolve().parents[1] / ".installing.json"


def installing():
    record = read_record(INSTALL_RECORD)
    return bool(record.get("started") and record["started"] == process_started(record.get("pid")))


@contextmanager
def maintenance():
    # Serialize only the handoff with aircraft control. An upgrade must not lock
    # other checkouts or the operator's manual controls during a long download.
    with flight_lock():
        if installing():
            raise ControlBusy("本目录的导航组件正在安装或检查。")
        pid = os.getpid()
        started = process_started(pid)
        if not started:
            raise ControlBusy("无法登记安装进程。")
        save_json(INSTALL_RECORD, {"pid": pid, "started": started})
    try:
        yield
    finally:
        INSTALL_RECORD.unlink(missing_ok=True)
