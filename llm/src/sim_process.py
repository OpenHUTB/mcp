"""Ownership of the local Windows HUTB instance, shared by mcp.bat and Web."""
from contextlib import contextmanager, ExitStack
import ctypes
from ctypes import wintypes
import json
from pathlib import Path
import socket
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
MARKER = ROOT / "logs" / "hutb-owner.json"


def launch_info():
    root = ROOT / "hutb"
    shipping = root / "CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe"
    if shipping.is_file():
        return str(shipping), True, str(root)
    launcher = root / "CarlaUE4.exe"
    if launcher.is_file():
        return str(launcher), False, str(root)
    return None, False, None


@contextmanager
def registry_lock():
    # Serialize startups across the batch launcher and multiple Web servers.
    if sys.platform != "win32":
        raise OSError("当前模拟器启动入口仅支持 Windows。")
    import msvcrt
    MARKER.parent.mkdir(exist_ok=True)
    with MARKER.with_suffix(".lock").open("a+b") as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        yield


@contextmanager
def process_handle(pid):
    import _winapi
    # Keep the same kernel object for verification and termination, even on PID reuse.
    try:
        handle = _winapi.OpenProcess(0x1000 | 0x100000 | 1, False, pid)
    except OSError as exc:
        if exc.winerror != 87:
            raise
        yield None
        return
    try:
        yield handle if _winapi.WaitForSingleObject(handle, 0) == _winapi.WAIT_TIMEOUT else None
    finally:
        _winapi.CloseHandle(handle)


def identity(handle):
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    h = wintypes.HANDLE(handle)
    buf = ctypes.create_unicode_buffer(32768)
    size = wintypes.DWORD(len(buf))
    if not kernel.QueryFullProcessImageNameW(h, 0, buf, ctypes.byref(size)):
        raise ctypes.WinError(ctypes.get_last_error())
    times = [wintypes.FILETIME() for _ in range(4)]
    if not kernel.GetProcessTimes(h, *(ctypes.byref(t) for t in times)):
        raise ctypes.WinError(ctypes.get_last_error())
    return Path(buf.value).resolve(), (times[0].dwHighDateTime << 32) | times[0].dwLowDateTime


def terminate(handle):
    import _winapi
    _winapi.TerminateProcess(handle, 1)
    if _winapi.WaitForSingleObject(handle, 10000) != _winapi.WAIT_OBJECT_0:
        raise TimeoutError("本项目的模拟器未能退出。")


def check_owned(exe, *, stop=False):
    try:
        record = json.loads(MARKER.read_text(encoding="utf8"))
    except (FileNotFoundError, ValueError):
        return False
    expected = Path(exe).resolve()
    if (not isinstance(record, dict) or type(record.get("pid")) is not int
            or not 0 < record["pid"] <= 0x7fffffff or record.get("exe") != str(expected)):
        return False
    with process_handle(record["pid"]) as handle:
        if handle is None or identity(handle) != (expected, record.get("started")):
            return False
        if stop:
            terminate(handle)
            MARKER.unlink(missing_ok=True)
        return True


def stop_owned(exe):
    with registry_lock():
        return check_owned(exe, stop=True)


def launch(args, cwd):
    with registry_lock():
        if check_owned(args[0]):
            raise RuntimeError("本项目已有模拟器运行，请刷新页面。")
        process = subprocess.Popen(args, cwd=cwd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
        try:
            with process_handle(process.pid) as handle:
                if handle is None:
                    raise RuntimeError("模拟器启动后立即退出。")
                path, started = identity(handle)
            if path != Path(args[0]).resolve():
                raise RuntimeError("模拟器路径校验失败。")
            tmp = MARKER.with_suffix(".tmp")
            tmp.write_text(json.dumps({"pid": process.pid, "started": started, "exe": str(path)}),
                           encoding="utf8")
            tmp.replace(MARKER)
        except Exception:
            if process.poll() is None:
                process.terminate()
            raise
        return process


def check_ports(ports):
    """Probe all ports together, including Windows loopback-only listeners."""
    with ExitStack() as sockets:
        for number in ports:
            probe = sockets.enter_context(socket.socket())
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            probe.bind(("0.0.0.0", number))


def bootstrap():
    exe, needs_project, cwd = launch_info()
    if not exe:
        print("HUTB executable missing. Skipping simulator.", file=sys.stderr)
        return
    if check_owned(exe):
        print("Reusing this project's running simulator.")
        return
    try:
        check_ports((2000, 2001, 2002, 41451))
    except OSError as exc:
        print(f"HUTB port unavailable: {exc}. Existing processes left untouched.", file=sys.stderr)
        return
    process = launch([exe, "CarlaUE4"] if needs_project else [exe], cwd)
    print(f"Started HUTB, PID {process.pid}")


def service_ports():
    import os
    override = os.getenv("MCP_WEB_PORT") or os.getenv("MCP_SSE_PORT")
    choices = [(int(os.getenv("MCP_WEB_PORT", 3000)), int(os.getenv("MCP_SSE_PORT", 3001)))]
    if not override:
        choices.extend([(3317, 3318), (13317, 13318)])
    for pair in choices:
        if pair[0] == pair[1] or not all(1 <= p <= 65535 for p in pair):
            raise ValueError("Web 和 SSE 端口须不同，并在 1–65535 之间。")
        try:
            check_ports(pair)
            return pair
        except OSError:
            continue
    raise OSError(f"Web / SSE 端口不可用：{choices}")


if __name__ == "__main__":
    if "--pick-ports" in sys.argv:
        print(*service_ports())
    else:
        bootstrap()
