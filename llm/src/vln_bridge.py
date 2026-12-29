"""Town10HD navigation tools for FastMCP, chat and the local web console."""
import asyncio
import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from contextvars import ContextVar
from contextlib import asynccontextmanager, ExitStack
from functools import wraps
import os
from pathlib import Path
import socket
import sys
from threading import Event, Lock
from typing import Literal

from fastapi import APIRouter, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse
from pydantic import TypeAdapter
from . import qwen_credentials, sim_process, vln_maps, vln_setup, vln_manual

ROOT = Path(__file__).resolve().parents[2]
VLN = ROOT / "vln"
CAMERA = VLN / "settings-vln-camera.json"
PYTHON = Path(os.getenv("VLN_PYTHON") or VLN / ".venv" /
              ("Scripts/python.exe" if os.name == "nt" else "bin/python"))
MODELS = Path(os.getenv("VLN_MODELS_DIR") or VLN / "Models")
router = APIRouter()
router.include_router(vln_manual.router)
tasks = None
_local_control = Lock()
_lease = ContextVar("vehicle_lease", default=None)
_rpc_pool = ThreadPoolExecutor(thread_name_prefix="sim-rpc")
enabled = os.getenv("VLN_ENABLED", "1").lower() not in {"0", "false", "off"}
disabled_reason = "VLN 已停用。" if not enabled else "内置 VLN 文件缺失，请检查 MCP 的 vln 目录。"


def local_browser(request):
    local = {"localhost", "127.0.0.1", "::1"}
    return (request.client and request.client.host in local and request.url.hostname in local
            and request.headers.get("origin") == f"{request.url.scheme}://{request.url.netloc}"
            and request.headers.get("content-type", "").split(";")[0] == "application/json")


async def web_access(request, call_next):
    # Same-origin browser requests may use an IP address on this server, including LAN.
    # Native clients without Origin explicitly opt in with a non-form header.
    if request.method not in ("GET", "HEAD", "OPTIONS") or request.url.path.startswith("/vln/"):
        host = request.url.hostname
        local = request.scope.get("server")
        hosts = {"localhost", "127.0.0.1", "::1"}
        if local:
            hosts.add(local[0])
        hosts.update(x.strip().lower() for x in os.getenv("MCP_WEB_HOSTS", "").split(",") if x.strip())
        origin = request.headers.get("origin")
        if (host not in hosts or request.headers.get("sec-fetch-site") == "cross-site"
                or (origin and origin != f"{request.url.scheme}://{request.url.netloc}")
                or (not origin and request.method == "POST" and request.headers.get("x-mcp-client") != "1")):
            return JSONResponse({"success": False, "detail": "请使用同源网页，脚本请求请设置 X-MCP-Client: 1。"}, 403)
    return await call_next(request)


def mcp_adapter(fn):
    """Return a structured failure to MCP while keeping internal validation strict."""
    @wraps(fn)
    async def wrapped(*args, **kwargs):
        try:
            return await fn(*args, **kwargs)
        except (ValueError, OSError, RuntimeError) as exc:
            return {"success": False, "error": str(exc), "message": str(exc)}
    return wrapped


def ports_free(port):
    """CARLA needs the RPC, streaming and secondary ports simultaneously."""
    try:
        sim_process.check_ports(range(port, port + 3))
    except OSError:
        return False
    return True


def launch_port(preferred, *, navigation):
    candidates = [preferred]
    if navigation and not os.getenv("VLN_CARLA_PORT"):
        candidates.extend([3200, 22000])
    for port in dict.fromkeys(candidates):
        if ports_free(port):
            return port
    raise ValueError(f"模拟器端口 {preferred}–{preferred + 2} 未完全释放或已被占用，请稍后重试。")


def set_navigation_port(port):
    global CARLA_PORT
    CARLA_PORT = port
    if tasks and tasks.env is not None:
        tasks.env["VLN_CARLA_PORT"] = str(port)


def navigation_port():
    if os.getenv("VLN_CARLA_PORT"):
        try:
            port = int(os.environ["VLN_CARLA_PORT"])
            if 1 <= port <= 65533:
                return port
        except ValueError:
            pass
        raise ValueError("VLN_CARLA_PORT 应为 1 到 65533 的端口号。")
    # Windows can reserve the entire 2000-2002 range. Do not change system reservations.
    if os.name == "nt":
        with socket.socket() as probe:
            probe.settimeout(0.25)
            if probe.connect_ex(("127.0.0.1", 2000)) == 0:
                return 2000
        with socket.socket() as probe:
            try:
                probe.bind(("127.0.0.1", 2000))
            except PermissionError:
                return 3200
            except OSError:
                pass
    return 2000


CARLA_PORT = 2000
if enabled and (VLN / "main/task_api.py").is_file():
    # Import the bundled supervisor without putting the worker's packages on sys.path.
    sys.path.insert(0, str(ROOT))
    try:
        from vln.main.runlog import installing
        from vln.main.readiness import camera_profile
        from vln.main.task_api import (Tasks, run_path, SHUTDOWN_TIMEOUT, shared_id,
                                       dispatch_lock, ControlBusy)
        CARLA_PORT = navigation_port()
        env = os.environ.copy()
        if env.get("VLN_LOG_DIR"):
            env["VLN_LOG_DIR"] = str(Path(env["VLN_LOG_DIR"]).resolve())
        env["VLN_CARLA_PORT"] = str(CARLA_PORT)
        env["VLN_MODELS_DIR"] = str(MODELS.resolve())
        env.pop("PYTHONHOME", None)
        env.pop("PYTHONPATH", None)
        if os.getenv("VLN_PYTHONPATH"):
            env["PYTHONPATH"] = os.environ["VLN_PYTHONPATH"]
        tasks = Tasks(PYTHON.resolve(), env)
    except (ImportError, SyntaxError, ValueError) as exc:
        disabled_reason = f"VLN 加载失败，请检查 vln 目录和配置。{exc}"
        print(disabled_reason, file=sys.stderr)
    finally:
        sys.path.pop(0)


def active():
    return (tasks.current_id() or shared_id()) if tasks else None


def nonempty(path):
    try:
        return path.is_file() and path.stat().st_size > 0
    except OSError:
        return False


def camera_profile_available():
    """Only select the AIR startup profile here. Live readiness requires a probe."""
    return bool(tasks and nonempty(PYTHON) and camera_profile(CAMERA))


class _ControlLease:
    """Keep ownership until the caller, cruise and all outstanding RPCs finish."""

    def __init__(self):
        self.owner = asyncio.current_task()
        self.cruise = None
        self.locks = ExitStack()
        self.mutex = Lock()
        self.users = 1

    def retain(self):
        with self.mutex:
            if not self.users:
                raise RuntimeError("控制权已释放。")
            self.users += 1

    def release(self, _future=None):
        with self.mutex:
            self.users -= 1
            if not self.users:
                self.owner = self.cruise = None
                self.locks.close()


async def run_blocking(fn, timeout, *, lease=None):
    lease = lease or _lease.get()
    if lease is None:
        return await asyncio.wait_for(asyncio.to_thread(fn), timeout)
    # The concurrent future, unlike the asyncio waiter, only completes after
    # the RPC returns or the executor cancels it before it ever starts.
    lease.retain()
    try:
        future = _rpc_pool.submit(fn)
    except BaseException:
        lease.release()
        raise
    future.add_done_callback(lease.release)
    pending = asyncio.wrap_future(future)
    if asyncio.current_task() is lease.cruise:
        # A timed-out waypoint must not race the next waypoint or final hover.
        # The AirSim transport and move commands have their own finite limits.
        return await pending
    return await asyncio.wait_for(pending, timeout)


def manual_control(fn=None, *, boolean=False, cruise=False):
    if fn is None:
        return lambda func: manual_control(func, boolean=boolean, cruise=cruise)

    @wraps(fn)
    async def guarded(*args, **kwargs):
        current = _lease.get()
        if current and current.owner is asyncio.current_task():
            return await fn(*args, **kwargs)
        if not _local_control.acquire(blocking=False):
            return False if boolean else "❌ 上一条控制指令尚未结束，请稍后重试。"
        lease = _ControlLease()
        lease.locks.callback(_local_control.release)
        token = _lease.set(lease)
        try:
            if tasks:
                if active():
                    return False if boolean else "❌ VLN 正在导航，请先取消任务并等待悬停。"
                try:
                    lease.locks.enter_context(dispatch_lock())
                except ControlBusy as exc:
                    return False if boolean else f"❌ {exc}"
            result = await fn(*args, **kwargs)
            if cruise:
                background = args[0].cruise_task
                if background and not background.done():
                    lease.cruise = background
                    args[0].cruise_lease = lease
                    lease.retain()
                    background.add_done_callback(lease.release)
            return result
        finally:
            _lease.reset(token)
            lease.release()
    return guarded


@asynccontextmanager
async def lifespan(_):
    try:
        yield {}
    finally:
        # Closing a stdio client must never stop another server's flight.
        current = tasks.current_id() if tasks else None
        if current:
            tasks.cancel(current)
            for _ in range(SHUTDOWN_TIMEOUT * 10):
                if not tasks.current_id():
                    break
                await asyncio.sleep(0.1)


def available(port):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.25) as probe:
            return probe.getsockname() != probe.getpeername()
    except OSError:
        return False


def setup_error(visual=False):
    if not tasks:
        return disabled_reason
    if installing():
        return "正在安装或检查导航组件，请稍后重试。"
    if not nonempty(PYTHON):
        return ("还没有安装导航组件，可以先预览地图。"
                "请在本机点「导航设置」或双击 MCP 根目录的 install_vln.bat（命令行可用 py -3.10 vln/install.py），或配置 VLN_PYTHON 后重启服务。")
    if visual:
        marker = PYTHON.parent.parent / "vln-install.json"
        if marker.is_file():
            try:
                if json.loads(marker.read_text(encoding="utf-8")).get("profile") == "map":
                    return "已安装基础导航。请在本机点「导航设置」或双击 install_vln.bat 选 2 或 3 安装视觉导航。"
            except (OSError, ValueError, AttributeError):
                pass
        for name in ("yoloe-26s-seg.pt", "mobileclip2_b.ts"):
            if not nonempty(MODELS / name):
                return f"模型 {name} 缺失或为空，请检查 VLN_MODELS_DIR 或运行 install_vln.bat 修复。"
    return ""


async def start_vln_task(instruction: str, navigation_mode: Literal["open", "map_only"] = "open",
                         target_profile: Literal["fountain", "court", "pier"] | None = None,
                         map_prior: str | None = None, auto_map_prior: bool = True,
                         standoff_m: float | None = None, cloud_budget: int = 0,
                         device: Literal["auto", "cpu", "cuda"] = "auto") -> dict:
    """在 Town10HD AIR 启动无人机导航。map_only 按地名或编号直达。open 选 fountain 喷泉、court 球场、pier 栈桥，未选类别使用百炼解析。返回 task_id，需再查询进度。"""
    error = setup_error(navigation_mode == "open")
    if error:
        raise ValueError(error)
    if not await asyncio.to_thread(lambda: available(CARLA_PORT) and available(41451)):
        raise ValueError(f"请先启动 Town10HD 的 AIR 模式，等待 {CARLA_PORT} 和 41451 端口就绪。")
    # Tasks.start checks the owner again under the cross-process dispatch lock.
    current = active()
    if current:
        return {"accepted": False, "active_task_id": current, "reason": "vehicle_busy"}
    cancelled = Event()

    try:
        return await asyncio.to_thread(tasks.start, instruction, target_profile, cloud_budget,
                                       device, map_prior, auto_map_prior, navigation_mode,
                                       standoff_m, cancelled=cancelled)
    except asyncio.CancelledError:
        cancelled.set()
        raise


async def get_vln_task_status(task_id: str) -> dict:
    """按 task_id 查询 VLN 导航进度、悬停距离或失败原因。"""
    if not tasks:
        raise ValueError(setup_error())
    data = tasks.status(task_id)
    path = run_path(task_id)
    if (path / "target.png").is_file():
        data["image_url"] = f"/vln/files/{task_id}/target.png"
    if (path / "result.json").is_file():
        data["result_url"] = f"/vln/files/{task_id}/result.json"
    if data.get("status") == "worker_exited":
        data["message"] = "导航进程异常退出，请检查 VLN 依赖和任务目录的 worker.log。"
    return data


async def cancel_vln_task(task_id: str) -> dict:
    """请求停止指定 VLN 任务，继续查询进度直至确认终止。"""
    if not tasks:
        raise ValueError(setup_error())
    return tasks.cancel(task_id)


TOOLS = {f.__name__: f for f in (start_vln_task, get_vln_task_status, cancel_vln_task)} if tasks else {}
SCHEMAS = {name: TypeAdapter(fn) for name, fn in TOOLS.items()}
CHAT_TOOLS = [{"type": "function", "function": {
    "name": name, "description": fn.__doc__, "parameters": SCHEMAS[name].json_schema()
}} for name, fn in TOOLS.items()]


async def invoke(name, arguments):
    return await SCHEMAS[name].validate_python(arguments)


@router.get("/vln")
def console():
    return RedirectResponse("/#drone-controls", status_code=302)


CHAT_SCRIPT = ROOT / "llm/static/drone_chat.js"


def chat_script_url():
    try:
        version = hashlib.sha256(CHAT_SCRIPT.read_bytes()).hexdigest()[:16]
    except OSError:
        return ""
    return f"/assets/drone-chat.js?v={version}"


@router.get("/assets/vln/{name}")
def installer_asset(name: Literal["vln_installer.js", "vln_installer.css"]):
    if name not in ("vln_installer.js", "vln_installer.css"):
        raise HTTPException(404)
    asset = ROOT / "llm/static" / name
    if not asset.is_file():
        raise HTTPException(404)
    return FileResponse(asset, media_type="text/css" if asset.suffix == ".css" else "application/javascript",
                        headers={"Cache-Control": "no-cache"})


@router.get("/assets/drone-chat.js")
def drone_chat():
    if not CHAT_SCRIPT.is_file():
        raise HTTPException(404, "缺少无人机前端资源。")
    return FileResponse(CHAT_SCRIPT, media_type="text/javascript", headers={"Cache-Control": "no-cache"})


@router.get("/vln/maps/{kind}.png")
def map_image(kind: str):
    if not tasks or kind not in vln_maps.IMAGES:
        raise HTTPException(404, "未知地图。")
    try:
        file = vln_maps.resolve(kind, VLN / "map_data", MODELS.parent / "map_data")
    except OSError as exc:
        name = vln_maps.IMAGES[kind][0]
        raise HTTPException(503, f"地图暂不可用，请重试或将原图 {name} 放入 vln/map_data。") from exc
    return FileResponse(file, media_type="image/png", headers={"Cache-Control": "private, max-age=3600"})


@router.post("/vln/qwen-key")
async def set_qwen_key(request: Request):
    if not tasks:
        raise HTTPException(404, disabled_reason)
    # Never send a secret through /chat, MCP tool arguments or validation error bodies.
    if not local_browser(request):
        raise HTTPException(403, "请在本机使用 127.0.0.1 打开 MCP 首页后设置密钥。")
    if os.name != "nt" or not os.getenv("LOCALAPPDATA"):
        raise HTTPException(400, "此功能需要 Windows，其他平台请配置 DASHSCOPE_API_KEY。")
    if os.getenv("DASHSCOPE_API_KEY", "").strip():
        raise HTTPException(409, "环境变量 DASHSCOPE_API_KEY 优先，请在其配置来源更新并重启服务。")
    try:
        payload = await request.json()
    except ValueError:
        raise HTTPException(400, "请求格式错误。") from None
    key = payload.get("key") if isinstance(payload, dict) else None
    if not isinstance(key, str) or not (key.startswith("sk-") and 16 <= len(key) <= 256
                                        and key.isascii() and key.isprintable() and " " not in key):
        raise HTTPException(400, "请输入有效的百炼 API Key。")
    try:
        await asyncio.to_thread(qwen_credentials.save, key)
    except OSError:
        raise HTTPException(500, "未能保存密钥，请检查当前 Windows 用户的目录权限。") from None
    return {"saved": True}


@router.post("/vln/setup")
def setup(request: Request, action: Literal["info", "map", "cpu", "gpu", "check", "repair"]):
    if not tasks or not local_browser(request):
        raise HTTPException(403, "请在运行 MCP 的电脑上通过 127.0.0.1 打开网页。")
    if action == "info":
        return dict(vln_setup.snapshot(), busy=bool(active()))
    if active():
        raise HTTPException(409, "请在导航结束后安装。")
    try:
        return vln_setup.start(action)
    except ValueError as exc:
        raise HTTPException(409, str(exc)) from exc


@router.get("/vln/state")
def state(check: Literal["map_only", "open"] | None = None):
    """Keep polling lightweight. Only explicit checks and flight requests run the worker."""
    current = active()
    result = {"installed": tasks is not None, "camera_profile": camera_profile_available(),
              "active": current, "setup": setup_error(), "visual": setup_error(True),
              "qwen_configured": qwen_credentials.configured(), "carla_port": CARLA_PORT,
              "carla": available(CARLA_PORT), "air": available(41451)}
    if current:
        progress = tasks.status(current)
        for field in ("heartbeat_age_s", "heartbeat_stale", "cancel_requested", "air_lost"):
            result[field] = progress.get(field)
    # An open port alone does not demonstrate that this is the expected simulator.
    result["navigation_ready"] = None if (not current and not result["setup"]
                                          and result["carla"] and result["air"]) else False
    if check is None:
        return result

    report = {"ready": False, "checks": [], "error": result["setup"]}
    if current:
        report["error"] = "导航任务正在执行，请结束后再检查。"
    elif not report["error"]:
        try:
            with dispatch_lock():
                report = tasks.check(check)
        except ControlBusy as exc:
            report["error"] = str(exc)
    result.update(navigation_ready=report["ready"], checks=report["checks"],
                  error=report["error"], checked_mode=check)
    return result


@router.get("/vln/places")
def places():
    path = VLN / "map_data/Town10HD.json"
    if not tasks or not path.is_file():
        raise HTTPException(404, disabled_reason if not tasks else "缺少 vln/map_data/Town10HD.json。")
    return FileResponse(path)


@router.get("/vln/files/{task_id}/{filename}")
def artifact(task_id: str, filename: str):
    if tasks and filename in ("target.png", "result.json"):
        try:
            path = run_path(task_id) / filename
            if path.is_file() and not path.is_symlink():
                return FileResponse(path)
        except ValueError:
            pass
    raise HTTPException(404, "找不到该任务的结果。")
