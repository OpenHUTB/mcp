"""Shared task supervisor. Only the worker imports flight and vision packages."""

import json
import math
import os
from pathlib import Path
import subprocess
import sys
from threading import Lock, Thread
from time import monotonic, time

if __package__:
    from . import runlog
    from .language import MIN_STANDOFF_M
    from .runlog import new_run_id, run_path, save_json
else:
    import runlog
    from language import MIN_STANDOFF_M
    from runlog import new_run_id, run_path, save_json


ROOT = Path(__file__).resolve().parent


ControlBusy = runlog.ControlBusy
dispatch_lock = runlog.flight_lock


def shared_id():
    for path in (runlog.CONTROL_DIR / "active.json", runlog.RUNS / ".current.json",
                 runlog.CONTROL_DIR / "pending.json"):
        record = runlog.read_record(path)
        if record.get("runs") == str(runlog.RUNS.resolve()) and runlog.live_record(record):
            return record["task_id"]
    return None


# Allow the worker's 35 s watchdog to brake or report its own timeout first.
CANCEL_TIMEOUT = 40
POLL_INTERVAL = 0.5
SHUTDOWN_TIMEOUT = CANCEL_TIMEOUT + 5


def worker_command(command, env):
    """Keep the Popen handle on the actual interpreter, including Windows venvs."""
    exe = Path(command[0])
    if os.name == "nt" and exe.parent.name.lower() == "scripts":
        cfg = exe.parent.parent / "pyvenv.cfg"
        if cfg.is_file():
            # CPython's Windows redirector normally spawns a second python.exe.
            # Use its venv selection mechanism directly so killing the launcher
            # cannot leave an orphan holding the flight lock.
            home = next((v.strip() for k, sep, v in
                         (line.partition("=") for line in cfg.read_text(encoding="utf8").splitlines())
                         if sep and k.strip().lower() == "home"), None)
            if not home or not (Path(home) / "python.exe").is_file():
                raise OSError("导航环境缺少基础解释器，请修复 VLN 环境。")
            env = dict(os.environ if env is None else env, __PYVENV_LAUNCHER__=str(exe.resolve()))
            command = [str(Path(home) / "python.exe"), *command[1:]]
    return command, env


class Tasks:
    def __init__(self, python=sys.executable, env=None):
        self.python = str(python)
        self.env = env
        self.lock = Lock()
        self.active = None

    def current_id(self):
        with self.lock:
            if self.active is not None and self.active[1].poll() is None:
                return self.active[0]
        return None

    def _supervise(self, task_id, worker, directory):
        # Only the parent holding this exact Popen may force an exit. Never
        # reopen a PID from a file. Other MCP services only signal cancellation.
        deadline = None
        forced = False
        while worker.poll() is None:
            if deadline is None and (directory / "cancel.request").is_file():
                deadline = monotonic() + CANCEL_TIMEOUT
            if deadline is not None and monotonic() >= deadline:
                with self.lock:
                    if not self.active or self.active[0] != task_id or self.active[1] is not worker:
                        return
                    if worker.poll() is None:
                        try:
                            worker.kill()
                            forced = True
                        except OSError:
                            # Keep supervising until the OS confirms exit.
                            pass
            try:
                worker.wait(timeout=POLL_INTERVAL)
            except subprocess.TimeoutExpired:
                continue
        result = directory / "result.json"
        if not result.exists():
            report = {"status": "worker_exited", "exit_code": worker.returncode}
            if forced:
                report.update(status="cancel_timeout", hover_stable=False,
                              message="取消超时，父进程已终止导航进程。悬停未确认，请检查仿真器。")
            save_json(result, report)

    def check(self, mode, device="auto", use_map=True):
        """Check with the same interpreter, working directory and env as the task."""
        def failed(reason):
            return {"ready": False, "checks": [], "error": reason}

        if runlog.installing():
            return failed("正在安装或检查导航组件，请稍后重试。")
        command = [self.python, "-B", "-X", "utf8", str(ROOT / "readiness.py"),
                   "--mode", mode, "--device", device]
        if not use_map:
            command.append("--no-map")
        try:
            result = subprocess.run(
                command, cwd=ROOT.parent, env=self.env, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=40,
                encoding="utf8", errors="replace",
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except subprocess.TimeoutExpired:
            return failed("环境检查超时（40 秒），请检查 VLN Python 和仿真器响应。")
        except OSError:
            return failed("无法运行 VLN Python，请检查 VLN_PYTHON 或重新安装 VLN 环境。")
        if result.returncode:
            return failed(f"VLN 环境检查进程异常退出（{result.returncode}），请核对解释器、依赖和 vln 目录。")
        try:
            line = next(line for line in result.stdout.splitlines() if line.startswith("VLN_CHECK "))
            checks = json.loads(line.removeprefix("VLN_CHECK "))
            if not isinstance(checks, list) or not checks or not all(
                isinstance(c, dict) and isinstance(c.get("name"), str)
                and isinstance(c.get("detail"), str) and isinstance(c.get("ok"), bool)
                for c in checks
            ):
                raise ValueError
            errors = [c["detail"] for c in checks if not c["ok"]]
            if not errors:
                required = {"Python", "基础依赖", "仿真器"}
                if use_map:
                    required.add("地点目录")
                if mode == "open":
                    required.update({"模型", "视觉依赖", "相机 0"})
                if not required.issubset(c["name"] for c in checks):
                    raise ValueError
        except (StopIteration, ValueError):
            return failed("未收到完整的 VLN 检查结果，请核对解释器和 vln 目录。")
        return {"ready": not errors, "checks": checks, "error": " ".join(errors)}

    def start(self, instruction, target_profile=None, cloud_budget=8, device="auto", map_prior=None,
              auto_map_prior=True, navigation_mode="open", standoff_m=None, *, cancelled=None):
        instruction = instruction.strip()
        if not 1 <= len(instruction) <= 1000:
            raise ValueError("请输入 1 到 1000 字的单地标指令。")
        if not 0 <= cloud_budget <= 100:
            raise ValueError("云端请求上限应在 0 到 100 之间。")
        if map_prior is not None and not 1 <= len(map_prior.strip()) <= 200:
            raise ValueError("地点先验须为 1 到 200 字的地名、地址或编号。")
        if map_prior is not None and not auto_map_prior:
            raise ValueError("手动指定地点和关闭地点检索只能选一项。")
        if navigation_mode == "map_only" and (not auto_map_prior or target_profile is not None):
            raise ValueError("地图直达需要启用地图目录，且不使用视觉测试类别 target_profile。")
        if standoff_m is not None and (not math.isfinite(standoff_m) or standoff_m < MIN_STANDOFF_M):
            raise ValueError(f"悬停距离须至少为 {MIN_STANDOFF_M:g} 米。")
        current = self.current_id() or shared_id()
        if current:
            return {"accepted": False, "active_task_id": current, "reason": "vehicle_busy"}
        with dispatch_lock():
            owner = self.current_id() or shared_id()
            if owner:
                return {"accepted": False, "active_task_id": owner, "reason": "vehicle_busy"}
            # Keep the vehicle lock through the handoff. Leave status reads
            # responsive while the probe imports the worker's dependencies.
            report = self.check(navigation_mode, device, use_map=auto_map_prior)
            if not report["ready"]:
                raise ValueError(report["error"])
            if cancelled is not None and cancelled.is_set():
                raise ValueError("已取消环境检查，未启动导航。")
            run_id = new_run_id()
            directory = run_path(run_id)
            directory.mkdir(parents=True, exist_ok=False)
            save_json(directory / "status.json", {"phase": "queued"})
            command = [
                self.python, "-X", "utf8", "-u", str(ROOT / "main.py"), "--mode", navigation_mode,
                "--instruction", instruction, "--no-preview", "--run-id", run_id,
                "--cloud-budget", str(cloud_budget), "--device", device,
            ]
            if target_profile is not None:
                command.extend(("--target", target_profile))
            if map_prior is not None:
                command.extend(("--map-prior", map_prior.strip()))
            if not auto_map_prior:
                command.append("--no-map-prior")
            if standoff_m is not None:
                command.extend(("--standoff", str(standoff_m)))
            try:
                command, worker_env = worker_command(command, self.env)
                with (directory / "worker.log").open("wb") as log:
                    worker = subprocess.Popen(
                        command, cwd=ROOT.parent, env=worker_env, stdin=subprocess.DEVNULL,
                        stdout=log, stderr=subprocess.STDOUT,
                        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
                    )
            except OSError:
                save_json(directory / "result.json", {"status": "error", "message": "无法启动任务进程。"})
                raise
            with self.lock:
                self.active = run_id, worker
            try:
                Thread(target=self._supervise, args=(run_id, worker, directory),
                       name=f"vln-{run_id}", daemon=True).start()
            except RuntimeError:
                # Still holding dispatch_lock: this worker cannot yet take off.
                worker.kill()
                worker.wait()
                raise
            try:
                record = runlog.worker_record(run_id, worker.pid)
                save_json(runlog.CONTROL_DIR / "pending.json", record)
                save_json(runlog.RUNS / ".current.json", record)
            except OSError:
                (directory / "cancel.request").touch()
                raise
            return {"accepted": True, "task_id": run_id, "phase": "queued"}

    def status(self, task_id):
        path = run_path(task_id)
        if not path.is_dir():
            return {"task_id": task_id, "phase": "unknown"}
        status_file = path / "status.json"
        result_file = path / "result.json"
        # Check liveness before reading the result. A worker publishes the
        # result before dropping its ownership record.
        running = self.current_id() == task_id or shared_id() == task_id
        if result_file.is_file():
            result = runlog.read_record(result_file)
            if not isinstance(result.get("status"), str) or not result["status"].strip():
                return {"task_id": task_id, "phase": "finished", "status": "invalid_result",
                        "message": "任务结果损坏，无法确认是否到达。请检查 result.json 和 worker.log。"}
            return {"task_id": task_id, "phase": "finished", "status": result["status"],
                    "message": result.get("message"), "result_file": str(result_file),
                    "exit_code": result.get("exit_code"), "hover_stable": result.get("hover_stable"),
                    "navigation_mode": result.get("mode"),
                    "map_lookup": result.get("map_lookup"),
                    "final_standoff_m": result.get("final_standoff_m"),
                    "arrival_method": result.get("arrival_method"),
                    "final_map_distance_m": result.get("final_map_distance_m"),
                    "run_log": str(path / "run.log")}
        if not running:
            with self.lock:
                worker = self.active[1] if self.active and self.active[0] == task_id else None
            return {"task_id": task_id, "phase": "finished", "status": "worker_exited",
                    "exit_code": worker.poll() if worker else None,
                    "message": "导航进程已退出，未找到完成记录，请检查 worker.log。",
                    "run_log": str(path / "worker.log")}
        status = runlog.read_record(status_file)
        if not isinstance(status.get("phase"), str) or status["phase"] in ("", "finished", "unknown"):
            status = {"phase": "recovering", "message": "任务仍在运行，等待更新进度，可请求取消。"}
        age = runlog.heartbeat_age(path)
        # Imports or a stalled startup may prevent even the first heartbeat.
        if age is None:
            try:
                stale = time() - status_file.stat().st_mtime > 10
            except OSError:
                stale = True
        else:
            stale = age > 10
        return {**status, "task_id": task_id, "cancel_requested": (path / "cancel.request").exists(),
                "heartbeat_age_s": age, "heartbeat_stale": stale,
                "air_lost": (path / "air_lost").exists()}

    def cancel(self, task_id):
        path = run_path(task_id)
        if (task_id not in (self.current_id(), shared_id()) or not path.is_dir()
                or (path / "result.json").exists()):
            return {"task_id": task_id, "requested": False, "reason": "task_not_running"}
        (path / "cancel.request").touch()
        return {"task_id": task_id, "requested": True}
