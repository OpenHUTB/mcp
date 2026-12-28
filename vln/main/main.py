"""Follow a Chinese landmark instruction in the CarlaAir Town10HD simulator."""

import argparse
import math
import random
import os
from pathlib import Path
from time import monotonic

import numpy as np
from msgpackrpc.error import RPCError

from flight import NavigationStopped
from language import MIN_STANDOFF_M
from runlog import flight_lock, installing, worker_watch, new_run_id, run_logging, run_path, save_json

PROGRAM = Path(__file__).resolve().parents[1]
TARGET_LOSS_GRACE_SECONDS = 2.5
TRACKING_FRESH_SECONDS = 1.0
DEPTH_UPDATE_ALLOWANCE_SECONDS = 1.5
TARGET_LOSS_ADVANCE_MAX = 4
TARGET_LOSS_SPEED_MPS = 0.8
APPROACH_MAX_SPEED_MPS = 4.0
APPROACH_MAX_SEGMENT_M = 10.0
APPROACH_RENEW_LEAD_SECONDS = 0.3
APPROACH_RAMP_UPDATE_SECONDS = 0.35
APPROACH_ACCELERATION_MPS2 = 1.4
APPROACH_YAW_RATE_DEG_S = 24.0
APPROACH_TARGET_WEIGHT = 0.25


def record_approach(report, view, position):
    distance = float(np.linalg.norm(view.point - position))
    report["approach"].append({"position_ned_m": position.tolist(),
                               "target_range_m": round(distance, 2),
                               "target_surface_ned_m": view.point.tolist(),
                               "confidence": round(view.confidence, 4),
                               "box_xyxy": list(view.box)})
    return distance


def glide_to_target(flight, vision, view, standoff, deadline, report):
    last_seen = monotonic()
    last_depth = last_seen
    loss_position = None
    loss = None
    logged_view = view
    guide_point = view.point.copy()
    velocity = flight.linear_velocity()
    heading = flight.heading()
    last_command = last_seen - APPROACH_RAMP_UPDATE_SECONDS
    with vision.watch_for_target(view.point) as watch, vision.stabilize_camera(guide_point) as set_camera_target:
        def tracking_age():
            return monotonic() - min(last_seen, last_depth + DEPTH_UPDATE_ALLOWANCE_SECONDS)

        def update():
            nonlocal view, guide_point, last_seen, last_depth
            measured = watch()
            if watch.last_visible is not None:
                last_seen = max(last_seen, watch.last_visible)
            if measured is not None:
                view = measured
                guide_point += (measured.point - guide_point) * APPROACH_TARGET_WEIGHT
                watch.expected = measured.point
                last_seen = last_depth = monotonic()
                set_camera_target(guide_point)
            age_now = tracking_age()
            return (monotonic() >= deadline
                    or (age_now < TRACKING_FRESH_SECONDS) != tracking
                    or (tracking and age_now >= refresh_age)
                    or (measured is not None and np.linalg.norm(guide_point - command_point) >= 1.0))

        while monotonic() < deadline:
            position = flight.position()
            direction = view.point - position
            distance = float(np.linalg.norm(direction))
            remaining = distance - standoff
            age = tracking_age()
            tracking = age < TRACKING_FRESH_SECONDS
            refresh_age = max(TRACKING_FRESH_SECONDS / 2, age + APPROACH_RAMP_UPDATE_SECONDS)
            if view is not logged_view:
                record_approach(report, view, position)
                logged_view = view

            if loss is not None:
                loss["advanced_m"] = round(float(np.linalg.norm(position - loss_position)), 2)
                if tracking:
                    loss["status"] = "recovered"
                    loss_position = loss = None
            if remaining <= 0.6:
                if loss is not None:
                    loss["status"] = "braking"
                return view, "near_target"

            guide_direction = guide_point - position
            guide_distance = float(np.linalg.norm(guide_direction))
            unit = guide_direction / guide_distance if guide_distance > 0.01 else direction / distance
            speed = min(APPROACH_MAX_SPEED_MPS, 0.5 * remaining)
            if tracking:
                speed = min(speed, TARGET_LOSS_SPEED_MPS + 5.0 * (TRACKING_FRESH_SECONDS - age))
                vision.preview.status = f"连续靠近 · 距目标约 {distance:.1f} 米"
            else:
                if loss is None:
                    loss_position = position.copy()
                    loss = {"position_ned_m": position.tolist(), "advanced_m": 0.0, "status": "gliding"}
                    report.setdefault("tracking_losses", []).append(loss)
                    TARGET_LOSS_ADVANCE_M = round(random.uniform(1.5,TARGET_LOSS_ADVANCE_MAX), 2)
                    print(f"短暂丢失 · 沿最后核验方向低速前进，{TARGET_LOSS_ADVANCE_M:g} 米。", flush=True)
                advance_left = TARGET_LOSS_ADVANCE_M - loss["advanced_m"]
                time_left = TARGET_LOSS_GRACE_SECONDS - age
                forward_speed = max(0.0, float(np.dot(flight.linear_velocity(), unit)))
                # Reserve room for the motion that continues after the zero-velocity command.
                braking_allowance = forward_speed * 0.55
                if advance_left <= braking_allowance + 0.1 or time_left <= 0.05:
                    loss["status"] = "braking"
                    return view, "target_lost"
                speed = min(speed, TARGET_LOSS_SPEED_MPS, advance_left / 0.5)
                vision.preview.status = "短暂丢失 · 低速前进并复核"

            control_step = min(APPROACH_RAMP_UPDATE_SECONDS, monotonic() - last_command)
            requested_velocity = unit * speed
            ramping = False
            if tracking:
                change = requested_velocity - velocity
                change_size = float(np.linalg.norm(change))
                max_change = APPROACH_ACCELERATION_MPS2 * control_step
                ramping = change_size > max_change
                velocity += change * (max_change / change_size) if ramping else change
            else:
                velocity = requested_velocity
            velocity_size = float(np.linalg.norm(velocity))
            flight_direction = velocity / velocity_size if velocity_size > 0.01 else unit
            desired_heading = math.degrees(math.atan2(unit[1], unit[0]))
            turn = (desired_heading - heading + 180.0) % 360.0 - 180.0
            yaw_change = APPROACH_YAW_RATE_DEG_S * control_step
            heading += max(-yaw_change, min(yaw_change, turn))
            heading = (heading + 180.0) % 360.0 - 180.0

            segment = min(APPROACH_MAX_SEGMENT_M, 0.45 * remaining)
            duration = min(APPROACH_MAX_SEGMENT_M / APPROACH_MAX_SPEED_MPS,
                           segment / max(1.0, velocity_size))
            short_segment = ramping or abs(turn) > yaw_change or loss is not None
            if short_segment:
                duration = min(duration, APPROACH_RAMP_UPDATE_SECONDS + APPROACH_RENEW_LEAD_SECONDS)
            if loss is not None:
                duration = min(duration, time_left, advance_left / max(0.1, velocity_size))
            clearance = min(remaining, max(1.5, velocity_size * (duration + 0.8) + 1.0))
            corridor_end = position + flight_direction * clearance
            if not flight.clear(position, corridor_end):
                report["approach_obstacle"] = {"position_ned_m": position.tolist(),
                                               "corridor_end_ned_m": corridor_end.tolist(),
                                               "target_range_m": round(distance, 2)}
                if loss is not None:
                    loss["status"] = "braking"
                return view, "route_blocked"
            if loss is not None:
                duration = min(duration, TARGET_LOSS_GRACE_SECONDS - tracking_age())
                if duration <= 0.05:
                    loss["status"] = "braking"
                    return view, "target_lost"
            # Leave time to read the pose and check the next corridor before the old command expires.
            refresh_after = duration - min(APPROACH_RENEW_LEAD_SECONDS, duration * 0.45)
            if short_segment:
                refresh_after = min(refresh_after, APPROACH_RAMP_UPDATE_SECONDS)
            command_point = guide_point.copy()
            last_command = monotonic()
            flight.glide(velocity, heading, duration, refresh_after, update)
    raise NavigationStopped("approach_limit", "已达到本次靠近时间上限。")


def approach(flight, vision, view, name, standoff, report, run_dir):
    distance = record_approach(report, view, flight.position())
    deadline = monotonic() + max(45.0, distance + 30.0)
    print(f"视觉确认「{name}」· 距离约 {distance:.1f} 米 · 开始连续靠近。", flush=True)
    try:
        while distance > standoff + 0.6:
            try:
                view, reason = glide_to_target(flight, vision, view, standoff, deadline, report)
                vision.preview.status = "刹车后等待悬停稳定"
                with vision.stabilize_camera(view.point):
                    settled_position, settle_seconds = flight.brake_and_settle()
            except (NavigationStopped, KeyboardInterrupt, OSError, RPCError, RuntimeError, ValueError):
                try:
                    flight.brake(update_preview=False)
                except (OSError, RPCError, RuntimeError):
                    pass  # The mission cleanup will attempt hover and record any RPC failure.
                raise

            report["approach"][-1]["settle_seconds"] = round(settle_seconds, 2)
            losses = report.get("tracking_losses", [])
            if losses and losses[-1]["status"] == "braking":
                loss = losses[-1]
                loss["stopped_advance_m"] = round(float(np.linalg.norm(settled_position - loss["position_ned_m"])), 2)
                loss["status"] = "stopped"
            look_direction = view.point - settled_position
            if reason == "route_blocked":
                settled_distance = float(np.linalg.norm(look_direction))
                if settled_distance > standoff + 0.6:
                    raise NavigationStopped("route_blocked", f"靠近航线受阻，已在距目标约 {settled_distance:.1f} 米处停稳。")
                print("靠近航线受阻，已停稳并在当前位置复核目标。", flush=True)
            vision.preview.status = "悬停稳定 · 对准目标重新确认"
            if reason in ("near_target", "route_blocked"):
                next_view = vision.confirm_with_grace(look_direction, view.point, TARGET_LOSS_GRACE_SECONDS)
            else:
                next_view = None
            if next_view is None:
                vision.preview.status = "悬停换角度重搜"
                print("已悬停，开始换角度重搜。", flush=True)
                next_view = vision.acquire_range(look_direction, view.point)
            if next_view is None:
                raise NavigationStopped("target_lost", "悬停重搜后仍未能重新确认目标，已停止继续飞行。")
            view = next_view
            distance = record_approach(report, view, flight.position())
            if reason == "route_blocked" and distance > standoff + 0.6:
                raise NavigationStopped("route_blocked", f"靠近航线受阻，停稳后重新测得距目标 {distance:.1f} 米。")
            print(f"重新确认「{name}」· 距离约 {distance:.1f} 米。", flush=True)
    finally:
        view.save(run_dir / "target.png", name)
    return view


def main():
    parser = argparse.ArgumentParser(description="在 Town10HD 按中文指令搜索并靠近地标。")
    parser.add_argument("--mode", choices=("open", "map_only"), default="open",
                        help="open 为默认模式，map_only 按地图坐标直达")
    parser.add_argument("--instruction")
    parser.add_argument("--carla-port", type=int, default=int(os.getenv("VLN_CARLA_PORT", "2000")))
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--standoff", type=float, help="距视觉目标或地图点的悬停距离（米）")
    parser.add_argument("--target", choices=("pier", "court", "fountain"),
                        help="开放搜索的固定测试描述，可离线复现")
    parser.add_argument("--weights", type=Path, default=Path(os.environ.get("VLN_MODELS_DIR", PROGRAM / "Models")) / "yoloe-26s-seg.pt")
    parser.add_argument("--no-specialist", action="store_true", help="开放搜索只使用 YOLOE 提议候选")
    parser.add_argument("--device", choices=("auto", "cpu", "cuda"), default="auto")
    parser.add_argument("--cloud-budget", type=int, default=8,
                        help="云端视觉复核请求上限，0 同时关闭地图模型兜底")
    parser.add_argument("--search-height", type=float, default=38)
    map_source = parser.add_mutually_exclusive_group()
    map_source.add_argument("--map-prior", help="手动指定地图地名、地址或编号")
    map_source.add_argument("--no-map-prior", action="store_true", help="关闭开放搜索的地点目录检索")
    parser.add_argument("--max-viewpoints", type=int, help="调试用，提前退出时返回搜索未完成")
    parser.add_argument("--no-preview", action="store_true")
    parser.add_argument("--run-id", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not 0 < args.conf <= 1:
        parser.error("置信度须在 (0, 1] 内。")
    if args.standoff is not None and (not math.isfinite(args.standoff) or args.standoff < MIN_STANDOFF_M):
        parser.error(f"悬停距离须至少为 {MIN_STANDOFF_M:g} 米。")
    if not 10 <= args.search_height <= 120 or not 0 <= args.cloud_budget <= 100:
        parser.error("搜索高度须在 10 到 120 米之间，复核请求上限须在 0 到 100 之间。")
    if args.max_viewpoints is not None and args.max_viewpoints < 1:
        parser.error("观察点数上限须为正整数。")
    if args.mode == "open" and not args.instruction:
        parser.error("开放搜索需要 --instruction。")
    if args.map_prior is not None and not args.map_prior.strip():
        parser.error("--map-prior 需要有效的地名、地址或编号。")
    if args.mode == "map_only":
        if args.no_map_prior or args.target is not None:
            parser.error("地图直达需要地图目录，且不使用视觉测试类别 --target。")
        args.instruction = args.instruction or args.map_prior
        if not args.instruction or not 1 <= len(args.instruction.strip()) <= 1000:
            parser.error("地图直达需要 1 到 1000 字的 --instruction 或 --map-prior。")
    try:
        args.run_dir = run_path(args.run_id or new_run_id())
    except ValueError as error:
        parser.error(str(error))
    with run_logging(args.run_dir):
        print(f"任务日志：{args.run_dir}", flush=True)
        try:
            with flight_lock(args.run_id), worker_watch(args.run_dir, bool(args.run_id)):
                if installing():
                    raise RuntimeError("导航组件正在安装或检查，请稍后重试。")
                from open_mission import run_open
                return run_open(args, approach, map_only=args.mode == "map_only")
        except (OSError, RuntimeError, ValueError) as error:
            print(str(error), flush=True)
            save_json(args.run_dir / "result.json", {"status": "error", "message": str(error)})
            return 1


if __name__ == "__main__":
    raise SystemExit(main())
