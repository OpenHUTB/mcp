"""Town10HD geometry-guided open landmark search."""

import hashlib
import math
import os
from pathlib import Path
import re
from time import monotonic

import carla
import numpy as np

from camera import LandmarkDetector, UltralyticsDetector
from flight import Flight, NavigationStopped, VEHICLE
from language import MIN_STANDOFF_M
from map_places import CATEGORY_TERMS, find_map_place, load_map_place, occurrences, text_key
from open_target import CandidateReview, Target, VISION_MODEL, court_kind, load_target
from runlog import save_json
from vision import Vision


PROJECT = Path(__file__).resolve().parents[1]
WEIGHTS = Path(os.environ.get("VLN_MODELS_DIR", PROJECT / "Models")) / "yoloe-26s-seg.pt"
SPECIALIST_WEIGHTS = Path(os.environ.get("VLN_MODELS_DIR", PROJECT / "Models")) / "town10hd-yolo26n-14class.pt"
SCAN_YAWS = (0, 90, 180, 270)
SEARCH_CELL = 65.0
MAP_STANDOFF = re.compile(r"(?<![\d.])([-+]?\d+(?:\.\d+)?|[零〇一二两三四五六七八九十百千万点]+)\s*(?:米|m(?![a-z]))")


def plan_views(flight, height):
    """Use static geometry as search coverage prior, without any named targets."""
    road = flight.world.get_map().generate_waypoints(18)
    if not road:
        raise RuntimeError("当前地图没有可用的道路几何。")
    road_xyz = np.array([[w.transform.location.x, w.transform.location.y, w.transform.location.z]
                         for w in road])
    buildings = flight.world.get_level_bbs(carla.CityObjectLabel.Buildings)
    xy = road_xyz[:, :2]
    if buildings:
        xy = np.vstack((xy, [[b.location.x, b.location.y] for b in buildings]))
    low = xy.min(axis=0) - 35
    high = xy.max(axis=0) + 35
    points = []
    ground = float(np.median(road_xyz[:, 2]))
    for x in np.arange(low[0], high[0] + SEARCH_CELL / 2, SEARCH_CELL):
        for y in np.arange(low[1], high[1] + SEARCH_CELL / 2, SEARCH_CELL):
            world = np.array([min(x, high[0]), min(y, high[1]), ground + height])
            points.append(flight.flip_z(world - flight.origin))
    return points, [low.round(2).tolist(), high.round(2).tolist()]


def follow_plan(flight, vision, views, report, progress, max_viewpoints, map_point=None):
    pending = dict(enumerate(views, start=1))
    observed_points = []
    priority = None
    if map_point is not None and pending:
        priority = min(pending, key=lambda i: np.linalg.norm(pending[i][:2] - map_point[:2]))
    while pending:
        vision.show_live()
        start = flight.position()

        def score(index):
            point = pending[index]
            travel = np.linalg.norm(point - start)
            novelty = min((np.linalg.norm(point - old) for old in observed_points), default=0)
            return travel / (1 + min(2, novelty / SEARCH_CELL))

        index = priority if priority in pending else min(pending, key=score)
        point = pending.pop(index)
        entries = report["observations"]
        if max_viewpoints is not None and len(entries) >= max_viewpoints:
            raise NavigationStopped("search_incomplete", "已达到本次试飞观察点数上限。")
        entry = {"id": index, "point_ned_m": point.tolist(), "observed_yaws": []}
        entries.append(entry)
        progress("searching", {"visited": sum(e["status"] == "observed" for e in entries[:-1]),
                               "planned": len(views), "viewpoint": index})
        try:
            route = flight.route(point)
            entry["status"] = "in_progress"
            for waypoint in route:
                delta = waypoint - flight.position()
                yaw = math.degrees(math.atan2(delta[1], delta[0]))
                with vision.watch_for_target() as observe:
                    reached, found = flight.move(waypoint, speed=6.0, yaw=yaw, observe=observe)
                report["travel"].append(reached.tolist())
                if found is not None:
                    entry["status"] = "candidate_confirmed"
                    return found
            if index == priority:
                direction = map_point - flight.position()
                if np.linalg.norm(direction) > 0.1:
                    entry["map_prior_scan"] = True
                    vision.aim(direction)
                    view = vision.confirm(deadline=monotonic() + 4)
                    if view is not None and view.point is not None:
                        entry["status"] = "candidate_confirmed"
                        return view
            for yaw in SCAN_YAWS:
                flight.turn(yaw)
                angle = math.radians(yaw)
                vision.aim(np.array([math.cos(angle), math.sin(angle), 0.65]))
                observed_after = monotonic()
                view = vision.confirm(deadline=observed_after + 4)
                _, detection = vision.feed.latest()
                if detection is not None and detection.frame.started >= observed_after:
                    entry["observed_yaws"].append(yaw)
                if view is not None and view.point is not None:
                    entry["status"] = "candidate_confirmed"
                    return view
            entry["status"] = "observed" if len(entry["observed_yaws"]) == len(SCAN_YAWS) else "partial"
            if entry["status"] == "observed":
                observed_points.append(point)
        except NavigationStopped as error:
            if error.status not in ("route_blocked", "movement_failed"):
                raise
            entry.update(status="unreachable", reason=str(error))
    return None


def mapped_court_point(target, place, map_point):
    """A mapped basketball court can also satisfy an untyped sports court request."""
    if target.profile != "court" or not place or place["id"] != "T10-P19":
        return None
    if target.court_kind == "basketball":
        return map_point
    if target.court_kind is None and target.name in {"球场", "绿色球场", "运动场", "绿色运动场"}:
        words = set(target.prompt.casefold().replace("-", " ").split())
        if "court" in words and words <= {"court", "sports", "green", "with", "light", "colored",
                                          "boundary", "lines", "markings"}:
            return map_point
    return None


def load_detector(path, target, confidence, requested_device="auto", *, specialist_path=None, mapped_court=False):
    config_directory = PROJECT / "MainLOG" / ".ultralytics"
    config_directory.mkdir(parents=True, exist_ok=True)
    os.environ["YOLO_CONFIG_DIR"] = str(config_directory)
    if not path.is_file():
        raise FileNotFoundError(f"找不到模型权重：{path}。请按 README 准备后再运行。")
    import torch
    from ultralytics import YOLO, YOLOE

    model = YOLOE(str(path))
    # Keep the text encoder cache in the project when launched from any directory.
    original_directory = Path.cwd()
    try:
        os.chdir(path.parent)
        model.set_classes([target.prompt])
    finally:
        os.chdir(original_directory)
    if requested_device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("当前 Python 无法使用 CUDA。")
    device = 0 if requested_device != "cpu" and torch.cuda.is_available() else "cpu"
    model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device=device, verbose=False)
    proposal_confidence = min(confidence, max(0.12, confidence * 0.5))
    detector = UltralyticsDetector(model, device, proposal_confidence, segmentation=True)
    trained_class = {"pier": "pier", "fountain": "fountain"}.get(target.profile)
    if target.court_kind == "basketball" or mapped_court:
        trained_class = "basketball_court"
    if trained_class and specialist_path is not None and specialist_path.is_file():
        specialist = YOLO(str(specialist_path))
        class_ids = {label: index for index, label in specialist.names.items()}
        if trained_class not in class_ids:
            raise ValueError(f"Town10HD 权重中没有类别「{trained_class}」。")
        fixed = UltralyticsDetector(specialist, device, proposal_confidence, classes=[class_ids[trained_class]])
        target_id = next(index for index, label in model.names.items() if label == target.prompt)
        direct_score = max(confidence, 0.55) if trained_class == "fountain" and not target.attributes else None
        detector = LandmarkDetector(detector, fixed, target_id, confidence, direct_score=direct_score)
    return model, detector, device


def resolve_task_place(args, target, map_name, report, *, required=False):
    if args.no_map_prior:
        report["map_lookup"] = {"status": "disabled"}
        return None
    if args.map_prior is not None:
        try:
            place = load_map_place(args.map_prior, map_name)
        except ValueError as error:
            if required:
                report["map_lookup"] = {"status": "unresolved", "method": "manual", "query": args.map_prior}
                raise NavigationStopped("map_place_unresolved", str(error)) from error
            raise
        result = {"status": "matched", "method": "manual", "candidate_ids": [place["id"]]}
    else:
        try:
            place, result = find_map_place(args.instruction, target, map_name,
                                           use_model=args.cloud_budget > 0)
        except (OSError, ValueError, KeyError, TypeError) as error:
            place, result = None, {"status": "unavailable", "reason": str(error)}
    report["map_lookup"] = result
    model_lookup = result.get("model_lookup")
    if model_lookup is not None:
        if model_lookup["status"] == "matched":
            print(f"地图语义匹配：「{model_lookup['mention']}」→「{place['name']}」。", flush=True)
        else:
            print(f"地图语义匹配：{model_lookup['status']}。", flush=True)
    if place is None:
        if required:
            status = {"ambiguous": "map_ambiguous", "unavailable": "map_unavailable"}.get(
                result["status"], "map_not_found")
            raise NavigationStopped(status, "地图目录中没有唯一可用的目的地，请指定完整地名、地址或编号。")
        print(f"地图检索结果：{result['status']}，继续按网格搜索。", flush=True)
        return None
    report["map_prior"] = place
    if required:
        return place
    print(f"优先观察「{place['name']}」附近（{place['id']}）。", flush=True)
    return place


def select_map_prior(args, target, flight, report):
    place = resolve_task_place(args, target, flight.map_name, report)
    return flight.flip_z(np.asarray(place["carla_world_m"]) - flight.origin) if place else None


def map_standoff(instruction, explicit_distance):
    if explicit_distance is not None:
        return explicit_distance
    values = MAP_STANDOFF.findall(text_key(instruction))
    if not values:
        return 30.0
    try:
        distance, = {float(value) for value in values}
    except ValueError:
        raise NavigationStopped("invalid_standoff", "请用 --standoff 或 MCP 的 standoff_m 指定一个数字停距。") from None
    if not math.isfinite(distance) or distance < MIN_STANDOFF_M:
        raise NavigationStopped("invalid_standoff", f"悬停距离须至少为 {MIN_STANDOFF_M:g} 米。")
    return distance


def is_map_destination(target, place):
    description = text_key(f"{target.name} {target.prompt}")
    entrance = any(any(occurrences(term, description)) for term in CATEGORY_TERMS["entrance"])
    if entrance:
        return place["category"] == "entrance"
    return target.profile == "other"


def plan_map_destination(flight, destination, standoff, check_cancel):
    start = flight.position()
    from_target = start - destination
    bearing = math.atan2(from_target[1], from_target[0])
    points = [destination + np.array([0, 0, -standoff])]
    for fraction in (.8, .55):
        height = standoff * fraction
        radius = standoff * math.sqrt(1 - fraction ** 2)
        for angle in (0, 45, -45, 90, -90, 135, -135, 180):
            direction = bearing + math.radians(angle)
            points.append(destination + np.array([radius * math.cos(direction), radius * math.sin(direction), -height]))

    clearance = np.array([0, 0, 2.0])
    for point in points:
        check_cancel()
        if not flight.clear(point - clearance, point + clearance):
            continue
        try:
            return point, flight.route(point)
        except NavigationStopped as error:
            if error.status != "route_blocked":
                raise
    raise NavigationStopped("route_blocked", "地图地点附近找不到符合停距的可达悬停点。")


def follow_map_destination(flight, destination, place, standoff, report, progress, check_cancel):
    """Reach a clear hover point at the requested distance from the map reference."""
    report.update(arrival_method="map_coordinates", destination_ned_m=destination.tolist())
    progress("navigating_to_map", {"place": place["name"], "place_id": place["id"]})
    print(f"按地图坐标前往「{place['name']}」，计划在距地图点 {standoff:g} 米处悬停。", flush=True)
    flight.update = check_cancel
    check_cancel()
    flight.acquire()
    point, route = plan_map_destination(flight, destination, standoff, check_cancel)

    report["planned_hover_ned_m"] = point.tolist()

    def move_to(waypoint, speed):
        check_cancel()
        offset = waypoint - flight.position()
        face = destination - point if np.linalg.norm(offset[:2]) < .4 else offset
        yaw = math.degrees(math.atan2(face[1], face[0])) if np.linalg.norm(face[:2]) >= .4 else flight.heading()
        reached, _ = flight.move(waypoint, speed=speed, yaw=yaw)
        report["travel"].append(reached.tolist())

    for waypoint in route[:-1]:
        move_to(waypoint, 6.0)
    delta = point - flight.position()
    remaining = float(np.linalg.norm(delta))
    if remaining > 10:
        move_to(point - delta * (10 / remaining), 6.0)
        flight.brake_and_settle()
    move_to(point, 1.5)
    settled, _ = flight.brake_and_settle()
    check_cancel()
    if np.linalg.norm(settled - point) > 2:
        print("首次悬停位置偏离计划点，低速修正。", flush=True)
        move_to(point, 1.0)
        settled, _ = flight.brake_and_settle()
        check_cancel()
    distance = float(np.linalg.norm(settled - destination))
    error = float(np.linalg.norm(settled - point))
    report.update(final_map_distance_m=round(distance, 2), hover_point_error_m=round(error, 2))
    if error > 2 or abs(distance - standoff) > 2:
        raise NavigationStopped("standoff_mismatch", f"实际悬停距地图点 {distance:.1f} 米，超出预定悬停点容差。")
    report.update(status="arrived", message=f"已按地图到达「{place['name']}」附近，距地图点 {distance:.1f} 米，已悬停。")


def run_open(args, approach, *, map_only=False):
    directory = args.run_dir
    report = {"instruction": args.instruction, "mode": "map_only" if map_only else "open", "coordinate_frame": "AirSim NED",
              "observations": [], "travel": [], "approach": [], "reviews": []}

    def progress(phase, details=None):
        save_json(directory / "status.json", {"phase": phase, **(details or {})})

    def check_cancel():
        if (directory / "cancel.request").exists():
            raise NavigationStopped("cancelled", "收到取消请求。")

    flight = vision = review = None
    try:
        progress("preparing")
        check_cancel()
        if map_only:
            distance = map_standoff(args.instruction, args.standoff)
            hint = Target("other", "", "", (), distance, False, court_kind(args.instruction))
            place = resolve_task_place(args, hint, "Town10HD", report, required=True)
            check_cancel()
            flight = Flight(args.carla_port)
            map_point = flight.flip_z(np.asarray(place["carla_world_m"]) - flight.origin)
            target = Target("other", "", place["name"], (), distance, False)
        else:
            flight = Flight(args.carla_port)
            target = load_target(args.instruction, args.target, args.standoff)
            map_point = select_map_prior(args, target, flight, report)
        report["target"] = {"profile": target.profile, "name": target.name,
                            "prompt": target.prompt, "attributes": target.attributes,
                            "standoff_m": target.standoff_m, "preset": target.preset,
                            "court_kind": target.court_kind}
        place = report.get("map_prior")
        if map_only or (map_point is not None and is_map_destination(target, place)):
            follow_map_destination(flight, map_point, place, target.standoff_m, report, progress, check_cancel)
        else:
            path = Path(args.weights).resolve()
            specialist_path = None if args.no_specialist else SPECIALIST_WEIGHTS
            known_court = mapped_court_point(target, place, map_point)
            model, detector, device = load_detector(path, target, args.conf, args.device,
                                                    specialist_path=specialist_path,
                                                    mapped_court=known_court is not None)
            report["model"] = {"file": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                               "device": str(device), "min_confidence": args.conf,
                               "cloud": VISION_MODEL if args.cloud_budget else None}
            if isinstance(detector, LandmarkDetector):
                label = detector.specialist.names[detector.specialist.classes[0]]
                report["model"]["specialist"] = {"file": specialist_path.name, "class": label,
                                                  "sha256": hashlib.sha256(specialist_path.read_bytes()).hexdigest()}
                print(f"启用 Town10HD 专项检测「{label}」，YOLOE 补充未检出和分割。", flush=True)
            views, bounds = plan_views(flight, args.search_height)
            report["search_plan"] = {"planned": len(views), "bounds_carla_xy_m": bounds,
                                     "relative_ground_height_m": args.search_height, "grid_spacing_m": SEARCH_CELL}
            check_cancel()
            review = CandidateReview(target, directory, report["reviews"], args.cloud_budget, known_court=known_court)
            vision = Vision(flight.client, model, target.prompt, device, args.conf,
                            detector=detector, headless=args.no_preview,
                            check_cancel=check_cancel, accept_candidate=review.accept)
            flight.update = vision.show_live
            vision.preview.status = "搜索中 · 正在识别并定位候选"
            print(f"开始搜索「{target.name}」，共 {len(views)} 个观察点。", flush=True)
            flight.acquire()
            found = follow_plan(flight, vision, views, report, progress, args.max_viewpoints, map_point)
            if found is None:
                count = sum(e["status"] == "observed" for e in report["observations"])
                report.update(status="not_found" if count == len(views) else "search_incomplete",
                              message=f"未确认匹配目标，完整观察 {count}/{len(views)} 个计划点。")
            else:
                report["first_detection"] = {"source": found.source, "confirmation": found.confirmation,
                                             "confidence": found.confidence,
                                             "point_ned_m": found.point.tolist()}
                progress("approaching", {"target": target.name, "point_ned_m": found.point.tolist()})
                tracked = approach(flight, vision, found, target.name, target.standoff_m, report, directory)
                flight.hover()
                settled = flight.position()
                fresh = vision.confirm_with_grace(tracked.point - settled, tracked.point, 3.0)
                if fresh is None:
                    raise NavigationStopped("target_lost", "悬停后未能复核原目标。")
                distance = float(np.linalg.norm(fresh.point - settled))
                report["final_standoff_m"] = round(distance, 2)
                if abs(distance - target.standoff_m) > 2.0:
                    raise NavigationStopped("standoff_mismatch", f"停靠误差较大，测得距目标 {distance:.1f} 米。")
                fresh.save(directory / "target.png", target.name)
                report.update(status="arrived", message=f"已确认「{target.name}」并悬停。")
    except NavigationStopped as error:
        report.update(status=error.status, message=str(error))
    except KeyboardInterrupt:
        report.update(status="cancelled", message="已取消任务。")
    except Exception as error:
        report.update(status="error", message=str(error))
    finally:
        if flight is not None and flight.in_control:
            try:
                if report.get("status") != "arrived":
                    progress("stopping")
                    flight.client.cancelLastTask(vehicle_name=VEHICLE)
                    flight.brake(update_preview=False)
                flight.hover()
                if report.get("status") != "arrived":
                    flight.wait_stable(update_preview=False)
                    report["hover_stable"] = True
                    if report.get("status") == "cancelled":
                        report["message"] = "已取消导航，无人机已稳定悬停。"
                report["final_position_ned_m"] = flight.position().tolist()
            except NavigationStopped as error:
                report.update(status=error.status, message=str(error), hover_stable=False)
            except Exception as error:
                report["hover_error"] = str(error)
                report.update(status="error", message="无法确认任务结束后的悬停。")
        if review is not None:
            review.close()
        if vision is not None:
            try:
                vision.close()
                vision.restore_camera()
            except Exception as error:
                report["camera_cleanup_error"] = str(error)
        if (directory / "air_lost").exists():
            report.update(status="simulator_lost", hover_stable=False,
                          message="AIR 连接丢失，无法确认悬停，请重新检查仿真器。")
        save_json(directory / "result.json", report)
        progress("finished", {"result": report.get("status", "error")})
        print(report.get("message", "任务结束。"), flush=True)
    return 0 if report["status"] == "arrived" else 130 if report["status"] == "cancelled" else 1
