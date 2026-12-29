import io
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import cv2
import airsim


MAIN = Path(__file__).resolve().parents[1] / "main"
sys.path.insert(0, str(MAIN))

from camera import Detection, LandmarkDetector
from flight import Flight, NavigationStopped
from map_places import find_map_place, load_map_place
from open_mission import (follow_plan, is_map_destination, map_standoff, mapped_court_point,
                          plan_map_destination, run_open, select_map_prior)
from open_target import CandidateReview, Target, load_target, local_evidence
from runlog import RUNS, new_run_id, run_logging, run_path
from vision import Vision, range_to_mask


def setUpModule():
    RUNS.mkdir(exist_ok=True)


class FlightSafetyTests(unittest.TestCase):
    def setUp(self):
        f = self.flight = Flight.__new__(Flight)
        f.origin = np.zeros(3)
        f.world = Mock()
        f.world.cast_ray.return_value = []
        f.client = Mock()
        f.client.isApiControlEnabled.return_value = True
        f.position = Mock(return_value=np.zeros(3))
        f.check_collision = Mock()
        f.update = Mock(return_value=None)
        kinematics = SimpleNamespace(linear_velocity=airsim.Vector3r(), angular_velocity=airsim.Vector3r())
        self.state = SimpleNamespace(landed_state=airsim.LandedState.Flying, kinematics_estimated=kinematics)
        f.client.getMultirotorState.return_value = self.state

    def test_cruise_route_climbs_to_avoid_corner_outside_one_metre(self):
        f = self.flight

        def corner(start, end):
            if start.x < 30 < end.x and abs(start.y - 2) < 0.01 and start.z < 6:
                return [object()]
            return []

        f.world.cast_ray.side_effect = corner
        target = np.array([80., 0., 0.])
        route = f.route(target)
        self.assertEqual(len(route), 3)
        self.assertLess(route[0][2], -6)
        np.testing.assert_array_equal(route[-1], target)

    def test_cancel_during_takeoff_waits_for_hover(self):
        f = self.flight
        self.state.landed_state = airsim.LandedState.Landed

        def airborne():
            self.state.landed_state = airsim.LandedState.Flying
            f.update.side_effect = NavigationStopped("cancelled", "cancel")

        f.client.takeoffAsync.return_value.attach_callback.side_effect = AssertionError("interruptible takeoff")
        f.client.takeoffAsync.return_value.get.side_effect = airborne
        with self.assertRaisesRegex(NavigationStopped, "cancel"):
            f.acquire()
        f.client.hoverAsync.assert_called_once()
        f.client.cancelLastTask.assert_not_called()

    def test_resume_keeps_existing_hover_control(self):
        f = self.flight
        f.acquire()
        f.client.enableApiControl.assert_not_called()
        f.client.takeoffAsync.assert_not_called()
        f.client.hoverAsync.assert_called_once()

    def test_overhead_obstacle_prevents_arm(self):
        f = self.flight
        self.state.landed_state = airsim.LandedState.Landed
        f.world.cast_ray.return_value = [object()]
        with self.assertRaises(NavigationStopped):
            f.acquire()
        f.client.armDisarm.assert_not_called()

    def test_airborne_but_too_close_to_roof(self):
        f = self.flight
        f.world.cast_ray.return_value = [object()]
        with self.assertRaises(NavigationStopped) as error:
            f.acquire()
        self.assertEqual(error.exception.status, "insufficient_clearance")
        f.client.moveToPositionAsync.assert_not_called()

    def test_cleanup_waits_for_continuous_stability_without_rechecking_cancel(self):
        f = self.flight
        f.update.side_effect = NavigationStopped("cancelled", "cancel")
        self.state.kinematics_estimated.angular_velocity = airsim.Vector3r(0, 0, 1)
        with patch("flight.monotonic", side_effect=[0, 1, 5]), patch("flight.sleep"):
            with self.assertRaises(NavigationStopped) as error:
                f.wait_stable(update_preview=False)
        self.assertEqual(error.exception.status, "hover_unstable")
        f.update.assert_not_called()


class RunTests(unittest.TestCase):
    def test_log_routing_and_run_id(self):
        self.assertEqual(run_path(new_run_id()).parent.name, "MainLOG")
        with self.assertRaises(ValueError):
            run_path("../outside")
        with TemporaryDirectory(dir=RUNS) as dirname, patch("sys.stdout", io.StringIO()):
            path = Path(dirname)
            with run_logging(path):
                print("搜索开始")
            self.assertEqual((path / "run.log").read_text(encoding="utf-8"), "搜索开始\n")

    def test_local_target_preserves_standoff(self):
        target = load_target("找绿色球场", "court", 24)
        self.assertEqual((target.prompt, target.standoff_m), ("sports court", 24))

    def test_qwen_round_attribute_reaches_local_fountain_check(self):
        reply = dict(profile="fountain", prompt="fountain", name="喷泉",
                     attributes=["circular"], standoff_m=30)
        mask = np.zeros((100, 100), np.uint8)
        cv2.circle(mask, (50, 50), 46, 1, -1)
        frame = np.full((100, 100, 3), [190, 130, 40], np.uint8)
        frame[43:57, 43:57] = 240
        view = SimpleNamespace(confidence=0.9, image=frame, box=(0, 0, 100, 100))
        with patch("open_target.request", return_value=reply):
            target = load_target("寻找一个圆形的喷水景观", None, None)
            self.assertFalse(target.preset)
            self.assertEqual(local_evidence(view, mask, target), "match")
            reply["attributes"] = ["circular", "red lights"]
            extra = load_target("寻找带红灯的圆形喷泉", None, None)
            self.assertEqual(local_evidence(view, mask, extra), "review")

    def test_qwen_court_attributes_keep_unknown_constraints(self):
        reply = dict(profile="court", prompt="sports court", name="球场",
                     attributes=[" Green ", "light-colored boundary lines", "blue fence"])
        with patch("open_target.request", return_value=reply):
            target = load_target("找浅色边线、蓝色围栏的绿色球场", None, None)
        self.assertEqual(target.attributes, ("绿色", "浅色边线", "blue fence"))

    def test_generic_mapped_court_requires_local_lines_and_correct_location(self):
        place = {"id": "T10-P19"}
        pos = np.array([12., 18., 20.])
        reply = dict(profile="court", name="绿色球场", prompt="green court with light colored lines",
                     attributes=["带浅色边线"])
        with patch("open_target.request", return_value=reply):
            target = load_target("帮我找一个带浅色边线的绿色球场", None, None)
        self.assertIsNone(mapped_court_point(target, {"id": "T10-P10"}, pos))
        known = mapped_court_point(target, place, pos)
        self.assertIs(known, pos)
        image = np.full((220, 400, 3), [98, 125, 108], np.uint8)
        view = SimpleNamespace(point=pos, confidence=0.95, image=image, box=(0, 0, 400, 220),
                               source="town10hd")
        reviewer = CandidateReview(target, RUNS, [], 0, known_court=known)
        try:
            self.assertFalse(reviewer.accept(view, None, monotonic()))
            cv2.line(image, (200, 50), (200, 199), (225, 225, 225), 2)
            cv2.line(image, (45, 80), (355, 80), (225, 225, 225), 2)
            self.assertEqual(reviewer.accept(view, None, monotonic()), "mapped_basketball_visual")
            view.point = pos + [30., 0., 0.]
            self.assertFalse(reviewer.accept(view, None, monotonic()))
        finally:
            reviewer.close()

    def test_mapped_court_never_substitutes_a_different_sport(self):
        for name, prompt, kind in [("足球场", "soccer field", "soccer"), ("球场", "tennis court", None),
                                   ("网球场", "sports court", None)]:
            target = Target("court", prompt, name, (), 30, False, kind)
            self.assertIsNone(mapped_court_point(target, {"id": "T10-P19"}, np.zeros(3)))

    def test_depth_uses_mask_and_rejects_invalid(self):
        depth = np.full((40, 60), 100.0, dtype=np.float32)
        depth[14:25, 24:37] = 18
        mask = np.zeros(depth.shape, np.uint8)
        mask[14:25, 24:37] = 1
        measured, ray = range_to_mask(depth, mask, depth.shape, 90)
        self.assertEqual(measured, 18)
        self.assertTrue(math.isclose(float(np.linalg.norm(ray)), 1))
        depth[mask > 0] = np.nan
        self.assertEqual(range_to_mask(depth, mask, depth.shape, 90), (None, None))

    def test_cloud_uncertain_candidate_is_skipped_for_this_run(self):
        target = load_target("找栈桥", "pier", 30)
        frame = np.full((80, 80, 3), 127, np.uint8)
        view = SimpleNamespace(point=np.array([1, 2, 3]), confidence=0.8, image=frame, box=(0, 0, 75, 75))
        called = []

        def uncertain(*args):
            called.append(True)
            return "uncertain", "背景可能是道路"

        with TemporaryDirectory(dir=RUNS) as dirname:
            report = []
            reviewer = CandidateReview(target, Path(dirname), report, 2, review=uncertain)
            try:
                self.assertFalse(reviewer.accept(view, np.ones(frame.shape[:2], np.uint8), monotonic()))
                reviewer.pending[0].result(timeout=2)
                self.assertFalse(reviewer.accept(view, np.ones(frame.shape[:2], np.uint8), monotonic()))
                self.assertEqual(report[0]["verdict"], "uncertain")
                self.assertEqual(len(called), 1)
                self.assertTrue((Path(dirname) / report[0]["image"]).exists())
            finally:
                reviewer.close()

    def test_clear_mapped_basketball_view_can_lock_after_uncertain_earlier_view(self):
        target = load_target("找长青里篮球场", "court", 30)
        court = np.full((220, 400, 3), [98, 125, 108], np.uint8)
        cv2.line(court, (200, 50), (200, 199), (225, 225, 225), 2)
        cv2.line(court, (45, 80), (355, 80), (225, 225, 225), 2)
        pos = np.array([12.0, 18.0, 20.0])
        view = SimpleNamespace(point=pos, confidence=0.95, image=court, box=(0, 0, 400, 220),
                               source="town10hd")
        report = [{"point_ned_m": pos.tolist(), "verdict": "uncertain"}]
        reviewer = CandidateReview(target, RUNS, report, 0)
        reviewer.known_court = pos
        self.assertTrue(reviewer.accept(view, None, monotonic()))
        view.image = np.full_like(court, [98, 125, 108])
        self.assertFalse(reviewer.accept(view, None, monotonic()))
        view.image = court
        view.point = pos + [20, 0, 0]
        self.assertFalse(reviewer.accept(view, None, monotonic()))
        view.point = pos
        self.assertFalse(reviewer.accept(view, None, monotonic() - 3))

    def test_debug_view_cap_does_not_claim_no_target(self):
        class BlockedFlight:
            def position(self):
                return np.zeros(3)

            def route(self, point):
                raise NavigationStopped("route_blocked", "测试阻挡")

        report = {"observations": [], "travel": []}
        flight = BlockedFlight()
        vision = SimpleNamespace(show_live=lambda: None)
        with self.assertRaises(NavigationStopped) as error:
            follow_plan(flight, vision, [np.array([1, 0, 0]), np.array([2, 0, 0])],
                        report, lambda *_: None, 1)
        self.assertEqual(error.exception.status, "search_incomplete")
        self.assertEqual(report["observations"][0]["status"], "unreachable")

    def test_town10hd_map_place_lookup(self):
        place = load_map_place("长青里球场", "Carla/Maps/Town10HD")
        self.assertEqual(place["id"], "T10-P19")
        self.assertEqual(load_map_place("p19", "Town10HD"), place)
        self.assertEqual(load_map_place(place["address"], "Town10HD"), place)
        with self.assertRaisesRegex(ValueError, "当前地图"):
            load_map_place("p19", "Town01")

    def test_description_resolves_unique_place_category(self):
        command = "找一个带浅色边线的绿色球场，在距目标表面30米处悬停"
        target = load_target(command, "court", 30)
        place, lookup = find_map_place(command, target, "Town10HD")
        self.assertEqual(place["name"], "长青里球场")
        self.assertEqual(lookup, {"status": "matched", "method": "category", "candidate_ids": ["T10-P19"]})

    def test_soccer_does_not_inherit_basketball_location_or_green_line_rule(self):
        command = "找绿色足球场"
        target = load_target(command, "court", 30)
        self.assertEqual((target.court_kind, target.prompt), ("soccer", "soccer field"))
        place, lookup = find_map_place(command, target, "Town10HD")
        self.assertIsNone(place)
        self.assertEqual(lookup["status"], "no_match")
        frame = np.full((80, 80, 3), [25, 145, 30], np.uint8)
        cv2.line(frame, (5, 10), (75, 10), (230, 230, 230), 2)
        cv2.line(frame, (8, 8), (8, 72), (230, 230, 230), 2)
        view = SimpleNamespace(confidence=0.9, image=frame, box=(0, 0, 80, 80))
        mask = np.ones(frame.shape[:2], np.uint8)
        self.assertEqual(local_evidence(view, mask, load_target("找绿色球场", "court", 30)), "match")
        self.assertEqual(local_evidence(view, mask, target), "review")

    def test_specialist_preserves_open_masks_and_does_not_prove_basketball(self):
        frame = SimpleNamespace(depth=object())
        mask = np.ones((80, 80), np.uint8)
        open_detector = SimpleNamespace(detect=lambda frame: Detection(frame, [[0, 0, 80, 80, .5, 0]], [mask]))
        fixed = SimpleNamespace(detect=lambda frame: Detection(frame, [[4, 4, 76, 76, .6, 12]]))
        detector = LandmarkDetector(open_detector, fixed, 0, .25)
        result = detector.detect(frame)
        self.assertEqual(result.specialist_start, 1)
        self.assertEqual([box[-1] for box in result.boxes], [0, 0])
        self.assertIs(result.masks[0], mask)
        self.assertIsNone(result.masks[1])
        target = load_target("找篮球场", "court", 30)
        view = SimpleNamespace(confidence=.6, box=(4, 4, 76, 76), source="town10hd")
        self.assertEqual(local_evidence(view, None, target), "review")
        fountain = Target("fountain", "round fountain", "喷泉", (), 30, False)
        self.assertEqual(local_evidence(view, None, fountain), "match")

    def test_box_only_specialist_uses_paired_depth_and_preserves_source(self):
        camera = {"camera_position": airsim.Vector3r(), "camera_orientation": airsim.Quaternionr()}
        depth = np.full((80, 80), 28.0, dtype=np.float32)
        frame = SimpleNamespace(image=np.zeros((80, 80, 3), np.uint8), started=monotonic(),
                                rgb=SimpleNamespace(**camera), depth=SimpleNamespace(
                                    width=80, height=80, image_data_float=depth.ravel(), **camera))
        box = [12, 12, 67, 67, .7, 0]
        detection = Detection(frame, [box], specialist_start=0)
        vision = Vision.__new__(Vision)
        vision.fov = 90
        vision.accept_candidate = lambda view, mask, _: view.source == "town10hd" and mask is None
        result = vision.locate(detection, detection.boxes, None)
        self.assertEqual((result.source, result.range_m), ("town10hd", 28.0))
        depth[:] = np.nan
        self.assertIsNone(vision.locate(detection, detection.boxes, None))

    def test_map_search_resolves_area_and_specific_names(self):
        cases = [
            ("找文澜广场里的圆形喷泉", "fountain", "T10-P10", "area_and_category"),
            ("找望潮栈桥入口", "pier", "T10-P21", "place_mention"),
            ("找 Ｐ１９ 的球场", "court", "T10-P19", "name_and_category"),
        ]
        for command, profile, expected, method in cases:
            with self.subTest(command=command):
                place, lookup = find_map_place(command, load_target(command, profile, 30), "Town10HD")
                self.assertEqual((place["id"], lookup["method"]), (expected, method))

    def test_cultural_center_aliases_keep_building_and_entrance_distinct(self):
        target = Target("other", "cultural center", "文化馆", (), 30, False)
        for instruction, expected in (("去文化馆", "T10-B07"), ("找文化中心", "T10-B07"),
                                      ("去澄湾文化馆正门", "T10-P11"), ("找文化馆过街点", "T10-P12")):
            with self.subTest(instruction=instruction):
                place, lookup = find_map_place(instruction, target, "Town10HD")
                self.assertEqual(lookup["status"], "matched")
                self.assertEqual(place["id"], expected)
        self.assertEqual(load_map_place("文化馆", "Town10HD")["id"], "T10-B07")

    def test_map_search_falls_back_for_ambiguous_or_unknown_targets(self):
        for name, prompt, status in (("广场", "plaza", "ambiguous"), ("消防栓", "fire hydrant", "no_match")):
            with self.subTest(name=name):
                target = Target("other", prompt, name, (), 30, False)
                place, lookup = find_map_place(f"找一个{name}", target, "Town10HD")
                self.assertIsNone(place)
                self.assertEqual(lookup["status"], status)

    def test_map_llm_corrects_typo_without_receiving_coordinates(self):
        target = Target("other", "cultural center", "文化管", (), 30, False)
        answer = {"place_id": "T10-B07", "mention": "文化管", "matched_label": "文化馆", "reason": "同音错字"}
        with patch("map_places.request", return_value=answer) as model:
            place, lookup = find_map_place("找文化管", target, "Town10HD", use_model=True)
            self.assertEqual((place["id"], lookup["method"], lookup["local_status"]),
                             ("T10-B07", "llm_fallback", "no_match"))
            message = model.call_args.args[1][-1]["content"]
            self.assertNotIn("carla_world_m", message)
            self.assertNotIn("image_px", message)

    def test_map_llm_keeps_normal_matches_local_and_respects_soccer_filter(self):
        culture = Target("other", "cultural center", "文化馆", (), 30, False)
        soccer = load_target("找足球场", "court", 30)
        with patch("map_places.request") as model:
            self.assertEqual(find_map_place("找文化馆", culture, "Town10HD", use_model=True)[0]["id"], "T10-B07")
            self.assertIsNone(find_map_place("找足球场", soccer, "Town10HD", use_model=True)[0])
            model.assert_not_called()

    def test_map_llm_rejects_unknown_id_ambiguity_and_timeout(self):
        target = Target("other", "plaza", "广场", (), 30, False)
        answers = [
            ({"place_id": "T10-UNKNOWN", "mention": "广场", "matched_label": "海鸣广场", "reason": "测试"}, "invalid_response"),
            ({"place_id": "T10-B07", "mention": "广场", "matched_label": "文化中心", "reason": "测试"}, "invalid_response"),
            ({"place_id": None, "reason": "有多个广场"}, "no_match"),
        ]
        for answer, expected in answers:
            with self.subTest(answer=answer), patch("map_places.request", return_value=answer):
                place, lookup = find_map_place("找一个广场", target, "Town10HD", use_model=True)
                self.assertIsNone(place)
                self.assertEqual((lookup["status"], lookup["model_lookup"]["status"]), ("ambiguous", expected))
        with patch("map_places.request", side_effect=RuntimeError("timeout")):
            place, lookup = find_map_place("找一个广场", target, "Town10HD", use_model=True)
            self.assertIsNone(place)
            self.assertEqual(lookup["model_lookup"]["status"], "unavailable")

    def test_mission_applies_automatic_match_and_can_disable_it(self):
        args = SimpleNamespace(instruction="找绿色球场", map_prior=None, no_map_prior=False, cloud_budget=0)
        target = load_target(args.instruction, "court", 30)
        flight = SimpleNamespace(map_name="Town10HD", origin=np.array([1.0, 2.0, 3.0]),
                                 flip_z=lambda point: point * [1, 1, -1])
        report = {}
        result = select_map_prior(args, target, flight, report)
        np.testing.assert_allclose(result, [-17.23, 107.73, 1.9])
        self.assertEqual(report["map_prior"]["id"], "T10-P19")
        args.no_map_prior = True
        report = {}
        self.assertIsNone(select_map_prior(args, target, flight, report))
        self.assertEqual(report, {"map_lookup": {"status": "disabled"}})

    def test_mapped_gate_mission_arrives_without_loading_a_detector(self):
        command = "前往文化馆大门，在距目标30米处悬停"
        target = Target("other", "main entrance", "文化馆大门", (), 30, False)
        position = np.zeros(3)
        speeds = []

        def move(waypoint, *, speed, yaw):
            nonlocal position
            speeds.append(speed)
            position = waypoint.copy()
            return position, None

        def settle():
            nonlocal position
            if len(speeds) == 2:
                position = position + [4.4, 0, 0]
            return position, .3

        flight = SimpleNamespace(map_name="Town10HD", origin=np.zeros(3), flip_z=lambda point: point * [1, 1, -1],
                                 acquire=lambda: setattr(flight, "in_control", True), position=lambda: position,
                                 clear=lambda *_: True, route=lambda point: [point], move=move,
                                 brake_and_settle=settle, hover=lambda: None, heading=lambda: 0, in_control=False)
        with (TemporaryDirectory(dir=RUNS) as directory,
              patch("open_mission.Flight", return_value=flight), patch("open_mission.load_target", return_value=target),
              patch("open_mission.load_detector") as detector):
            args = SimpleNamespace(instruction=command, run_dir=Path(directory), carla_port=2000, target=None,
                                   standoff=None, no_map_prior=False, map_prior=None, cloud_budget=0)
            self.assertEqual(run_open(args, None), 0)
            detector.assert_not_called()
            result = json.loads((args.run_dir / "result.json").read_text(encoding="utf-8"))
            self.assertEqual(result["map_prior"]["id"], "T10-P11")
            self.assertEqual((result["arrival_method"], result["final_map_distance_m"]), ("map_coordinates", 30))
            self.assertEqual(speeds, [6.0, 1.5, 1.0])
            self.assertNotIn("first_detection", result)

    def test_mapped_gate_does_not_use_a_building_as_the_entrance(self):
        gate = Target("other", "front gate", "大门", (), 30, False)
        self.assertFalse(is_map_destination(gate, load_map_place("B07", "Town10HD")))
        fountain = load_target("找圆形喷泉", "fountain", 30)
        self.assertFalse(is_map_destination(fountain, load_map_place("P10", "Town10HD")))

    def test_map_only_routes_a_trained_landmark_without_open_search(self):
        class MapFlight:
            map_name = "Town10HD"
            origin = np.zeros(3)
            flip_z = staticmethod(lambda point: point * [1, 1, -1])
            in_control = False
            position = lambda self: np.array([10.0, 20.0, -5.0])

        with (TemporaryDirectory(dir=RUNS) as directory,
              patch("open_mission.Flight", return_value=MapFlight()), patch("open_mission.load_target") as language,
              patch("open_mission.load_detector") as detector, patch("open_mission.plan_views") as grid,
              patch("open_mission.follow_map_destination") as direct):
            args = SimpleNamespace(instruction="前往文澜喷泉，在距目标25米处悬停", run_dir=Path(directory),
                                   carla_port=2000, standoff=None, no_map_prior=False, map_prior=None, cloud_budget=0)
            direct.side_effect = lambda _flight, _point, _place, _distance, report, *_: report.update(status="arrived")
            self.assertEqual(run_open(args, None, map_only=True), 0)
            self.assertEqual(direct.call_args.args[2]["id"], "T10-P10")
            self.assertEqual(direct.call_args.args[3], 25)
            for unused in (language, detector, grid):
                unused.assert_not_called()

    def test_map_only_stops_on_unresolved_place_before_connecting_to_drone(self):
        cases = (("去一个广场", "map_ambiguous"), ("找一处消防栓", "map_not_found"))
        for instruction, expected in cases:
            with (self.subTest(instruction=instruction), TemporaryDirectory(dir=RUNS) as directory,
                  patch("open_mission.Flight") as flight, patch("open_mission.plan_views") as grid):
                args = SimpleNamespace(instruction=instruction, run_dir=Path(directory), standoff=30,
                                       no_map_prior=False, map_prior=None, cloud_budget=0)
                self.assertEqual(run_open(args, None, map_only=True), 1)
                result = json.loads((args.run_dir / "result.json").read_text(encoding="utf-8"))
                self.assertEqual((result["mode"], result["status"]), ("map_only", expected))
                flight.assert_not_called()
                grid.assert_not_called()

    def test_map_only_standoff_parsing(self):
        self.assertEqual(map_standoff("文澜喷泉", None), 30)
        self.assertEqual(map_standoff("文澜喷泉，距离目标２５．５米悬停", None), 25.5)
        self.assertEqual(map_standoff("文澜喷泉，距离二十米", 20), 20)
        with self.assertRaises(NavigationStopped):
            map_standoff("文澜喷泉，距离2米处悬停", None)

    def test_map_destination_uses_side_hover_if_above_is_blocked(self):
        target = np.array([20.0, 25.0, 0.0])
        blocked = target + [0, 0, -30]
        flight = SimpleNamespace(position=lambda: np.zeros(3), route=lambda point: [point],
                                 clear=lambda a, b: not np.allclose((a + b) / 2, blocked))
        point, route = plan_map_destination(flight, target, 30, lambda: None)
        self.assertAlmostEqual(np.linalg.norm(point - target), 30)
        self.assertFalse(np.allclose(point, blocked))
        np.testing.assert_array_equal(route[-1], point)

    def test_map_place_prioritizes_nearest_view_and_scans_toward_it(self):
        mapped = np.array([45, 0, 3])
        near = np.array([42, 0, -30])
        far = np.array([2, 0, -30])
        visited = []
        directions = []

        def route(point):
            visited.append(point)
            return []

        view = SimpleNamespace(point=mapped)
        flight = SimpleNamespace(position=lambda: near if visited else far, route=route)
        vision = SimpleNamespace(show_live=lambda: None, aim=directions.append, confirm=lambda **_: view)
        report = {"observations": [], "travel": []}
        found = follow_plan(flight, vision, [far, near], report, lambda *_: None, None, map_point=mapped)
        self.assertIs(found, view)
        np.testing.assert_array_equal(visited[0], near)
        np.testing.assert_array_equal(directions[0], mapped - near)
        self.assertTrue(report["observations"][0]["map_prior_scan"])


if __name__ == "__main__":
    unittest.main()
