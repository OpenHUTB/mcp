import json
import math
import os
import tempfile
import unittest
import zipfile

import cv2
import numpy as np

from src.bounding_box_export import (FrameImage, export_frame, export_live_snapshot,
                                     package_annotations, project_vehicle_boxes, validate_work_paths)
from src.bounding_box_mcp import call_tool


class V:
    def __init__(self, x, y, z): self.x, self.y, self.z = x, y, z
    def __add__(self, other): return V(self.x + other.x, self.y + other.y, self.z + other.z)


class T:
    def __init__(self, x=0, y=0, z=0): self.location, self._inverse = V(x, y, z), np.eye(4).tolist()
    def get_inverse_matrix(self): return self._inverse


class BB:
    def __init__(self, cx, cy, cz, ex, ey, ez): self.location, self.extent = V(cx, cy, cz), V(ex, ey, ez)
    def get_world_vertices(self, transform):
        c = transform.location + self.location
        return [V(c.x + sx * self.extent.x, c.y + sy * self.extent.y, c.z + sz * self.extent.z)
                for sx, sy, sz in [(-1,-1,-1), (-1,1,-1), (1,1,-1), (1,-1,-1), (-1,-1,1), (-1,1,1), (1,1,1), (1,-1,1)]]


class Actor:
    def __init__(self, ident, x, y=0, frame=7, type_id="vehicle.synthetic"):
        self.id, self.type_id, self.frame = ident, type_id, frame
        self.semantic_label, self._transform = "car", T(x, y, 0)
        self.bounding_box = BB(0, 0, 1, 1, 1, 1)
    def get_transform(self): return self._transform


class Camera:
    fov = 90
    id = 500
    def get_transform(self): return T()


class Sensor:
    id = 500


class CarlaImage:
    frame = 7
    width = 100
    height = 80
    fov = 90
    transform = T()
    raw_data = bytes(np.zeros((80, 100, 4), dtype=np.uint8))


def image(frame=7): return FrameImage(frame, 100, 80, np.zeros((80, 100, 4), dtype=np.uint8))


class BoundingBoxExportTests(unittest.TestCase):
    def test_near_plane_intersections_expand_the_visible_box(self):
        actor = Actor(1, 0.5, 0.13)
        actor.bounding_box = BB(0, 0, 0, 0.6, 0.03, 0.02)
        box = project_vehicle_boxes([actor], Camera(), image(), frame_id=7)["objects"][0]
        self.assertEqual(box["bbox_2d"], [55, 30, 99, 50])

    def test_camera_inside_box_does_not_generate_full_image_annotation(self):
        actor = Actor(1, 0)
        actor.bounding_box = BB(0, 0, 0, 1, 2, 2)
        box = project_vehicle_boxes([actor], Camera(), image(), frame_id=7)["objects"][0]
        self.assertNotEqual(box["status"], "ok")
        self.assertNotIn("bbox_2d", box)

    def test_projected_silhouette_misses_corner_even_when_its_aabb_overlaps(self):
        actor = Actor(1, 1)
        actor.bounding_box.get_world_vertices = lambda _: [
            V(1 + x, 1.1 + t + s, 1.0 - t + s)
            for x in (-0.02, 0.02) for t in (-0.21, 0.21) for s in (-0.025, 0.025)
        ]
        box = project_vehicle_boxes([actor], Camera(), image(), frame_id=7)["objects"][0]
        self.assertEqual(box["status"], "outside_image")

    def test_projection_with_camera_yaw_pitch_and_translation(self):
        # Camera yaw +90°, pitch -30°. The box center is 10 m straight ahead.
        camera_transform = T(2, -3, 6)
        c = math.sqrt(3) / 2
        camera_to_world = np.array([[0, -1, 0], [c, 0, 0.5], [-0.5, 0, c]])
        origin = np.array([2, -3, 6])
        inverse = np.eye(4)
        inverse[:3, :3] = camera_to_world.T
        inverse[:3, 3] = -camera_to_world.T @ origin
        camera_transform._inverse = inverse.tolist()
        camera = Camera()
        camera.get_transform = lambda: camera_transform
        actor = Actor(1, 10)
        actor.bounding_box.get_world_vertices = lambda _: [
            V(*(origin + camera_to_world @ (10 + x, y, z)))
            for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)
        ]
        box = project_vehicle_boxes([actor], camera, image(), frame_id=7)["objects"][0]
        self.assertEqual(box["bbox_2d"], [44, 34, 56, 46])
        np.testing.assert_allclose(box["center_camera"], [50, 40, 10])

    def test_projection_clips_and_skips_edge_cases(self):
        result = project_vehicle_boxes([Actor(1, 10, 0), Actor(2, -10), Actor(3, 10, 200), Actor(4, 10, frame=6), Actor(5, 10, type_id="walker.pedestrian.0001")], Camera(), image(), frame_id=7)
        by_id = {o["actor_id"]: o for o in result["objects"]}
        self.assertEqual(by_id[1]["status"], "ok")
        self.assertEqual(by_id[1]["bbox_2d"], [44, 29, 56, 40])
        self.assertEqual(by_id[2]["status"], "behind_camera")
        self.assertEqual(by_id[3]["status"], "outside_image")
        self.assertEqual(by_id[4]["status"], "stale_actor_frame")
        self.assertNotIn(5, by_id)

    def test_frame_mismatch_and_empty_scene(self):
        with self.assertRaises(ValueError): project_vehicle_boxes([], Camera(), image(8), frame_id=7)
        self.assertEqual(project_vehicle_boxes([], Camera(), image(), frame_id=7)["objects"], [])

    def test_tool_paths_cannot_escape_selected_work_directory(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError): validate_work_paths(d, os.path.join(d, "..", "outside.zip"))

    def test_overlapping_objects_are_retained_for_occlusion_review(self):
        result = project_vehicle_boxes([Actor(1, 10, 0), Actor(2, 11, 0)], Camera(), image(), frame_id=7)
        self.assertEqual({item["actor_id"] for item in result["objects"]}, {1, 2})
        self.assertTrue(all(item["status"] == "ok" for item in result["objects"]))

    def test_export_and_zip_keep_same_frame_pair(self):
        with tempfile.TemporaryDirectory() as d:
            result = export_frame(d, [Actor(1, 10)], Camera(), image(), frame_id=7)
            self.assertTrue(os.path.isfile(result["raw_png"]))
            self.assertTrue(os.path.isfile(result["preview_png"]))
            self.assertTrue(os.path.isfile(result["json"]))
            self.assertEqual(cv2.imdecode(np.fromfile(result["raw_png"], dtype=np.uint8), cv2.IMREAD_UNCHANGED).shape[2], 3)
            rendered = cv2.imdecode(np.fromfile(result["png"], dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            self.assertGreater(int(np.count_nonzero(rendered)), 0)
            with open(result["json"], encoding="utf-8") as h: self.assertEqual(json.load(h)["frame_id"], 7)
            with zipfile.ZipFile(package_annotations(d, os.path.join(d, "labels.zip"))) as h:
                self.assertEqual(set(h.namelist()), {"frame_00000007.rgb.png", "frame_00000007.json", "manifest.json"})
                manifest = json.loads(h.read("manifest.json"))
                self.assertEqual(manifest["training_image"], "raw RGB PNG")

    def test_protocol_marks_synthetic_source_and_excludes_preview_from_training_zip(self):
        with tempfile.TemporaryDirectory() as d:
            fixture = os.path.join(d, "fixture.json")
            corners = [[10 + sx, sy, 1 + sz] for sx, sy, sz in [(-1,-1,-1), (-1,1,-1), (1,1,-1), (1,-1,-1), (-1,-1,1), (-1,1,1), (1,1,1), (1,-1,1)]]
            data = {"fixture": "synthetic-bounding-box-v1", "frame_id": 7, "width": 100, "height": 80, "image_rgba": np.zeros((80, 100, 4), dtype=np.uint8).tolist(), "camera": {"fov": 90, "location": [0, 0, 0], "world_to_camera": np.eye(4).tolist()}, "actors": [{"id": 9, "frame_id": 7, "location": [0, 0, 0], "extent": [1, 1, 1], "vertices": corners}]}
            with open(fixture, "w", encoding="utf-8") as h: json.dump(data, h)
            from src.bounding_box_export import export_fixture_frame
            result = export_fixture_frame(d, fixture, frame_id=7)
            with open(result["json"], encoding="utf-8") as h:
                self.assertEqual(json.load(h)["source"]["synthetic"], True)
            with zipfile.ZipFile(package_annotations(d, os.path.join(d, "labels.zip"))) as h:
                self.assertNotIn("frame_00000007.preview.png", h.namelist())
                self.assertIn("synthetic-bounding-box-v1", json.loads(h.read("manifest.json"))["synthetic_sources"])

    def test_snapshot_image_and_actor_transforms_must_share_frame(self):
        class SnapshotActor:
            def __init__(self, ident, frame): self.id, self.frame = ident, frame
            def get_transform(self): return T(10)
        class Snapshot:
            frame = 7
            def __iter__(self): return iter([SnapshotActor(1, 7), SnapshotActor(500, 7)])
        class World:
            def get_snapshot(self): return Snapshot()
            class Actors(list):
                def filter(self, _pattern): return self
            def get_actors(self): return self.Actors([Actor(1, 10)])
        with tempfile.TemporaryDirectory() as d:
            result = export_live_snapshot(World(), Sensor(), CarlaImage(), d)
            self.assertEqual(result["synchronization"]["world_snapshot"], 7)
            bad_image = CarlaImage()
            bad_image.frame = 8
            with self.assertRaises(ValueError): export_live_snapshot(World(), Sensor(), bad_image, d)

    def test_live_snapshot_empty_vehicles_and_missing_camera_snapshot(self):
        class SnapshotItem:
            def __init__(self, ident): self.id = ident
            def get_transform(self): return T(10)
        class Snapshot:
            frame = 7
            def __init__(self, ids): self.items = [SnapshotItem(i) for i in ids]
            def __iter__(self): return iter(self.items)
        class Actors(list):
            def filter(self, _pattern): return self
        class World:
            def __init__(self, ids, vehicles): self.snap = Snapshot(ids); self.vehicles = Actors(vehicles)
            def get_snapshot(self): return self.snap
            def get_actors(self): return self.vehicles
        with tempfile.TemporaryDirectory() as d:
            result = export_live_snapshot(World([500], []), Sensor(), CarlaImage(), d)
            with open(result["json"], encoding="utf-8") as f:
                self.assertEqual(json.load(f)["objects"], [])
            with self.assertRaisesRegex(ValueError, "camera snapshot missing"):
                export_live_snapshot(World([1], [Actor(1, 10)]), Sensor(), CarlaImage(), d)

    def test_live_snapshot_keeps_valid_vehicles_when_actor_set_changes(self):
        class Snapshot:
            frame = 7

            def __iter__(self):
                class Entry:
                    def __init__(self, ident): self.id = ident
                    def get_transform(self): return T(10)
                return iter([Entry(i) for i in (500, 1, 2, 3)])

        class InvalidVehicle(Actor):
            @property
            def bounding_box(self):
                raise RuntimeError("actor destroyed during read")

            @bounding_box.setter
            def bounding_box(self, value):
                pass

        class Actors(list):
            def filter(self, _pattern): return self

        class World:
            def get_actors(self):
                return Actors([Actor(1, -90), InvalidVehicle(2, 10), Actor(4, 10)])

        with tempfile.TemporaryDirectory() as d:
            result = export_live_snapshot(World(), Sensor(), CarlaImage(), d, snapshot=Snapshot())
        self.assertEqual([(obj["actor_id"], obj["status"]) for obj in result["objects"]], [(1, "ok")])
        self.assertEqual(
            {row["actor_id"]: row["reason"] for row in result["skipped_actors"]},
            {2: "actor_unavailable", 3: "actor_unavailable", 4: "not_in_snapshot"},
        )

    def test_explicit_fixture_and_mock_mcp_call(self):
        with tempfile.TemporaryDirectory() as d:
            fixture = os.path.join(d, "fixture.json")
            corners = [[10 + sx, sy, 1 + sz] for sx, sy, sz in [(-1,-1,-1), (-1,1,-1), (1,1,-1), (1,-1,-1), (-1,-1,1), (-1,1,1), (1,1,1), (1,-1,1)]]
            data = {"fixture": "synthetic-bounding-box-v1", "frame_id": 7, "width": 100, "height": 80, "image_rgba": np.zeros((80, 100, 4), dtype=np.uint8).tolist(), "camera": {"fov": 90, "location": [0, 0, 0], "world_to_camera": np.eye(4).tolist()}, "actors": [{"id": 9, "frame_id": 7, "location": [0, 0, 0], "extent": [1, 1, 1], "vertices": corners}]}
            with open(fixture, "w", encoding="utf-8") as h: json.dump(data, h)
            response = call_tool("export_vehicle_bbox_frame", {"out_dir": d, "fixture_path": fixture, "frame_id": 7})
            self.assertTrue(response["success"])
            self.assertEqual(response["data"]["objects"][0]["actor_id"], 9)
            self.assertFalse(call_tool("not_a_tool", {})["success"])


if __name__ == "__main__": unittest.main()
