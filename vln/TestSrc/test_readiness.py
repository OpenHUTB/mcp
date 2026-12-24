"""Offline fault injection for the same checks used by the Web and MCP transports."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import airsim
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Main"))
import flight
import map_places
import readiness
import download_models


class ReadinessTests(unittest.TestCase):
    def test_catalog_rejects_invalid_coordinates(self):
        with TemporaryDirectory() as root:
            file = Path(root) / "Town10HD.json"
            data = json.loads(map_places.MAP_DATA.read_text(encoding="utf-8-sig"))
            data["places"][0]["position"]["carla_world_m"] = [1, 2]
            file.write_text(json.dumps(data), encoding="utf8")
            with patch.object(map_places, "MAP_DATA", file), self.assertRaises(ValueError):
                readiness.catalog()

    def test_visual_checks_pinned_models_without_download(self):
        with TemporaryDirectory() as root, patch.object(download_models, "urlopen") as network:
            folder = Path(root)
            (folder / "yoloe-26s-seg.pt").write_bytes(b"invalid")
            with self.assertRaisesRegex(RuntimeError, "yoloe-26s-seg"):
                readiness.verify_models(folder)
            network.assert_not_called()

    def test_world_and_vehicle_before_control(self):
        with (patch.object(flight.socket, "create_connection"),
              patch.object(flight.carla, "Client") as carla,
              patch.object(flight.airsim, "MultirotorClient") as air):
            world = carla.return_value.get_world.return_value
            world.get_map.return_value.name = "Carla/Maps/Town03"
            with self.assertRaisesRegex(RuntimeError, "Town03"):
                flight.Flight(2000, rpc_timeout=5)
            world.get_map.return_value.name = "Carla/Maps/Town10HD"
            world.get_settings.return_value.synchronous_mode = True
            with self.assertRaisesRegex(RuntimeError, "同步"):
                flight.Flight(2000, rpc_timeout=5)
            world.get_settings.return_value.synchronous_mode = False
            world.get_actors.return_value.filter.return_value = [Mock()]
            air.return_value.listVehicles.return_value = ["other"]
            with self.assertRaisesRegex(RuntimeError, "SimpleFlight"):
                flight.Flight(2000, rpc_timeout=5)
            air.return_value.armDisarm.assert_not_called()
            air.return_value.enableApiControl.assert_not_called()

    def test_camera_requires_rgb_and_depth_without_changing_pose(self):
        client = Mock()
        client.simGetCameraInfo.return_value.fov = 90
        rgb = SimpleNamespace(width=256, height=144)
        depth = SimpleNamespace(width=2, height=1, image_data_float=[1., 2.])
        client.simGetImages.return_value = [rgb, depth]
        with self.assertRaisesRegex(RuntimeError, "256"):
            readiness.camera_sample(client)
        rgb.width, rgb.height = readiness.RGB_SIZE
        rgb.image_data_uint8 = cv2.imencode(".png", np.zeros((960, 1280, 3), np.uint8))[1].tobytes()
        for invalid in ([2.], [float("nan"), 0.]):
            depth.image_data_float = invalid
            with self.assertRaisesRegex(RuntimeError, "深度"):
                readiness.camera_sample(client)
        depth.image_data_float = [2., 3.]
        self.assertIn("1280", readiness.camera_sample(client))
        requests = client.simGetImages.call_args.args[0]
        self.assertEqual([req.image_type for req in requests],
                         [airsim.ImageType.Scene, airsim.ImageType.DepthPerspective])
        client.simSetCameraPose.assert_not_called()
        client.takeoffAsync.assert_not_called()

    def test_map_only_does_not_need_models_or_camera(self):
        with (patch("flight.Flight", return_value=SimpleNamespace(origin=np.zeros(3))),
              patch.object(readiness, "camera_sample") as camera,
              patch.object(readiness, "verify_models") as models):
            checks = readiness.probe("map_only", "auto", True)
            self.assertTrue(all(row["ok"] for row in checks), checks)
            camera.assert_not_called()
            models.assert_not_called()
