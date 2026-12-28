"""Installer tests use temporary paths and do not invoke pip, Git or a simulator."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import install
import vision_wheel


class InstallerTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.marker = self.root / "vln-install.json"
        self.args = argparse.Namespace(check=False, repair=False, profile=None,
                                       torch_index_url=None, skip_models=False)

    def profile(self, **packages):
        return install.select_profile(self.args, self.marker, packages)

    def test_cpu_default_and_legacy_skip(self):
        self.assertEqual(self.profile(), ("cpu", False))
        self.args.skip_models = True
        self.assertEqual(self.profile(), ("cpu", True))

    def test_repair_remembers_missing_packages(self):
        self.args.repair = True
        self.marker.write_text(json.dumps({"profile": "gpu"}))
        self.assertEqual(self.profile(), ("gpu", False))
        self.marker.write_text(json.dumps({"profile": "map"}))
        self.assertEqual(self.profile(), ("map", False))
        self.args.profile = "cpu"
        self.assertEqual(self.profile(), ("cpu", False))

    def test_legacy_profile_and_custom_index(self):
        self.args.check = True
        self.assertEqual(self.profile(torch="2.8.0+cu128"), ("gpu", False))
        self.assertEqual(self.profile(torch="2.14.1"), ("cpu", False))
        self.assertEqual(self.profile(), ("map", False))
        self.args.check, self.args.repair = False, True
        self.marker.write_text(json.dumps({"profile": "gpu", "custom_index": True}))
        with self.assertRaisesRegex(ValueError, "torch-index-url"):
            self.profile()
        self.args.torch_index_url = "https://download.pytorch.org/whl/cu128"
        self.assertEqual(self.profile(), ("gpu", False))

    def test_refuse_to_modify_web_or_unmanaged_directory(self):
        with patch.object(install, "run") as run:
            for folder in [(install.ROOT.parent / ".venv").resolve(), self.root]:
                (self.root / "keep").touch()
                with self.assertRaises(ValueError):
                    install.ensure_worker(folder, False)
            run.assert_not_called()

    def test_map_no_vision_install(self):
        with (patch.object(install, "run") as run, patch.object(install, "installed", return_value={}),
              patch.object(vision_wheel, "build") as build):
            install.install_packages("python", "hutb.whl", "map", None, False)
            build.assert_not_called()
            for cmd in run.call_args_list:
                self.assertNotIn("torch", str(cmd))
            self.assertIn("requirements-map.txt", run.call_args.args)
            self.assertIn("hutb.whl", run.call_args.args)
            requirements = (install.ROOT / "requirements-map.txt").read_text()
            for name in ["torch", "clip", "ultralytics", "opencv-python"]:
                self.assertNotIn(name, requirements)

    def test_cv_migration_only_uninstalls_conflicting_packages(self):
        old = {"opencv-python": "4", "opencv-contrib-python": "4", "ultralytics": "8.4.115"}
        with (patch.object(install, "run") as run, patch.object(install, "installed", return_value=old),
              patch.object(vision_wheel, "build", return_value="local.whl")):
            install.install_packages("python", "hutb.whl", "gpu", None, True)
            calls = [c.args for c in run.call_args_list]
            self.assertEqual([args[-1] for args in calls if "uninstall" in args], ["opencv-python"])
            self.assertIn(install.CONTRIB, calls[-2])
            self.assertIn("local.whl", calls[-1])
            self.assertTrue(any(install.CUDA_INDEX in args for args in calls))

    def test_metadata_preserves_constraints(self):
        data = b"Version: 8.4.115\nRequires-Dist: opencv-python!=4.13.0.90,>=4.6.0\n"
        changed = vision_wheel.update_metadata(data)
        self.assertIn(b"opencv-contrib-python!=4.13.0.90,>=4.6.0", changed)
        self.assertIn(vision_wheel.LOCAL.encode(), changed)
        with self.assertRaises(ValueError):
            vision_wheel.update_metadata(b"Version: 8.4.115\n")

    def test_ambiguous_client_is_rejected(self):
        dist = self.root / "PythonAPI/carla/dist"
        dist.mkdir(parents=True)
        with self.assertRaises(ValueError):
            install.wheel(self.root)
        for v in ("1", "2"):
            (dist / f"hutb-{v}-cp310-cp310-win_amd64.whl").touch()
        with self.assertRaises(ValueError):
            install.wheel(self.root)
