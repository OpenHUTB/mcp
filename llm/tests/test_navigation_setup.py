"""Offline coverage for the capability picker and its local user guide."""
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from urllib.parse import unquote

from fastapi import HTTPException
from lxml import html

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src import vln_bridge as bridge, vln_manual as manual, vln_setup as setup


class DeviceTests(unittest.TestCase):
    def test_gpu_preflight(self):
        for line, compatible in ((b"CUDA Version: 12.7", False), (b"CUDA Version: 12.8", True),
                                 (b"CUDA UMD Version: 13.5", True), (b"CUDA Version: N/A", False)):
            with self.subTest(line=line), patch.object(subprocess, "check_output",
                                                      side_effect=[b"NVIDIA GPU", line]):
                self.assertEqual(setup.device_info(), ("NVIDIA GPU", compatible))

    def test_no_device_or_timeout(self):
        for exc in (FileNotFoundError(), subprocess.TimeoutExpired("nvidia-smi", 4)):
            with patch.object(subprocess, "check_output", side_effect=exc):
                self.assertEqual(setup.device_info(), ("", False))

    def test_missing_interpreter_and_upgrade(self):
        with TemporaryDirectory() as tmp, patch.object(setup, "VLN", Path(tmp)), \
                patch.object(setup, "device_info", return_value=("NVIDIA GPU", True)):
            folder = Path(tmp) / ".venv"
            (folder / "Scripts").mkdir(parents=True)
            (folder / "vln-install.json").write_text(json.dumps({"profile": "map"}))
            self.assertIsNone(setup.snapshot()["installed"])
            (folder / "Scripts/python.exe").touch()
            info = setup.snapshot()
            self.assertEqual(info["installed"], "map")
            self.assertEqual(info["recommended"], "gpu")

    def test_polling_does_not_reprobe_devices(self):
        with patch.dict(setup._JOB, state="running", action="cpu", stage=1), \
                patch.object(setup, "device_info", side_effect=AssertionError):
            self.assertEqual(setup.snapshot()["stage"], 1)


class ManualTests(unittest.TestCase):
    def test_guide_and_sections(self):
        doc = html.fromstring(manual.manual().body.decode())
        ids = doc.xpath("//*[@id]/@id")
        for section in ("选择计算设备", "检查飞行环境", "常见问题"):
            self.assertIn(section, ids)
        self.assertIn("智能视觉导航", doc.text_content())
        self.assertTrue(doc.xpath("//img"))
        for src in doc.xpath("//img/@src"):
            name = unquote(src.rsplit("/", 1)[-1])
            self.assertTrue(Path(manual.manual_asset(name).path).is_file())
        for page in manual.PAGES:
            rendered = html.fromstring(manual.manual(page).body.decode())
            self.assertFalse(rendered.xpath("//script|//iframe"))
            self.assertFalse(rendered.xpath("//img[not(@src)]"))

    def test_only_known_public_assets(self):
        for func in (bridge.installer_asset, manual.manual_asset, manual.manual):
            for name in ("../.env", "main_ai.py", "unknown", "download_models.py"):
                with self.assertRaises(HTTPException) as error:
                    func(name)
                self.assertEqual(error.exception.status_code, 404)
        for filename in ("vln_installer.js", "vln_installer.css"):
            self.assertTrue(bridge.installer_asset(filename).path.is_file())


if __name__ == "__main__":
    unittest.main()
