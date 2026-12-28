import queue
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from src.live_bbox_capture import capture_live_vehicle_bbox_frame, capture_matching_frame


class Snapshot:
    def __init__(self, frame): self.frame = frame


class World:
    def __init__(self, frames): self.frames = iter(frames)
    def tick(self): return next(self.frames)
    def get_snapshot(self): return Snapshot(self._last)


class CaptureWorld(World):
    def tick(self):
        self._last = next(self.frames)
        return self._last


class Image:
    def __init__(self, frame): self.frame = frame


class LiveCaptureTests(unittest.TestCase):
    def test_mcp_allocates_a_new_directory_under_server_work_root(self):
        with tempfile.TemporaryDirectory() as temp:
            work = Path(temp).resolve() / "work"
            with patch("src.live_bbox_capture.MCP_WORK_ROOT", work), patch(
                "src.live_bbox_capture.capture_live_frame", return_value={"runtime_source": True}
            ) as capture:
                for path in ("../outside", str(work.parent / "outside"), "."):
                    with self.subTest(path=path), self.assertRaisesRegex(ValueError, "llm/work"):
                        capture_live_vehicle_bbox_frame(path)
                self.assertFalse(work.exists())
                self.assertEqual(capture_live_vehicle_bbox_frame("trial"), {"runtime_source": True})
                capture.assert_called_once_with(out_dir=str(work / "trial"))
                with self.assertRaises(FileExistsError):
                    capture_live_vehicle_bbox_frame("trial")
                self.assertEqual(capture.call_count, 1)

    def test_gpu_delayed_image_matches_cached_snapshot_by_frame(self):
        world = CaptureWorld([1, 2])
        images = queue.Queue()
        images.put(Image(1))
        snapshot, image = capture_matching_frame(world, images, max_ticks=2, wait_per_tick=0.01)
        self.assertEqual(snapshot.frame, image.frame)
        self.assertEqual(snapshot.frame, 1)

    def test_unmatched_gpu_frames_fail_after_bounded_ticks(self):
        world = CaptureWorld([1, 2])
        images = queue.Queue()
        images.put(Image(99))
        with self.assertRaisesRegex(RuntimeError, "有限同步 tick"):
            capture_matching_frame(world, images, max_ticks=2, wait_per_tick=0.01)


if __name__ == "__main__": unittest.main()
