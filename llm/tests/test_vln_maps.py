"""Map preview must stay optional and never require a real download in CI."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from io import BytesIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src import vln_maps as maps


class MapTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.original = self.folder / "map.png"
        self.cache = self.folder / "cache" / "map.png"
        self.content = b"valid"
        change = patch.dict(maps.IMAGES, places=("map.png", 5, sha256(self.content).hexdigest()))
        change.start()
        self.addCleanup(change.stop)
        delay = patch.object(maps, "sleep")
        delay.start()
        self.addCleanup(delay.stop)

    def resolve(self):
        return maps.resolve("places", self.folder, self.folder / "legacy")

    def test_existing_original_requires_no_network(self):
        self.original.write_bytes(self.content)
        with patch.object(maps, "urlopen", side_effect=AssertionError):
            self.assertEqual(self.resolve(), self.original)
            self.original.rename(self.folder / "backup.png")
            (self.folder / "legacy").mkdir()
            source = self.folder / "legacy/map.png"
            source.write_bytes(self.content)
            self.assertEqual(self.resolve(), source)

    def test_concurrent_cache_repair_preserves_local_original(self):
        self.original.write_bytes(b"other")
        self.cache.parent.mkdir()
        self.cache.write_bytes(b"wrong")
        with patch.object(maps, "urlopen", return_value=BytesIO(self.content)) as fetch:
            with ThreadPoolExecutor(4) as pool:
                paths = list(pool.map(lambda _: self.resolve(), range(4)))
            self.assertEqual(paths, [self.cache] * 4)
            fetch.assert_called_once()
        self.assertEqual(self.original.read_bytes(), b"other")
        self.assertEqual(self.cache.read_bytes(), self.content)

    def test_bad_downloads_never_published(self):
        for data in (b"ab", b"wrong", b"too long"):
            with self.subTest(data=data), patch.object(maps, "urlopen", side_effect=lambda *a, **kw: BytesIO(data)):
                with self.assertRaises(OSError):
                    self.resolve()
                self.assertEqual(list(self.cache.parent.iterdir()), [])

    def test_resume_or_restart_after_interruption(self):
        for partial in (True, False):
            response = BytesIO(self.content[2:] if partial else self.content)
            response.status = 206 if partial else 200
            response.headers = {"Content-Range": "bytes 2-4/5"}
            with patch.object(maps, "urlopen", side_effect=[BytesIO(b"va"), response]) as fetch:
                self.assertEqual(self.resolve().read_bytes(), self.content)
                self.assertEqual(fetch.call_args.args[0].get_header("Range"), "bytes=2-")
                self.cache.unlink()

    def test_invalid_range_is_discarded(self):
        response = BytesIO(self.content[2:])
        response.status = 206
        response.headers = {"Content-Range": "bytes 1-3/5"}
        with patch.object(maps, "urlopen", side_effect=[BytesIO(b"va"), response]):
            with self.assertRaises(OSError):
                self.resolve()
        self.assertEqual(list(self.cache.parent.iterdir()), [])

    def test_offline_failure_leaves_no_partial_files(self):
        with patch.object(maps, "urlopen", side_effect=TimeoutError) as fetch:
            with self.assertRaises(OSError):
                self.resolve()
        self.assertEqual(fetch.call_count, 3)
        self.assertEqual(list(self.cache.parent.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
