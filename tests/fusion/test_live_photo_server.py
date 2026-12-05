import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "fusion"))
from live_photo_server import capture_viewer


class LivePhotoServerTest(unittest.TestCase):
    def test_publication_and_two_independent_readers(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work) / "sectores-foto"
            info = {}
            with capture_viewer(root, "sesion-1", "127.0.0.1", ["127.0.0.1"], info.update, port=0):
                self.assertTrue(info["available"], info)
                base = info["urls"][0]
                def get(path):
                    with urlopen(base + path, timeout=2) as response:
                        return response.read()
                self.assertEqual(json.loads(get("status.json")), {"session":"sesion-1", "sector":0, "views":0})
                sector = root / "sector-1"
                sector.mkdir(parents=True)
                (sector / "sector.obj").write_text("g foto123\n")
                (sector / "123.tga").write_bytes(b"first photo")
                (root / "status.json").write_text('{"sector":1,"views":1}')
                with ThreadPoolExecutor(max_workers=2) as pool:
                    data = list(pool.map(get, ["sector-1/sector.obj?v=1", "sector-1/123.tga?s=sesion-1"]))
                self.assertEqual(data, [b"g foto123\n", b"first photo"])
                (sector / "sector.obj").write_text("g foto456\n")
                (root / "status.json").write_text('{"sector":1,"views":2}')
                self.assertEqual(json.loads(get("status.json"))["views"], 2)
                self.assertEqual(get("sector-1/sector.obj?v=2"), b"g foto456\n")
                (sector / "456.tga").symlink_to(root / "status.json")
                for path in ("sector-1/123.tga?s=otra", "sector-1/456.tga", "lidar/raw/events.atlas"):
                    with self.assertRaises(HTTPError) as denied:
                        get(path)
                    self.assertEqual(denied.exception.code, 404)
                    denied.exception.close()
            with capture_viewer(root, "sesion-2", "127.0.0.1", [], info.update, port=info["port"]):
                self.assertTrue(info["available"])


if __name__ == "__main__":
    unittest.main()
