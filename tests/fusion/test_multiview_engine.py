"""Pruebas de RGB sin sensores ni datos de clientes."""
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import cv2
import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools/fusion"))
from multiview import colorize
from multiview.batches import cameras
from multiview.projection import Tiles, project


class MultiviewTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = folder = Path(tmp.name)
        self.src = folder/"in.laz"
        self.out = folder/"out.laz"
        self.pose = folder/"cameras.npz"
        self.npz = folder/"sample.npz"
        header = laspy.LasHeader(point_format=7, version="1.4")
        for field in ("has_color", "color_source", "semantic"):
            header.add_extra_dim(laspy.ExtraBytesParams(name=field, type="u1"))
        las = laspy.LasData(header)
        las.x = np.array([-1., 0., 1., 0., 4., -4., 5.])
        las.z = np.array([-4., -4., -4., 1., -12., -12., -4.])
        las.intensity = np.arange(7)
        las.semantic = np.arange(7)+2
        las.color_source = np.array([1, 2, 0, 0, 0, 2, 2], dtype=np.uint8)
        las.has_color = (las.color_source != 0).astype("u1")
        las.green = las.has_color.astype("u2")*2570
        las.write(self.src)
        self.meta = dict(width=320, height=240, intrinsics_row_major=[200., 0., 160., 0., 200., 120., 0., 0., 1.])
        for i in range(4):
            name = f"{i:08}.jpg"
            data = dict(self.meta, image=name, sequence=i)
            (folder/f"{i:08}.json").write_text(json.dumps(data))
            image = np.full((240, 320, 3), [17, 81, 160] if i != 3 else [220]*3, np.uint8)
            cv2.imwrite(str(folder/name), image)
        self.registry()

    def registry(self, seq=(0, 1, 2, 3)):
        np.savez(self.pose, seq=seq, M=np.tile(np.eye(4), (4, 1, 1)), valid=np.ones(4, bool),
                 session="test", excluded=[3])

    def run_export(self):
        return colorize(self.src, self.out, self.folder, self.pose, session_id="test",
                        workers=2, measurements=self.npz, work=self.folder)

    def test_derivative_protects_direct_colors_and_attributes(self):
        original = hashlib.sha256(self.src.read_bytes()).digest()
        stats = self.run_export()
        self.assertEqual([stats[k] for k in ("points", "before", "after", "recovered", "missing")],
                         [7, 4, 6, 2, 1])
        self.assertEqual(stats["extended_recovered"], 1)
        cloud = laspy.read(self.out)
        src = laspy.read(self.src)
        for name in ("X", "Y", "Z", "intensity", "semantic"):
            np.testing.assert_array_equal(cloud[name], src[name])
        np.testing.assert_array_equal(cloud.rgb_views, [0, 3, 3, 0, 3, 0, 0])
        np.testing.assert_array_equal(cloud.color_source, [1, 2, 2, 0, 2, 2, 2])
        for name in ("red", "green", "blue"):
            np.testing.assert_array_equal(cloud[name][[0, 5, 6]], src[name][[0, 5, 6]])
        with np.load(self.npz) as result:
            np.testing.assert_array_equal(result["ids"], [1, 2, 4])
            np.testing.assert_allclose(result["rgb"][0], [160, 81, 17], atol=2.)
        self.assertEqual(original, hashlib.sha256(self.src.read_bytes()).digest())
        with self.assertRaises(FileExistsError):
            self.run_export()

    def test_nearest_surface_blocks_hidden_points(self):
        tiles = Tiles(np.array([[0., 0, -2], [0., 0, -3], [0., 0., 1.]]))
        ids, *_ = project(tiles, np.eye(4), self.meta)
        np.testing.assert_array_equal(ids, [0])

    def test_no_single_camera_or_wrong_session(self):
        with self.assertRaises(ValueError):
            cameras(self.pose, "different")
        self.registry((0, 0, 0, 0))
        with self.assertRaises(ValueError):
            self.run_export()
        self.assertFalse(self.out.exists())

    def test_bad_jpeg_does_not_publish(self):
        (self.folder/"00000001.jpg").write_bytes(b"truncated")
        with self.assertRaises(ValueError):
            self.run_export()
        self.assertFalse(self.out.exists())
        self.assertFalse(self.npz.exists())
