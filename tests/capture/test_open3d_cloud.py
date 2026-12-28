"""Check the optional Open3D environment on a COPC plane crossing the crop."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools.capture.copc_export import export_copc
from tools.capture.laz_export import export_laz
from tools.capture.open3d_cloud import load_region


@unittest.skipUnless(importlib.util.find_spec("open3d"), "Open3D is optional in the capture environment")
class Open3DCloudTests(unittest.TestCase):
    def test_crop_uses_neighbors_outside_box(self):
        with tempfile.TemporaryDirectory() as directory:
            ply = Path(directory) / "source.ply"
            laz = ply.with_suffix(".laz")
            copc = ply.with_suffix(".copc.laz")
            # Only one return is strictly inside the requested box. Without
            # the halo there is no way to estimate its plane normal.
            with ply.open("w") as output:
                output.write("ply\nformat ascii 1.0\nelement vertex 25\n"
                             "property double x\nproperty double y\nproperty double z\n"
                             "property uchar reflectivity\nproperty uchar red\nproperty uchar green\n"
                             "property uchar blue\nproperty uchar has_color\nend_header\n")
                for y in range(-2, 3):
                    for z in range(-2, 3):
                        output.write(f"1 {y / 20} {z / 20} 130 0 255 0 1\n")
            export_laz(ply, laz)
            export_copc(laz, copc)
            cloud = load_region(copc, [.99, -.01, -.01, 1.01, .01, .01], normal_radius=.15)
            np.testing.assert_allclose(cloud.point.positions.numpy(), [[1., 0., 0.]])
            np.testing.assert_allclose(np.abs(cloud.point.normals.numpy()), [[1., 0., 0.]], atol=1e-6)
            np.testing.assert_allclose(cloud.point.colors.numpy(), [[0., 1., 0.]])
            self.assertEqual(cloud.point.intensity.numpy().tolist(), [[130]])
            self.assertEqual(cloud.point.has_color.numpy().tolist(), [[1]])
            self.assertEqual(cloud.point.color_source.numpy().tolist(), [[1]])
            empty = load_region(copc, [5] * 6, normal_radius=.1)
            self.assertEqual(len(empty.point.positions), 0)
