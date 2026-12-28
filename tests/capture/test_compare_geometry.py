"""Check geometry comparison against small clouds with known distances."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/capture"))
import compare_geometry as geometry


class CompareGeometryTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.base = Path(root.name) / "base.laz"
        self.dense = Path(root.name) / "dense.laz"
        self.uniform = Path(root.name) / "uniform.laz"

    def write(self, path, xyz, scale=.001):
        header = laspy.LasHeader(point_format=7, version="1.4")
        header.scales = np.full(3, scale)
        cloud = laspy.LasData(header)
        cloud.xyz = np.asarray(xyz, dtype=float)
        cloud.write(path)

    def test_cli_synthetic_finite_surfaces_and_aggregate(self):
        base = [[-4., 0., 0.], [2.1, -1., 0.]]
        # One sample near the obstacle and one beyond two room faces.
        added = [[2.09, -1., 0.], [6.03, 4.04, 1.]]
        self.write(self.base, base)
        self.write(self.dense, base + added)
        result = subprocess.run([sys.executable, geometry.__file__, self.base, self.dense,
                                 "--synthetic-room"], check=True, text=True, capture_output=True)
        report = json.loads(result.stdout)
        self.assertNotIn("plane_consistency", report)
        errors = report["surface_error"]
        coverage = report["visible_coverage"]
        self.assertEqual(coverage["base"]["count"], geometry.QUERY_LIMIT)
        self.assertLessEqual(coverage["dense"]["rmse_m"], coverage["base"]["rmse_m"])
        self.assertAlmostEqual(errors["base"]["rmse_m"], 0)
        self.assertEqual(errors["added"]["count"], 2)
        self.assertAlmostEqual(errors["added"]["max_m"], .05)
        self.assertAlmostEqual(errors["added"]["rmse_m"], np.sqrt(.0026 / 2))
        self.assertAlmostEqual(errors["dense"]["rmse_m"], np.sqrt(.0026 / 4))

    def test_occupancy_and_nearest_include_coincident_returns(self):
        base = [[x, 0., 0.] for x in (-.025, -.001, 0., .025)]
        self.write(self.base, base)
        self.write(self.dense, base + [[0., 0., 0.], [.05, 0., 0.]])
        report = geometry.compare(self.base, self.dense)
        self.assertEqual(report["base"]["occupied_voxels_25mm"], 3)
        self.assertEqual(report["base"]["occupied_voxels_12_5mm"], 4)
        self.assertEqual(report["new_occupied_voxels_12_5mm"], 1)
        self.assertEqual(report["new_occupied_voxels_25mm"], 1)
        self.assertEqual(report["added_points"], 2)
        self.assertAlmostEqual(report["base"]["nearest_neighbor"]["median_m"], .0125)
        self.assertAlmostEqual(report["dense"]["nearest_neighbor"]["median_m"], .0125)
        self.assertEqual(report["plane_consistency"]["added"]["count"], 0)

    def test_uniform_cli_shared_and_exclusive_cells_with_interleaved_additions(self):
        def xyz(mm):
            return [[x / 1000., 0., 0.] for x in mm]

        self.write(self.base, xyz([0, -25]))
        # Repeated returns and equal cells need not occur at matching positions.
        self.write(self.dense, xyz([0, -25, 25, 13, 50, -12, 26, 13]))
        self.write(self.uniform, xyz([0, -25, 75, 27, -13, 75]))
        result = subprocess.run([sys.executable, geometry.__file__, self.base, self.dense,
                                 "--uniform", self.uniform], check=True, text=True, capture_output=True)
        report = json.loads(result.stdout)
        self.assertEqual(report["uniform"]["points"], 6)
        self.assertEqual(report["uniform"]["added_points"], 4)
        self.assertEqual(report["uniform"]["new_occupied_voxels_25mm"], 2)
        self.assertEqual(report["new_occupied_voxels_25mm"], 2)
        self.assertEqual(report["uniform"]["new_occupied_voxels_12_5mm"], 2)
        self.assertEqual(report["new_occupied_voxels_12_5mm"], 4)
        self.assertEqual(report["dense_only_voxels_25mm"], 1)
        self.assertEqual(report["dense_only_voxels_12_5mm"], 3)
        for suffix in ("25mm", "12_5mm"):
            self.assertEqual(report[f"shared_new_voxels_{suffix}"], 1)
            self.assertEqual(report[f"uniform_only_voxels_{suffix}"], 1)

    def test_submillimetre_boundary_and_large_signed_mm_coordinates(self):
        mm = np.array([-2147483648, -26, -25, -13, -12, -1, 0, 12, 13, 24, 25, 2147483647])
        points = np.column_stack((mm, np.zeros((len(mm), 2)))) / 1000.
        keys = geometry._occupied(points, 2).view(np.int64).reshape(-1, 3)
        np.testing.assert_array_equal(np.sort(keys[:, 0]), np.unique(mm.astype(np.int64) * 2 // 25))

        self.write(self.base, [[x, 0., 0.] for x in (-.0126, -.0125, -.0001, 0., .0124, .0125,
                                                      .0249, .025)], scale=.0001)
        report = geometry.compare(self.base, self.base, uniform=self.base)
        self.assertEqual(report["base"]["occupied_voxels_25mm"], 3)
        self.assertEqual(report["base"]["occupied_voxels_12_5mm"], 5)
        self.assertEqual(report["shared_new_voxels_12_5mm"], 0)
        self.assertEqual(report["dense_only_voxels_12_5mm"], 0)

    def test_reject_uniform_with_mismatched_prefix(self):
        self.write(self.base, [[1., 0., 0.], [2., 0., 0.]])
        self.write(self.uniform, [[2., 0., 0.], [1., 0., 0.]])
        with self.assertRaisesRegex(ValueError, "uniforme"):
            geometry.compare(self.base, self.base, uniform=self.uniform)

    def test_fixed_planes_detect_offset_and_report_unsupported_queries(self):
        base = [[.04 * x, .04 * y, 1.] for x in range(20) for y in range(20)]
        self.write(self.base, base)
        self.write(self.dense, base + [[.4, .4, 1.01], [.3, .2, 1.01], [10., 10., 10.]])
        report = geometry.compare(self.base, self.dense)
        self.assertNotIn("surface_error", report)
        self.assertEqual(report, geometry.compare(self.base, self.dense))
        planes = report["plane_consistency"]
        self.assertEqual(planes["training_points"], 280)
        self.assertEqual(planes["base_holdout"]["queries"], 120)
        self.assertAlmostEqual(planes["base_holdout"]["rmse_m"], 0.)
        self.assertEqual(planes["added"]["queries"], 3)
        self.assertEqual(planes["added"]["count"], 2)
        self.assertAlmostEqual(planes["added"]["rmse_m"], .01)

    def test_no_additions_and_wrong_prefix(self):
        self.write(self.base, [[0., 0., 0.]])
        report = geometry.compare(self.base, self.base, synthetic_room=True)
        self.assertEqual(report["added_points"], 0)
        self.assertIsNone(report["surface_error"]["added"]["rmse_m"])
        self.assertIsNone(report["base"]["nearest_neighbor"]["median_m"])
        self.write(self.dense, [[.001, 0., 0.], [0., 0., 0.]])
        with self.assertRaisesRegex(ValueError, "mismo orden"):
            geometry.compare(self.base, self.dense)


if __name__ == "__main__":
    unittest.main()
