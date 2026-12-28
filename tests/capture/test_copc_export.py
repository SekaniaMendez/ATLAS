"""Check indexed, sequential and regional access to the same ATLAS records."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/capture"))
import copc_export


def records(points):
    """Compare every byte, including duplicates, after the octree permutation."""
    return np.sort(points.array.view(np.dtype(f"V{points.array.itemsize}")))


@unittest.skipUnless(laspy.LazBackend.Lazrs.is_available(), "COPC requiere lazrs")
class CopcExportTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.source = root / "mediciones.laz"
        self.output = root / "mediciones.copc.laz"

    def cloud(self, xyz):
        header = laspy.LasHeader(point_format=7, version="1.4")
        header.scales = np.full(3, 0.001)
        header.global_encoding.synthetic_return_numbers = True
        header.global_encoding.wkt = True
        header.add_extra_dims([laspy.ExtraBytesParams(name=field, type=np.uint8)
                               for field in ("has_color", "color_source")])
        cloud = laspy.LasData(header)
        cloud.X, cloud.Y, cloud.Z = np.asarray(xyz).T
        indices = np.arange(len(xyz))
        cloud.intensity = indices % 256
        cloud["color_source"] = indices % 3
        cloud["has_color"] = (indices % 3 != 0).astype(np.uint8)
        for i, key in enumerate(("red", "green", "blue")):
            cloud[key] = ((indices + i) % 256) * 257 * cloud["has_color"]
        cloud.return_number[:] = 1
        cloud.number_of_returns[:] = 1
        cloud.write(self.source)
        return cloud

    def test_hierarchy_full_detail_subset_and_coarse_level(self):
        # Several returns per root cell, including an exact duplicate.
        xyz = np.random.default_rng(0).integers(-5000, 5001, size=(20_000, 3))
        xyz[:, 2] = 0
        xyz[768] = xyz[0]
        cloud = self.cloud(xyz)
        original = self.source.read_bytes()
        report = copc_export.export_copc(self.source, self.output)
        self.assertEqual(self.source.read_bytes(), original)
        self.assertEqual(report["points"], len(xyz))
        self.assertEqual(report["bytes"], self.output.stat().st_size)
        self.assertGreater(report["levels"], 1)
        with laspy.CopcReader.open(self.output) as reader:
            self.assertEqual(len(reader.root_page.entries), report["nodes"])
            self.assertTrue(reader.header.global_encoding.synthetic_return_numbers)
            self.assertEqual(reader.header.point_format, cloud.header.point_format)
            np.testing.assert_equal(reader.header.scales, cloud.header.scales)
            np.testing.assert_equal(reader.header.offsets, cloud.header.offsets)
            root = reader.query(level=0)
            self.assertGreater(len(root), 0)
            self.assertLess(len(root), len(xyz))
        full = copc_export.query_copc(self.output)
        np.testing.assert_equal(records(full), records(cloud.points))
        for backend in laspy.LazBackend.detect_available():
            with self.subTest(backend=backend):
                sequential = laspy.read(self.output, laz_backend=backend)
                np.testing.assert_equal(records(sequential.points), records(full))
        coarse = copc_export.query_copc(self.output, resolution=100)
        np.testing.assert_equal(records(coarse), records(root))
        bounds = (-1, -2, -1, 1, 2, 1)
        for resolution, expected in [(None, cloud.points), (100, root)]:
            subset = copc_export.query_copc(self.output, bounds=bounds, resolution=resolution)
            mask = (np.abs(expected.X) <= 1000) & (np.abs(expected.Y) <= 2000)
            self.assertGreater(len(subset), 0)
            np.testing.assert_equal(records(subset), records(expected[mask]))
        # The entire plane coincides with the root split in Z.
        plane = copc_export.query_copc(self.output, bounds=(-5, -5, 0, 5, 5, 0))
        np.testing.assert_equal(records(plane), records(cloud.points))

    @patch.object(copc_export, "_LEAF_POINTS", 8)
    def test_priority_subcells_preserve_general_coverage_and_all_records(self):
        # Root cube 6.4 m, cells 100 mm, adaptive subcells 50 mm. The second
        # 100 mm cell contains plenty of returns but has no priority.
        x = [10, 20, 65, 70, 90, 90, 110, 165, 170, 180, -3199, 3199]
        cloud = self.cloud([[value, 0, 0] for value in x])
        ranks = np.array([0, 2, 1, 2, 2, 2, 0, 0, 0, 0, 0, 0], dtype=np.uint8)
        uniform = self.source.parent / "uniform.copc.laz"
        baseline = copc_export.export_copc(self.source, uniform)
        self.assertNotIn("extra_promotions", baseline)
        report = copc_export.export_copc(self.source, self.output, adaptive=True, priority=ranks)
        self.assertEqual(report["extra_promotions"], 1)
        standard = copc_export.query_copc(uniform, resolution=.11)
        root = copc_export.query_copc(self.output, resolution=.11)
        # The general sample at x=10 already covers the first half. In the
        # other half x=70 wins over x=65 by priority and over x=90 by order.
        np.testing.assert_equal(records(standard), records(cloud.points[[0, 6, 10, 11]]))
        np.testing.assert_equal(records(root), records(cloud.points[[0, 3, 6, 10, 11]]))
        local = copc_export.query_copc(self.output, bounds=[0, 0, 0, .099, 0, 0])
        np.testing.assert_equal(records(local), records(cloud.points[:6]))
        np.testing.assert_equal(records(copc_export.query_copc(self.output)), records(cloud.points))
        np.testing.assert_equal(records(laspy.read(self.output).points), records(cloud.points))

    def test_priority_validation_and_leaf_noop(self):
        cloud = self.cloud([[-1, 0, 0], [1, 0, 0]])
        for ranks in ([0], [-1, 0], [1, 3], [.2, .1], [[1, 0]]):
            with self.subTest(ranks=ranks), self.assertRaisesRegex(ValueError, "prioridad"):
                copc_export.export_copc(self.source, self.output, priority=ranks)
            self.assertFalse(self.output.exists())
        result = copc_export.export_copc(self.source, self.output, priority=[1, 2])
        self.assertEqual(result["extra_promotions"], 0)
        np.testing.assert_equal(records(copc_export.query_copc(self.output)), records(cloud.points))

    def test_repeated_cli_regions_promote_real_samples_on_flat_surface(self):
        # A flat wall with uniform support. Both ends are explicit detail boxes.
        x, y = np.mgrid[0:5000:25, 0:2100:25].reshape(2, -1)
        cloud = self.cloud(np.column_stack((x, y, np.zeros_like(x))))
        uniform = self.source.parent / "uniform.copc.laz"
        copc_export.export_copc(self.source, uniform)
        boxes = [(0, 0, -.1, 1, 2, .1), (4, 0, -.1, 5, 2, .1)]
        command = [sys.executable, copc_export.__file__, self.source, self.output]
        for box in boxes:
            command.extend(["--detail-box", *map(str, box)])
        run = subprocess.run(command, check=True, capture_output=True, text=True)
        self.assertGreater(json.loads(run.stdout)["extra_promotions"], 0)
        for box in boxes:
            standard = copc_export.query_copc(uniform, bounds=box, resolution=.1)
            adaptive = copc_export.query_copc(self.output, bounds=box, resolution=.1)
            self.assertGreater(len(adaptive), len(standard))
        np.testing.assert_equal(records(copc_export.query_copc(self.output)), records(cloud.points))

    def test_automatic_detail_concentrates_at_intersection_of_two_planes(self):
        along, across = np.mgrid[-6000:6001:50, 0:2201:50].reshape(2, -1)
        floor = np.column_stack((along, across, np.zeros_like(across)))
        wall = floor[across > 0][:, [0, 2, 1]]
        cloud = self.cloud(np.concatenate((floor, wall)))
        uniform = self.source.parent / "uniform.copc.laz"
        copc_export.export_copc(self.source, uniform)
        report = copc_export.export_copc(self.source, self.output, adaptive=True)
        self.assertGreater(report["extra_promotions"], 0)
        edge = (-5, 0, 0, 5, .15, .15)
        flat = (-5, 0, 1, 5, 0, 2)

        def preview(path, bounds):
            return records(copc_export.query_copc(path, bounds=bounds, resolution=.2))

        self.assertGreater(len(preview(self.output, edge)), len(preview(uniform, edge)))
        np.testing.assert_equal(preview(self.output, flat), preview(uniform, flat))
        np.testing.assert_equal(records(copc_export.query_copc(self.output)), records(cloud.points))

    def test_single_node_submillimetre_box_and_empty_queries(self):
        self.cloud([[-1, 0, 0], [0, 0, 0], [1, 0, 0]])
        report = copc_export.export_copc(self.source, self.output)
        self.assertEqual(report["nodes"], 1)
        for lower, upper, expected in [(-0.001, 0.001, [-1, 0, 1]), (-0.0009, 0.0009, [0]),
                                       (0.0001, 0.0008, []), (10, 100, []), (0, 0, [0])]:
            subset = copc_export.query_copc(self.output, bounds=(lower, 0, 0, upper, 0, 0))
            self.assertEqual(subset.X.tolist(), expected)

    def test_rejects_invalid_queries(self):
        for kwargs in (dict(resolution=0), dict(resolution=float("nan")), dict(bounds=[0, 1]),
                       dict(bounds=[1, 0, 0, -1, 0, 0]), dict(bounds=[0] * 5 + [np.inf])):
            with self.assertRaises(ValueError):
                copc_export.query_copc(self.output, **kwargs)

    def test_refuses_to_overwrite_or_publish_failed_export(self):
        self.cloud([[1, 2, 3]])
        with self.assertRaises(ValueError):
            copc_export.export_copc(self.source, self.source)
        with patch.object(copc_export, "_verify_copc", side_effect=ValueError("invalid COPC")):
            with self.assertRaisesRegex(ValueError, "invalid COPC"):
                copc_export.export_copc(self.source, self.output)
        self.assertFalse(self.output.exists())
        self.output.write_bytes(b"existing")
        with self.assertRaises(FileExistsError):
            copc_export.export_copc(self.source, self.output)
        self.assertEqual(self.output.read_bytes(), b"existing")

    def test_requires_original_atlas_attributes(self):
        cloud = laspy.create(point_format=7, file_version="1.4")
        cloud.X = [10]
        cloud.write(self.source)
        with self.assertRaisesRegex(ValueError, "ATLAS"):
            copc_export.export_copc(self.source, self.output)
        self.assertFalse(self.output.exists())


if __name__ == "__main__":
    unittest.main()
