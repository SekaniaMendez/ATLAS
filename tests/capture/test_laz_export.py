"""Check the standalone Hephaestus cloud with real LAZ encoders and decoders."""

import errno
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/capture"))
import laz_export
import session_manifest


def ply(path, rows, *, count=None, fields=laz_export.FIELDS):
    properties = "".join(f"property {'double' if i < 3 else 'uchar'} {name}\n"
                         for i, name in enumerate(fields))
    vertices = len(rows) if count is None else count
    path.write_text(f"ply\nformat ascii 1.0\ncomment ATLAS test\nelement vertex {vertices}\n"
                    + properties + "end_header\n" + "".join(row + "\n" for row in rows))
    return path


class LazExportTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.input = root / "mediciones.ply"
        self.preview = root / "completo.ply"
        self.output = root / "mediciones.laz"

    @patch.object(laz_export, "CHUNK_POINTS", 2)
    def test_complete_cloud_keeps_direct_rgb_and_adds_only_observed_camera_colors(self):
        ply(self.input, ["-0.12349 2 3 90 90 90 90 0", "4 5 6 85 10 255 33 1",
                         "7 8 9 60 60 60 60 0", "0 0 0 255 0 0 0 1"])
        ply(self.preview, ["-0.12349 2 3 90 200 21 17 1", "4 5 6 85 5 4 3 1",
                           "7 8 9 60 140 140 140 0", "0 0 0 255 91 20 55 1"])
        result = laz_export.export_laz(self.input, self.output, color_source=self.preview)
        self.assertEqual(result["points"], 4)
        self.assertEqual(result["colored_points"], 3)
        self.assertEqual(result["provisional_colored_points"], 1)
        self.assertEqual(result["bytes"], self.output.stat().st_size)
        for backend in laspy.LazBackend.detect_available():
            with self.subTest(backend=backend):
                cloud = laspy.read(self.output, laz_backend=backend)
                self.assertTrue(cloud.header.are_points_compressed)
                self.assertEqual(str(cloud.header.version), "1.4")
                self.assertEqual(cloud.header.point_format.id, 7)
                self.assertEqual(cloud.header.system_identifier, "ATLAS SLAM local (metres)")
                self.assertEqual(cloud.header.scales.tolist(), [.001] * 3)
                self.assertEqual(cloud.header.offsets.tolist(), [0] * 3)
                self.assertTrue(cloud.header.global_encoding.synthetic_return_numbers)
                self.assertEqual(cloud.header.number_of_points_by_return.tolist(), [4] + [0] * 14)
                self.assertEqual(list(cloud.return_number), [1] * 4)
                self.assertEqual(list(cloud.number_of_returns), [1] * 4)
                self.assertEqual(cloud.gps_time.tolist(), [0] * 4)
                np.testing.assert_allclose(cloud.xyz, [[-.12349, 2, 3], [4, 5, 6], [7, 8, 9], [0, 0, 0]],
                                           rtol=0, atol=.0005)
                self.assertEqual(cloud.intensity.tolist(), [90, 85, 60, 255])
                self.assertEqual(cloud["has_color"].tolist(), [1, 1, 0, 1])
                self.assertEqual(cloud["color_source"].tolist(), [2, 1, 0, 1])
                self.assertEqual(cloud.red.tolist(), [200 * 257, 10 * 257, 0, 0])
                self.assertEqual(cloud.green.tolist(), [21 * 257, 65535, 0, 0])
                self.assertEqual(cloud.blue.tolist(), [17 * 257, 33 * 257, 0, 0])

    def test_xyz_only_keeps_all_points_without_inventing_rgb(self):
        ply(self.input, ["1 2 3", "4 5 6"], fields=("x", "y", "z"))
        result = laz_export.export_laz(self.input, self.output)
        self.assertEqual(result["colored_points"], 0)
        cloud = laspy.read(self.output)
        self.assertEqual(cloud.xyz.tolist(), [[1, 2, 3], [4, 5, 6]])
        self.assertEqual(cloud["has_color"].tolist(), [0, 0])
        self.assertEqual(cloud.intensity.tolist(), [0, 0])

    def test_refuses_partial_or_misaligned_rgb_even_below_las_resolution(self):
        rows = ["0 0 0 90 0 0 0 0", "1 2 3 85 5 4 3 1"]
        ply(self.input, rows)
        for preview in (rows[:1], rows[::-1], ["0.0001 0 0 90 2 4 6 1", rows[1]],
                        ["0 0 0 91 2 4 6 1", rows[1]]):
            with self.subTest(preview=preview):
                ply(self.preview, preview)
                with self.assertRaisesRegex(ValueError, "PLY de color"):
                    laz_export.export_laz(self.input, self.output, color_source=self.preview)
                self.assertFalse(self.output.exists())

    def test_rejects_malformed_or_out_of_range_points_before_publication(self):
        row = "0 0 0 1 2 3 4 1"
        for rows, count in [([row], 2), ([row, row], 1), ([], 0),
                            (["nan 0 0 0 0 0 0 0"], 1), (["2147484 0 0 0 0 0 0 0"], 1),
                            (["0 0 0 256 0 0 0 0"], 1), (["0 0 0 1 3.5 0 0 1"], 1),
                            (["0 0 0 0 -1 0 0 1"], 1), (["0 0 0 1 2 3 4 2"], 1)]:
            with self.subTest(rows=rows, count=count):
                ply(self.input, rows, count=count)
                with self.assertRaises(ValueError):
                    laz_export.export_laz(self.input, self.output)
                self.assertEqual(list(self.input.parent.iterdir()), [self.input])

    def test_readback_failure_preserves_input_and_never_publishes(self):
        ply(self.input, ["0 0 0 0 0 0 0 0"])
        original = self.input.read_bytes()
        with patch.object(laz_export, "_verify_laz", side_effect=RuntimeError("LAZ ilegible")):
            with self.assertRaisesRegex(RuntimeError, "LAZ ilegible"):
                laz_export.export_laz(self.input, self.output)
        self.assertEqual(list(self.input.parent.iterdir()), [self.input])
        self.assertEqual(self.input.read_bytes(), original)

    def test_never_replaces_an_existing_export(self):
        self.output.write_bytes(b"previous capture")
        with self.assertRaises(FileExistsError):
            laz_export.export_laz(self.input, self.output)
        self.assertEqual(self.output.read_bytes(), b"previous capture")

    def test_same_session_name_has_distinct_deliveries_and_rejects_a_collision(self):
        with patch.dict(os.environ, {"HOME": str(self.output.parent)}):
            first = session_manifest.prepare_cloud_path(Path("a/site"), "f06abb23")
            first.write_bytes(b"previous capture")
            second = session_manifest.prepare_cloud_path(Path("b/site"), "9bae2312")
            self.assertNotEqual(first, second)
            with self.assertRaises(FileExistsError):
                session_manifest.prepare_cloud_path(Path("b/site"), "f06abb23")
            self.assertEqual(first.read_bytes(), b"previous capture")

    @patch("session_manifest.os.link", side_effect=OSError(errno.EXDEV, "other volume"))
    def test_external_session_gets_a_portable_copy_without_clobbering(self, link):
        published = self.output.with_name("site-977a8345.laz")
        published.write_bytes(b"verified cloud")
        session_manifest.keep_session_cloud(published, self.output)
        self.assertEqual(self.output.read_bytes(), published.read_bytes())
        with self.assertRaises(FileExistsError):
            session_manifest.keep_session_cloud(published, self.output)

    @patch("session_manifest.os.link", side_effect=OSError(errno.EXDEV, "other volume"))
    def test_external_disk_full_keeps_delivery_and_removes_incomplete_copy(self, link):
        published = self.output.with_name("site-977a8345.laz")
        published.write_bytes(b"verified cloud")
        with patch("session_manifest.shutil.copyfileobj", side_effect=OSError(errno.ENOSPC, "disk full")):
            with self.assertRaises(OSError):
                session_manifest.keep_session_cloud(published, self.output)
        self.assertFalse(self.output.exists())
        self.assertEqual(published.read_bytes(), b"verified cloud")

    def test_dependency_check_requires_a_compression_backend(self):
        with patch.object(laspy.LazBackend, "detect_available", return_value=()):
            with self.assertRaisesRegex(RuntimeError, "laspy"):
                laz_export.check_laz_dependencies()


if __name__ == "__main__":
    unittest.main()
