from pathlib import Path
import json
import os
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import laspy
import numpy as np

from tools.capture import reconstruct as dense
from tools.capture.benchmark_registration import benchmark
from tools.capture.compare_geometry import compare
from tools.capture.laz_export import export_laz


class DenseExportTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.session = Path(folder.name)
        self.base = self.session / "mediciones.laz"
        self.output = self.session / "densa.laz"
        self.ply = self.session / "mediciones.ply"
        self.ply.write_text(
            "ply\nformat ascii 1.0\nelement vertex 1\nproperty double x\nproperty double y\n"
            "property double z\nproperty uchar reflectivity\nproperty uchar red\nproperty uchar green\n"
            "property uchar blue\nproperty uchar has_color\nend_header\n-1 2 3 123 50 130 0 1\n")
        export_laz(self.ply, self.base)
        (self.session / "raw").mkdir()
        (self.session / "raw/events.atlas").touch()
        (self.session / "slam_session.txt").write_text("fatal_error=0\n")

    def run_fake(self, payload):
        def helper(command, stdin, stdout, **kwargs):
            np.testing.assert_array_equal(np.fromfile(stdin, dtype=np.int32), [-1000, 2000, 3000])
            stdout.write(payload)
            return subprocess.CompletedProcess(command, 0, stderr="transformed=100 skipped=1 added=1\n")

        with patch.object(dense.subprocess, "run", side_effect=helper):
            return dense.reconstruct(self.session, self.output, executable=__file__, copc=True, adaptive=False)

    def test_real_color_only_on_original_and_verified_copc(self):
        report = self.run_fake(np.array([-972, 2000, 3000, 222], dtype=np.int32).tobytes())
        result = laspy.read(self.output)
        self.assertEqual(report["copc"]["points"], 2)
        np.testing.assert_array_equal(result.points.array[:1], laspy.read(self.base).points.array)
        self.assertEqual(result.intensity.tolist(), [123, 222])
        self.assertEqual(result.has_color.tolist(), [1, 0])
        self.assertEqual(result.color_source.tolist(), [1, 0])
        self.assertEqual(result.red.tolist(), [50 * 257, 0])
        with self.assertRaises(FileExistsError):
            self.run_fake(b"")

    def test_bad_record_and_wrong_session_not_published(self):
        with self.assertRaisesRegex(ValueError, "incompleto"):
            self.run_fake(b"123")
        self.ply.write_text(self.ply.read_text().replace("-1 2 3", "1 2 3"))
        with self.assertRaisesRegex(ValueError, "no coinciden"):
            self.run_fake(b"")
        self.assertFalse(self.output.exists())


@unittest.skipUnless(os.environ.get("ATLAS_APP_DIR"), "Set ATLAS_APP_DIR to the compiled apps directory")
class ReconstructionIntegrationTests(unittest.TestCase):
    def test_synthetic_room_replay_both_indices_and_raw(self):
        apps = Path(os.environ["ATLAS_APP_DIR"]).resolve()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            session = root / "runs/voxel"
            subprocess.run([apps / "atlas_capture", "synth-room", root / "raw"], check=True)
            result = benchmark(apps / "atlas_capture", root / "raw", root / "runs", rounds=1)
            self.assertTrue(result["same_cloud"] and result["same_trajectory"])
            (session / "raw").symlink_to(root / "raw", target_is_directory=True)
            base, output = session / "mediciones.laz", session / "densa.laz"
            export_laz(session / "mediciones.ply", base)
            summary = dense.reconstruct(session, output, executable=apps / "atlas_dense", adaptive=False)
            geometry = compare(base, output, synthetic_room=True)
            self.assertGreater(summary["added"], 0)
            self.assertEqual(summary["added"], geometry["new_occupied_voxels_25mm"])
            self.assertLess(geometry["surface_error"]["dense"]["rmse_m"], .06)
            fine = session / "detalle.laz"
            refined = dense.reconstruct(session, fine, executable=apps / "atlas_dense", copc=True,
                                        regions=[(-1, -1, -1.41, 1, 1, -1.38)])
            self.assertEqual(refined["added_25mm"], summary["added"])
            self.assertGreater(refined["region_added"], 0)
            self.assertEqual(refined["points"], summary["points"] + refined["added_12_5mm"])
            self.assertEqual(refined["copc"]["points"], refined["points"])
            cloud = laspy.read(fine)
            # Compare full records, including reflectivity and RGB, without
            # assuming the added finer measurements are a suffix.
            def records(points):
                return points.array.view(f"V{points.array.itemsize}")
            self.assertTrue(np.isin(records(laspy.read(output).points), records(cloud.points)).all())
            self.assertEqual(len(np.unique(cloud.xyz, axis=0)) - len(np.unique(laspy.read(output).xyz, axis=0)),
                             refined["added_12_5mm"])
            # Synthetic semantic votes over the same floor patch must recover exactly
            # the same measured samples, even though some roots have no stable seed.
            semantic = session / "semantic"
            semantic.mkdir()
            floor = np.mgrid[-20:21, -20:21, -29:-27].reshape(3, -1).T
            (semantic / "detail.json").write_text(json.dumps(dict(
                schema="atlas_yolo_detail_v1", session=session.name, frame="slam_local_uncorrected",
                cells_50mm=floor.tolist(), limited=False)))
            guided = session / "guiada.laz"
            with self.assertRaisesRegex(ValueError, "adaptativo"):
                dense.reconstruct(session, guided, executable=apps / "atlas_dense", adaptive=False, yolo_detail=True)
            stats = dense.reconstruct(session, guided, executable=apps / "atlas_dense", copc=True, yolo_detail=True)
            self.assertGreater(stats["yolo_added"], 0)
            self.assertEqual(stats["region_added"], 0)
            self.assertEqual(stats["added_12_5mm"], stats["geometry_added"] + stats["yolo_added"])
            self.assertEqual(stats["copc"]["points"], refined["points"])
            np.testing.assert_array_equal(laspy.read(guided).points.array, cloud.points.array)
            trajectory = session / "trayectoria.csv"
            lines = trajectory.read_text().splitlines()
            # No consecutive pair is eligible if every pose starts a new segment.
            trajectory.write_text(lines[0] + "\n" + "".join(
                f"{row.rsplit(',', 1)[0]},{i}\n" for i, row in enumerate(lines[1:])))
            with self.assertRaisesRegex(RuntimeError, "No aligned returns"):
                dense.reconstruct(session, session / "invalid.laz", executable=apps / "atlas_dense")
            self.assertFalse((session / "invalid.laz").exists())
