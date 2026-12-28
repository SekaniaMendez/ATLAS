"""El segundo LAZ sólo se produce por solicitud expresa y conserva el de campo."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import sqlite3
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import cv2
import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/fusion"))
import run_session as runner
from laz_export import export_laz
from multiview_export import finish_multiview, main
from multiview_clock import synchronize
from multiview_registry import world_from_camera


PROFILE = dict(expected_rotation=np.eye(3).flatten().tolist(), expected_translation=[0., 0., 0.])


def fixture(root):
    phone, lidar = root/"camera", root/"lidar"
    phone.mkdir()
    lidar.mkdir()
    (phone/"session.json").write_text(json.dumps(dict(mac_session_id="capture1")))
    (phone/"complete.json").write_text(json.dumps(dict(complete=True, keyframes=15)))
    db = sqlite3.connect(lidar/"rgb_archive.sqlite")
    db.executescript("CREATE TABLE metadata(key TEXT, value TEXT);"
                     "INSERT INTO metadata VALUES ('schema_version', '1'),"
                     "('timestamps', 'uint64 little-endian blobs');"
                     "CREATE TABLE rgb_colors(camera_timestamp_ns BLOB,lidar_point_timestamp_ns BLOB);")
    for i in range(15):
        t = 1_000_000_000 + i*200_000_000
        entry = dict(sequence=i, image=f"{i:08}.jpg", timestamp_s=t*1e-9, tracking_state="normal",
                     world_from_camera_row_major=np.eye(4).flatten().tolist(),
                     width=32, height=32, intrinsics_row_major=[20, 0, 16, 0, 20, 16, 0, 0, 1])
        (phone/f"{i:08}.json").write_text(json.dumps(entry))
        cv2.imwrite(str(phone/entry["image"]), np.full((32, 32, 3), 120, np.uint8))
        for j in range(5):
            db.execute("INSERT INTO rgb_colors VALUES (?,?)", (t.to_bytes(8, "little"),
                       (t+1_000_000_000+(j-2)*10000).to_bytes(8, "little")))
    db.commit()
    db.close()
    with (lidar/"trayectoria.csv").open("w") as out:
        print("timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id", file=out)
        for j in range(32):
            print(f"{1_900_000_000 + j*100_000_000},0,0,0,0,0,0,1,0", file=out)
    ply = lidar/"mediciones.ply"
    ply.write_text("ply\nformat ascii 1.0\nelement vertex 2\nproperty double x\nproperty double y\n"
                   "property double z\nproperty uchar reflectivity\nend_header\n0 0 -2 30\n0 0 1 1\n")
    status = dict(state="partial", session_id="capture1", camera=dict(state="copied"),
                  warnings=[], rgb_preview=PROFILE, laz_export=export_laz(ply, root/"original.laz"))
    (root/"session.json").write_text(json.dumps(status))
    os.link(root/"original.laz", root/"mediciones.laz")
    return status


class MultiviewSession(unittest.TestCase):
    def test_opt_in(self):
        self.assertFalse(runner.arguments(["--iphone-rgb"]).rgb_multivista)
        self.assertTrue(runner.arguments(["--iphone-rgb", "--rgb-multivista"]).rgb_multivista)
        for opt in ("--stream-only", "--without-camera", "--without-rgb-preview"):
            with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                runner.arguments(["--iphone-rgb", "--rgb-multivista", opt])

    def test_temporal_includes_multiview_and_requires_photos(self):
        for flags in ([], ["--rgb-multivista"]):
            args = runner.arguments(["--iphone-rgb", *flags])
            self.assertFalse(args.rgb_temporal)
            args = runner.arguments(["--iphone-rgb", *flags, "--rgb-temporal"])
            self.assertTrue(args.rgb_multivista and args.rgb_temporal)
        for option in ("--without-camera", "--without-rgb-preview", "--stream-only"):
            with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                runner.arguments(["--iphone-rgb", "--rgb-temporal", option])

    def test_temporal_plan_is_offline(self):
        buf = io.StringIO()
        with redirect_stdout(buf), patch.object(runner, "check_dependencies"), \
                patch.object(runner, "session_probe_command", return_value=[]), \
                patch.object(runner, "validate_preview", return_value={"profile_id": "mount"}), \
                patch.object(runner, "run_session") as capture:
            self.assertEqual(runner.main(["--dry-run", "--iphone-rgb", "--without-gnss", "--rgb-temporal"]), 0)
        capture.assert_not_called()
        plan = json.loads(buf.getvalue())
        self.assertTrue(plan["rgb_temporal"])
        self.assertIn("rgb_multiview", plan)

    def test_temporal_unclassified_session_is_a_separate_product(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = fixture(root)
            original = root/"original.laz"
            before = original.read_bytes()
            normal = root/"original-multivista.laz"
            normal.write_bytes(b"preexisting")
            finish_multiview(root, status, original, lambda _: None, temporal=True)
            result = status["rgb_multiview"]
            self.assertEqual(result["state"], "saved", result)
            self.assertEqual(result["path"], "mediciones-multivista-temporal.laz")
            self.assertEqual(original.read_bytes(), before)
            self.assertEqual(normal.read_bytes(), b"preexisting")
            saved = root/result["path"]
            self.assertTrue(saved.samefile(root/"original-multivista-temporal.laz"))
            cloud = laspy.read(saved)
            self.assertEqual(cloud.has_color.tolist(), [1, 0])
            self.assertEqual(cloud.red[0], 120*257)
            self.assertGreaterEqual(cloud.rgb_views[0], 2)

    def test_live_postprocess_preserves_original(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = fixture(root)
            field = root/"mediciones.laz"
            original = field.read_bytes()
            finish_multiview(root, status, root/"original.laz", lambda _: None)
            self.assertEqual(status["rgb_multiview"]["state"], "saved", status)
            self.assertEqual(status["rgb_multiview"]["recovered"], 1)
            self.assertEqual(original, field.read_bytes())
            self.assertTrue(field.samefile(root/"original.laz"))
            saved = root/"mediciones-multivista.laz"
            self.assertTrue(saved.samefile(root/"original-multivista.laz"))
            las = laspy.read(saved)
            self.assertEqual(las.has_color.tolist(), [1, 0])
            self.assertEqual(las.color_source.tolist(), [2, 0])
            self.assertGreaterEqual(las.rgb_views[0], 2)
            self.assertEqual(las.red[0], 120*257)

    def test_unsafe_clock_does_not_discard_field_delivery(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            status = fixture(root)
            (root/"lidar/rgb_archive.sqlite").unlink()
            finish_multiview(root, status, root/"original.laz", lambda _: None)
            self.assertEqual(status["rgb_multiview"]["state"], "failed")
            self.assertTrue(status["warnings"])
            self.assertFalse((root/"original-multivista.laz").exists())
            self.assertTrue((root/"mediciones.laz").samefile(root/"original.laz"))

    def test_cli_accepts_closed_partial_capture_and_rejects_another_session(self):
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            root = Path(tmp)
            fixture(root)
            args = ["--session", str(root), "--cloud", str(root/"original.laz"), "--output",
                    str(root/"result.laz"), "--registry", str(root/"poses.npz")]
            for identity in ("other", root.name):
                np.savez(root/"poses.npz", seq=[0, 1], valid=[True, True],
                         M=np.stack([np.eye(4), np.eye(4)]), session=identity)
                if identity == "other":
                    with self.assertRaises(ValueError):
                        main(args)
                else:
                    main(args)
            self.assertTrue((root/"result.laz").is_file())

    def test_no_extrapolation_across_segments_or_large_gaps(self):
        poses = np.tile([0., 0., 0., 0., 0., 0., 1.], (4, 1))
        t = np.array([1., 1.1, 1.2, 1.7])
        when = np.array([0., 1.05, 1.15, 1.5, 2.])
        profile = dict(PROFILE, expected_translation=[-.1, 0., 0.])
        m, good, _ = world_from_camera(t, np.array([0, 0, 1, 1]), poses, when, profile)
        self.assertEqual(good.tolist(), [False, True, False, False, False])
        self.assertAlmostEqual(m[1, 0, 3], .1)
        with self.assertRaises(ValueError):
            synchronize([(i*200_000_000, i*30_000_000) for i in range(20)], [1_000_000_000], 0)
