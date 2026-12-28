from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

from tools.fusion import benchmark_references as bench


class ReferenceBenchmarkTests(unittest.TestCase):
    def test_evenly_spaced_frames_native_axes_and_rgb(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            bgr = np.full((720, 960, 3), (10, 50, 240), dtype=np.uint8)
            for number in range(5):
                self.assertTrue(cv2.imwrite(str(folder / f"{number}.jpg"), bgr))
            images = bench.load_frames(folder, 3)
            self.assertEqual(list(images), ["0.jpg", "2.jpg", "4.jpg"])
            self.assertEqual(images["0.jpg"].shape, (480, 640, 3))
            np.testing.assert_allclose(images["0.jpg"][0, 0], [240, 50, 10], atol=2)
            with self.assertRaises(ValueError):
                bench.load_frames(folder, 6)

    def test_timings_and_mask_digest(self):
        images = {"one": np.zeros((2, 2, 3), dtype=np.uint8)}
        mask = np.zeros((2, 2), dtype=np.uint8)

        def detect(_):
            return [("chair", 0.95, mask)]

        with patch.object(bench.time, "perf_counter_ns", side_effect=[10, 1_000_010] * 2):
            original = bench.measure(detect, images)
            mask[0, 0] = 1
            changed = bench.measure(detect, images)
        self.assertEqual(original["times_ms"], [1.])
        self.assertEqual(original["detections"], 1)
        self.assertNotEqual(original["predictions_sha256"], changed["predictions_sha256"])

    def test_summary_uses_per_frame_mean_and_voxel_baseline(self):
        trials = [dict(mode=mode, times_ms=[ms - 1, ms + 1], predictions_sha256="same")
                  for mode, ms in zip(bench.MODES, (10, 20, 25))]
        summary = bench.summarize(trials)
        self.assertEqual(summary["ikd"]["fps"], 40.)
        self.assertEqual(summary["voxel"]["mean_vs_solo_pct"], 100.)
        self.assertEqual(summary["ikd_vs_voxel_pct"], 25.)
        self.assertTrue(summary["same_predictions"])

    def test_reject_wrong_backend_lost_or_empty_replay(self):
        log = ("[ATLAS REPLAY] search_backend=voxel elapsed_s=8 duration_limited=1\n"
               "[ATLAS SLAM] state=tracking scans=76 accepted=72 rejected=4")
        self.assertEqual(bench.validated_scans(log, "voxel"), 72)
        for invalid in ("", log.replace("tracking", "lost"), log.replace("72", "0"),
                        log.replace("voxel", "ikd")):
            with self.assertRaises(RuntimeError):
                bench.validated_scans(invalid, "voxel")

    def test_replay_must_overlap_all_inferences(self):
        def fake_replay(command, stdout, stderr):
            self.assertIn("--live-loop-closure", command)
            self.assertEqual(command[command.index("--search-backend") + 1], "ikd")
            stdout.write("[ATLAS SLAM] state=tracking scans=8 accepted=1\n")
            stdout.flush()
            process = MagicMock()
            process.__enter__.return_value = process
            process.poll.return_value = 0
            return process

        with patch.object(bench.subprocess, "Popen", side_effect=fake_replay):
            with self.assertRaisesRegex(RuntimeError, "terminó antes"):
                bench.trial(lambda image: [], {"one": None}, "ikd", Path("bin"), Path("raw"), 8)
