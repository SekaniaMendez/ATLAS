"""Cronología, rayos libres, consenso y protección de la medición de campo."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools/fusion"))
from multiview.episodes import conflicts
from multiview.projection import TIMED
from multiview.timeline import timeline
from multiview.visibility import free_space
from multiview.fusion import combine


def visits(first, second, color=(24, 160, 20)):
    rows = np.zeros(first+second, TIMED)
    rows["rgb"][:first] = [180, 22, 17]
    rows["rgb"][first:] = color
    rows["near"] = True
    rows["seq"] = np.r_[np.arange(first), 60+np.arange(second)]
    return rows


class TemporalTests(unittest.TestCase):
    def test_point_time_wins_over_longer_visit(self):
        rows = visits(4, 14)
        bad = conflicts(rows, 0, np.array([1.]), rows["seq"].astype(float))
        np.testing.assert_array_equal(bad, np.arange(18) >= 4)

    def test_similar_brightness_change_or_equal_support(self):
        for rows in [visits(4, 4), visits(3, 14, (90, 11, 8)), visits(3, 2)]:
            self.assertFalse(conflicts(rows, 0, np.array([np.nan]), rows["seq"].astype(float)).any())

    def test_separate_interleaved_points(self):
        rows = np.repeat(visits(4, 12), 2)
        rows["id"][1::2] = 1
        bad = conflicts(rows, 0, np.array([2., 65.]), rows["seq"].astype(float))
        np.testing.assert_array_equal(bad[::2], np.arange(16) >= 4)
        np.testing.assert_array_equal(bad[1::2], np.arange(16) < 4)

    def test_bad_clock(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for k in [0, 1]:
                (root/f"{k:08}.json").write_text(json.dumps(dict(timestamp_s=1.)))
            with self.assertRaises(ValueError):
                timeline(root, [(0, np.eye(4)), (1, np.eye(4))])

    def test_multiple_rays_and_no_vote_behind_hit(self):
        xyz = np.array([[1.12, .16, .16], [3., .16, .16], [4., .16, .16]])
        eyes = np.repeat([[.0, .16, .16]], len(xyz), axis=0)
        low, high, before, after = free_space(xyz, np.arange(3), eyes, np.array([60., 1., 60.]), 3)
        self.assertEqual(before[0], 1)
        self.assertEqual(before[2], 0)
        self.assertEqual(high[2], low[2])

    def test_filter_applied_before_support_and_protects_sensor(self):
        class Gate:
            def mask(self, rows, start, stop):
                return rows["seq"] < 50
        with TemporaryDirectory() as tmp:
            group = np.repeat(visits(2, 4), 3)
            group["id"] = np.arange(len(group))%3
            group["near"][0] = False
            group.tofile(Path(tmp)/"0.bin")
            _, views, far = combine(Path(tmp), np.array([0, 1, 0]), temporal=Gate())
            np.testing.assert_array_equal(views, [0, 0, 2])
            self.assertFalse(far.any())
