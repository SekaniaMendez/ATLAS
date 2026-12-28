"""Adaptive decisions use independent roots and preserve local session coordinates."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools.capture.adaptive import priorities, read_yolo_detail, reference_boxes


class AdaptiveTests(unittest.TestCase):
    def test_planar_noise_and_isolated_spike_do_not_request_refinement(self):
        xy = np.mgrid[-400:401:50, -400:401:50].reshape(2, -1).T
        z = np.random.default_rng(360).integers(-4, 5, size=len(xy))
        z[len(xy) // 2] = 65
        cloud = np.column_stack((xy, z))
        self.assertFalse(priorities(cloud).any())
        self.assertFalse(priorities(np.repeat(cloud[:10], 5, axis=0)).any())

    def test_root_boundaries_negatives_and_repeated_regions(self):
        points = np.zeros((8, 3), dtype=np.int32)
        points[:, 0] = [-51, -50, -49, -1, 0, 49, 50, 99]
        boxes = [(-.05, 0, 0, -.049, 0, 0), (.05, 0, 0, .05, 0, 0)]
        np.testing.assert_array_equal(priorities(points, boxes), [0, 2, 2, 2, 0, 0, 2, 2])
        for box in ((1, 0, 0, -1, 0, 0), (0, 0, np.inf, 0, 0, 1), (0, 1, 2)):
            with self.assertRaises(ValueError):
                priorities(points, [box])

    def test_priority_across_a_crease_and_box_override(self):
        xy = np.mgrid[-500:501:50, 0:501:50].reshape(2, -1).T
        floor = np.column_stack((xy, np.zeros(len(xy), dtype=int)))
        xyz = np.vstack((floor, floor[floor[:, 1] > 0][:, [0, 2, 1]]))
        levels = priorities(xyz)
        center = np.all(xyz == 0, axis=1)
        self.assertTrue((levels[center] == 1).all())
        self.assertFalse(levels[xyz[:, 2] >= 300].any())
        self.assertTrue((priorities(xyz, [(0,) * 6])[center] == 2).all())
        self.assertTrue((priorities(xyz, yolo_cells=[[0, 0, 0]])[center] == 1).all())

    def test_yolo_only_refines_supported_roots_and_keeps_manual_priority(self):
        p = np.array([[-51, 0, 0], [-50, 0, 0], [-1, 0, 0], [0, 0, 0]], dtype=np.int32)
        cells = [[-1, 0, 0], [0, 0, 0], [999, 999, 999], [-1, 0, 0]]
        np.testing.assert_array_equal(priorities(p, [(0,) * 6], yolo_cells=cells), [0, 3, 3, 2])

    def test_yolo_must_match_session_and_coordinate_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "detail.json"
            base = dict(schema="atlas_yolo_detail_v1", session=path.parent.resolve().name,
                        frame="slam_local_uncorrected", cells_50mm=[], limited=False)
            report = dict(loop_closure="false")
            with self.assertRaises(FileNotFoundError):
                read_yolo_detail(tmp, path, report)
            path.write_text(json.dumps(base))
            self.assertEqual(read_yolo_detail(tmp, path, report)[0].shape, (0, 3))
            for invalid in ({}, {"loop_closure": "true"}, dict(report, live_loop_partial_closures="1")):
                with self.assertRaisesRegex(ValueError, "corrección"):
                    read_yolo_detail(tmp, path, invalid)
            for updates in ({"session": "other"}, {"frame": "camera"}, {"cells_50mm": [[True, 1, 2]]},
                            {"cells_50mm": [[0, 0]]}, {"cells_50mm": [[1, 0, 1 << 32]]}):
                path.write_text(json.dumps(dict(base, **updates)))
                with self.assertRaises(ValueError):
                    read_yolo_detail(tmp, path, report)

    def test_only_independent_local_anchors_are_used(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "referencias.json"
            self.assertEqual(reference_boxes(temp), [])
            refs = dict(schema="atlas_structural_references_v1", local_only=True, frames=[
                dict(independent_observations=n, origin_m=[n, 0, -1]) for n in [1, 2, 3]])
            path.write_text(json.dumps(refs))
            np.testing.assert_allclose(reference_boxes(temp), [[2.7, -.3, -1.3, 3.3, .3, -.7]])
            refs["local_only"] = False
            path.write_text(json.dumps(refs))
            with self.assertRaisesRegex(ValueError, "local"):
                reference_boxes(temp)
