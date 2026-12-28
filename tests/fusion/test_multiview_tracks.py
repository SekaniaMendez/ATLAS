"""Una ocupación temporal solo se excluye con evidencia de varias vistas."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools/fusion"))
from multiview.tracks import detect
from multiview.track_geometry import crossings


class TrackTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.masks = self.folder/"masks.npz"
        xx, yy = np.mgrid[-.75:.76:.05, -.5:.51:.05]
        self.xyz = np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, -4.)])
        self.ids = np.full(len(self.xyz), 720, dtype=np.uint32)
        self.pose = []

    def scan(self, observations, session="s", stamps=None):
        # Tiempo, coordenada X de cámara y desplazamiento del objeto en metros.
        masks = {"config": json.dumps({"session": session, "size": 320})}
        for n, (t, eye, offset) in enumerate(observations):
            seq = 10*n+9
            pose = np.eye(4)
            pose[0, 3] = eye
            self.pose.append((seq, pose))
            meta = dict(width=320, height=240, timestamp_s=t, sequence=seq,
                        intrinsics_row_major=[200., 0., 160., 0., 200., 120., 0., 0., 1.])
            (self.folder/f"{seq:08}.json").write_text(json.dumps(meta))
            if offset is None:
                continue
            plane = np.zeros((1, 240, 320), np.uint8)
            center = int(160+50*(offset-eye))
            plane[:, 93:148, center-39:center+40] = 1
            masks[str(seq)] = np.packbits(plane, axis=2)
        np.savez(self.masks, **masks)
        return detect(self.xyz, self.ids, self.folder, self.pose, self.masks, "s", stamps=stamps)

    @staticmethod
    def visit(t, occupied):
        return [(t+i, x, 0 if occupied else (2.4 if x >= 0 else -2.4))
                for i, x in enumerate([-.5, 0, .5])]

    def test_arrival(self):
        reject, (info,) = self.scan(self.visit(0, False)+self.visit(100, True))
        self.assertEqual(info["status"], "arrival")
        np.testing.assert_array_equal(reject[720], [9, 19, 29])

    def test_departure(self):
        reject, (info,) = self.scan(self.visit(0, True)+self.visit(100, False))
        self.assertEqual(info["status"], "departure")
        np.testing.assert_array_equal(reject[720], [39, 49, 59])

    def test_moving_mask(self):
        reject, (info,) = self.scan([(i, 0., .2*i) for i in range(5)])
        self.assertEqual(info["status"], "motion")
        self.assertNotIn(9, reject[720])
        self.assertIn(49, reject[720])

    def test_duplicate_pose_does_not_prove_change(self):
        reject, (info,) = self.scan(self.visit(0, True)+[(100+i, 0., 2.) for i in range(5)])
        self.assertEqual(info["status"], "uncertain")
        self.assertFalse(reject)

    def test_missing_or_single_missed_mask(self):
        reject, _ = self.scan(self.visit(0, True)+[(61, -.5, None), (62, 0., 2.), (63, .5, None)])
        self.assertFalse(reject)

    def test_timestamp_vetoes_departure(self):
        reject, (info,) = self.scan(self.visit(0, True)+self.visit(100, False),
                                   stamps=np.full(len(self.xyz), 102.))
        self.assertEqual(info["status"], "uncertain")
        self.assertFalse(reject)

    def test_camera_must_cross_volume(self):
        cube = self.xyz.copy()
        cube[:, 2] = np.arange(len(cube)) % 2
        path = np.array([[-.3, 0, .5], [0., 0, .5], [.3, 0, .5]])
        self.assertEqual(len(crossings(cube, (np.arange(3), np.arange(3), path))), 1)
        self.assertFalse(crossings(cube, (np.arange(3), np.arange(3), path+[0, 0, 2.])))

    def test_wrong_session(self):
        with self.assertRaisesRegex(ValueError, "sesión"):
            self.scan(self.visit(0, True), "otra")
