import math
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
from tools.fusion.semantic_capture import semantic_capture
from tools.fusion.semantic_worker import assess, Coverage, HEADER, SAMPLE, unpack


class Semantics(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((80, 80, 3), np.uint8)
        self.mask = np.zeros((80, 80), np.uint8)
        self.mask[10:70, 10:70] = 1
        ys, xs = np.mgrid[10:70:3, 10:70:3]
        self.points = np.zeros(xs.size, SAMPLE)
        self.points["pixel"] = (ys*80+xs).ravel()
        self.points["depth"] = 2.
        self.points["xyz"] = [0, 0, 0]

    def assess(self, label, confidence, stamp, angle, coverage, segment=1):
        a = math.radians(angle)
        return assess([(label, confidence, self.mask)], self.rgb, self.points, segment, stamp,
                      np.array([math.sin(a), math.cos(a), 0.]), coverage)

    def test_foreground_person_only(self):
        self.points["depth"][-1] = 4.
        out, reports = self.assess("person", .9, 5, 0, Coverage())
        self.assertEqual(out[0], 0)  # exact mask boundary
        self.assertEqual(out[-1], 0)  # occluded/far return
        self.assertGreater(out.sum(), 100)
        self.assertFalse(reports)
        self.assertFalse(self.assess("person", .59, 5, 0, Coverage())[0].any())
        self.assertFalse(self.assess("chair", .9, 5, 0, Coverage())[0].any())

    def test_repeated_view_and_tracking_gap(self):
        coverage = Coverage()
        def view(stamp, angle, segment=1):
            _, result = self.assess("chair", .9, stamp, angle, coverage, segment)
            return result[0]
        self.assertEqual(view(1, 0)["views"], 1)
        self.assertEqual(view(2, 0)["views"], 1)
        self.assertEqual(view(1, 20)["views"], 1)
        self.assertFalse(view(3, 12)["sufficient"])
        self.assertTrue(view(4, 24)["sufficient"])
        self.assertFalse(view(5, 30, 2)["sufficient"])

    def test_wire_bounds_and_packet_alignment(self):
        header = HEADER.pack(b"ASG1", 20, 21, 0, 80, 80, len(self.points), 1., 2., 3.)
        packet = header + self.rgb.tobytes() + self.points.tobytes()
        ticket, stamp, segment, origin, image, points = unpack(packet)
        self.assertEqual((ticket, stamp, segment), (20, 21, 0))
        np.testing.assert_array_equal(image, self.rgb)
        np.testing.assert_array_equal(points, self.points)
        with self.assertRaises(ValueError):
            unpack(packet[:-1])
        with self.assertRaises((ValueError, struct.error)):
            unpack(b"ASG1")

    def test_no_camera_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            with semantic_capture(Path(tmp), enabled=False) as folder:
                self.assertIsNone(folder)
            self.assertIn("unavailable", (Path(tmp)/"semantic/status.json").read_text())
