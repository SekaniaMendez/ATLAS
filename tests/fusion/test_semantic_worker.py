import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np
from tools.fusion.semantic_capture import semantic_capture
from tools.fusion.semantic_worker import assess, Coverage, HEADER, SAMPLE, load_detector, run, unpack
from tools.capture.adaptive import read_yolo_detail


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

    def test_optional_outlet_model_keeps_general_filter_even_if_specialist_fails(self):
        def fake_model(names):
            model = Mock(task="segment", names=dict(enumerate(names)))
            result = Mock(names=model.names)
            result.boxes.cls.tolist.return_value = list(range(len(names)))
            result.boxes.conf.tolist.return_value = [.95] * len(names)
            result.masks.data.cpu.return_value.numpy.return_value = np.stack([self.mask] * len(names))
            model.predict.return_value = [result]
            return model
        general = fake_model(["person", "door"])
        special = fake_model(["electrical outlet", "electrical panel"])
        modules = {"ultralytics": Mock(YOLO=Mock(return_value=special)), "torch": Mock()}
        with patch.dict(sys.modules, modules), patch("tools.fusion.semantic_worker.load_guide_model", return_value=general):
            detector = load_detector(outlet_weights=Path(__file__))
            self.assertEqual([p[0] for p in detector(self.rgb)], ["person", "door", "electrical outlet"])
            special.predict.side_effect = RuntimeError("fallo simulado")
            for _ in range(2):
                self.assertEqual([p[0] for p in detector(self.rgb)], ["person", "door"])
            self.assertEqual(special.predict.call_count, 2)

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

    def test_small_object_detail_is_independent_of_guide_completion(self):
        # Six returns per view, with a single accidental foreground cell in view one.
        self.points = self.points[30:36].copy()
        self.points["xyz"][:, 0] = -.002
        c = Coverage()
        self.points["xyz"][0, 0] = .06
        self.assess("electrical outlet", .7, 1, 0, c)
        self.points["xyz"][0, 0] = -.002
        self.assess("electrical outlet", .5, 2, 12, c)
        self.assess("electrical outlet", .7, 2, 24, c)
        self.assess("electrical outlet", .7, 3, 24, c, segment=2)
        self.assess("electrical outlet", .7, 4, 1, c)
        self.assertFalse(c.detail_cells)
        _, reports = self.assess("electrical outlet", .5, 5, 24, c)
        self.assertFalse(reports[0]["sufficient"])
        self.assertEqual(c.detail_cells, {(-1, 0, 0)})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "detail.json"
            c.save_detail(path, Path(tmp).resolve().name)
            cells, limited = read_yolo_detail(tmp, path, {"loop_closure": "false"})
            self.assertFalse(limited)
            self.assertEqual(cells.tolist(), [[-1, 0, 0]])

    def test_detail_requires_fixed_class_confidence_parallax_and_unmasked_returns(self):
        for label, confidence, angles, overlap, expected in (
            ("person", .9, (0, 15, 30), False, False),
            ("vehicle", .9, (0, 15, 30), False, False),
            ("door", .59, (0, 15, 30), False, False),
            ("window", .8, (0, 9, 18), False, False),
            ("door", .8, (0, 15, 30), True, False),
            ("electrical panel", .8, (0, 15, 30), False, True),
        ):
            with self.subTest(label=label, overlap=overlap):
                c = Coverage()
                for stamp, a in enumerate(np.deg2rad(angles)):
                    objects = [(label, confidence, self.mask)]
                    if overlap:
                        objects.append(("person", .9, self.mask))
                    assess(objects, self.rgb, self.points, 0, stamp,
                           np.array([math.sin(a), math.cos(a), 0.]), c)
                self.assertEqual(bool(c.detail_cells), expected)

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

    def test_worker_filters_synchronized_returns_without_photo_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            header = HEADER.pack(b"ASG1", 20, 21, 0, 80, 80, len(self.points), 1., 2., 3.)
            (folder / "request.bin").write_bytes(header + self.rgb.tobytes() + self.points.tobytes())

            def detector(rgb):
                np.testing.assert_array_equal(rgb, self.rgb)
                (folder / "stop").touch()
                return [("person", .9, self.mask)]

            run(folder, detector)
            response = (folder / "response.bin").read_bytes()
            self.assertEqual(struct.unpack_from("<Q", response)[0], 20)
            self.assertEqual(len(response), 8 + len(self.points))
            self.assertEqual(response[8], 0)  # mask boundary
            self.assertGreater(sum(response[8:]), 100)
            status = json.loads((folder / "status.json").read_text())
            self.assertEqual(status["state"], "completed")
            self.assertEqual(status["votes_person"], sum(response[8:]))
            self.assertEqual(json.loads((folder / "detail.json").read_text())["cells_50mm"], [])

    def test_no_camera_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            with semantic_capture(Path(tmp), enabled=False) as folder:
                self.assertIsNone(folder)
            self.assertIn("unavailable", (Path(tmp)/"semantic/status.json").read_text())
