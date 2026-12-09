import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from tools.refinement.adaptive_observations import RegionFilter
from tools.refinement.poses import PoseTrack
from tools.refinement.raw_capture import POINT
from tools.refinement.refine_survey_objects import screen


class SelectiveSurveyTests(unittest.TestCase):
    def test_moving_packet_keeps_returns_that_enter_the_requested_region(self):
        times = np.array([1_000_000_000, 1_100_000_000, 1_200_000_000])
        rotation = Rotation.from_euler("z", [[0], [20], [35]], degrees=True)
        track = PoseTrack(times, [[0, 0, 0], [.2, .1, 0], [.35, .2, 0]], rotation.as_quat())
        packet = np.zeros(80, dtype=POINT)
        packet["x"] = 4
        packet["y"] = np.linspace(-.6, .6, len(packet))
        packet["offset"] = np.linspace(0, 180_000_000, len(packet)).astype("u4")
        translation, rotated, valid = track.sample(times[0] + packet["offset"].astype("i8"))
        world = rotated.apply(np.column_stack([packet[k] for k in ("x", "y", "z")])) + translation
        center = world[55]
        plan = {"session": "ruta", "session_id": "id",
                "regions": [{"min_m": (center-.10).tolist(), "max_m": (center+.10).tolist()}]}
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"plan.json"
            path.write_text(json.dumps(plan))
            crop = RegionFilter(path, Path("ruta"), "id", track)
            selected = crop.in_packet(packet, times[0])
            expected = packet[valid & crop.contains(world)]
            self.assertGreater(len(expected), 0)
            self.assertLess(len(expected), len(packet))
            self.assertTrue(np.isin(expected["offset"], selected["offset"]).all())
            second = world[18]
            plan["regions"].append({"min_m": (second-.2).tolist(), "max_m": second.tolist()})
            path.write_text(json.dumps(plan))
            multiple = RegionFilter(path, Path("ruta"), "id", track)
            exact = crop.contains(world) | np.all((world >= second-.2) & (world <= second), axis=1)
            np.testing.assert_array_equal(multiple.contains(world), exact)

    def test_cable_only_proposal_triggers_independent_neighboring_views(self):
        def detector(session, frames, output, cable_tiles=False):
            return {"vocabulary": {}, "context_prompts": [], "input_size": 768, "threshold": .2,
                    "frames": [{"seq": int(seq), "width": 100, "height": 80,
                                "detections": [{"class_name": "electrical cable"}]
                                if cable_tiles and seq == 4 else []} for seq in frames]}

        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            poses = np.tile(np.eye(4), (10, 1, 1))
            poses[:, 0, 3] = np.arange(10)*.10
            np.savez(path/"registro-camaras.npz", seq=np.arange(10), valid=np.ones(10, bool), M=poses, session="ruta")
            with patch("tools.refinement.refine_survey_objects.run_detector", side_effect=detector):
                screen(Path("ruta"), path, path, path/"resultado.json", None, 4, cable_tiles=True)
            result = json.loads((path/"resultado.json").read_bytes())
            self.assertEqual([r["seq"] for r in result["frames"]], [0, 2, 4, 6, 8, 9])
            self.assertEqual(result["frames"][2]["detections"][0]["source"], "cable_tiles")
            self.assertEqual(result["muestreo"]["vistas_adicionales"], 2)
