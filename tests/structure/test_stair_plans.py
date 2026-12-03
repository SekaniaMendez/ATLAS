"""Measured interstorey overlays must preserve both the base plan and missing data."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import ezdxf
from ezdxf.addons import r12writer
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "structure"))
from add_stair_plans import create_stair_plans, measured_stair_records


def feature():
    return {"id": "observed", "kind": "tread",
            "outline_xyz_m": [[1, 2, .7], [2, 2, .7], [2, 3, .7], [1, 3, .7], [1, 2, .7]],
            "holes_xyz_m": [[[1.2, 2.2, .7], [1.2, 2.4, .7], [1.4, 2.4, .7],
                              [1.4, 2.2, .7], [1.2, 2.2, .7]]]}


class StairPlansTest(unittest.TestCase):
    def test_keeps_missing_support_hole_and_original_height(self):
        rows = measured_stair_records({"features": [feature()]})
        self.assertEqual(len(rows), 8)
        self.assertEqual(sum(r["is_hole"] for r in rows), 4)
        for row in rows:
            np.testing.assert_allclose(np.array(row["source_endpoints_xyz_m"])[:, 2], .7)
            np.testing.assert_allclose(np.array(row["cad_endpoints_xyz_m"])[:, 2], 0.)

    def test_rejects_open_nonfinite_and_duplicate_features(self):
        f = feature(); f["outline_xyz_m"] = f["outline_xyz_m"][:-1]
        with self.assertRaises(ValueError): measured_stair_records({"features": [f]})
        f = feature(); f["outline_xyz_m"][1][0] = float("nan")
        with self.assertRaises(ValueError): measured_stair_records({"features": [f]})
        with self.assertRaises(ValueError): measured_stair_records({"features": [feature(), feature()]})

    @patch("add_stair_plans.preview_plans")
    def test_same_overlay_on_both_levels_preserves_wall_lines_and_rejects_wrong_source(self, _):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)/"base"; base.mkdir()
            source = Path(tmp)/"source.ply"; source.write_text("test source unchanged")
            digest = hashlib.sha256(source.read_bytes()).hexdigest()
            report = {"source": str(source), "source_sha256": digest, "levels": [], "limitations": []}
            for name, height in [("low", 0.), ("high", 3.)]:
                row = {"layer": "CORTE_MUROS", "role": "exact_wall_section",
                       "source_endpoints_xyz_m": [[10, 20, height], [11, 20, height]],
                       "cad_endpoints_xyz_m": [[10, 20, 0], [11, 20, 0]]}
                with r12writer(base/(name+".dxf"), fixed_tables=False) as writer:
                    writer.add_line((10,20,0), (11,20,0), layer="CORTE_MUROS", color=3)
                report["levels"].append({"file": name+".dxf", "entities": [row], "counts": {}})
            (base/"floor_plans_report.json").write_text(json.dumps(report))
            (base/"levels.json").write_text("{}")
            (base/"LEEME.txt").write_text("Base")
            evidence = Path(tmp)/"stairs.json"
            evidence.write_text(json.dumps({"source_sha256": digest, "features": [feature()]}))
            result = create_stair_plans(base, evidence, Path(tmp)/"result")
            for level, original in zip(result["levels"], report["levels"]):
                self.assertEqual(level["entities"][0]["cad_endpoints_xyz_m"], original["entities"][0]["cad_endpoints_xyz_m"])
                entities = list(ezdxf.readfile(Path(tmp)/"result"/level["file"]).modelspace())
                self.assertEqual(len(entities), 9)
                self.assertEqual(level["validation"]["audit_errors"], 0)
            self.assertEqual(result["levels"][0]["entities"][1:], result["levels"][1]["entities"][1:])
            evidence.write_text(json.dumps({"source_sha256": "wrong", "features": [feature()]}))
            with self.assertRaises(ValueError):
                create_stair_plans(base, evidence, Path(tmp)/"bad")
            self.assertFalse((Path(tmp)/"bad").exists())


if __name__ == "__main__":
    unittest.main()
