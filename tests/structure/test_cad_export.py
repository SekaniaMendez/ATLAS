"""Exchange-file and measured-support regression tests for CAD export."""
from pathlib import Path
import sys
import tempfile
import unittest

import ezdxf
import numpy as np
from shapely.geometry import Polygon

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "structure"))
from export_cad import export_drawings, patch_polygon, section_segments, simplify_contour, validate_dxf
from planar_support import triangulate_polygon


def wall_patch(polygon):
    vertices, triangles, boundary = triangulate_polygon(polygon)
    return {"id": "plane_measured", "kind": "vertical", "origin": np.array([10., 20., 0.]),
            "axes": np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]]),
            "normal": np.array([0., -1., 0.]), "offset": 20., "rmse_m": .006,
            "area_m2": polygon.area, "support_indices": np.arange(500),
            "vertices": vertices, "triangles": triangles, "boundary_segments": boundary}


class CadExportTest(unittest.TestCase):
    def test_contours_and_section_preserve_hole_and_original_world_frame(self):
        polygon = Polygon([(0, 0), (4, 0), (4, 3), (0, 3)],
                          [[(1, .5), (2, .5), (2, 2.5), (1, 2.5)]])
        patch = wall_patch(polygon)
        # An unused vertex cannot expand a measured contour or CAD bounds.
        patch["vertices"] = np.vstack([patch["vertices"], [500, 600, 700]])
        reconstructed = patch_polygon(patch)
        self.assertAlmostEqual(reconstructed.area, polygon.area)
        self.assertEqual(len(reconstructed.interiors), 1)
        sections = section_segments(patch, reconstructed, 1.2)
        self.assertEqual(len(sections), 2)
        intervals = sorted((segment[:, 0].min(), segment[:, 0].max()) for segment in sections)
        self.assertEqual(intervals, [(10., 11.), (12., 14.)])
        self.assertTrue(all(np.allclose(segment[:, 2], 1.2) for segment in sections))
        with tempfile.TemporaryDirectory() as temp:
            report, _, _ = export_drawings([patch], temp, labels={patch["id"]: "wall"}, section_z=1.2)
            three = validate_dxf(Path(temp) / "estructuras_3d.dxf")
            two = validate_dxf(Path(temp) / "planta_seccion_2d.dxf")
            self.assertEqual(three["entities"], {"POLYLINE": 2})
            self.assertEqual(two["entities"], {"LWPOLYLINE": 2})
            self.assertEqual(three["bounds_m"], [[10., 20., 0.], [14., 20., 3.]])
            self.assertEqual(three["point_entities"], 0)
            self.assertEqual(three["units"], "metres")
            self.assertEqual(three["audit_errors"], 0)
            self.assertEqual(three["audit_fixes"], 0)
            self.assertFalse(report["surfaces"][0]["semantic_confirmed"])
            doc = ezdxf.readfile(Path(temp) / "estructuras_3d.dxf")
            self.assertTrue(all(entity.is_closed for entity in doc.modelspace()))
            self.assertEqual({entity.dxf.layer for entity in doc.modelspace()},
                             {"MUROS_CANDIDATOS", "VACIOS_NO_OBSERVADOS"})

    def test_sections_do_not_bridge_concavity_or_extend_outside_observed_height(self):
        # An opening extending to the floor is exterior concavity, not an
        # interior hole. A hull or bounding rectangle would wrongly seal it.
        polygon = Polygon([(0, 0), (1, 0), (1, 2), (2, 2), (2, 0), (4, 0), (4, 3), (0, 3)])
        patch = wall_patch(polygon)
        restored = patch_polygon(patch)
        self.assertEqual(len(section_segments(patch, restored, 1.2)), 2)
        self.assertEqual(len(section_segments(patch, restored, 2.5)), 1)
        self.assertEqual(section_segments(patch, restored, 3.5), [])

    def test_simplification_retains_holes_and_bounds_displacement(self):
        bottom = [(x, .004 * np.sin(x * 30)) for x in np.linspace(0, 4, 101)]
        polygon = Polygon(bottom + [(4, 3), (0, 3)],
                          [[(1, 1), (2, 1), (2, 2), (1, 2)]])
        simplified, deviation = simplify_contour(polygon, .02)
        self.assertLess(len(simplified.exterior.coords), 10)
        self.assertEqual(len(simplified.interiors), 1)
        self.assertLessEqual(deviation, .02)
        self.assertTrue(simplified.is_valid)

    def test_touching_boundary_uses_measured_triangle_union_without_hull(self):
        polygon = Polygon([(0, 0), (4, 0), (4, 3), (0, 3)],
                          [[(0, 1.5), (1, 1), (1, 2)]])
        self.assertTrue(polygon.is_valid)
        patch = wall_patch(polygon)
        reconstructed = patch_polygon(patch)
        self.assertTrue(reconstructed.is_valid)
        self.assertAlmostEqual(reconstructed.area, polygon.area)
        self.assertLess(reconstructed.symmetric_difference(polygon).area, 1e-9)
        self.assertEqual(len(section_segments(patch, reconstructed, 1.5)), 1)
        segment = section_segments(patch, reconstructed, 1.5)[0]
        self.assertAlmostEqual(segment[:, 0].min(), 11.)

    def test_small_noise_is_excluded_and_absent_section_is_explicit(self):
        large = wall_patch(Polygon([(0, 0), (4, 0), (4, 3), (0, 3)]))
        small = wall_patch(Polygon([(0, 0), (.2, 0), (.2, .2), (0, .2)]))
        small["id"] = "noise"
        with tempfile.TemporaryDirectory() as temp:
            report, _, _ = export_drawings([large, small], temp)
            self.assertIsNone(report["section_z_m"])
            self.assertEqual(len(report["surfaces"]), 1)
            self.assertEqual(report["skipped_surfaces"], [{"id": "noise", "reason": "insufficient_extent_or_support"}])
            result = validate_dxf(Path(temp) / "planta_seccion_2d.dxf")
            self.assertEqual(result["entity_count"], 0)
            self.assertIsNone(result["bounds_m"])


if __name__ == "__main__":
    unittest.main()
