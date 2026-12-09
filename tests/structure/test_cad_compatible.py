"""Portable R12 entities and complete-height measured projection regression."""
from pathlib import Path
import sys
import tempfile
import unittest

import ezdxf
import numpy as np
from shapely.geometry import Polygon, Point

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "structure"))
from export_cad_compatible import export_r12_surfaces, projection_curves, validate_r12, measured_mesh, preview_surfaces
from planar_support import triangulate_polygon


def patch(polygon, *, kind="vertical"):
    vertices, faces, boundary = triangulate_polygon(polygon)
    return {"id": "wall_with_gap", "kind": kind, "origin": np.array([10., 20., 0.]),
            "axes": np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]]),
            "vertices": vertices, "triangles": faces, "boundary_segments": boundary,
            "normal": np.array([0., -1., 0.]), "offset": 20., "rmse_m": .005,
            "area_m2": polygon.area, "support_indices": np.arange(200)}


class CompatibleCadTest(unittest.TestCase):
    def test_r12_contains_only_basic_entities_and_faces_keep_measured_hole(self):
        polygon = Polygon([(0, 0), (4, 0), (4, 3), (0, 3)],
                          [[(1, .5), (2, .5), (2, 2.5), (1, 2.5)]])
        wall = patch(polygon)
        with tempfile.TemporaryDirectory() as temp:
            info, _, _ = export_r12_surfaces([wall], temp, labels={wall["id"]: "wall"}, section_z=1.2)
            model = Path(temp) / "modelo_3d_superficies_R12.dxf"
            audit = validate_r12(model)
            self.assertEqual(audit["dxf_version"], "R12_AC1009_ASCII")
            self.assertEqual(audit["entities"], {"3DFACE": len(wall["triangles"])})
            self.assertEqual(audit["point_entities"], 0)
            self.assertEqual(audit["audit_errors"], 0)
            self.assertEqual(audit["audit_fixes"], 0)
            self.assertEqual(audit["bounds_m"], [[10., 20., 0.], [14., 20., 3.]])
            doc = ezdxf.readfile(model)
            total_area = 0.
            for entity in doc.modelspace():
                xyz = np.asarray([tuple(entity.dxf.get('vtx'+str(i))) for i in range(3)])
                uv = xyz[:, [0, 2]] - [10, 0]
                triangle = Polygon(uv)
                self.assertTrue(polygon.buffer(1e-7).covers(triangle))
                self.assertFalse(triangle.contains(Point(1.5, 1.5)))
                total_area += triangle.area
            self.assertAlmostEqual(total_area, polygon.area)
            self.assertEqual(info["counts"]["section_lines"], 2)
            self.assertEqual(validate_r12(Path(temp) / "planta_proyeccion_R12.dxf")["entities"], {"LINE": 1})
            self.assertEqual(validate_r12(Path(temp) / "planta_corte_R12.dxf")["entities"], {"LINE": 2})

    def test_full_height_projection_retains_lintel_but_does_not_claim_door(self):
        polygon = Polygon([(0, 0), (1, 0), (1, 2), (2, 2), (2, 0), (4, 0), (4, 3), (0, 3)])
        wall = patch(polygon)
        projected = projection_curves(wall, polygon)
        self.assertEqual(len(projected), 1)
        self.assertTrue(np.allclose(projected[0], [[10., 20.], [14., 20.]]) or
                        np.allclose(projected[0], [[14., 20.], [10., 20.]]))

    def test_nonplanar_detail_is_exported_even_without_a_structural_contour(self):
        detail = {"id": "detail", "kind": "freeform", "origin": np.zeros(3), "axes": np.eye(3),
                  "vertices": np.array([[0., 0., 0.], [1., 0., .1], [0., 1., .2]]),
                  "triangles": np.array([[0, 1, 2]]), "support_indices": np.arange(3)}
        with tempfile.TemporaryDirectory() as temp:
            info, _, _ = export_r12_surfaces([detail], temp)
            self.assertEqual(info["counts"]["faces"], 1)
            self.assertEqual(info["surface_entity_ranges"][0]["layer"], "DETALLE_MEDIDO")
            self.assertEqual(validate_r12(Path(temp) / "modelo_3d_superficies_R12.dxf")["entity_count"], 1)
            self.assertEqual(validate_r12(Path(temp) / "planta_proyeccion_R12.dxf")["entity_count"], 0)

    def test_primary_plan_keeps_horizontal_clutter_in_separate_file(self):
        floor = patch(Polygon([(0, 0), (4, 0), (4, 3), (0, 3)]), kind="horizontal")
        floor["axes"] = np.eye(3)
        with tempfile.TemporaryDirectory() as temp:
            export_r12_surfaces([floor], temp, labels={floor["id"]: "floor"})
            self.assertEqual(validate_r12(Path(temp) / "planta_proyeccion_R12.dxf")["entity_count"], 0)
            self.assertEqual(validate_r12(Path(temp) / "proyeccion_otras_superficies_R12.dxf")["entities"], {"LINE": 4})

    def test_surface_frames_cannot_silently_scale_or_reflect_coordinates(self):
        measured = patch(Polygon([(0, 0), (4, 0), (4, 3), (0, 3)]))
        measured["axes"] = np.eye(3) * 1000
        with self.assertRaises(ValueError):
            measured_mesh(measured)
        measured["axes"] = np.diag([1., 1., -1.])
        with self.assertRaises(ValueError):
            measured_mesh(measured)

    def test_preview_without_planes_and_invalid_ceiling_still_shows_measured_surface(self):
        detail = {"id": "detail", "kind": "freeform", "origin": np.zeros(3), "axes": np.eye(3),
                  "vertices": np.array([[0., 0., 0.], [1., 0., .1], [0., 1., .2]]),
                  "triangles": np.array([[0, 1, 2]])}
        with tempfile.TemporaryDirectory() as temp:
            preview_surfaces(Path(temp), [detail], [], detail["vertices"], ceiling_z=-10.)
            self.assertGreater((Path(temp) / "vista_cad_R12.png").stat().st_size, 1000)


if __name__ == "__main__":
    unittest.main()
