"""Height isolation, exact openings, and provenance of independent floor plans."""
from pathlib import Path
import sys
import tempfile
import unittest

import ezdxf
import numpy as np
import shapely
from shapely.geometry import Polygon, box

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "structure"))
from export_floor_plans import clipped_components, export_level, validate_levels
from planar_support import triangulate_polygon


def wall(polygon):
    vertices, triangles, _ = triangulate_polygon(polygon)
    return {"id": "wall", "kind": "vertical", "vertices": vertices, "triangles": triangles,
            "origin": np.array([10., 20., 0.]),
            "axes": np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])}


def level(name="planta_baja", low=0., high=1.5, cut=1.2):
    return {"id": name, "name": name, "z_min_m": low, "z_max_m": high, "section_z_m": cut}


class FloorPlansTest(unittest.TestCase):
    def test_shared_edge_intersections_do_not_erase_measured_support(self):
        # Reduced measured regression: clipping each triangle independently
        # loses 0.047 m² because roundoff makes shared edge intersections differ.
        vertices = np.array([
            [0.01750118030304371, -0.1832205644983639, 0.],
            [-0.2809745840252986, 0.210791640430384, 0.],
            [-0.268398189170723, 0.2886466816489446, 0.],
            [-0.13726242184238763, 0.35416224278786534, 0.],
            [0.06032316090011017, 0.41805192843360894, 0.],
            [0.1759005478218075, 0.42729894908834487, 0.],
            [0.10112972898592511, 0.4358002586078829, 0.],
            [0.4099574465435998, 0.2648452092644082, 0.],
            [0.3923949324492575, 0.4100924642888944, 0.],
            [0.278599562562737, -0.027134161293885642, 0.],
            [0.1921694577394455, -0.21667318381625353, 0.],
            [0.25822872515427625, -0.1936329367755295, 0.],
            [0.37237597994093063, 0.1844502814070591, 0.]])
        faces = np.array([[4, 5, 6], [5, 7, 8], [9, 10, 11], [3, 2, 1], [9, 4, 3],
                          [12, 7, 5], [0, 10, 9], [3, 1, 0], [5, 4, 12], [3, 0, 9], [9, 12, 4]])
        origin = np.array([-1.4376767410563267, -2.4555808488109974, 2.3259232832942214])
        axes = np.array([[-0.5905366769266752, -0.005622626081829967, 0.8069912138805129],
                         [0.8070108011696, -0.00411440208377994, 0.5905223437695591],
                         [0., 0.9999757285911679, 0.006967225313070284]])
        measured = {"id": "shared_edges", "kind": "vertical", "vertices": vertices,
                    "triangles": faces, "origin": origin, "axes": axes}
        actual = shapely.union_all(clipped_components(measured, 2.25, 4.4))
        # This fixture's height depends only on V: an axis-aligned UV box is an
        # independent exact reference, without the production strip algorithm.
        original = shapely.union_all(shapely.polygons(vertices[faces, :2]))
        expected = original.intersection(box(-1., (2.25-origin[2])/axes[2, 1],
                                              1., (4.4-origin[2])/axes[2, 1]))
        self.assertAlmostEqual(actual.area, 0.2632224886807454, places=11)
        self.assertLess(actual.symmetric_difference(expected).area, 1e-11)

    def test_same_patch_spans_storeys_but_each_plan_gets_only_its_clipped_xy(self):
        # One connected wall, with its two storeys occupying different X ranges.
        measured = wall(Polygon([(0, 0), (2, 0), (2, 1), (6, 1),
                                 (6, 3), (4, 3), (4, 2), (0, 2)]))
        levels = validate_levels([level(low=.1, high=.9, cut=.5),
                                  level("segunda_planta", low=2.1, high=2.9, cut=2.5)])
        with tempfile.TemporaryDirectory() as temp:
            for band, expected_x in zip(levels, [(10., 12.), (14., 16.)]):
                report = export_level([measured], band, Path(temp) / (band["id"] + ".dxf"))
                self.assertGreater(len(report["entities"]), 0)
                self.assertEqual(report["validation"]["audit_errors"], 0)
                self.assertEqual(report["validation"]["audit_fixes"], 0)
                for record in report["entities"]:
                    xyz = np.asarray(record["source_endpoints_xyz_m"])
                    self.assertGreaterEqual(xyz[:, 2].min(), band["z_min_m"] - 1e-8)
                    self.assertLessEqual(xyz[:, 2].max(), band["z_max_m"] + 1e-8)
                    self.assertGreaterEqual(xyz[:, 0].min(), expected_x[0] - 1e-8)
                    self.assertLessEqual(xyz[:, 0].max(), expected_x[1] + 1e-8)
                    if record["role"] == "exact_wall_section":
                        np.testing.assert_allclose(xyz[:, 2], band["section_z_m"])
                drawing = ezdxf.readfile(Path(temp) / (band["id"] + ".dxf"))
                for entity in drawing.modelspace():
                    self.assertEqual(entity.dxftype(), "LINE")
                    self.assertEqual(entity.dxf.start.z, 0.)
                    self.assertEqual(entity.dxf.end.z, 0.)

    def test_clipping_below_lintel_keeps_doorway_open_in_section_and_context(self):
        measured = wall(Polygon([(0, 0), (1, 0), (1, 2), (2, 2),
                                 (2, 0), (4, 0), (4, 3), (0, 3)]))
        pieces = clipped_components(measured, .1, 1.5)
        self.assertEqual(len(pieces), 2)
        with tempfile.TemporaryDirectory() as temp:
            report = export_level([measured], level(low=.1), Path(temp) / "door.dxf")
            self.assertEqual(report["counts"]["exact_wall_section_lines"], 2)
            self.assertEqual(report["counts"]["clipped_vertical_context_lines"], 2)
            for record in report["entities"]:
                endpoints = np.asarray(record["cad_endpoints_xyz_m"])[:, 0]
                self.assertTrue(endpoints.max() <= 11. + 1e-8 or endpoints.min() >= 12. - 1e-8)

    def test_wall_outside_band_never_falls_back_to_whole_patch(self):
        measured = wall(Polygon([(0, 4), (4, 4), (4, 5), (0, 5)]))
        self.assertEqual(clipped_components(measured, 0., 1.5), [])
        with tempfile.TemporaryDirectory() as temp:
            report = export_level([measured], level(), Path(temp) / "empty.dxf")
            self.assertEqual(report["entities"], [])
            self.assertEqual(report["counts"]["vertical_patches_outside_band"], 1)
            self.assertEqual(report["validation"]["entity_count"], 0)

    def test_tilted_wall_context_stays_within_height_band(self):
        measured = wall(Polygon([(0, 0), (4, 0), (4, 5), (0, 5)]))
        theta = .08
        rotation = np.array([[1, 0, 0], [0, np.cos(theta), -np.sin(theta)],
                             [0, np.sin(theta), np.cos(theta)]])
        measured["axes"] = rotation @ measured["axes"]
        with tempfile.TemporaryDirectory() as temp:
            band = level(low=2.2, high=4.4, cut=3.3)
            report = export_level([measured], band, Path(temp) / "tilted.dxf")
            for record in report["entities"]:
                xyz = np.asarray(record["source_endpoints_xyz_m"])
                self.assertGreaterEqual(xyz[:, 2].min(), 2.2 - 1e-8)
                self.assertLessEqual(xyz[:, 2].max(), 4.4 + 1e-8)

    def test_invalid_config_cannot_mix_storeys_or_escape_destination(self):
        invalid = [[level(), level("segunda_planta", low=1., high=3., cut=2.)],
                   [level(low=float("nan"))], [level(high=float("inf"))],
                   [level(cut=5.)], [level(name="../other")], [level(), level()]]
        for config in invalid:
            with self.subTest(config=config), self.assertRaises(ValueError):
                validate_levels(config)
        self.assertEqual(len(validate_levels([level(), level("segunda_planta", low=2., high=4., cut=3.)])), 2)


if __name__ == "__main__":
    unittest.main()
