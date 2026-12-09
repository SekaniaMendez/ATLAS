import unittest

try:
    import numpy as np
except ImportError:
    np = None

if np is not None:
    from tools.fusion.pack_refined_route import clip_box


@unittest.skipIf(np is None, "El entorno de reconstrucción necesita NumPy.")
class DetailBoundaryTest(unittest.TestCase):
    def setUp(self):
        self.bounds = np.array([[-.25, -.25, -1], [.25, .25, 1]])
        self.triangle = np.array([[-1., -.4, 0], [1., -.4, 0], [.2, 1., 0]])
        self.face = np.array([[0, 1, 2]])
        self.uv = self.triangle[:, :2] + .5

    def test_replacement_preserves_area_and_interpolates_texture(self):
        areas = []
        for inside in (True, False):
            p, uv, f = clip_box(self.triangle, self.uv, self.face, self.bounds, inside)
            a, b, c = p[f].transpose(1, 0, 2)
            areas.append(.5 * np.linalg.norm(np.cross(b-a, c-a), axis=1).sum())
            np.testing.assert_allclose(uv, p[:, :2] + .5, atol=1e-7)
        self.assertAlmostEqual(areas[0], .25)
        self.assertAlmostEqual(sum(areas), 1.4, places=6)

    def test_unrelated_sector_is_untouched(self):
        p = self.triangle + [4., 0, 0]
        result = clip_box(p, self.uv, self.face, self.bounds, False)
        self.assertIs(result[0], p)
        self.assertEqual(len(clip_box(p, self.uv, self.face, self.bounds, True)[2]), 0)


if __name__ == '__main__':
    unittest.main()
