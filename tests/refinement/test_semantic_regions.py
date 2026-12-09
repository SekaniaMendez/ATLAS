import unittest

import numpy as np
import open3d as o3d

from tools.refinement.semantic_regions import (Observation, SUPPORT_CELL_M, centers_in_silhouette,
                                               confirm, disjoint_regions, regions_for, sample_pixels,
                                               visible_cells)


class SemanticProjectionTests(unittest.TestCase):
    def test_fixture_owns_shared_cells_but_separate_outlets_are_not_merged(self):
        def region(label, start, end):
            return dict(id=f"{label}-{start}", class_name=label, cells_m=SUPPORT_CELL_M,
                        cells_xyz=[[x,0,0] for x in range(start, end)], observations=[2,4])
        outlet = region("electrical outlet", 2, 6)
        box = region("electrical junction box", 0, 8)
        conduit = region("electrical conduit", 5, 15)
        result = disjoint_regions([conduit, box, outlet])
        self.assertEqual(len(result), 2)
        self.assertEqual(result[0]["components"], [outlet["id"], box["id"]])
        self.assertEqual(result[0]["cells_xyz"], box["cells_xyz"])
        self.assertEqual(result[1]["cells_xyz"], [[x,0,0] for x in range(8,15)])
        self.assertEqual(result, disjoint_regions([outlet, box, conduit]))
        second_outlet = region("electrical outlet", 5, 8)
        result = disjoint_regions([outlet, second_outlet, box])
        self.assertEqual([r["class_name"] for r in result].count("electrical outlet"), 2)
        self.assertTrue(all(len(r["components"]) == 1 for r in result))
        self.assertEqual(sum(len(r["cells_xyz"]) for r in result), 8)

    def test_mask_is_required_for_thin_objects(self):
        row = dict(xyxy=[10, 10, 30, 30], class_name="electrical cable")
        self.assertEqual(len(sample_pixels(row, 100, 100)), 0)
        row["polygon"] = [[10,10], [11,10], [29,29], [30,30]]
        sampled = sample_pixels(row, 100, 100)
        self.assertGreater(len(sampled), 0)
        self.assertTrue(np.all(abs(sampled[:,0]-sampled[:,1]) <= 1))

    def test_different_wires_seen_inside_same_grid_cells(self):
        # The photographed strips touch opposing sides of the same column of 25 mm cells.
        k = np.array([[300,0,100],[0,300,100],[0,0,1]])
        cells = {(0,y,-80) for y in range(-4,4)}
        raw, verified, centered = [], [], []
        for seq, eye_x, pixel_x in ((1, 0., 100.5), (2, .3, 58.)):
            pose = np.eye(4)
            pose[0,3] = eye_x
            def vertical_strip(x, half_width):
                return [[x-half_width,80],[x+half_width,80],
                        [x+half_width,120],[x-half_width,120]]
            strip = vertical_strip(pixel_x, .4)
            seen = centers_in_silhouette(cells, strip, pose, k, 200, 200)
            center_x = 100 + 300 * (.0125-eye_x) / (79.5*SUPPORT_CELL_M)
            true_hits = centers_in_silhouette(cells, vertical_strip(center_x, .4), pose, k, 200, 200)
            raw.append(Observation(seq, "electrical wire bundle", pose[:3,3], cells))
            verified.append(Observation(seq, "electrical wire bundle", pose[:3,3], seen))
            centered.append(Observation(seq, "electrical wire bundle", pose[:3,3], true_hits))
        self.assertTrue(regions_for(confirm(raw)))
        self.assertFalse(regions_for(confirm(verified)))
        self.assertEqual(len(regions_for(confirm(centered))[0]["cells_xyz"]), len(cells))

    def test_first_surface_only_multiview_only(self):
        # Two registered photos observe a small planar fixture in front of a wall.
        # GLB uses Y-up. The front surface is at world z = -2 m, the wall is at -3.
        scene = o3d.t.geometry.RaycastingScene()
        vertices = [[x, -depth, y] for depth in (2, 3) for x,y in ((-2,-2),(2,-2),(2,2),(-2,2))]
        scene.add_triangles(o3d.core.Tensor(vertices, dtype=o3d.core.Dtype.Float32),
                            o3d.core.Tensor([[0,1,2],[0,2,3],[4,5,6],[4,6,7]], dtype=o3d.core.Dtype.UInt32))
        K = np.array([[300,0,100],[0,300,100],[0,0,1]])
        photos = []
        for i, eye_x in enumerate((0., .3)):
            pose = np.eye(4)
            pose[0,3] = eye_x
            x = 100 - 150*eye_x
            row = dict(class_name="electrical outlet", xyxy=[x-10,90,x+10,110])
            visible = visible_cells(scene, sample_pixels(row,200,200), pose, K)
            self.assertTrue(all(-2.03 < z*SUPPORT_CELL_M < -1.97 for _,_,z in visible))
            photos.append(Observation(i, row["class_name"], pose[:3,3], visible))
        self.assertFalse(regions_for(confirm([photos[0]])))
        duplicate = Observation(2, photos[0].label, photos[0].eye, photos[0].cells)
        self.assertFalse(regions_for(confirm([photos[0],duplicate])))
        wrong_label = Observation(1, "survey prism", photos[1].eye, photos[1].cells)
        self.assertFalse(regions_for(confirm([photos[0],wrong_label])))
        regions = regions_for(confirm(photos))
        self.assertGreater(len(regions), 0)
        self.assertEqual(regions[0]["observations"], [0,1])


if __name__ == "__main__":
    unittest.main()
