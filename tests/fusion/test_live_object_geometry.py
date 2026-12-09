import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools.fusion.live_object_geometry import ObjectTracker, load_sector, measure_polygon


class TestLiveObjectGeometry(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        path = Path(self.tmp.name) / "sector.obj"
        # 101×101 top-left texture; each projected pixel corresponds to 1 cm.
        self.uv = np.asarray([[5,5],[95,5],[95,95],[5,95]],float)
        xyz = np.column_stack([self.uv[:,0]/100, np.ones(4), 1-self.uv[:,1]/100])
        obj = ["# atlas_view 81 19 0 0 1", "usemtl foto81"]
        obj.extend("v %f %f %f" % tuple(pt) for pt in xyz)
        obj.extend("vt %.10f %.10f" % ((u+.5)/101, 1-(v+.5)/101) for u,v in self.uv[::-1])
        obj.extend(["f 1/4 3/2 2/3","f 1/4 4/1 3/2"])
        path.write_text("\n".join(obj))
        self.mesh = load_sector(path)

    def test_visible_footprint_and_uv_index(self):
        g = measure_polygon(self.mesh, "foto81", self.uv, 101, 101)
        self.assertEqual(g["status"], "lidar_supported")
        np.testing.assert_allclose(g["center_m"], [.5,1,.5], atol=.012)
        np.testing.assert_allclose([g["width_m"],g["height_m"]],[.90,.90],atol=.015)
        self.assertEqual(g["support"]["vertices_inside"],4)
        self.assertEqual(self.mesh.views["foto81"]["segment_id"],19)
        self.assertGreater(float(np.dot(g["normal_m"],[0,-1,0])),.99)
        self.assertIsNone(measure_polygon(self.mesh,"foto99",self.uv,101,101)["width_m"])

    def test_interpolation_alone_and_collinear_or_split_depth(self):
        box=[[30,30],[70,30],[70,70],[30,70]]
        no_hits=measure_polygon(self.mesh,"foto81",box,101,101)
        self.assertEqual(no_hits["status"],"rgb_only")
        grid=np.mgrid[32:70:4,32:70:4].reshape(2,-1).T
        x,y=grid.T
        points=np.column_stack([x,y,x/100,np.ones(len(x)),1-y/100])
        g=measure_polygon(self.mesh,"foto81",box,101,101,points=points)
        self.assertEqual(g["status"],"lidar_supported")
        self.assertGreater(g["support"]["returns_inside"],60)
        self.assertLess(g["width_m"],.39)
        np.testing.assert_allclose(g["center_m"],[.5,1,.5],atol=.02)
        self.assertEqual(measure_polygon(self.mesh,"foto81",box,101,101,points=points[x==32])["status"],"rgb_only")
        points[::2,3]+=.5
        self.assertEqual(measure_polygon(self.mesh,"foto81",box,101,101,points=points)["status"],"rgb_only")

    def test_conservative_tracking(self):
        tracker=ObjectTracker()
        g=measure_polygon(self.mesh,"foto81",self.uv,101,101)
        first=tracker.observe("tablero",19,"a",g,view_id="view1")
        self.assertEqual(first["observed_faces"],["front"])
        again=tracker.observe("tablero",19,"a",g,view_id="view1")
        self.assertEqual(again["observations"],1)
        next_frame=tracker.observe("tablero",19,"b",g,view_id="view2")
        self.assertEqual(next_frame["id"],first["id"])
        self.assertEqual(next_frame["observations_supported"],2)
        self.assertIn("back",next_frame["pending_faces"])
        other_same_view=tracker.observe("tablero",19,"c",g,view_id="view2")
        self.assertNotEqual(other_same_view["id"],first["id"])
        ambiguous=tracker.observe("tablero",19,"d",g,view_id="view3")
        self.assertTrue(ambiguous["ambiguous_association"])
        other_segment=tracker.observe("tablero",20,"e",g,view_id="view4")
        self.assertNotEqual(other_segment["id"],first["id"])
        back={**g,"normal_m":(-np.array(g["normal_m"])).tolist()}
        t=tracker.observe("tablero",19,"f",back,view_id="view5",confirmed_track_id=first["id"])
        self.assertEqual(t["observed_faces"],["front","back"])
        rgb=measure_polygon(self.mesh,"missing",self.uv,101,101)
        rgb_track=tracker.observe("logo",19,"h",rgb,view_id="view5")
        self.assertEqual(rgb_track["observed_faces"],[])
        self.assertIsNone(rgb_track["geometry"]["height_m"])

    def test_side_requires_measured_common_edge(self):
        px = np.mgrid[5:96:5,5:96:5].reshape(2,-1).T
        u,v = px.T
        front = np.column_stack([u,v,(u-5)/100,np.ones(len(u)),1-v/100])
        side = np.column_stack([u,v,np.full(len(u),.9),1+(u-5)*.4/90,1-v/100])
        g = measure_polygon(self.mesh, "front-photo", self.uv, 101,101,[.4,0,.5],front)
        h = measure_polygon(self.mesh, "side-photo", self.uv, 101,101,[2,1.2,.5],side)
        tracker=ObjectTracker()
        first=tracker.observe("panel",9,"a",g)
        same=tracker.observe("panel",9,"b",h)
        self.assertEqual(first["id"],same["id"])
        self.assertEqual(same["observed_faces"],["front","right"])
        self.assertIn("back",same["pending_faces"])
        self.assertEqual(same["surfaces"]["right"]["material"],"side-photo")
        self.assertTrue(same["surfaces"]["front"]["footprint_world_m"])
        displaced=side.copy()
        displaced[:,2] += .08
        # A separate parallel enclosure located nearby must not gain the first panel's side.
        shifted = measure_polygon(self.mesh,"offset-photo",self.uv,101,101,[2,1.2,.5],displaced)
        self.assertNotEqual(first["id"],tracker.observe("panel",9,"c",shifted)["id"])
        reversed_view={**g,"normal_m":(-np.array(g["normal_m"])).tolist()}
        independent=ObjectTracker()
        a=independent.observe("panel",9,"x",g)
        b=independent.observe("panel",9,"y",reversed_view)
        self.assertNotEqual(a["id"],b["id"])
        # Points near only one endpoint cannot certify the seam across the rest of the face.
        poor={**h,"support":{**h["support"],"edge_samples_m":h["support"]["edge_samples_m"][:2]}}
        single=ObjectTracker()
        self.assertNotEqual(single.observe("panel",8,"x",g)["id"],single.observe("panel",8,"y",poor)["id"])

if __name__ == "__main__":
    unittest.main()
