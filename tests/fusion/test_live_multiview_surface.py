"""Local surface evidence, identity and directions from registered synthetic pinhole views."""
import unittest
from unittest.mock import patch

import numpy as np

from tools.fusion.live_multiview_surface import EDGE_M, LiveSurfaceAccumulator


def picture(eye, front, centers=(0.,), wall_only=False, half_width=.061):
    # A vertical wall at y=0, optionally with sockets that protrude by 5 cm.
    eye = np.array(eye,float)
    def project(xyz):
        ray = np.array(xyz,float)-eye
        return np.column_stack([320+800*ray[:,0]/ray[:,1],240-800*ray[:,2]/ray[:,1]])
    wall = np.array([[x,0.,z] for x in np.arange(-.34,.35,.019) for z in np.arange(-.18,.19,.019)])
    objects = []
    world = []
    visible = np.ones(len(wall),bool)
    for c in centers:
        corners = np.array([[c+x,-.05,z] for x,z in [(-half_width,-.046),(half_width,-.046),(half_width,.046),(-half_width,.046)]])
        uv = project(corners)
        objects.append(dict(class_name="electrical outlet",confidence=.8,polygon=uv.tolist()))
        if not wall_only:
            # Foreground measurements remove the hidden wall in this silhouette.
            xy = project(wall)
            inside = ((xy>=uv.min(0)) & (xy<=uv.max(0))).all(1)
            visible &= ~inside
            world.extend([[c+x,-.05,z] for x,z in front])
    xyz = np.round(np.vstack([wall[visible],np.array(world).reshape(-1,3)]),6)
    return objects,np.column_stack([project(xyz),xyz])


class MultiviewSurfaceTest(unittest.TestCase):
    def test_supported_mesh_and_latest_single_view(self):
        a = LiveSurfaceAccumulator()
        snapshots = []
        for i,xcam in enumerate([-.20,0.,.20]):
            front = [(x,z) for x in np.arange(-.05+i*.006,.055,.023)
                     for z in np.arange(-.034+i*.003,.038,.022)]
            # Every exposure alone supports small local triangles.
            eye = [xcam,-1.5,.09]
            objects,points = picture(eye,front)
            snapshots.append(a.observe(3,str(i),i,objects,points,eye)[0])
        result = snapshots[-1]
        self.assertEqual(len({s["id"] for s in snapshots}),1)
        self.assertEqual(result["views"],3)
        self.assertEqual(result["status"],"mesh_supported")
        self.assertEqual(result["last_view"],"2")
        self.assertEqual(result["last_camera_position_m"],eye)
        self.assertTrue(result["pending_back"])
        verts,faces = np.array(result["vertices_m"]),np.array(result["triangles"])
        self.assertTrue(np.allclose(verts[:,1],-.05,atol=.0001))
        edges = verts[faces] - np.roll(verts[faces],1,axis=1)
        self.assertLessEqual(np.linalg.norm(edges,axis=2).max(), EDGE_M+.00001)
        single = result["single_view_mesh"]
        self.assertGreater(result["mesh_area_m2"],single["mesh_area_m2"])
        self.assertEqual(single["view"],"2")
        g = result["guidance"]
        self.assertTrue(set(g["supported_azimuths_deg"])<=set(g["sampled_azimuths_deg"]))
        centre = np.asarray(result["center_m"])
        delta = np.array(eye)-centre
        yaw = np.degrees(np.arctan2(delta[1],delta[0]))
        desired = np.degrees(np.arctan2(g["direction_world"][1],g["direction_world"][0]))
        self.assertAlmostEqual((desired-yaw+180)%360-180,g["relative_yaw_deg"],places=1)
        self.assertEqual(a.observe(3,"2",2,objects,points,eye)[0], result)
        self.assertEqual(a.observe(4,"2",2,objects,points,eye)[0]["views"],1)

    def test_wall_only_cannot_gain_surface_and_duplicates_do_not_count(self):
        a = LiveSurfaceAccumulator()
        for i,xcam in enumerate([-.12,0.,.12]):
            eye = [xcam,-1.5,.09]
            objects,points = picture(eye,[],wall_only=True)
            objects.append(dict(objects[0],confidence=.35))
            first,duplicate = a.observe(1,i,1,objects,points,eye)
            self.assertIsNone(duplicate)
            self.assertEqual(first["views"],i+1)
            self.assertEqual(first["foreground_points"],0)
            self.assertFalse(first["triangles"])
            self.assertTrue(first["pending_back"])
        old = first
        latest = a.observe(1,4,1,objects,points,eye)[0]
        self.assertEqual(latest["raw_returns"],old["raw_returns"])
        self.assertEqual(latest["unique_points"],old["unique_points"])
        self.assertEqual(latest["last_view"],str(i))
        self.assertEqual(latest["single_view_mesh"]["view"],"4")

    def test_neighboring_objects_stay_distinct_and_rear_is_unknown(self):
        a = LiveSurfaceAccumulator()
        for i,xcam in enumerate([0.,.13,-.13]):
            eye = [xcam,-1.5,.06]
            front = [(x,z) for x in [-.03,-.015,0,.015,.03] for z in [-.02,0,.02]]
            objects,pts = picture(eye,front,centers=(-.045,.045),half_width=.034)
            outputs = a.observe(5,i,1,objects,pts,eye)
            self.assertNotEqual(outputs[0]["id"],outputs[1]["id"])
            self.assertEqual([r["views"] for r in outputs],[i+1]*2)
            self.assertTrue(all(r["pending_back"] for r in outputs))
        self.assertEqual(a.observe(None,"new",1,objects,pts,eye),[None,None])
        self.assertEqual(a.observe(5,"new",1,objects,None,eye),[None,None])

    @patch("tools.fusion.live_multiview_surface.MAX_VIEWS", 4)
    def test_new_angle_replaces_redundant_view_in_a_full_track(self):
        a = LiveSurfaceAccumulator()
        for i,xcam in enumerate([-.20,-.15,-.10,0.,.6]):
            front = [(x,z) for x in [-.04,-.02,0,.02,.04] for z in [-.03,-.01,.01,.03]]
            eye = [xcam,-1.5,.06]
            obj,pts = picture(eye,front)
            r = a.observe(1,i,1,obj,pts,eye)[0]
        self.assertEqual(r["id"],"mv-000001")
        self.assertEqual(r["observations"],4)
        self.assertEqual(r["last_view"],"4")
        self.assertGreater(r["view_span_deg"],23.)
        self.assertTrue(r["triangles"])

    def test_local_triangulation_preserves_a_gap(self):
        a = LiveSurfaceAccumulator()
        for i,xcam in enumerate([.20,-.2]):
            eye = [xcam,-1.5,.06]
            front = [(sign*(x+i*.002), z+i*.001) for sign in [-1,1]
                     for x in [.029,.04,.05] for z in [-.03,-.01,.01,.03]]
            obj,pts = picture(eye,front)
            result = a.observe(1,i,1,obj,pts,eye)[0]
        t=np.array(result["vertices_m"])[result["triangles"]]
        self.assertGreater(len(t),0)
        self.assertTrue(np.all((t[:,:,0]>0).all(1)|(t[:,:,0]<0).all(1)))


if __name__ == "__main__":
    unittest.main()
