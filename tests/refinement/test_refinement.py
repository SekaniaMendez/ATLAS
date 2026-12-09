import json,struct,tempfile,unittest,zlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.refinement.raw_capture import CaptureReader,POINT
from tools.refinement.poses import PoseTrack
from tools.refinement.loops import validate_pair,optimize_graph
from tools.refinement.reintegrate import OBS,robust_voxels
from tools.refinement.controls import validate_controls,TEMPLATE

def record(payload):return struct.pack('<II',len(payload),zlib.crc32(payload))+payload

def capture_bytes():
    p=np.zeros(4,dtype=POINT);p['x']=[1,2,3,.2];p['tag']=[0,2,0,0];p['offset']=[0,1,2,3]
    event=struct.pack('<BQQIQBIBII',1,0,0,1,1000,0,1,0,10,len(p))+p.tobytes()
    return b'ATLCAP01'+record(struct.pack('<I',2)+b'{}')+record(event)+record(struct.pack('<BQ',0,1))

class RawTests(unittest.TestCase):
    def test_crc_footer_filter_and_point_times(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'events.atlas';p.write_bytes(capture_bytes());reader=CaptureReader(p);b=list(reader.batches());self.assertEqual(len(b[0][0]),2);self.assertEqual(b[0][1].tolist(),[1000,1002]);self.assertTrue(reader.stats['complete']);self.assertEqual(reader.stats['raw_points'],4)
    def test_corruption_and_missing_footer_rejected(self):
        for kind in ['crc','footer']:
            with tempfile.TemporaryDirectory() as td:
                p=Path(td)/'events.atlas';data=bytearray(capture_bytes())
                if kind=='crc':data[70]^=1
                else:data=data[:-17]
                p.write_bytes(data)
                with self.assertRaises(ValueError):list(CaptureReader(p).batches())

class PoseTests(unittest.TestCase):
    def test_per_point_pose_and_no_gap_extrapolation(self):
        t=np.array([1000000000,1100000000,1200000000,2000000000]);p=np.c_[np.arange(4),np.zeros((4,2))];r=Rotation.from_rotvec(np.c_[np.zeros((4,2)),[0,.1,.2,.3]]);track=PoseTrack(t,p,r.as_quat());xyz,rot,valid=track.sample(np.array([999000000,1050000000,1500000000]));self.assertEqual(valid.tolist(),[False,True,False]);self.assertAlmostEqual(xyz[1,0],.5);self.assertAlmostEqual(rot[1].magnitude(),.05)

class ClosureTests(unittest.TestCase):
    def test_true_revisit_passes_but_moving_single_door_is_rejected(self):
        rng=np.random.default_rng(7);u=rng.uniform(-2,2,(6000,2));points=np.vstack([np.c_[u,np.zeros(len(u))],np.c_[u[:,0],np.full(len(u),2),u[:,1]],np.c_[np.full(len(u),2),u]])
        T=np.eye(4);T[:3,:3]=Rotation.from_rotvec([.01,-.012,.015]).as_matrix();T[:3,3]=[.04,-.03,.02];source=np.einsum('nj,ji->ni',points-T[:3,3],T[:3,:3]);source+=rng.normal(0,.001,source.shape)
        metrics,result=validate_pair(source,points,np.eye(4));self.assertTrue(metrics['accepted'],metrics);self.assertLess(np.linalg.norm(result-T),.025)
        door=np.c_[u,np.zeros(len(u))];m,_=validate_pair(door+[0,0,.08],door,np.eye(4));self.assertFalse(m['accepted']);self.assertIn(m['reason'],['single_plane_or_parallel_structure','unobservable_geometry','nonreciprocal_alignment'])
    def test_moving_door_cannot_drag_static_room_alignment(self):
        rng=np.random.default_rng(12);u=rng.uniform(-2,2,(5000,2));room=np.vstack([np.c_[u,np.zeros(len(u))],np.c_[u[:,0],np.full(len(u),2),u[:,1]],np.c_[np.full(len(u),2),u]])
        d=rng.uniform(-1,1,(1800,2));door=np.c_[np.zeros(len(d)),d[:,0],d[:,1]+1];a=np.vstack([room,door+[.25,0,0]]);b=np.vstack([room,door]);m,T=validate_pair(a,b,np.eye(4));self.assertLess(np.linalg.norm(T[:3,3]),.02);self.assertLess(Rotation.from_matrix(T[:3,:3]).magnitude(),.02)
    def test_pose_graph_anchor_and_no_forced_closure(self):
        poses=np.tile(np.eye(4),(5,1,1));poses[:,0,3]=[0,1,2,1.04,.08]
        unchanged,info=optimize_graph(poses,[]);np.testing.assert_array_equal(unchanged,poses);self.assertFalse(info['optimized'])
        loop={'i':0,'j':4,'measurement':np.eye(4).tolist(),'kind':'loop','translation_sigma_m':.04,'rotation_sigma_rad':.02};refined,info=optimize_graph(poses,[loop]);self.assertTrue(info['optimized'],info);np.testing.assert_array_equal(refined[0],poses[0]);self.assertLess(abs(refined[-1,0,3]),.08)

class ConsensusTests(unittest.TestCase):
    def test_duplicate_votes_and_single_view_do_not_create_support(self):
        rows=np.zeros(6,dtype=OBS);rows['xyz']=[.01,.01,.01];rows['epoch']=[0,0,0,1,2,3];rows['origin'][:,0]=[0,0,0,.1,.2,.3]
        out,_=robust_voxels(rows);self.assertEqual(len(out),1);self.assertEqual(out['observations'][0],4)
        rows['epoch']=0;self.assertEqual(len(robust_voxels(rows)[0]),0)
        rows['epoch']=np.arange(6);rows['origin']=0;self.assertEqual(len(robust_voxels(rows)[0]),0)
    def test_outlier_viewpoint_cannot_confirm_stationary_inliers(self):
        rows=np.zeros(4,dtype=OBS);rows['xyz'][:3]=.001;rows['xyz'][3]=.024;rows['epoch']=np.arange(4);rows['origin'][3,0]=.2
        self.assertEqual(len(robust_voxels(rows)[0]),0)

class ControlTests(unittest.TestCase):
    def test_missing_unknown_and_frame_coordinates(self):
        self.assertEqual(validate_controls(None)['status'],'unknown');self.assertEqual(validate_controls(TEMPLATE)['status'],'unknown')
        c={'frames':[{'id':'r','origin_m':[10,20,30],'axes_columns':[[0,1,0],[-1,0,0],[0,0,1]],'wall_normal':[1,0,0],'wall_offset_m':-10,'physical_reference_identified':True}],'measurements':[{'id':'d','reference_frame_id':'r','metric':'distance_to_origin','point':{'coordinate_frame':'reference','xyz_m':[3,4,0]},'measured_distance_m':5,'tolerance_m':.01}]}
        r=validate_controls(c);self.assertEqual(r['before_status'],'pass');self.assertEqual(r['status'],'unknown');self.assertEqual(r['controls'][0]['before_distance_m'],5);self.assertFalse(r['pose_adjusted'])
        c['measurements'][0]['metric']='perpendicular_distance_to_plane';c['measurements'][0]['measured_distance_m']=4;self.assertEqual(validate_controls(c)['before_status'],'pass')
        c['measurements'][0]['refined_point']={'coordinate_frame':'reference','xyz_m':[3,5,0]};self.assertEqual(validate_controls(c)['status'],'fail')
        self.assertEqual(validate_controls(c,refined_map=True)['status'],'unknown')
        c['measurements'][0].pop('refined_point');c['measurements'][0]['metric']='height_difference';c['measurements'][0]['point']={'coordinate_frame':'map','xyz_m':[11,22,33]};c['measurements'][0]['measured_distance_m']=3;c['frames'][0]['axes_columns']=[[1,0,0],[0,0,-1],[0,1,0]];self.assertEqual(validate_controls(c)['before_status'],'pass')

class ReferenceTests(unittest.TestCase):
    def test_confirmed_frame_transforms_origin_axes_and_plane(self):
        from tools.refinement.references import transform_references
        t=np.array([1000000000,1100000000]);q=np.tile([0,0,0,1.],(2,1));base=PoseTrack(t,np.zeros((2,3)),q)
        rotation=Rotation.from_rotvec([0,0,np.pi/2]);new=PoseTrack(t,np.tile([1,2,3.],(2,1)),np.tile(rotation.as_quat(),(2,1)))
        f={'id':'r','origin_m':[2,0,0],'axes_columns':np.eye(3).tolist(),'wall_normal':[1,0,0],'wall_offset_m':-2,'confirmed_timestamp_ns':1050000000}
        r=transform_references({'frames':[f]},base,new)['frames'][0];np.testing.assert_allclose(r['origin_m'],[1,4,3]);np.testing.assert_allclose(r['axes_columns'][0],[0,1,0],atol=1e-12);np.testing.assert_allclose(r['wall_normal'],[0,1,0],atol=1e-12);self.assertAlmostEqual(r['wall_offset_m'],-4)
        f['confirmed_timestamp_ns']=999000000
        with self.assertRaises(ValueError):transform_references({'frames':[f]},base,new)

if __name__=='__main__':unittest.main()
