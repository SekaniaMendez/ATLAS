import hashlib
import tempfile
import unittest
from pathlib import Path
from io import BytesIO

try:
    import numpy as np
    import open3d
    import shapely
    from PIL import Image
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(f"Requiere el entorno de geometría: {exc.name}") from exc

from tools.fusion.export_adaptive_route import Route, base_arrays, gltf_positions
from tools.fusion.mesh_survey_detail import run
from tools.fusion.pack_photo_sectors import write_glb


class SurveyDetailMeshTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.base = self.folder/'base.glb'
        self.layer = self.folder/'layer'
        self.layer.mkdir()
        self.destination = self.folder/'detail.glb'
        face = np.array([[0,1,2]],dtype='<u4')
        self.points = np.array([[-.1,-.1,0],[.1,-.1,0],[0,.1,0]],dtype='<f4')
        uv = np.array([[0,0],[1,0],[.5,1]],dtype='<f4')
        jpeg = BytesIO()
        Image.new('RGB',(3,3),'red').save(jpeg,format='JPEG')
        parts = [(str(i),gltf_positions(self.points+[i,0,0]),uv,face,jpeg.getvalue()) for i in range(2)]
        write_glb(parts,self.base)

    def evidence(self, height=.002, projection_inside=True):
        # Repeat the same neighborhood in independent half-second epochs.
        held = np.array([[x,y,height] for x,y in [(-.001,0),(0,.001),(.001,0),(0,-.001),(.0005,0),(-.0005,0)]])
        np.savez(self.layer/'detalle.npz',xyz=[[0.,0.,.002]],cell_m=[.02],
                 support_min=[[-.01,-.01,-.01 if projection_inside else .001]],
                 support_max=[[.01,.01,.01]],held_xyz=held,
                 held_epoch=[3,3,8,8,4,9],held_leaf=np.zeros(6,dtype=int))

    def test_supported_patch_preserves_texture_boundary_and_other_material(self):
        self.evidence()
        report = run(self.base,self.layer,self.destination)
        self.assertEqual(report['accepted'],1)
        self.assertGreater(report['held_return_distances_full_mesh']['confirmation']['gain_mm'],0.5)
        self.assertEqual(report['base'],'base.glb')
        self.assertEqual(report['layer'],'layer')
        base, result = Route(self.base), Route(self.destination)
        self.assertEqual(base.doc['materials'],result.doc['materials'])
        _, texpos, texuv, indices, jpeg = result.parts[0]
        self.assertEqual(bytes(result.view(jpeg)),bytes(base.view(base.parts[0][-1])))
        pos, _ = base_arrays(result)
        local = pos[indices]
        # Each non-coplanar triangle is strictly contained in the semantic support.
        lifted = local[np.any(local[:,:,2] != 0,axis=1)]
        self.assertGreater(len(lifted),0)
        self.assertTrue((np.abs(lifted) < .01).all())
        np.testing.assert_allclose(texuv, (pos[:len(texpos),:2]+.1)/.2,atol=2e-6)
        for source, target in zip(base.parts[1][1:4],result.parts[1][1:4]):
            np.testing.assert_array_equal(source,target)

    def test_held_returns_on_base_reject_changed_surface(self):
        self.evidence(height=0)
        report = run(self.base,self.layer,self.destination)
        self.assertEqual(report['leaves'][0]['status'],'selection_did_not_improve_mesh')
        self.assertEqual(self.base.read_bytes(),self.destination.read_bytes())
        self.assertEqual(report['base_sha256'],hashlib.sha256(self.base.read_bytes()).hexdigest())
        with self.assertRaises(FileExistsError):
            run(self.base,self.layer,self.destination)

    def test_projection_outside_confirmed_cell_keeps_mesh(self):
        self.evidence(projection_inside=False)
        report = run(self.base,self.layer,self.destination)
        self.assertEqual(report['leaves'][0]['status'],'edge_offset_or_projection_outside_support')
        self.assertTrue(report['byte_identical_to_base'])

    def test_empty_overlay_reuses_the_photographed_surface(self):
        np.savez(self.layer/'detalle.npz',xyz=np.empty((0,3)))
        report = run(self.base,self.layer,self.destination)
        self.assertEqual(report['candidates'],0)
        self.assertEqual(self.base.read_bytes(),self.destination.read_bytes())


if __name__ == '__main__':
    unittest.main()
