import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from tools.refinement.semantic_voxel_detail import build, MIN_CELL_M, refine_region, region_rows, support_mask, verify_crop


def observations(n):
    rng = np.random.default_rng(42)
    xyz = rng.uniform([.00015,.007,.001], [.0398,.017,.038], (n,3))
    epochs = rng.integers(0,45,n,dtype='i4')
    origins = np.column_stack((np.linspace(0,1.,45), np.zeros((45,2))))
    return xyz, epochs, origins, rng


class SemanticVoxels(unittest.TestCase):
    def test_well_measured_crease_reaches_limit_and_representatives_are_observed(self):
        xyz, epochs, origins, rng = observations(160000)
        xyz[:,2] = .0092 + 1.15*abs(xyz[:,0]-.01178) + rng.normal(0,.000018,len(xyz))
        leaves, report = refine_region(xyz,epochs,origins)
        self.assertEqual(report['finest_observed_leaf_m'],MIN_CELL_M)
        fitted_x = set(xyz[epochs%5 < 3,0])
        for key, width, point, _, _ in leaves:
            self.assertIn(point[0],fitted_x)
            np.testing.assert_array_equal(np.floor(point/width).astype(int),key)
        audit = report['audit_by_child_m']['0.00125']
        self.assertGreater(audit['median_parent_error_m'],audit['median_children_error_m'])

    def test_plane_noise_and_single_view(self):
        xyz, epochs, origins, rng = observations(15000)
        for noise in (.00002,.005):
            xyz[:,2] = .015+.06*xyz[:,0]+rng.normal(0,noise,len(xyz))
            leaves, _ = refine_region(xyz,epochs,origins)
            self.assertEqual(leaves, [])
        xyz[:,2] = .0092 + 1.15*abs(xyz[:,0]-.01178)
        leaves, _ = refine_region(xyz,epochs,origins*0.)
        self.assertEqual(leaves, [])

    def test_negative_keys_and_gap_between_regions(self):
        rows = np.array([[-2,0,0], [1,0,0]], dtype='<i8')
        xyz = np.array([[-.041,.001,.001],[-.001,.001,.001],[.03,.001,.001]])
        np.testing.assert_array_equal(support_mask(xyz,rows,.025),[True,False,True])

    def test_shared_index_preserves_source_order_and_overlap_on_negative_boundaries(self):
        def roi(side,cells):
            return {'cells_m':side,'cells_xyz':cells,'observations':[1,2]}
        regions = [roi(.025,[[-1,0,0],[-2,0,0],[-1,0,0]]),
                   roi(.025,[[0,0,0],[-1,0,0]]),roi(.05,[[-1,0,0]]),roi(.05,[[99,99,99]])]
        boundary = -.025
        x = [0.,boundary,np.nextafter(boundary,-np.inf),.001,-.05,0.,np.nextafter(boundary,0.),-.02]
        points = np.column_stack((x,np.zeros((len(x),2))))
        expected = [np.flatnonzero(support_mask(points,np.asarray(r['cells_xyz'],dtype='<i8'),r['cells_m']))
                    for r in regions]
        for new, old in zip(region_rows(points,regions,block_size=3),expected,strict=True):
            np.testing.assert_array_equal(new,old)

    def test_indexed_build_is_byte_identical_to_independent_masks(self):
        xyz, epoch, origins, _ = observations(20000)
        xyz[:,2] = .0092 + 1.15*abs(xyz[:,0]-.01178)
        xyz[:,0] -= .04
        regions = []
        for i,side in enumerate((.025,.02)):
            cells = np.unique(np.floor(xyz/side).astype('i8'),axis=0)
            regions.append({'id':str(i),'class_name':'fixture','observations':[1,2],
                            'cells_m':side,'cells_xyz':cells.tolist()})
        def independent_masks(points,regions):
            for roi in regions:
                mask = support_mask(points,np.asarray(roi['cells_xyz'],dtype='<i8'),roi['cells_m'])
                yield np.flatnonzero(mask)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, a in [('xyz',xyz),('epoch',epoch),('origins',origins)]:
                np.save(root/f'{name}.npy',a)
            spec = root/'regions.json'
            spec.write_text(json.dumps({'regions':regions,'session':'bench','frame':'SLAM_Z_UP'}))
            (root/'resumen.json').write_text(json.dumps({'stride':1,'sesion_captura':'bench'}))
            with patch('tools.refinement.semantic_voxel_detail.region_rows',independent_masks):
                expected = build(spec,root,root/'reference')
            actual = build(spec,root,root/'indexed')
            self.assertGreater(actual['points'],0)
            self.assertEqual(actual,expected)
            for filename in ('detalle.ply','detalle.npz','metricas.json'):
                self.assertEqual((root/'indexed'/filename).read_bytes(),(root/'reference'/filename).read_bytes())

    def test_empty_semantic_support_and_wrong_raw_session(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = {'session':'test','frame':'SLAM_Z_UP','regions':[]}
            file = root/'regions.json'
            file.write_text(json.dumps(spec))
            report = build(file,root/'absent',root/'empty')
            self.assertEqual(report['points'],0)
            with np.load(root/'empty/detalle.npz') as result:
                self.assertEqual(result['xyz'].shape,(0,3))
            spec['regions'] = [{'id':'one','class_name':'cable','cells_m':.025,
                                'cells_xyz':[[0,0,0]],'observations':[1,2]}]
            file.write_text(json.dumps(spec))
            (root/'resumen.json').write_text(json.dumps({'stride':1,'sesion_captura':'other'}))
            with self.assertRaisesRegex(ValueError,'misma captura'):
                build(file,root,root/'bad')
            self.assertFalse((root/'bad').exists())

    def test_reusing_crop_checks_footprint_and_hash(self):
        with tempfile.TemporaryDirectory() as directory:
            plan = Path(directory)/'source.json'
            plan.write_text(json.dumps({'regions':[{'min_m':[0,0,0],'max_m':[.05,.05,.05]}]}))
            digest = hashlib.sha256(plan.read_bytes()).hexdigest()
            roi = {'cells_xyz':[[1,0,1]],'cells_m':.025}
            verify_crop([roi],digest,'revision',plan)
            with self.assertRaisesRegex(ValueError,'no coincide'):
                verify_crop([roi],'mismatch','revision',plan)
            roi['cells_xyz'].append([2,0,1])
            with self.assertRaisesRegex(ValueError,'fuera del recorte'):
                verify_crop([roi],digest,'revision',plan)


if __name__ == '__main__':
    unittest.main()
