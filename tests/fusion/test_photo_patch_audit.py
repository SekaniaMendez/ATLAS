import unittest
from unittest.mock import patch

try:
    import numpy as np
    from tools.fusion import check_photo_patch_views as check
except ImportError:
    check = None


@unittest.skipIf(check is None, "Requiere las bibliotecas de reconstrucción fotográfica.")
class IndependentViewAuditTest(unittest.TestCase):
    def test_different_capture_clusters_get_independent_votes(self):
        class Recorded:
            def __init__(self):
                self.poses = {}
                for i in range(100):
                    m = np.eye(4)
                    m[0,3] = i*.02
                    self.poses[i] = m

            def timestamp(self, seq):
                return .2*seq

            def calibration(self, seq):
                return np.array([[400,0,500],[0,400,400],[0,0,1]]), 1000, 800

        cameras = Recorded()
        forbidden = set(range(0,100,4))
        strata = check.audit_strata(cameras, np.array([[0.,0.,-4.]]), 0, forbidden)
        selected = [ids[0] for ids in strata]
        self.assertTrue(3 <= len(selected) <= 12)
        self.assertTrue(set(selected).isdisjoint(forbidden))
        self.assertTrue(min(selected)<12 and max(selected)>87)

    def test_transfer_gain_on_earlier_groups_cannot_override_trajectory_loss(self):
        # Reproduces the short capture case: strong initial matches and degraded new views.
        def scores(before,after):
            return {'center_detail_mae':[before,after], 'center_rgb_mae':[before,after],
                    'boundary_mae':[2.,2.], 'rim_rgb_mae':[5.,5.]}

        self.assertTrue(check.select_policy([scores(10,9)]*4)[0])
        with patch.object(check, 'audit_strata', return_value=[[1],[2],[3]]), \
             patch.object(check, 'frame_score', side_effect=[(dict(scores(10,11),frame=i),[]) for i in (1,2,3)]):
            class Cams:
                poses = {i: np.eye(4) for i in range(4)}
            for i in range(4):
                Cams.poses[i][0,3] = i*.15
            rec = {'views':[]}
            ok,_ = check.audit(None, None, np.array([[0.,0.,-2.]]), Cams(), 0, set(), rec)
        self.assertFalse(ok)
        self.assertEqual(rec['audit']['sampled_frames'],[1,2,3])
        self.assertGreater(rec['audit']['view_direction_span_deg'],2)


if __name__ == '__main__':
    unittest.main()
