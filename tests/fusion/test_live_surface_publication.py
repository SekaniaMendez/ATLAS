"""Exercise live publication and recovery independently of the YOLO checkpoint."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

from tools.fusion.live_object_worker import Worker, publish


class TestSurfacePublication(unittest.TestCase):
    def test_rgb_observations_share_a_fused_surface_across_sectors_and_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            worker = Worker(root/"sectores-foto",root/"objetos-en-vivo","prueba")
            geometry = {"status":"rgb_only","width_m":None,"height_m":None,"center_m":None}
            detection = {"class_name":"electrical outlet","polygon":[[2,2],[8,2],[8,9],[2,9]],
                         "confidence":.8,"geometry":geometry}

            def combined(segment,view,sector,prepared,camera):
                count = int(view)-10
                return [dict(id="mv-000001", status="accumulating", views=count, raw_returns=4*count,
                             unique_points=3*count, mesh_area_m2=0., view_span_deg=8.*(count-1),
                             vertices_m=[[0.,0.,1.]], triangles=[], guidance={"status":"more_views"},
                             single_view_mesh={"vertices_m":[[0.,0.,1.]],"triangles":[]})]

            worker.accumulator.observe_prepared = Mock(side_effect=combined)
            for sector in (1,2):
                view = str(10+sector)
                record = dict(key="rgb",sector=sector,view=view,session="prueba",segment=3,
                              width=16,height=12,inference_ms=10.,surface_inputs=[{}],
                              camera_position_m=[sector*.1,2.,1.],observations=[detection])
                publish(worker.records/f"{sector}-{view}-rgb.json",record)
                worker.apply(record)
            worker.status("ready")
            self.assertEqual(len(worker.tracks),1)
            self.assertEqual(len(worker.surfaces),1)
            self.assertEqual(worker.latest["observations"][0]["track_id"],"obj-000001")
            summary = worker.latest["observations"][0]["multiview"]
            self.assertEqual(summary["views"],2)
            self.assertNotIn("vertices_m",summary)
            path = worker.out/"superficies/mv-000001.json"
            measured = json.loads(path.read_text())
            self.assertEqual(measured["last_view"],"12")
            self.assertEqual(measured["last_camera_position_m"],[.2,2.,1.])
            self.assertIn("single_view_mesh",measured)
            restored = Worker(worker.sectors,worker.out,worker.session)
            restored.accumulator.observe_prepared = Mock(side_effect=combined)
            restored.restore()
            self.assertEqual(restored.tracks,worker.tracks)
            self.assertEqual(restored.surfaces,worker.surfaces)
            self.assertEqual(json.loads(path.read_text()),measured)
            self.assertIn("back",restored.tracks["obj-000001"]["pending_faces"])


if __name__ == "__main__":
    unittest.main()
