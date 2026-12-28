"""Exercise capture shutdown and the portable session index with a stub probe.

No network sockets, LiDAR SDK or live sensor processes are started.
"""

import json
import laspy
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest


RUNNER = Path(__file__).resolve().parents[2] / "tools/capture/run_session.py"

PROBE = r'''
import json, os, signal, sys, time
from pathlib import Path
root = Path(__file__).resolve().parents[3]
settings = json.loads((root / "fixture.json").read_text())
args = sys.argv[1:]
done = False
def stop(sig, frame):
    global done
    done = True
signal.signal(signal.SIGINT, stop)
(root / "probe-ready").write_text("ready")
deadline = time.monotonic() + 6
while settings.get("wait_probe") and not done and time.monotonic() < deadline:
    time.sleep(.01)
def value(option):
    return Path(args[args.index(option) + 1])
if not settings.get("no_ply"):
    value("--ply").write_text("ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n1 0 0\n0 1 0\n")
if settings.get("truncated_ply"):
    cloud = value("--ply")
    cloud.write_text(cloud.read_text().replace("vertex 3", "vertex 4"))
if settings.get("empty_ply"):
    value("--ply").write_text("ply\nformat ascii 1.0\nelement vertex 0\nend_header\n")
value("--trajectory").write_text("timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id\n1,0,0,0,0,0,0,1,0\n")
value("--session-report").write_text("frame=local metric\nimu_mode=gyro prediction and rotational deskew; stationary gravity initialization\n")
if settings.get("failure_reason"):
    print("[ATLAS SLAM] stopping after fatal error: " + settings["failure_reason"], file=sys.stderr, flush=True)
if "--map" in args:
    value("--map").mkdir()
    (value("--map") / "map.atlas").write_text("stub map")
if "--record" in args:
    value("--record").mkdir()
    if not settings.get("missing_raw"):
        (value("--record") / "events.atlas").write_bytes(b"ATLCAP01 fixture")
sys.exit(settings.get("probe_exit", 0))
'''

class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="atlas session tests ")
        self.root = Path(self.temporary.name)
        probe = self.root / "build/mac-release/apps/atlas_livox_probe"
        probe.parent.mkdir(parents=True)
        probe.write_text("#!" + sys.executable + "\n" + PROBE)
        probe.chmod(0o755)
        config = self.root / "config/livox/mid360.json"
        config.parent.mkdir(parents=True)
        config.write_text("{}")
        self.original = self.root / "output/existing/mapa.ply"
        self.original.parent.mkdir(parents=True)
        self.original.write_text("previous user measurements")
        self.process = None

    def tearDown(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.communicate(timeout=2)
        self.temporary.cleanup()

    def start(self, settings=None, keep=False):
        (self.root / "fixture.json").write_text(json.dumps(settings or {}))
        command = [sys.executable, str(RUNNER), "--root", str(self.root)]
        if keep:
            command.append("--keep-source")
        self.process = subprocess.Popen(command, cwd="/tmp", stdout=subprocess.PIPE,
                                        env={**os.environ, "HOME": str(self.root)},
                                        stderr=subprocess.STDOUT, text=True, start_new_session=True)

    def wait_marker(self, marker):
        deadline = time.monotonic() + 6
        while not (self.root / marker).exists() and time.monotonic() < deadline:
            if self.process.poll() is not None:
                self.fail("Runner exited before marker: " + self.process.communicate()[0])
            time.sleep(.01)
        self.assertTrue((self.root / marker).exists(), marker)

    def finish(self):
        output, _ = self.process.communicate(timeout=15)
        statuses = list((self.root / "output").glob("*/session.json"))
        self.assertEqual(len(statuses), 1, output)
        self.assertEqual(self.original.read_text(), "previous user measurements")
        status = json.loads(statuses[0].read_text())
        return self.process.returncode, statuses[0].parent, status, output

    def test_sigint_closes_live_capture_and_keeps_reconstructable_session(self):
        self.start({"wait_probe": True})
        self.wait_marker("probe-ready")
        index = next((self.root / "output").glob("*/atlas-session.json"))
        self.assertEqual(json.loads(index.read_text())["status"], "capturing")
        self.process.send_signal(signal.SIGINT)
        code, session, status, output = self.finish()
        self.assertEqual(code, 0, output)
        self.assertEqual(status["state"], "complete")
        manifest = json.loads(index.read_text())
        self.assertEqual(manifest["schema"], "atlas-session")
        self.assertEqual(manifest["version"], 2)
        self.assertEqual(manifest["status"], "complete")
        self.assertLessEqual(manifest["started_utc"], manifest["finished_utc"])
        self.assertEqual(manifest["source_ply"], "mediciones.ply")
        cloud = manifest["point_cloud"]
        self.assertEqual((cloud["path"], cloud["units"], cloud["frame"], cloud["format"]),
                         ("mediciones.laz", "m", "slam_local", "laz"))
        self.assertEqual((cloud["points"], cloud["colored_points"]), (3, 0))
        delivery = self.root / "Dev/PC_DATA" / f"{session.name}-{status['session_id'][:8]}.laz"
        self.assertEqual(cloud["published_path"], str(delivery))
        self.assertTrue(delivery.samefile(session / cloud["path"]))
        self.assertIn(str(delivery), output)
        saved = laspy.read(delivery)
        self.assertTrue(saved.header.are_points_compressed)
        self.assertEqual(saved["has_color"].tolist(), [0, 0, 0])
        for entry in (manifest["point_cloud"], manifest["trajectory"], manifest["raw"]):
            self.assertTrue((session / entry["path"]).is_file())
        self.assertTrue((session / manifest["calibration"]["livox_config"]).is_file())
        self.assertIsNone(manifest["camera"])
        self.assertIsNone(manifest["gnss"])
        self.assertFalse((session / "geometria").exists())

    def test_keep_source_preserves_optional_voxel_archive(self):
        self.start({"wait_probe": True}, keep=True)
        self.wait_marker("probe-ready")
        self.process.terminate()
        code, session, status, output = self.finish()
        self.assertEqual(code, 0, output)
        self.assertTrue((session / "mapa/map.atlas").is_file())
        self.assertTrue((session / "mediciones.ply").is_file())

    def test_tracking_failure_publishes_partial_index_and_diagnostic(self):
        reason = "Input queue overflow in a partial acquisition"
        self.start({"probe_exit": 1, "failure_reason": reason})
        code, session, status, output = self.finish()
        self.assertEqual(code, 1, output)
        self.assertEqual(status["error"], reason)
        manifest = json.loads((session / "atlas-session.json").read_text())
        self.assertEqual(manifest["status"], "partial")
        self.assertTrue((session / manifest["raw"]["path"]).is_file())

    def check_missing_measurement(self, setting, key):
        self.start({setting: True})
        code, session, _, message = self.finish()
        self.assertEqual(code, 1, message)
        manifest = json.loads((session / "atlas-session.json").read_text())
        self.assertEqual(manifest["status"], "partial")
        self.assertIsNone(manifest[key])
        self.assertIsNone(manifest["point_cloud"])
        self.assertFalse((session / "mediciones.laz").exists())
        self.assertEqual(list((self.root / "Dev/PC_DATA").glob("*.laz")), [])

    def test_empty_ply_marks_session_partial(self):
        self.start({"empty_ply": True})
        code, session, status, message = self.finish()
        self.assertNotEqual(code, 0, message)
        self.assertIn("vértices", status["error"])
        self.assertEqual(json.loads((session / "atlas-session.json").read_text())["status"], "partial")

    def test_truncated_ply_preserves_partial_capture(self):
        self.start({"truncated_ply": True})
        code, session, status, message = self.finish()
        self.assertNotEqual(code, 0, message)
        self.assertIn("PLY incompleto", status["error"])
        self.assertEqual(json.loads((session / "atlas-session.json").read_text())["status"], "partial")

    def test_missing_ply_preserves_raw(self):
        self.check_missing_measurement("no_ply", "point_cloud")

    def test_missing_raw_is_reported(self):
        self.check_missing_measurement("missing_raw", "raw")


if __name__ == "__main__":
    unittest.main()
