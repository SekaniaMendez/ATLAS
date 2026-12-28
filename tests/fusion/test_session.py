"""Supervisor tests with real local SIGINT-aware child processes, never sensors."""
import contextlib
import io
import laspy
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/fusion"))
import run_session as runner


STUB = r'''
import json, signal, sys, time
from pathlib import Path
role = Path(__file__).stem
root = Path(__file__).parent
configuration = json.loads((root / 'stub-config.json').read_text())
def event(name):
    with (root / 'events.jsonl').open('a') as stream:
        stream.write(json.dumps(dict(role=role, event=name)) + '\n')
stopping = False
def interrupt(*_):
    global stopping
    event('sigint')
    stopping = True
signal.signal(signal.SIGINT, interrupt)
event('ready')
if configuration.get('fail_start') == role:
    event('failed_start')
    if role == 'gnss' and configuration.get('fatal_reason'):
        print('ATLAS GNSS · Error fatal: ' + configuration['fatal_reason'], file=sys.stderr, flush=True)
    raise SystemExit(17)
if role == 'gnss':
    output = Path(sys.argv[sys.argv.index('--output') + 1])
    output.mkdir(parents=True)
    (output / 'session.json').write_text(json.dumps(dict(unique_epochs=1, errors=0)))
elif role == 'probe':
    output = Path(sys.argv[sys.argv.index('--record') + 1])
    output.mkdir(parents=True)
    if not configuration.get('no_raw'):
        (output / 'events.atlas').write_bytes(b'ATLCAP01 fixture')
    ply = Path(sys.argv[sys.argv.index('--ply') + 1])
    header = ('ply\nformat ascii 1.0\nelement vertex 3\nproperty double x\nproperty double y\n'
              'property double z\nproperty uchar reflectivity\nproperty uchar red\n'
              'property uchar green\nproperty uchar blue\nproperty uchar has_color\nend_header\n')
    if not configuration.get('no_ply'):
        ply.write_text(header + '0 0 0 90 90 90 90 0\n1 2 3 80 80 80 80 0\n4 5 6 70 70 70 70 0\n')
    trajectory = Path(sys.argv[sys.argv.index('--trajectory') + 1])
    trajectory.write_text('timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id\n'
                          + ('' if configuration.get('empty_trajectory') else '1,0,0,0,0,0,0,1,0\n'))
    if configuration.get('revisit_warning'):
        print('[ATLAS SLAM] state=tracking scans=8 accepted=8 rejected=0 voxels=50 '
              'rgb_preview_export_voxels=0 live_loop_attempts=1 live_loop_last_reason='
              + json.dumps(configuration['revisit_warning']), flush=True)
started = time.monotonic()
while not stopping:
    if configuration.get('fail_during') == role and time.monotonic() - started > .85:
        event('failed_during')
        if configuration.get('fatal_reason'):
            print('[ATLAS SLAM] stopping after fatal error: ' + configuration['fatal_reason'], flush=True)
        if role == 'probe' and configuration.get('wait_for_joint_stop'):
            deadline = time.monotonic() + 5
            while not stopping and time.monotonic() < deadline:
                time.sleep(.01)
            if not stopping:
                raise SystemExit(23)
        raise SystemExit(19)
    time.sleep(.01)
time.sleep(configuration.get('drain_seconds', .15))
if role == 'probe' and configuration.get('failure_at_shutdown'):
    print('[ATLAS SLAM] capture failed: ' + configuration['failure_at_shutdown'], flush=True)
    raise SystemExit(24)
if role == 'probe' and '--rgb-preview-ply' in sys.argv:
    rgb_path = Path(sys.argv[sys.argv.index('--rgb-preview-ply') + 1])
    colored = '0 0 0 90 0 0 0 1\n1 2 3 80 255 10 20 1\n'
    if configuration.get('no_rgb'):
        colored = ''
    rgb_path.write_text(header.replace('vertex 3', 'vertex ' + str(len(colored.splitlines()))) + colored)
    if '--rgb-full-ply' in sys.argv:
        full = header + (colored or '0 0 0 90 140 140 140 0\n1 2 3 80 140 140 140 0\n') + '4 5 6 70 140 140 140 0\n'
        if configuration.get('misaligned_rgb'):
            full = full.replace('1 2 3 80', '1 2 4 80')
        if configuration.get('wrong_rgb_count'):
            full = full.replace('255 10 20 1', '255 10 20 0')
        Path(sys.argv[sys.argv.index('--rgb-full-ply') + 1]).write_text(full)
event('closed')
'''


class FakeCamera:
    device = "synthetic-phone"
    def __init__(self, root, ready=None):
        self.root, self.ready = root, ready
        self.action = None
        self.request = None
        self.frames = 0
        self.stream_only = False
    def event(self, name):
        with (self.root / "events.jsonl").open("a") as stream:
            stream.write(json.dumps(dict(role="camera", event=name)) + "\n")
    def launch(self):
        self.event("launch")
    def send(self, session, action, host=None, rgb_preview_profile_id=None, stream_only=False):
        if action == "start":
            self.stream_only = stream_only
        self.action = action
        self.request = dict(session_id=session, command_id=str(uuid.uuid4()), action=action)
        if rgb_preview_profile_id is not None:
            self.request["rgb_preview_profile_id"] = rgb_preview_profile_id
        self.event(action)
        return self.request
    def status(self, session, command_id=None):
        if command_id and command_id != self.request["command_id"]:
            return None
        if self.action == "start":
            self.frames += 1
            if self.ready:
                self.ready.set()
        return dict(schema_version=1, session_id=session, command_id=self.request["command_id"],
                    rgb_preview_profile_id=self.request.get("rgb_preview_profile_id"),
                    observed_rgb_only="rgb_preview_profile_id" in self.request,
                    state="recording" if self.action == "start" else "complete", keyframes=0 if self.stream_only else max(1, self.frames),
                    stream_only=self.stream_only, transmitted_frames=self.frames,
                    pose_samples=0 if self.stream_only else 10,
                    recording_directory=None if self.stream_only else "ATLASCaptures/" + str(uuid.uuid4()))
    def deliver_map(self, path):
        self.event("deliver_map")
        self.map_data = path.read_bytes()
    def copy_capture(self, ack, destination, session):
        self.event("copy")
        destination.mkdir()
        (destination / "session.json").write_text(json.dumps({"mac_session_id": session}))
        return dict(complete=True, keyframes=ack["keyframes"], pose_samples=10)


class SupervisorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="atlas-fusion-supervisor-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        home = patch.dict(os.environ, {"HOME": str(self.root)})
        home.start()
        self.addCleanup(home.stop)
        self.config = {"drain_seconds": .15}
        self.save_config()
        for role in ("probe", "gnss", "unrelated"):
            script = self.root / (role + ".py")
            script.write_text("#!" + sys.executable + "\n" + STUB)
            script.chmod(0o755)
        self.paths = dict(probe=self.root / "probe.py", config=self.root / "livox.json",
                          gnss_script=self.root / "gnss.py")
        self.paths["config"].write_text("{}")
        self.output = self.root / "session"
        guide = patch.object(runner, "semantic_capture", return_value=contextlib.nullcontext())
        self.semantic_capture = guide.start()
        self.addCleanup(guide.stop)

    def save_config(self):
        (self.root / "stub-config.json").write_text(json.dumps(self.config))

    def events(self):
        path = self.root / "events.jsonl"
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def run_capture(self, camera=None, seconds=.2, extra=()):
        args = runner.arguments(["--output", str(self.output), "--seconds", str(seconds), *extra])
        if camera is None and not args.without_camera:
            camera = FakeCamera(self.root)
        self.capture_stdout = io.StringIO()
        with contextlib.redirect_stdout(self.capture_stdout):
            result = runner.run_session(args, self.paths, {"synthetic": True}, None, camera)
        return result, json.loads((self.output / "session.json").read_text())

    def test_joint_shutdown_signals_each_owned_child_once_and_copies_after_close(self):
        result, status = self.run_capture()
        self.assertEqual(result, 0, status)
        self.assertEqual(status["state"], "recorded")
        self.assertEqual(status["camera"]["state"], "copied")
        self.assertIn("--require-ui", status["commands"]["lidar"])
        self.assertIn("--live-loop-closure", status["commands"]["lidar"])
        events = self.events()
        for role in ("gnss", "probe"):
            self.assertEqual(events.count(dict(role=role, event="sigint")), 1)
            self.assertEqual(events.count(dict(role=role, event="closed")), 1)
        stop = events.index(dict(role="camera", event="stop"))
        self.assertLess(stop, events.index(dict(role="probe", event="closed")))
        self.assertGreater(events.index(dict(role="camera", event="copy")), events.index(dict(role="probe", event="closed")))
        self.assertFalse(status["gnss_applied_to_slam"])
        self.assertFalse(status["georeferenced_lidar"])

    def assert_partial_measurements(self, option, diagnostic):
        self.config[option] = True
        self.save_config()
        result, report = self.run_capture(extra=("--without-camera", "--without-gnss"))
        self.assertNotEqual(result, 0)
        self.assertEqual(report["state"], "partial")
        self.assertIn(diagnostic, str(report["errors"]))
        manifest = json.loads((self.output / "atlas-session.json").read_text())
        self.assertEqual(manifest["status"], "partial")
        self.assertIsNotNone(manifest["finished_utc"])

    def test_missing_raw_leaves_final_partial_manifest(self):
        self.assert_partial_measurements("no_raw", "raw/events.atlas")

    def test_missing_ply_leaves_final_partial_manifest(self):
        self.assert_partial_measurements("no_ply", "mediciones.ply")

    def test_empty_trajectory_leaves_final_partial_manifest(self):
        self.assert_partial_measurements("empty_trajectory", "poses")

    def test_disabling_live_corrections_keeps_structural_reference_collection(self):
        result, status = self.run_capture(extra=("--without-camera", "--without-gnss", "--no-live-loop-closure"))
        self.assertEqual(result, 0, status)
        command = status["commands"]["lidar"]
        self.assertIn("--no-live-loop-closure", command)
        self.assertNotIn("--live-loop-closure", command)
        self.assertNotIn("--no-structural-references", command)

    def test_view_and_reference_options_reach_capture(self):
        args=runner.arguments(["--without-gnss", "--without-camera"])
        command=runner.probe_command(self.paths,self.output,lidar_view=args.lidar_view,
            lidar_min_range=args.lidar_min_range,structural_references=not args.no_structural_references,
            motion_compensation=not args.no_motion_compensation)
        self.assertEqual(command[command.index("--lidar-view")+1],"cable-front")
        self.assertEqual(command[command.index("--lidar-min-range")+1],"0.85")
        self.assertEqual(command[command.index("--lidar-view-scope")+1],"map")
        self.assertIn("--record",command)
        self.assertNotIn("--no-structural-references",command)
        args=runner.arguments(["--lidar-view","all","--lidar-min-range","0.4",
                               "--no-structural-references","--no-motion-compensation"])
        command=runner.probe_command(self.paths,self.output,lidar_view=args.lidar_view,
            lidar_min_range=args.lidar_min_range,structural_references=not args.no_structural_references,
            motion_compensation=not args.no_motion_compensation)
        self.assertEqual(command[command.index("--lidar-view")+1],"all")
        self.assertIn("--no-motion-compensation",command)
        self.assertIn("--no-structural-references",command)
        self.assertIn("--no-live-loop-closure",command)

    def test_preview_expiry_keeps_geometry_capture_running_and_unverified(self):
        args = runner.arguments(["--output", str(self.output), "--seconds", "2.5", "--without-gnss"])
        preview = dict(phone_to_lidar_offset_ns=-1000, clock_uncertainty_ns=16667771,
                       profile_id="test-profile",
                       lidar_clock="unsynchronized", valid_until_unix_s=time.time()+2,
                       expected_rotation=[1,0,0,0,1,0,0,0,1], expected_translation=[0,0,0])
        camera = FakeCamera(self.root)
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, camera, preview)
        status = json.loads((self.output / "session.json").read_text())
        self.assertEqual(result, 0, status)
        self.assertEqual(status["state"], "recorded")
        self.assertEqual(status["rgb_preview_state"], "expired")
        self.assertIsNone(status["camera_clock_alignment"])
        self.assertEqual(status["camera"]["state"], "copied")
        self.assertIn("--rgb-preview-offset-ns", status["commands"]["lidar"])
        self.assertNotIn("--camera-offset-ns", status["commands"]["lidar"])
        self.assertEqual(status["rgb_export"]["state"], "saved")
        self.assertEqual(status["rgb_export"]["colored_points"], 2)
        self.assertEqual(status["camera"]["confirmed_rgb_profile_id"], "test-profile")
        self.assertFalse(status["rgb_export"]["clock_alignment_verified"])
        self.assertTrue((self.output / "lidar/modelo_rgb_provisional.json").exists())
        events = self.events()
        self.assertLess(events.index(dict(role="camera", event="start")),
                        events.index(dict(role="probe", event="ready")))

    def test_preview_requires_matching_profile_ack_before_starting_lidar(self):
        class WrongProfileCamera(FakeCamera):
            def status(self, *args):
                value = super().status(*args)
                value["rgb_preview_profile_id"] = "unexpected-profile"
                return value
        args = runner.arguments(["--output", str(self.output), "--seconds", ".1", "--without-gnss"])
        preview = dict(profile_id="expected-profile")
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, WrongProfileCamera(self.root), preview)
        status = json.loads((self.output / "session.json").read_text())
        self.assertEqual(result, 2)
        self.assertTrue(any("perfil RGB" in error for error in status["errors"]))
        self.assertFalse(any(event["role"] == "probe" for event in self.events()))
        self.assertIn(dict(role="camera", event="stop"), self.events())

    def test_iphone_shows_only_observed_rgb_but_laz_keeps_all_returns(self):
        args = runner.arguments(["--iphone-rgb", "--without-gnss", "--output", str(self.output), "--seconds", ".1"])
        preview = dict(profile_id="phone-mount", observed_rgb_only=True, continuous_time_sync=True,
                       lidar_clock="unsynchronized", expected_rotation=[1,0,0,0,1,0,0,0,1],
                       expected_translation=[0,0,0])
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, FakeCamera(self.root), preview)
        status = json.loads((self.output / "session.json").read_text())
        self.assertEqual(result, 0, status)
        self.assertEqual(status["rgb_export"]["colored_points"], 2)
        self.assertEqual(status["iphone_map"]["state"], "delivered")
        self.assertEqual(status["camera"]["state"], "copied")
        manifest = json.loads((self.output / "atlas-session.json").read_text())
        self.assertEqual(manifest["status"], "complete")
        self.assertEqual(manifest["version"], 2)
        self.assertEqual(manifest["source_ply"], "lidar/mediciones.ply")
        cloud = manifest["point_cloud"]
        self.assertEqual(cloud["path"], "mediciones.laz")
        self.assertEqual((cloud["points"], cloud["colored_points"], cloud["provisional_colored_points"]), (3, 2, 2))
        delivery = self.root / "Dev/PC_DATA" / f"session-{status['session_id'][:8]}.laz"
        self.assertEqual(cloud["published_path"], str(delivery))
        self.assertTrue(delivery.samefile(self.output / cloud["path"]))
        saved = laspy.read(delivery)
        self.assertEqual(saved.xyz.tolist(), [[0, 0, 0], [1, 2, 3], [4, 5, 6]])
        self.assertEqual(saved["has_color"].tolist(), [1, 1, 0])
        self.assertEqual(saved["color_source"].tolist(), [2, 2, 0])
        self.assertEqual(saved.red.tolist(), [0, 65535, 0])
        self.assertEqual(saved.intensity.tolist(), [90, 80, 70])
        self.assertTrue((self.output / manifest["raw"]["path"]).is_file())
        self.assertTrue((self.output / manifest["camera"]["manifest"]).is_file())
        self.assertTrue((self.output / manifest["calibration"]["rgb_profile"]).is_file())
        self.assertIsNone(manifest["gnss"])
        data = (self.output / "lidar" / status["iphone_map"]["file"]).read_bytes()
        header, points = data.split(b"end_header\n")
        self.assertIn(b"format binary_little_endian 1.0", header)
        self.assertEqual(list(struct.iter_unpack("<fffBBBB", points)),
                         [(0, 0, 0, 0, 0, 0, 1), (1, 2, 3, 255, 10, 20, 1)])
        self.assertFalse(runner.arguments(["--iphone-rgb", "--save-camera-originals"]).stream_only)
        self.assertTrue(runner.arguments(["--iphone-rgb", "--stream-only"]).stream_only)
        self.assertIn("--rgb-full-ply", status["commands"]["lidar"])
        self.assertTrue((self.output / "lidar/raw").is_dir())

    def capture_with_preview(self, **settings):
        self.config.update(settings)
        self.save_config()
        args = runner.arguments(["--iphone-rgb", "--without-gnss", "--output", str(self.output), "--seconds", ".1"])
        preview = dict(profile_id="phone-mount", observed_rgb_only=True, continuous_time_sync=True,
                       lidar_clock="unsynchronized", expected_rotation=[1,0,0,0,1,0,0,0,1],
                       expected_translation=[0,0,0])
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, FakeCamera(self.root), preview)
        return result, json.loads((self.output / "atlas-session.json").read_text())

    def test_zero_camera_matches_still_publishes_all_lidar_returns(self):
        result, manifest = self.capture_with_preview(no_rgb=True)
        self.assertEqual(result, 0, manifest)
        self.assertEqual(manifest["point_cloud"]["colored_points"], 0)
        self.assertEqual(laspy.read(self.output / "mediciones.laz")["has_color"].tolist(), [0, 0, 0])

    def test_mismatched_color_geometry_never_publishes_a_miscolored_map(self):
        result, manifest = self.capture_with_preview(misaligned_rgb=True)
        self.assertEqual(result, 2, manifest)
        self.assertEqual(manifest["status"], "partial")
        self.assertIsNone(manifest["point_cloud"])
        self.assertFalse((self.output / "mediciones.laz").exists())
        self.assertEqual(list((self.root / "Dev/PC_DATA").glob("*.laz")), [])
        self.assertTrue((self.output / manifest["source_ply"]).is_file())

    def test_missing_rgb_matches_fail_before_publication(self):
        result, manifest = self.capture_with_preview(wrong_rgb_count=True)
        self.assertEqual(result, 2, manifest)
        self.assertIsNone(manifest["point_cloud"])
        self.assertFalse((self.output / "mediciones.laz").exists())

    def test_semantic_worker_and_probe_share_the_session_directory(self):
        directory = self.output.resolve() / "semantic"
        self.semantic_capture.return_value = contextlib.nullcontext(directory)
        weights = self.root / "modelo-guia.pt"
        weights.touch()
        outlets = self.root / "modelo-tomas.pt"
        outlets.touch()
        args = runner.arguments(["--iphone-rgb", "--without-gnss", "--output", str(self.output),
                                 "--seconds", ".1", "--modelo-guia", str(weights), "--modelo-tomas", str(outlets)])
        preview = dict(profile_id="phone-mount", observed_rgb_only=True, continuous_time_sync=True,
                       lidar_clock="unsynchronized", expected_rotation=[1,0,0,0,1,0,0,0,1],
                       expected_translation=[0,0,0])
        with patch.object(runner, "check_probe_options") as check, contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, FakeCamera(self.root), preview)
        self.assertEqual(result, 0)
        check.assert_called_once_with(self.paths["probe"], runner.ROOT, require_semantic_guide=True)
        self.semantic_capture.assert_called_once_with(self.output.resolve(), enabled=True, weights=weights,
                                                      outlet_weights=outlets)
        command = json.loads((self.output / "session.json").read_text())["commands"]["lidar"]
        self.assertEqual(command[command.index("--semantic-guide") + 1], str(directory))

    def test_stream_only_closes_phone_without_requesting_originals(self):
        args = runner.arguments(["--iphone-rgb", "--stream-only", "--without-gnss",
                                 "--output", str(self.output), "--seconds", ".1"])
        preview = dict(profile_id="phone-mount", observed_rgb_only=True, continuous_time_sync=True,
                       lidar_clock="unsynchronized", expected_rotation=[1,0,0,0,1,0,0,0,1],
                       expected_translation=[0,0,0])
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, FakeCamera(self.root), preview)
        manifest = json.loads((self.output / "atlas-session.json").read_text())
        self.assertEqual(result, 0, manifest)
        self.assertEqual(manifest["camera"]["status"], "streamed")
        self.assertIsNone(manifest["camera"]["manifest"])
        self.assertFalse((self.output / "camera").exists())

    def test_gnss_calibration_travels_with_session_for_offline_adjustment(self):
        config = self.root / "survey-config.json"
        config.write_text('{"field_note":"survey profile supplied by operator"}')
        code, status = self.run_capture(extra=("--without-camera", "--georeference-config", str(config)))
        self.assertEqual(code, 0, status)
        manifest = json.loads((self.output / "atlas-session.json").read_text())
        self.assertEqual((self.output / manifest["calibration"]["georeference"]).read_text(), config.read_text())
        self.assertTrue((self.output / manifest["gnss"]["manifest"]).is_file())
        self.assertFalse((self.output / "georeference").exists())

    def test_phone_transfer_failure_preserves_map_and_requested_camera_originals(self):
        class TransferFailure(FakeCamera):
            def deliver_map(self, path):
                raise runner.DeviceError("transfer interrupted")

        args = runner.arguments(["--iphone-rgb", "--save-camera-originals", "--without-gnss",
                                 "--output", str(self.output), "--seconds", ".1"])
        preview = dict(profile_id="phone-mount", observed_rgb_only=True, continuous_time_sync=True,
                       lidar_clock="unsynchronized", expected_rotation=[1,0,0,0,1,0,0,0,1],
                       expected_translation=[0,0,0])
        with contextlib.redirect_stdout(io.StringIO()), patch.object(runner, "PHONE_MAP_LIMIT", 1):
            result = runner.run_session(args, self.paths, {}, None, TransferFailure(self.root), preview)
        status = json.loads((self.output / "session.json").read_text())
        self.assertEqual(result, 2)
        self.assertEqual(status["camera"]["state"], "copied")
        self.assertTrue((self.output / "camera/session.json").is_file())
        self.assertEqual(status["iphone_map"]["state"], "transfer_failed")
        self.assertEqual(status["laz_export"]["points"], 3)
        self.assertEqual(status["laz_export"]["colored_points"], 2)
        self.assertTrue(Path(status["iphone_map"]["source"]).is_file())
        self.assertEqual(status["rgb_export"]["points"], 2)
        self.assertEqual(status["rgb_export"]["phone_points"], 1)
        self.assertEqual(len(Path(status["iphone_map"]["source"]).read_bytes().split(b"end_header\n")[1]), 16)

    def test_iphone_rgb_requires_display_mode_ack(self):
        class OlderCamera(FakeCamera):
            def status(self, *args):
                value = super().status(*args)
                value.pop("observed_rgb_only")
                return value
        args = runner.arguments(["--iphone-rgb", "--without-gnss", "--output", str(self.output)])
        with contextlib.redirect_stdout(io.StringIO()):
            result = runner.run_session(args, self.paths, {}, None, OlderCamera(self.root),
                                        {"profile_id": "phone-mount", "observed_rgb_only": True})
        status = json.loads((self.output / "session.json").read_text())
        self.assertEqual(result, 2)
        self.assertTrue(any("no confirmó la vista" in error for error in status["errors"]))
        self.assertFalse(any(event["role"] == "probe" for event in self.events()))

    def test_gnss_start_failure_never_launches_lidar_or_camera(self):
        reason = "Failed to create GNSS output before metadata existed"
        self.config.update(fail_start="gnss", fatal_reason=reason)
        self.save_config()
        result, status = self.run_capture()
        self.assertEqual(result, 2)
        self.assertEqual(status["state"], "partial")
        manifest = json.loads((self.output / "atlas-session.json").read_text())
        self.assertEqual(manifest["status"], "partial")
        self.assertIsNone(manifest["raw"])
        self.assertIsNone(manifest["point_cloud"])
        self.assertEqual(status["errors"], ["GNSS: " + reason])
        self.assertIn(reason, self.capture_stdout.getvalue().split("Datos conservados:")[-1])
        self.assertFalse(any(event["role"] in ("probe", "camera") for event in self.events()))

    def test_lidar_runtime_failure_closes_gnss_and_camera(self):
        self.config.update(fail_during="probe", fatal_reason="RGB SQLite archive disk full", wait_for_joint_stop=True)
        self.save_config()
        result, status = self.run_capture(seconds=10)
        self.assertEqual(result, 2)
        self.assertEqual(status["exit_codes"]["lidar"], 19)
        self.assertTrue(any("Causa LiDAR: RGB SQLite archive disk full" in error
                            for error in status["errors"]))
        events = self.events()
        self.assertIn(dict(role="gnss", event="closed"), events)
        self.assertEqual(events.count(dict(role="camera", event="stop")), 1)

    def test_mac_sleep_uses_kernel_timestamps_and_is_optional(self):
        valid = b"{ sec = 100, usec = 125000 } date\n{ sec = 161, usec = 500000 } date\n"
        with patch.object(runner.sys, "platform", "darwin"):
            for output, expected in [(valid, (100.125, 161.5)), (valid.splitlines()[0], None),
                                     (b"invalid", None), (b"\n".join(reversed(valid.splitlines())), None)]:
                with patch.object(runner.subprocess, "run", return_value=SimpleNamespace(stdout=output)):
                    self.assertEqual(runner.mac_sleep_interval(), expected)
            with patch.object(runner.subprocess, "run", side_effect=PermissionError):
                self.assertIsNone(runner.mac_sleep_interval())
        with patch.object(runner.sys, "platform", "linux"), patch.object(runner.subprocess, "run") as command:
            self.assertIsNone(runner.mac_sleep_interval())
            command.assert_not_called()

    def test_mac_sleep_warns_once_per_overlap_without_changing_capture_outcome(self):
        status = {"errors": ["IMU gap"], "warnings": []}
        intervals = [None, (80, 90), (105, 190), (99, 120), (99, 120), (145, 155)]
        with patch.object(runner, "mac_sleep_interval", side_effect=intervals), patch.object(runner, "announce") as show:
            for _ in intervals:
                runner.report_mac_sleep(status, 100, 160)
        self.assertEqual([e["acquisition_paused_s"] for e in status["mac_system_sleeps"]], [20, 10])
        self.assertEqual(show.call_count, 2)
        self.assertEqual(len(status["warnings"]), 2)
        self.assertEqual(status["errors"], ["IMU gap"])

    def test_sleep_during_real_capture_is_persisted_as_a_warning(self):
        interval = None
        def current_sleep():
            nonlocal interval
            if interval is None:
                wake = time.time() - .05
                interval = (wake - .15, wake)
            return interval
        with patch.object(runner, "mac_sleep_interval", side_effect=current_sleep):
            result, status = self.run_capture(extra=("--without-gnss", "--without-camera"))
        self.assertEqual(result, 0, status)
        self.assertEqual(len(status["mac_system_sleeps"]), 1)
        self.assertAlmostEqual(status["mac_system_sleeps"][0]["acquisition_paused_s"], .15)
        self.assertEqual(self.capture_stdout.getvalue().count("La Mac entró en reposo"), 1)

    def test_rejected_revisit_is_reported_once_and_capture_continues(self):
        reason = "La coincidencia inversa no tiene soporte suficiente"
        self.config.update(revisit_warning=reason)
        self.save_config()
        result, status = self.run_capture(seconds=5.3, extra=("--without-gnss", "--without-camera"))
        self.assertEqual(result, 0, status)
        self.assertEqual(status["state"], "recorded")
        self.assertEqual(status["lidar_progress"]["live_loop_last_reason"], reason)
        self.assertEqual(self.capture_stdout.getvalue().count("Revisita estructural · " + reason), 1)

    def test_failure_during_finalization_prints_exact_cause_and_preserves_raw(self):
        reason = "Disk full while finalizing map"
        self.config.update(failure_at_shutdown=reason)
        self.save_config()
        result, status = self.run_capture()
        self.assertEqual(result, 2, status)
        self.assertEqual(status["state"], "partial")
        self.assertTrue(any(reason in error for error in status["errors"]))
        self.assertIn(reason, self.capture_stdout.getvalue().split("Datos conservados:")[-1])
        self.assertTrue((self.output / "lidar/raw").is_dir())
        self.assertEqual(status["camera"]["state"], "copied")

    def test_manifest_write_failure_during_shutdown_still_closes_every_sensor(self):
        real_write = runner.write_json
        failed = False
        def full_drive(path, value):
            nonlocal failed
            if not failed and value.get("state") == "stopping":
                failed = True
                raise OSError("synthetic disk full")
            real_write(path, value)
        with patch.object(runner, "write_json", full_drive):
            result, status = self.run_capture()
        self.assertEqual(result, 2, status)
        self.assertEqual(status["state"], "partial")
        self.assertIn("synthetic disk full", self.capture_stdout.getvalue().split("Datos conservados:")[-1])
        self.assertIn("No se pudo guardar session.json: synthetic disk full", status["errors"])
        self.assertEqual(status["camera"]["state"], "copied")
        for role in ("gnss", "probe"):
            self.assertEqual(self.events().count(dict(role=role, event="closed")), 1)

    def test_lidar_start_failure_closes_gnss_without_starting_camera(self):
        self.config["fail_start"] = "probe"; self.save_config()
        result, status = self.run_capture()
        self.assertEqual(result, 2)
        self.assertEqual(status["exit_codes"]["lidar"], 17)
        events = self.events()
        self.assertIn(dict(role="gnss", event="closed"), events)
        self.assertFalse(any(event["role"] == "camera" for event in events))

    def test_cancel_pending_camera_does_not_copy_or_claim_capture(self):
        real_wait = runner.wait_camera
        class PendingCamera(FakeCamera):
            def status(self, *args):
                status = super().status(*args)
                status.update(recording_directory=None, keyframes=0, pose_samples=0)
                return status
        def wait(device, session, request, children, states, **kwargs):
            if request["action"] == "start":
                # Test camera cancellation after the synthetic LiDAR has
                # installed its SIGINT handler; interpreter startup under load
                # can exceed the supervisor's early-exit observation interval.
                deadline = time.monotonic() + 3
                while dict(role="probe", event="ready") not in self.events() and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertIn(dict(role="probe", event="ready"), self.events())
                children.request_stop()
                raise InterruptedError("Synthetic cancellation before first ARFrame")
            return real_wait(device, session, request, children, states, **kwargs)
        with patch.object(runner, "wait_camera", wait):
            result, status = self.run_capture(PendingCamera(self.root))
        self.assertEqual(result, 130, status)
        self.assertEqual(status["state"], "cancelled")
        self.assertEqual(status["camera"]["state"], "cancelled_before_recording")
        self.assertEqual(status["errors"], [])
        self.assertNotIn("capturing_started_utc", status)
        self.assertNotIn(dict(role="camera", event="copy"), self.events())
        self.assertFalse((self.output / "camera").exists())

    def test_copy_failure_preserves_original_capture_and_exact_recovery_folder(self):
        class IncompleteCopyCamera(FakeCamera):
            def copy_capture(self, ack, destination, session):
                destination.mkdir()
                (destination / "partial.jpg").write_bytes(b"partial")
                raise runner.DeviceError("Synthetic incomplete camera transfer")
        result, status = self.run_capture(IncompleteCopyCamera(self.root))
        self.assertEqual(result, 2)
        self.assertEqual(status["state"], "partial")
        self.assertEqual(status["camera"]["state"], "needs_recovery")
        self.assertEqual(status["camera"]["ack"]["state"], "complete")
        self.assertTrue(status["camera"]["ack"]["recording_directory"].startswith("ATLASCaptures/"))
        self.assertTrue((self.output / "camera/partial.jpg").exists())
        self.assertTrue((self.output / "lidar/raw").is_dir())
        self.assertTrue((self.output / "gnss/session.json").is_file())
        self.assertTrue(status["raw_sources_preserved"])

    def test_pending_cancel_with_samples_but_no_folder_requires_recovery(self):
        real_wait = runner.wait_camera
        class BadPendingCamera(FakeCamera):
            def status(self, *args):
                status = super().status(*args)
                status.update(recording_directory=None, keyframes=0, pose_samples=1)
                return status
            def copy_capture(self, ack, destination, session):
                raise runner.DeviceError("No folder for declared camera samples")
        def wait(device, session, request, children, states, **kwargs):
            if request["action"] == "start":
                children.request_stop()
                raise InterruptedError("Synthetic cancellation")
            return real_wait(device, session, request, children, states, **kwargs)
        with patch.object(runner, "wait_camera", wait):
            result, status = self.run_capture(BadPendingCamera(self.root))
        self.assertEqual(result, 2)
        self.assertEqual(status["camera"]["state"], "needs_recovery")
        self.assertEqual(status["state"], "partial")

    def test_ctrl_c_does_not_signal_unrelated_process(self):
        unrelated = subprocess.Popen([sys.executable, str(self.root / "unrelated.py")], start_new_session=True)
        self.addCleanup(lambda: unrelated.poll() is None and unrelated.terminate())
        ready = threading.Event()
        done = threading.Event()
        def cancel():
            if ready.wait(5) and not done.is_set():
                os.kill(os.getpid(), signal.SIGINT)
        interrupt = threading.Thread(target=cancel)
        interrupt.start()
        try:
            result, status = self.run_capture(FakeCamera(self.root, ready), seconds=30)
            self.assertIn(result, (0, 130), status)
            self.assertIsNone(unrelated.poll())
            self.assertNotIn(dict(role="unrelated", event="sigint"), self.events())
        finally:
            done.set(); ready.set(); interrupt.join(timeout=1)
            unrelated.terminate(); unrelated.wait(timeout=3)

    def test_existing_session_is_never_overwritten_or_started(self):
        self.output.mkdir()
        marker = self.output / "keep.txt"; marker.write_text("keep")
        with self.assertRaises(FileExistsError):
            self.run_capture()
        self.assertEqual(marker.read_text(), "keep")
        self.assertEqual(self.events(), [])

    def test_cancelled_owner_cannot_launch_new_child(self):
        with runner.Children() as children:
            children.request_stop()
            with self.assertRaises(InterruptedError):
                children.start("probe", [sys.executable, str(self.root / "probe.py")], self.root, self.root / "log")
            self.assertEqual(children.stop(timeout=.1), {})

    def test_fresh_heartbeat_without_new_frames_is_not_live_camera(self):
        class Clock:
            value = 0
            @classmethod
            def monotonic(cls):
                cls.value += 2
                return cls.value
            @staticmethod
            def sleep(_): pass
            time = staticmethod(time.time)
        class FakeChildren:
            stop_requested = False
            def __init__(self): self.processes = {}
            def __enter__(self): return self
            def __exit__(self, *_): pass
            def start(self, name, *_):
                self.processes[name] = SimpleNamespace(pid=123, poll=lambda: None)
            def poll(self): return {name: None for name in self.processes}
            def signal_stop(self): pass
            def stop(self): return {name: 0 for name in self.processes}
        class FrozenCamera(FakeCamera):
            def status(self, *args):
                result = super().status(*args)
                result["keyframes"] = 1
                result["updated_unix_s"] = time.time()
                return result
        with patch.object(runner, "Children", FakeChildren), patch.object(runner, "time", Clock):
            result, status = self.run_capture(FrozenCamera(self.root), seconds=100, extra=["--without-gnss"])
        self.assertEqual(result, 2)
        self.assertTrue(any("cámara no responde" in error for error in status["errors"]), status)


class NetworkStartupTests(unittest.TestCase):
    def test_iphone_with_hotspot_and_unreachable_optional_z1(self):
        wifi = {"interface": "en0", "address": "172.20.10.2", "link_local": False}
        ethernet = dict(service="Ethernet", interface="en10", host_ip="192.168.1.1", lidar_ip="192.168.1.133")
        network = dict(ethernet=ethernet, host_ip=ethernet["host_ip"], viewer_addresses=[wifi])
        with patch.object(runner, "check_dependencies", return_value={"config": Path("dummy")}), \
                patch.object(runner, "check_local_network", return_value=network), \
                patch.object(runner, "wifi_addresses", return_value=[wifi]), \
                patch.object(runner, "validate_preview", return_value={"device":"phone","profile_id":"mount"}), \
                patch.object(runner, "Z1Client") as client, patch.object(runner, "DeviceControl") as phone, \
                patch.object(runner, "run_session", return_value=0) as capture, \
                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            phone.return_value.device = "phone"
            client.return_value.read.side_effect = TimeoutError("Z1 sin respuesta")
            self.assertEqual(runner.main(["--iphone-rgb"]), 0)
            args = capture.call_args.args[0]
            self.assertTrue(args.without_gnss)
            self.assertEqual(args.viewer_host, wifi["address"])
            self.assertTrue(capture.call_args.args[-1]["observed_rgb_only"])
            self.assertEqual(runner.main(["--iphone-rgb", "--check", "--with-gnss"]), 2)
            capture.assert_called_once()

    def test_turnkey_modes(self):
        default = runner.arguments(["--iphone-rgb"])
        self.assertEqual(default.rgb_preview_config, runner.IPHONE_RGB_CONFIG)
        self.assertTrue(default.rgb_preview and default.auto_gnss)
        self.assertFalse(runner.arguments(["--iphone-rgb", "--with-gnss"]).auto_gnss)
        self.assertFalse(runner.arguments(["--iphone-rgb", "--georeference-config", "survey.json"]).auto_gnss)
        other = runner.arguments(["--iphone-rgb", "--rgb-preview-config", "other.json"])
        self.assertEqual(other.rgb_preview_config, Path("other.json"))
        for option in ("--without-camera", "--wireless-viewer", "--without-rgb-preview"):
            self.assertFalse(runner.arguments(["--iphone-rgb", option]).rgb_preview)

    def test_wireless_viewer_never_uses_coredevice_and_prints_wifi_address(self):
        paths = {name: Path(name) for name in ("probe", "config", "gnss_script")}
        wifi = dict(interface="en2", address="192.168.100.182", link_local=False)
        network = dict(host_ip="192.168.1.1", viewer_addresses=[wifi],
                       ethernet=dict(service="USB LAN", interface="en8", host_ip="192.168.1.1", lidar_ip="192.168.1.133"))
        output = io.StringIO()
        with patch.object(runner, "check_dependencies", return_value=paths), \
                patch.object(runner, "check_local_network", return_value=network), \
                patch.object(runner, "wifi_addresses", return_value=[wifi]), \
                patch.object(runner, "DeviceControl", side_effect=AssertionError("USB must not be used")) as device, \
                patch.object(runner, "run_session", return_value=0) as capture, contextlib.redirect_stdout(output):
            self.assertEqual(runner.main(["--wireless-viewer", "--without-gnss"]), 0)
        device.assert_not_called()
        self.assertTrue(capture.call_args.args[0].without_camera)
        self.assertIsNone(capture.call_args.args[4])
        self.assertIn("192.168.100.182", output.getvalue())
        self.assertIn("no se requiere USB", output.getvalue())
        self.assertEqual(network["wireless_viewer_addresses"], [wifi])

    def test_wifi_bridge_announces_lidar_host_for_the_ipad(self):
        config = Path("mid360.json")
        link = dict(service="Wi-Fi", interface="en0", host_ip="192.168.1.1", lidar_ip="192.168.1.133")
        network = dict(host_ip=link["host_ip"], wifi_bridge=link, viewer_addresses=[])
        output = io.StringIO()
        with patch.object(runner, "check_dependencies", return_value={"config": config}), \
                patch.object(runner, "check_local_network", return_value=network) as preflight, \
                patch.object(runner, "DeviceControl", side_effect=AssertionError("iPad is only a viewer")), \
                patch.object(runner, "run_session", return_value=0) as capture, contextlib.redirect_stdout(output):
            self.assertEqual(runner.main(["--lidar-wifi-bridge", "--wireless-viewer", "--without-gnss"]), 0)
        preflight.assert_called_once_with(config, wifi_bridge=True)
        capture.assert_called_once()
        self.assertIn("Puente Wi-Fi verificado", output.getvalue())
        self.assertIn("Ajustes: 192.168.1.1", output.getvalue())

    def test_missing_laz_dependencies_stop_before_sensor_contact(self):
        with patch.object(runner, "check_dependencies", return_value={}), \
                patch.object(runner, "check_laz_dependencies", side_effect=RuntimeError("falta LAZ")), \
                patch.object(runner, "check_local_network") as network, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(runner.main(["--without-camera", "--without-gnss"]), 2)
            network.assert_not_called()

    def test_wireless_mode_dry_run_has_no_phone_camera_or_gnss_dependency(self):
        paths = {name: Path(name) for name in ("probe", "config", "gnss_script")}
        output = io.StringIO()
        with patch.object(runner, "check_dependencies", return_value=paths), \
                patch.object(runner, "check_local_network") as network, \
                patch.object(runner, "wifi_addresses") as wifi, \
                patch.object(runner, "DeviceControl") as device, contextlib.redirect_stdout(output):
            self.assertEqual(runner.main(["--dry-run", "--wireless-viewer", "--without-gnss", "--no-live-loop-closure"]), 0)
        network.assert_not_called(); wifi.assert_not_called(); device.assert_not_called()
        plan = json.loads(output.getvalue())
        self.assertEqual(plan["camera"], "disabled")
        self.assertEqual(plan["point_cloud"], str(Path.home() / "Dev/PC_DATA/NUEVA_SESION-ID.laz"))
        self.assertIsNone(plan["gnss"])
        self.assertIn("--slam", plan["lidar"])
        self.assertIn("--no-live-loop-closure", plan["lidar"])
        self.assertNotIn("--live-loop-closure", plan["lidar"])

    def test_failed_ethernet_never_opens_camera_or_creates_capture(self):
        paths = {name: Path(name) for name in ("probe", "config", "gnss_script")}
        with tempfile.TemporaryDirectory() as folder:
            destination = Path(folder) / "must-not-start"
            with patch.object(runner, "check_dependencies", return_value=paths), \
                    patch.object(runner, "check_local_network", side_effect=RuntimeError("Ethernet sin enlace")), \
                    patch.object(runner, "DeviceControl") as camera, \
                    patch.object(runner, "run_session") as capture, contextlib.redirect_stderr(io.StringIO()):
                result = runner.main(["--without-gnss", "--output", str(destination)])
            self.assertEqual(result, 2)
            camera.assert_not_called(); capture.assert_not_called()
            self.assertFalse(destination.exists())

    def test_dry_run_does_not_query_ethernet(self):
        paths = {name: Path(name) for name in ("probe", "config", "gnss_script")}
        with patch.object(runner, "check_dependencies", return_value=paths), \
                patch.object(runner, "check_local_network") as network, \
                patch.object(runner, "DeviceControl") as camera, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(runner.main(["--dry-run", "--without-gnss"]), 0)
        network.assert_not_called(); camera.assert_not_called()


class LidarProgressTests(unittest.TestCase):
    def test_applied_corrections_are_reported_separately_from_saved_references(self):
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "lidar.log"
            line = ("[ATLAS SLAM] state=tracking scans=100 accepted=99 rejected=1 voxels=3200 "
                    "rgb_preview_export_voxels=0 reference_count=3 ")
            log.write_text(line + "live_loop_closures=0 live_loop_last_reference_id=0\n")
            self.assertNotIn("correcciones", runner.lidar_progress_message(runner.read_lidar_progress(log)))
            log.write_text(line + "live_loop_closures=2 live_loop_last_reference_id=3\n")
            self.assertIn("correcciones por revisita: 2 · última referencia: 3",
                          runner.lidar_progress_message(runner.read_lidar_progress(log)))
            log.write_text(line + "live_loop_closures=2 live_loop_partial_closures=1 "
                           "live_loop_last_reference_id=3 live_loop_last_reference_rank=2\n")
            progress = runner.read_lidar_progress(log)
            self.assertEqual(progress["live_loop_partial_closures"], 1)
            self.assertIn("corrección parcial 2/3", runner.lidar_progress_message(progress))

    def test_explicit_failure_diagnostic_is_bounded_and_ignores_partial_lines(self):
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "lidar.log"
            reason = "Temporal canvas map block budget exceeded; save and start a new session"
            log.write_text("old SDK data\n" * 10000 +
                           f"[ATLAS SLAM] stopping after fatal error: {reason}\n" +
                           "[ATLAS SLAM] stopping after fatal error: unfinished")
            self.assertEqual(runner.read_lidar_failure(log), reason)
            log.write_text('[ATLAS SLAM] state=lost message="temporary alignment loss"\n')
            self.assertIsNone(runner.read_lidar_failure(log))
        self.assertIsNone(runner.read_lidar_failure(log))

    def test_recovery_keeps_capture_and_takes_priority_over_rgb_motion(self):
        progress = dict(state="lost", map_voxels=148679, colored_voxels=20878,
                        rgb_sync="waiting_motion", raw_only=False, recovery_active=True)
        message = runner.lidar_progress_message(progress, True)
        self.assertIn("RECUPERANDO SEGUIMIENTO", message)
        self.assertIn("148679 puntos conservados", message)
        self.assertIn("continúa la grabación", message)
        self.assertIn("posición y orientación", message)
        self.assertNotIn("haz giros", message)
        self.assertNotIn("SLAM activo", message)

    def test_recovery_configuration_and_status_roundtrip(self):
        paths = dict(probe="probe", config="config.json")
        self.assertNotIn("--no-auto-recovery", runner.probe_command(paths, Path("session")))
        self.assertIn("--no-auto-recovery", runner.probe_command(paths, Path("session"), automatic_recovery=False))
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "lidar.log"
            log.write_text("[ATLAS SLAM] state=lost scans=673 accepted=667 rejected=6 voxels=66473 "
                           "rgb_preview_export_voxels=123 rgb_sync=waiting_motion recovery_active=1 recovery_successes=2\n")
            progress = runner.read_lidar_progress(log)
            self.assertTrue(progress["recovery_active"])
            self.assertEqual(progress["recovery_successes"], 2)
            self.assertEqual(progress["recovery_last_reason"], "")

    def test_recovery_retains_quoted_search_reason_while_message_reports_waiting(self):
        reason = 'no_strict_local_alignment: "state=tracking" path=C:\\scan\nratio=0.32'
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "lidar.log"
            log.write_text("[ATLAS SLAM] state=lost scans=673 accepted=667 rejected=6 voxels=66473 "
                           "rgb_preview_export_voxels=123 rgb_sync=waiting_motion recovery_active=1 "
                           "recovery_successes=2 recovery_attempts=169 recovery_confirmations=0 "
                           f"recovery_reason={json.dumps(reason)} "
                           'message="RECOVERING: waiting for the next independent confirmation scan"\n')
            progress = runner.read_lidar_progress(log)
            self.assertEqual(progress["state"], "lost")
            self.assertEqual(progress["recovery_last_reason"], reason)
            self.assertEqual(progress["recovery_attempts"], 169)
            self.assertEqual(progress["recovery_confirmations"], 0)
            message = runner.lidar_progress_message(progress)
            self.assertIn("sin coincidencia fiable", message)
            self.assertNotIn("waiting", message)
            self.assertNotIn("state=tracking", message)

    def test_recovery_diagnostics_distinguish_causes_and_confirmation_progress(self):
        progress = dict(state="lost", map_voxels=257781, colored_voxels=0,
                        rgb_sync="waiting_motion", recovery_active=True,
                        recovery_confirmations=0)
        cases = (
            ("no_strict_local_alignment: ratio=0.32 rmse=0.02", "solapamiento o alineación"),
            ("no_strict_local_alignment: gate=overlap rmse=0.01343 overlap=0.465 center=imu",
             "solapamiento o alineación"),
            ("strict_refinement_rejected: gate=rmse center=imu", "sin coincidencia fiable"),
            ("strict_refinement_rejected", "sin coincidencia fiable"),
            ("ambiguous_local_hypotheses: candidates=2", "geometría ambigua"),
            ("refinement_changed_hypothesis", "geometría ambigua"),
            ("no_strict_local_alignment: unobservable geometry", "geometría visible"),
            ("stable_reference_budget_exceeded", "límite disponible"),
            ("insufficient_stable_reference", "faltan superficies estables"),
            ("no_stable_reference", "faltan superficies estables"),
            ("Missing IMU coverage or excessive IMU gap", "datos IMU continuos"),
            ("Keep sensor still: waiting for IMU initialization", "datos IMU continuos"),
            ("Scan registration did not converge after 15 iterations", "último barrido"),
            ("Insufficient downsampled scan points", "faltan puntos útiles"),
            ("Input queue overflow; interrupted SLAM events discarded", "datos recientes"),
        )
        for reason, expected in cases:
            with self.subTest(reason=reason):
                progress["recovery_last_reason"] = reason
                message = runner.lidar_progress_message(progress, True)
                self.assertIn(expected, message)
                self.assertIn("257781 puntos conservados", message)
                self.assertIn("posición y orientación", message)
                self.assertIn("continúa la grabación", message)
                self.assertNotIn("SLAM activo", message)
                self.assertNotIn("haz giros", message)
                if "center=imu" in reason:
                    self.assertNotIn("datos IMU", message)
        progress.update(recovery_last_reason="unique_strict_local_alignment", recovery_confirmations=2)
        self.assertIn("coincidencia provisional · confirmaciones 2/3", runner.lidar_progress_message(progress))

    def test_transient_alignment_retry_does_not_request_a_return_or_rgb_motion(self):
        progress = dict(state="lost", map_voxels=216878, colored_voxels=0,
                        rgb_sync="waiting_motion", recovery_active=False,
                        recovery_last_reason="transient_registration_retry: did_not_converge")
        message = runner.lidar_progress_message(progress, True)
        self.assertIn("REINTENTANDO ALINEACIÓN", message)
        self.assertIn("216878 puntos conservados", message)
        self.assertNotIn("vuelve", message)
        self.assertNotIn("RECUPERANDO SEGUIMIENTO", message)
        self.assertNotIn("SLAM activo", message)
        self.assertNotIn("haz giros", message)
        # A preserved reason cannot override an actual fatal/raw-only state or
        # a subsequent accepted tracking state.
        progress["raw_only"] = True
        self.assertIn("SLAM EN VIVO DETENIDO", runner.lidar_progress_message(progress))
        progress.update(raw_only=False, state="tracking")
        self.assertIn("SLAM activo", runner.lidar_progress_message(progress))

    def test_initialization_instruction_takes_priority_over_rgb_motion(self):
        p = dict(state="initializing", map_voxels=0, colored_voxels=0, rgb_sync="waiting_motion")
        result = runner.lidar_progress_message(p, True)
        self.assertIn("QUIETO", result)
        self.assertIn("todavía no hagas", result)
        p.update(state="tracking", map_voxels=66473)
        result = runner.lidar_progress_message(p, True)
        self.assertIn("66473 puntos", result)
        self.assertIn("ahora haz giros", result)
        p.update(rgb_sync="synchronized", colored_voxels=123)
        result = runner.lidar_progress_message(p, True)
        self.assertIn("123 con RGB guardados", result)
        self.assertNotIn("haz giros", result)

    def test_historical_raw_only_status_reports_stopped_tracking(self):
        progress = dict(state="lost", map_voxels=148679, colored_voxels=20878,
                        rgb_sync="stale", raw_only=True, queued_bytes=0)
        message = runner.lidar_progress_message(progress, True)
        self.assertIn("SLAM EN VIVO DETENIDO", message)
        self.assertNotIn("SLAM activo", message)

        # A resource limit may occur before the first accepted pose. RAW-only
        # must still take precedence over a stale initialization state.
        for state in ("uninitialized", "initializing", "tracking"):
            progress["state"] = state
            self.assertIn("SLAM EN VIVO DETENIDO", runner.lidar_progress_message(progress))
            self.assertNotIn("SLAM INICIALIZANDO", runner.lidar_progress_message(progress))

    def test_bounded_tail_ignores_sdk_and_incomplete_status(self):
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "lidar.log"
            line = ("[ATLAS SLAM] state=tracking scans=673 accepted=667 rejected=6 voxels=66473 "
                    "rgb_preview_export_voxels=0 rgb_sync=waiting_motion message=ok\n")
            log.write_text("old SDK data\n" * 10000 + line + "{\n  SDK JSON\n}\n" +
                           "[ATLAS SLAM] state=lost scans=674")
            progress = runner.read_lidar_progress(log)
            self.assertEqual(progress["state"], "tracking")
            self.assertEqual(progress["map_voxels"], 66473)
            self.assertEqual(progress["scans_accepted"], 667)
            self.assertEqual(progress["colored_voxels"], 0)
            self.assertNotIn("capacidad del mapa", runner.lidar_progress_message(progress))
            log.write_text(line.replace("message=ok", "map_capacity_pct=92 message=ok"))
            self.assertIn("capacidad del mapa al 92 %", runner.lidar_progress_message(runner.read_lidar_progress(log)))
            log.write_text("[ATLAS SLAM] state=tracking scans=no accepted=0\n")
            self.assertIsNone(runner.read_lidar_progress(log))
        self.assertIsNone(runner.read_lidar_progress(log))


if __name__ == "__main__":
    unittest.main()
