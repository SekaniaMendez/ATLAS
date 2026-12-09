"""CoreDevice contract tests: only a fake CLI and temporary local files."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/fusion"))
import device_control as dc


class FakeCoreDevice:
    def __init__(self, session):
        self.calls = []
        self.session = session
        self.request = None
        self.status = dict(schema_version=1, session_id=session, command_id=str(uuid.uuid4()),
                           state="recording", keyframes=2, pose_samples=2, error=None,
                           updated_unix_s=time.time(), recording_directory="ATLASCaptures/" + str(uuid.uuid4()))
        self.manifest = {"mac_session_id": session}
        self.complete = dict(complete=True, pose_log_complete=True, keyframes=2,
                             pose_samples=2, pose_samples_dropped=0)
        self.missing = set()
        self.devices = {"result": {"devices": []}}

    def __call__(self, command, **kwargs):
        self.calls.append((command, kwargs))
        def option(name):
            return command[command.index(name) + 1]
        if command[2:4] == ["list", "devices"]:
            Path(option("--json-output")).write_text(json.dumps(self.devices))
        elif command[2:5] == ["device", "copy", "to"]:
            self.request = json.loads((Path(option("--source")) / "request.json").read_text())
        elif command[2:5] == ["device", "copy", "from"]:
            destination = Path(option("--destination"))
            if option("--source").endswith("status.json"):
                destination.write_text(json.dumps(self.status))
            else:
                destination.mkdir()
                files = {"session.json": json.dumps(self.manifest), "complete.json": json.dumps(self.complete),
                         "calibration.json": "{}", "poses.jsonl": "\n".join(json.dumps(dict(
                             schema_version=1, sequence=i, timestamp_ns=1000 + i * 100,
                             tracking_normal=True, world_from_camera_row_major=[1, 0, 0, 0, 0, 1, 0, 0,
                                                                                0, 0, 1, 0, 0, 0, 0, 1]))
                             for i in range(2)) + "\n"}
                for i in range(2):
                    name = f"{i:08d}"
                    files[name + ".jpg"] = "synthetic JPEG fixture"
                    files[name + ".json"] = json.dumps({"sequence": i, "timestamp_s": 1.0 + i * .2,
                                                        "image": name + ".jpg"})
                for name, contents in files.items():
                    if name not in self.missing:
                        (destination / name).write_text(contents)
        return subprocess.CompletedProcess(command, 0, "", "")


class DeviceControlTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="atlas-fusion-device-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.session = str(uuid.uuid4())
        self.cli = FakeCoreDevice(self.session)
        self.device = dc.DeviceControl(run=self.cli)
        self.device.device = "fixture-device"

    def test_new_and_legacy_coredevice_schemas_and_explicit_ipad(self):
        new = {"identifier": "iphone-id", "properties": {
            "hardware": {"deviceType": "iPhone", "udid": "phone-udid"},
            "connection": {"state": "connected"}}}
        legacy = {"identifier": "ipad-id", "hardwareProperties": {"deviceType": "iPad", "udid": "pad-udid"},
                  "connectionProperties": {"tunnelState": "connected"}}
        doc = {"result": {"devices": [new, legacy]}}
        self.assertEqual(dc.select_device(doc), "phone-udid")
        self.assertEqual(dc.select_device(doc, "pad-udid"), "pad-udid")
        self.assertEqual(dc.select_device(doc, "ipad-id"), "pad-udid")
        with self.assertRaises(dc.DeviceError):
            dc.select_device({"result": {"devices": [legacy]}})
        other = copy.deepcopy(new)
        other["identifier"] = "second-phone"
        other["properties"]["hardware"]["udid"] = "second-udid"
        with self.assertRaisesRegex(dc.DeviceError, "varios"):
            dc.select_device({"result": {"devices": [new, other]}})
        new["properties"]["connection"]["state"] = "disconnected"
        with self.assertRaises(dc.DeviceError):
            dc.select_device(doc)

    def test_start_and_stop_are_private_bounded_and_non_destructive(self):
        self.device.launch()
        self.device.send(self.session, "start", "atlas-mac.local")
        request = self.cli.request
        self.assertEqual(request["action"], "start")
        self.assertEqual(request["session_id"], self.session)
        self.assertEqual(request["host"], "atlas-mac.local")
        self.assertTrue(0 < request["expires_unix_s"] - request["issued_unix_s"] <= 120)
        uuid.UUID(request["command_id"])
        self.device.send(self.session, "stop")
        self.assertNotEqual(self.cli.request["command_id"], request["command_id"])
        self.assertNotIn("host", self.cli.request)
        for command, kwargs in self.cli.calls:
            self.assertNotIn("--terminate-existing", command)
            self.assertNotIn("--payload-url", command)
            self.assertNotIn("install", command)
            self.assertTrue(kwargs["start_new_session"])
            self.assertLessEqual(kwargs["timeout"], 320)
            if "--remove-existing-content" in command:
                self.assertEqual(command[command.index("--remove-existing-content") + 1], "false")

    def test_rgb_start_carries_exact_profile_and_stop_cannot_change_it(self):
        self.device.send(self.session, "start", rgb_preview_profile_id="iphone14pro-preview.v1")
        self.assertEqual(self.cli.request["rgb_preview_profile_id"], "iphone14pro-preview.v1")
        self.assertNotIn("stream_only", self.cli.request)
        self.device.send(self.session, "start", rgb_preview_profile_id="phone", stream_only=True)
        self.assertIs(self.cli.request["stream_only"], True)
        before = len(self.cli.calls)
        for action, profile in (("stop", "phone"), ("start", ""), ("start", "a/b"),
                                ("start", "x"*129), ("start", True)):
            with self.subTest(action=action, profile=profile), self.assertRaises(ValueError):
                self.device.send(self.session, action, rgb_preview_profile_id=profile)
        self.assertEqual(len(self.cli.calls), before)
        self.device.send(self.session, "stop")
        self.assertNotIn("rgb_preview_profile_id", self.cli.request)

    def test_paired_connectable_phone_without_open_tunnel_is_available(self):
        phone = {"identifier": "phone-id", "properties": {
            "hardware": {"deviceType": "iPhone", "udid": "phone-udid"},
            "connection": {"state": "disconnected", "pairingState": "paired", "transportType": "wired"}},
            "capabilities": [{"featureIdentifier": "com.apple.coredevice.feature.connectdevice"}]}
        document = {"result": {"devices": [phone]}}
        self.assertEqual(dc.select_device(document), "phone-udid")
        for state, pairing, capabilities in (("unavailable", "paired", phone["capabilities"]),
                                             ("disconnected", "unpaired", phone["capabilities"]),
                                             ("disconnected", "paired", [])):
            with self.subTest(state=state, pairing=pairing, capabilities=capabilities):
                unavailable = copy.deepcopy(phone)
                unavailable["properties"]["connection"].update(state=state, pairingState=pairing)
                unavailable["capabilities"] = capabilities
                with self.assertRaises(dc.DeviceError):
                    dc.select_device({"result": {"devices": [unavailable]}})

    def test_status_requires_schema_session_command_and_valid_counters(self):
        self.assertIsNotNone(self.device.status(self.session, self.cli.status["command_id"]))
        self.assertIsNone(self.device.status(str(uuid.uuid4())))
        self.assertIsNone(self.device.status(self.session, str(uuid.uuid4())))
        for field, value in [("keyframes", True), ("pose_samples", -1), ("state", "invented")]:
            before = self.cli.status[field]
            self.cli.status[field] = value
            with self.assertRaises(dc.DeviceError):
                self.device.status(self.session)
            self.cli.status[field] = before
        self.cli.status["schema_version"] = 2
        self.assertIsNone(self.device.status(self.session))

    def test_copy_complete_capture_checks_manifest_and_refuses_overwrite(self):
        self.cli.status["state"] = "complete"
        destination = self.root / "camera"
        self.assertEqual(self.device.copy_capture(self.cli.status, destination, self.session), self.cli.complete)
        count = len(self.cli.calls)
        with self.assertRaisesRegex(dc.DeviceError, "existe"):
            self.device.copy_capture(self.cli.status, destination, self.session)
        self.assertEqual(len(self.cli.calls), count)
        self.cli.manifest["mac_session_id"] = str(uuid.uuid4())
        with self.assertRaises(dc.DeviceError):
            self.device.copy_capture(self.cli.status, self.root / "wrong-manifest", self.session)

    def test_copy_rejects_traversal_absolute_and_incomplete_states_before_transport(self):
        for directory in ["../../private", "/ATLASCaptures/" + str(uuid.uuid4()),
                          "ATLASCaptures/../" + str(uuid.uuid4()), "ATLASCaptures/" + "-" * 36,
                          "ATLASCaptures/" + str(uuid.uuid4()) + "/extra"]:
            with self.subTest(directory=directory):
                status = {**self.cli.status, "state": "complete", "recording_directory": directory}
                before = len(self.cli.calls)
                with self.assertRaises((dc.DeviceError, ValueError)):
                    self.device.copy_capture(status, self.root / "unsafe", self.session)
                self.assertEqual(len(self.cli.calls), before)
        with self.assertRaises(dc.DeviceError):
            self.device.copy_capture(self.cli.status, self.root / "running", self.session)

    def test_copy_requires_matching_status_session_before_transport(self):
        status = {**self.cli.status, "state": "complete", "session_id": str(uuid.uuid4())}
        with self.assertRaises(dc.DeviceError):
            self.device.copy_capture(status, self.root / "foreign", self.session)
        self.assertFalse(self.cli.calls)

    def test_copy_missing_pose_or_image_metadata_is_incomplete(self):
        self.cli.status["state"] = "complete"
        for missing in ["poses.jsonl", "00000000.json", "00000000.jpg"]:
            with self.subTest(missing=missing):
                self.cli.missing = {missing}
                with self.assertRaises((dc.DeviceError, OSError)):
                    self.device.copy_capture(self.cli.status, self.root / missing.replace(".", "-"), self.session)

    def test_cli_timeout_is_actionable(self):
        def timeout(*args, **kwargs):
            raise subprocess.TimeoutExpired(args[0], 15)
        self.device.run = timeout
        with self.assertRaisesRegex(dc.DeviceError, "CoreDevice"):
            self.device.launch()


if __name__ == "__main__":
    unittest.main()
