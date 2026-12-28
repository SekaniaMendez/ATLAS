"""Joint-capture preflight tests; never query hardware or open real sockets."""
import copy
import errno
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "fusion"))
import preflight


class FakeSocket:
    def __init__(self, kind, failure=None):
        self.kind = kind
        self.failure = failure
        self.bound = None
        self.options = []
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.closed = True

    def setsockopt(self, *option):
        self.options.append(option)

    def bind(self, endpoint):
        self.bound = endpoint
        if self.failure:
            raise OSError(self.failure, "synthetic bind failure")


class PreflightTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="atlas-preflight-test-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name).resolve()
        self.config = self.root / "config/livox/mid360.json"
        self.probe = self.root / "build/mac-release/apps/atlas_livox_probe"
        self.gnss = self.root / "tools/gnss/record_z1.py"
        for path in (self.config, self.probe, self.gnss):
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("fixture")
        self.probe.chmod(0o755)
        self.net = {"MID360": {"host_net_info": {
            "cmd_data_ip": "192.168.1.1", "cmd_data_port": 56101,
            "push_msg_ip": "192.168.1.1", "push_msg_port": 56201,
            "point_data_ip": "192.168.1.1", "point_data_port": 56301,
            "imu_data_ip": "192.168.1.1", "imu_data_port": 56401,
            "log_data_ip": "", "log_data_port": 56501}},
            "lidar_configs": [{"ip": "192.168.1.133"}]}
        self.config.write_text(json.dumps(self.net))
        self.alignment = self.root / "clock.json"
        self.certificate = {"schema_version": 1, "clock_alignment_verified": True,
                            "phone_to_lidar_offset_ns": -1234567890123, "clock_uncertainty_ns": 4_000_000,
                            "lidar_clock": "unsynchronized", "measured_at_unix_s": 900,
                            "valid_until_unix_s": 3600, "measurement_note": "synthetic test only"}

    def save_certificate(self, **changes):
        value = {**self.certificate, **changes}
        self.alignment.write_text(json.dumps(value))
        return value

    def test_dependencies_return_paths_and_only_run_help(self):
        completed = subprocess.CompletedProcess(
            [], 0, "--record DIR --session-report FILE [--live-loop-closure | --no-live-loop-closure] [--require-ui]", "")
        with patch.object(preflight.subprocess, "run", return_value=completed) as run:
            result = preflight.check_dependencies(self.root)
        self.assertEqual(result, {"probe": self.probe, "config": self.config, "gnss_script": self.gnss})
        self.assertEqual(run.call_args.args[0], [str(self.probe), "--help"])
        self.assertEqual(run.call_args.kwargs["timeout"], 10)
        self.assertEqual(run.call_args.kwargs["cwd"], self.root)

    def test_preview_requires_ordered_geometry_even_if_old_probe_advertised_full_ply(self):
        help_text = "--record --session-report --live-loop-closure --no-live-loop-closure --require-ui --rgb-full-ply"
        probe = subprocess.CompletedProcess([], 0, help_text, "")
        with patch.object(preflight.subprocess, "run", return_value=probe):
            preflight.check_dependencies(self.root)
            with self.assertRaisesRegex(preflight.PreflightError, "orden SLAM"):
                preflight.check_dependencies(self.root, rgb=True)
            probe.stdout += " atlas_rgb_order=slam_v1"
            preflight.check_dependencies(self.root, rgb=True)

    def test_dependencies_reject_missing_nonexecutable_or_stale_probe(self):
        self.probe.chmod(0o644)
        with patch.object(preflight.subprocess, "run") as run:
            with self.assertRaisesRegex(preflight.PreflightError, "ejecutable"):
                preflight.check_dependencies(self.root)
            run.assert_not_called()
        self.probe.chmod(0o755)
        for completed in [subprocess.CompletedProcess([], 0, "--slam", ""),
                          subprocess.CompletedProcess([], 0, "--record --session-report", ""),
                          subprocess.CompletedProcess([], 0, "--recording --session-report --live-loop-closure --no-live-loop-closure", ""),
                          subprocess.CompletedProcess([], 0, "--record --session-report --no-live-loop-closure", ""),
                          subprocess.CompletedProcess([], 1, "--record --session-report", "")]:
            with patch.object(preflight.subprocess, "run", return_value=completed):
                with self.assertRaisesRegex(preflight.PreflightError, "actualizarse"):
                    preflight.check_dependencies(self.root)
        self.gnss.unlink()
        with self.assertRaisesRegex(preflight.PreflightError, "gnss_script"):
            preflight.check_dependencies(self.root)

    def test_help_timeout_is_an_actionable_failure(self):
        with patch.object(preflight.subprocess, "run", side_effect=subprocess.TimeoutExpired("probe", 10)):
            with self.assertRaisesRegex(preflight.PreflightError, "comprobar el probe"):
                preflight.check_dependencies(self.root)

    def test_network_verifies_link_and_closes_every_temporary_socket(self):
        sockets = []
        def factory(family, kind):
            self.assertEqual(family, socket.AF_INET)
            item = FakeSocket(kind)
            sockets.append(item)
            return item
        addresses = [{"interface": "en0", "address": "192.168.10.13", "link_local": False}]
        ethernet = {"interface": "en8", "ping_verified": True}
        with patch.object(preflight.socket, "socket", side_effect=factory), \
                patch.object(preflight, "check_lidar_link", return_value=ethernet) as link, \
                patch.object(preflight, "local_addresses", return_value=addresses):
            result = preflight.check_local_network(self.config)
        link.assert_called_once_with("192.168.1.1", "192.168.1.133", wifi_bridge=False)
        self.assertEqual(result, {"host_ip": "192.168.1.1", "ethernet": ethernet, "viewer_addresses": addresses})
        expected_udp = {0, 56000, 56101, 56201, 56301, 56401, 56501}
        self.assertEqual({s.bound[1] for s in sockets if s.kind == socket.SOCK_DGRAM}, expected_udp)
        self.assertEqual([s.bound for s in sockets if s.kind == socket.SOCK_STREAM], [("0.0.0.0", 47777)])
        self.assertTrue(all(s.closed for s in sockets))
        self.assertTrue(all(not s.options for s in sockets if s.kind == socket.SOCK_DGRAM))
        self.assertIn((socket.SOL_SOCKET, socket.SO_REUSEADDR, 1), sockets[-1].options)

    def test_network_checks_per_stream_addresses(self):
        self.net["MID360"]["host_net_info"]["imu_data_ip"] = "192.168.2.1"
        self.config.write_text(json.dumps(self.net))
        with patch.object(preflight, "_bind_local") as bind, \
                patch.object(preflight, "check_lidar_link", return_value={}), \
                patch.object(preflight, "local_addresses", return_value=[]):
            preflight.check_local_network(self.config)
        self.assertIn((("192.168.2.1", 56401, socket.SOCK_DGRAM),), [(c.args,) for c in bind.call_args_list])

    def test_bad_ethernet_stops_before_ports_or_capture(self):
        with patch.object(preflight, "check_lidar_link", side_effect=preflight.LidarNetworkError("IP Ethernet incorrecta")), \
                patch.object(preflight, "_bind_local") as bind:
            with self.assertRaisesRegex(preflight.PreflightError, "IP Ethernet incorrecta"):
                preflight.check_local_network(self.config)
            bind.assert_not_called()

    def test_sensor_address_is_required_before_querying_network(self):
        for devices in (None, [], [{"ip": "sensor.local"}], [{"ip": "192.168.1.133"}] * 2):
            self.net["lidar_configs"] = devices
            self.config.write_text(json.dumps(self.net))
            with patch.object(preflight, "check_lidar_link") as link:
                with self.assertRaises(preflight.PreflightError):
                    preflight.check_local_network(self.config)
                link.assert_not_called()

    def test_network_rejects_bad_config_before_any_bind(self):
        for change in [{"cmd_data_ip": "0.0.0.0"}, {"cmd_data_ip": "example.com"},
                       {"cmd_data_ip": "224.0.0.1"}, {"cmd_data_ip": "255.255.255.255"},
                       {"point_data_port": True}, {"point_data_port": 56301.5},
                       {"point_data_port": 70000}, {"point_data_port": -1}]:
            with self.subTest(change=change):
                modified = copy.deepcopy(self.net)
                modified["MID360"]["host_net_info"].update(change)
                self.config.write_text(json.dumps(modified))
                with patch.object(preflight, "_bind_local") as bind:
                    with self.assertRaises(preflight.PreflightError):
                        preflight.check_local_network(self.config)
                    bind.assert_not_called()

    def test_bind_failure_diagnoses_missing_ip_busy_port_or_permission(self):
        for error, expected in [(errno.EADDRNOTAVAIL, "no está activa"),
                                (errno.EADDRINUSE, "ocupado"), (errno.EACCES, "No se pudo comprobar")]:
            with self.subTest(error=error):
                fake = FakeSocket(socket.SOCK_DGRAM, failure=error)
                with patch.object(preflight.socket, "socket", return_value=fake):
                    with self.assertRaisesRegex(preflight.PreflightError, expected):
                        preflight._bind_local("192.168.1.1", 56000, socket.SOCK_DGRAM)
                self.assertTrue(fake.closed)

    def test_no_alignment_keeps_rgb_fusion_disabled_without_file_access(self):
        with patch.object(preflight.Path, "read_text") as read:
            self.assertIsNone(preflight.validate_camera_alignment(None, 1000.0))
            read.assert_not_called()

    def test_verified_alignment_preserves_every_original_field(self):
        expected = self.save_certificate()
        self.assertEqual(preflight.validate_camera_alignment(self.alignment, 1000.0), expected)
        for offset in (-(2**63), 2**63 - 1):
            expected = self.save_certificate(phone_to_lidar_offset_ns=offset, clock_uncertainty_ns=15_000_000)
            self.assertEqual(preflight.validate_camera_alignment(self.alignment, 1000.0), expected)

    def test_alignment_rejects_candidates_even_if_someone_flips_verified_flag(self):
        for change in [{"clock_alignment_verified": False}, {"clock_alignment_verified": 1},
                       {"automatic_activation_allowed": False}, {"verified": False},
                       {"status": "candidate_requires_review"}, {"status": "rejected"},
                       {"uncertainty_kind": "empirical_motion_fit_not_a_clock_error_bound"}]:
            with self.subTest(change=change):
                self.save_certificate(**change)
                with self.assertRaises(preflight.PreflightError):
                    preflight.validate_camera_alignment(self.alignment, 1000.0)

    def test_alignment_rejects_bad_types_range_clocks_and_time(self):
        cases = [{"schema_version": True}, {"schema_version": 1.0},
                 {"phone_to_lidar_offset_ns": True}, {"phone_to_lidar_offset_ns": 0.0},
                 {"phone_to_lidar_offset_ns": 2**63}, {"phone_to_lidar_offset_ns": -(2**63) - 1},
                 {"clock_uncertainty_ns": True}, {"clock_uncertainty_ns": -1},
                 {"clock_uncertainty_ns": 15_000_001}, {"clock_uncertainty_ns": 1.5},
                 {"lidar_clock": "gps_utc"}, {"lidar_clock": 0},
                 {"measured_at_unix_s": True}, {"measured_at_unix_s": 1001},
                 {"measured_at_unix_s": float("nan")}, {"valid_until_unix_s": float("inf")},
                 {"measured_at_unix_s": 10**400},
                 {"valid_until_unix_s": 1000}, {"valid_until_unix_s": 4601},
                 {"measured_at_unix_s": 0, "valid_until_unix_s": 4000}]
        for change in cases:
            with self.subTest(change=change):
                self.save_certificate(**change)
                with self.assertRaises(preflight.PreflightError):
                    preflight.validate_camera_alignment(self.alignment, 1000.0)
        self.save_certificate()
        for now in (True, float("nan"), float("inf")):
            with self.subTest(now=now), self.assertRaises(preflight.PreflightError):
                preflight.validate_camera_alignment(self.alignment, now)

    def test_alignment_rejects_missing_file_missing_fields_and_wrong_json_root(self):
        with self.assertRaises(preflight.PreflightError):
            preflight.validate_camera_alignment(self.alignment, 1000)
        self.alignment.write_text("[]")
        with self.assertRaises(preflight.PreflightError):
            preflight.validate_camera_alignment(self.alignment, 1000)
        for name in ("phone_to_lidar_offset_ns", "clock_uncertainty_ns", "lidar_clock",
                     "measured_at_unix_s", "valid_until_unix_s"):
            with self.subTest(name=name):
                value = copy.deepcopy(self.certificate)
                del value[name]
                self.alignment.write_text(json.dumps(value))
                with self.assertRaises(preflight.PreflightError):
                    preflight.validate_camera_alignment(self.alignment, 1000)


if __name__ == "__main__":
    unittest.main()
