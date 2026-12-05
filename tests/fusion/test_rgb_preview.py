"""Preview cannot turn an empirical clock into fusion evidence or renew its age."""
import contextlib
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/fusion"))
import rgb_preview as preview
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/fusion"))
import run_session as runner
from preflight import PreflightError, validate_camera_alignment


class PreviewConfigTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.candidate = self.root / "estimate.json"
        self.session = self.root / "session.json"
        self.catalog = self.root / "profiles.json"
        self.config = self.root / "preview.json"
        self.camera = self.root / "camera"
        self.camera.mkdir()
        self.raw = self.root / "lidar/raw"
        self.raw.mkdir(parents=True)
        self.export = self.root / "export"
        self.export.mkdir()
        self.poses = self.camera / "poses.jsonl"
        self.poses.write_text('{"schema_version":1,"sequence":0,"timestamp_ns":100}\n')
        self.gyro = self.export / "gyro.csv"
        self.gyro.write_text("timestamp_ns,clock_source,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s\n100,0,0,0,1\n")
        self.raw_events = self.raw / "events.atlas"
        self.raw_events.write_bytes(b"synthetic raw capture for provenance tests")
        self.export_manifest = self.export / "source_manifest.txt"
        self.export_manifest.write_text("source=MID-360 raw bus\ncreated_unix_ns=1000000000000\n")
        self.session_id = "11111111-2222-4333-8444-555555555555"
        self.camera_manifest = dict(mac_session_id=self.session_id, pose_file="poses.jsonl")
        (self.camera / "session.json").write_text(json.dumps(self.camera_manifest))
        (self.camera / "complete.json").write_text(json.dumps(dict(
            complete=True, pose_log_complete=True, pose_samples=1, pose_samples_dropped=0)))
        self.export_metadata = dict(schema="atlas.calibration.raw_export.v1", capture_complete=True,
                                    source=str(self.raw), source_capture=str(self.raw), clock_source=0)
        (self.export / "metadata.json").write_text(json.dumps(self.export_metadata))
        self.estimate = dict(status="candidate_requires_review", reasons=[],
                             clock_alignment_verified=False, automatic_activation_allowed=False,
                             phone_to_lidar_offset_ns=-100000, empirical_uncertainty_ns=16667771,
                             lidar_clock_source=0, pose_source=str(self.camera), gyro_source=str(self.gyro))
        self.session_document = dict(capturing_started_utc=datetime.fromtimestamp(1000, timezone.utc).isoformat(),
                                     session_id=self.session_id,
                                     camera=dict(device="phone-1", state="copied"))
        self.profile = dict(id="experimental", verified=False, camera_lens="wide",
                            lidar_to_camera=dict(rotation_matrix_row_major=[1,0,0,0,1,0,0,0,1],
                                                 translation_m=[.06,.02,.03]))
        self.rebuild()

    def rebuild(self):
        self.candidate.write_text(json.dumps(self.estimate))
        self.session.write_text(json.dumps(self.session_document))
        self.catalog.write_text(json.dumps(dict(profiles=[self.profile])))
        value = preview.build_config(self.candidate, self.session, "experimental", self.catalog)
        self.config.write_text(json.dumps(value))
        return value

    def test_empirical_mode_is_explicit_preserves_flags_and_strict_fusion_rejects_it(self):
        value = preview.validate_preview(self.config, 1100)
        self.assertFalse(value["clock_alignment_verified"])
        self.assertFalse(value["spatial_calibration_verified"])
        self.assertFalse(value["automatic_activation_allowed"])
        with self.assertRaises(PreflightError):
            validate_camera_alignment(self.config, 1100)
        paths = dict(probe=Path("probe"), config=Path("livox.json"))
        with patch.object(runner.time, "time", return_value=1100):
            command = runner.probe_command(paths, Path("session"), preview=value)
        self.assertIn("--rgb-preview-offset-ns", command)
        self.assertNotIn("--camera-offset-ns", command)
        self.assertEqual(command[command.index("--rgb-preview-ply")+1],
                         "session/lidar/modelo_rgb_provisional.ply")
        self.assertEqual(command[command.index("--rgb-preview-valid-for-s")+1], "800")

    def test_continuous_uses_spatial_provenance_but_never_the_expired_clock(self):
        value = preview.validate_preview(self.config, 24 * 3600, continuous=True)
        self.assertTrue(value["continuous_time_sync"])
        self.assertNotIn("phone_to_lidar_offset_ns", value)
        self.assertNotIn("valid_until_unix_s", value)
        self.assertFalse(value["clock_alignment_verified"])
        self.assertEqual(value["initial_alignment"], "await_fresh_shared_motion")
        command = preview.preview_arguments(value, 48 * 3600)
        self.assertIn("--rgb-preview-continuous-sync", command)
        self.assertNotIn("--rgb-preview-offset-ns", command)
        self.assertNotIn("--rgb-preview-valid-for-s", command)
        self.catalog.write_text(self.catalog.read_text() + " ")
        with self.assertRaises(PreflightError):
            preview.validate_preview(self.config, 24 * 3600, continuous=True)

    def test_packaged_mount_after_archiving_calibration(self):
        # An isolated checkout has only the catalog and the reviewed preset.
        path = Path("config/fusion/iphone14pro-mid360-cajas-20261123.json")
        installed = preview.ROOT / path
        packaged = self.root / path
        packaged.parent.mkdir(parents=True)
        packaged.write_bytes(installed.read_bytes())
        manifest = json.loads(packaged.read_text())
        catalog = self.root / manifest["catalog"]["path"]
        catalog.parent.mkdir(parents=True)
        catalog.write_bytes((preview.ROOT / manifest["catalog"]["path"]).read_bytes())
        with patch.object(preview, "ROOT", self.root):
            value = preview.validate_preview(packaged, 10**10, continuous=True)
            self.assertFalse((self.root / "output").exists())
            self.assertEqual(value["lidar_clock"], "unsynchronized")
            self.assertEqual(value["device"], manifest["device"])
            profile = json.loads(catalog.read_bytes())["profiles"][0]
            self.assertEqual(value["expected_rotation"], profile["lidar_to_camera"]["rotation_matrix_row_major"])
            self.assertEqual(value["expected_translation"], profile["lidar_to_camera"]["translation_m"])
            self.assertEqual(value["quality"]["held_out"]["count"], 8)
            self.assertAlmostEqual(value["quality"]["held_out"]["p95_px"], 15.25498693)
            for key in ["clock_alignment_verified", "spatial_calibration_verified", "automatic_activation_allowed"]:
                self.assertIs(value[key], False)
            self.assertIs(value["quality"]["verified"], False)
            self.assertIs(value["quality"]["spatial_quality_gates_passed"], False)
            for key in ["phone_to_lidar_offset_ns", "clock_uncertainty_ns", "valid_until_unix_s"]:
                self.assertNotIn(key, value)
            self.assertIn("raw_capture", value["archived_sources"])
            self.assertIn("spatial_observations", value["archived_sources"])
            self.assertIn("historical_config", value["archived_sources"])
            self.assertIn("--rgb-preview-continuous-sync", preview.preview_arguments(value, 10**10))
            self.assertNotIn("--rgb-preview-offset-ns", preview.preview_arguments(value, 10**10))
            with self.assertRaisesRegex(PreflightError, "reloj fijo"):
                preview.validate_preview(packaged, 1000)
            with self.assertRaises(PreflightError):
                validate_camera_alignment(packaged, 1000)
            catalog.write_bytes(catalog.read_bytes() + b" ")
            with self.assertRaisesRegex(PreflightError, "catálogo iOS"):
                preview.validate_preview(packaged, 1000, continuous=True)
            catalog.unlink()
            with self.assertRaisesRegex(PreflightError, "leer el catálogo"):
                preview.validate_preview(packaged, 1000, continuous=True)

    def test_packaged_mount_cannot_be_reassigned_or_seeded_with_historical_offset(self):
        manifest = preview.read_document(preview.ROOT / "config/fusion/iphone14pro-mid360-cajas-20261123.json")
        for key, replacement in (("device", "another-phone"), ("lidar_clock", "ptp"),
                                 ("catalog", dict(manifest["catalog"], sha256="0"*64)),
                                 ("phone_to_lidar_offset_ns", -123), ("spatial_calibration_verified", True)):
            with self.subTest(key=key):
                self.config.write_text(json.dumps(dict(manifest, **{key: replacement})))
                with self.assertRaisesRegex(PreflightError, "preset revisado"):
                    preview.validate_preview(self.config, 1100, continuous=True)

    def test_full_export_retains_uncolored_points_and_valid_black_without_cap(self):
        path = self.root / "large.ply"
        header = ("ply\nformat ascii 1.0\nelement vertex 250002\nproperty double x\n"
                  "property double y\nproperty double z\nproperty uchar reflectivity\n"
                  "property uchar red\nproperty uchar green\nproperty uchar blue\n"
                  "property uchar has_color\nend_header\n")
        with path.open("w") as stream:
            stream.write(header)
            for _ in range(250001): stream.write("0 0 0 80 0 0 0 1\n")
            stream.write("1 2 3 80 128 128 128 0\n")
        result = runner.inspect_rgb_ply(path, False)
        self.assertEqual(result["points"], 250002)
        self.assertEqual(result["colored_points"], 250001)
        with self.assertRaises(ValueError): runner.inspect_rgb_ply(path, True)

    def test_extra_catalog_and_continuous_creation_preserve_historical_inputs(self):
        extra_catalog = self.root / "profiles-another-mount.json"
        extra_catalog.write_text(json.dumps(dict(profiles=[dict(self.profile, id="new-mount")])))
        output = self.root / "new-mount.json"
        args = ["rgb_preview.py", "--candidate", str(self.candidate), "--session", str(self.session),
                "--profile", "new-mount", "--output", str(output)]
        with patch.object(preview, "CATALOG", self.catalog), patch.object(preview.time, "time", return_value=2000):
            with patch.object(sys, "argv", args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                preview.main()
            with patch.object(sys, "argv", args + ["--continuous"]), contextlib.redirect_stdout(io.StringIO()):
                preview.main()
        current = preview.validate_preview(output, 2000, continuous=True)
        self.assertEqual(current["sources"]["catalog"], preview.source(extra_catalog))
        self.assertNotIn("phone_to_lidar_offset_ns", current)
        with self.assertRaises(PreflightError):
            preview.validate_preview(output, 2000)
        extra_catalog.write_text(extra_catalog.read_text() + " ")
        with self.assertRaises(PreflightError):
            preview.validate_preview(output, 2000, continuous=True)
        self.assertEqual(preview.validate_preview(self.config, 2000, continuous=True)["profile_id"], "experimental")

    def test_age_is_tied_to_capture_and_cannot_be_renewed(self):
        first = self.rebuild()
        self.assertEqual(first, self.rebuild())
        self.assertEqual(first["valid_until_unix_s"], 1900)
        for now in (999, 1900, 2000, float("nan"), True):
            with self.subTest(now=now), self.assertRaises(PreflightError):
                preview.validate_preview(self.config, now)
        with self.assertRaises(PreflightError):
            preview.preview_arguments(first, 1900)
        first["valid_until_unix_s"] = 2500
        self.config.write_text(json.dumps(first))
        with self.assertRaises(PreflightError):
            preview.validate_preview(self.config, 1100)

    def test_source_changes_and_cross_session_poses_are_rejected(self):
        self.candidate.write_text(self.candidate.read_text()+"\n")
        with self.assertRaises(PreflightError):
            preview.validate_preview(self.config, 1100)
        self.estimate["pose_source"] = str(self.root / "other-camera")
        with self.assertRaises(PreflightError):
            self.rebuild()

    def test_hashes_freeze_real_inputs_and_export_provenance(self):
        value = preview.validate_preview(self.config, 1100)
        expected = {"candidate", "session", "catalog", "poses", "camera_session", "camera_complete",
                    "gyro", "export_metadata", "export_manifest", "raw_capture"}
        self.assertEqual(set(value["sources"]), expected)
        for name, record in value["sources"].items():
            path = Path(record["path"])
            original = path.read_bytes()
            with self.subTest(source=name, mutation="changed"):
                path.write_bytes(original + b"changed")
                with self.assertRaises(PreflightError):
                    preview.validate_preview(self.config, 1100)
                path.write_bytes(original)
            with self.subTest(source=name, mutation="removed"):
                path.unlink()
                with self.assertRaises(PreflightError):
                    preview.validate_preview(self.config, 1100)
                path.write_bytes(original)

    def test_missing_inputs_cannot_create_a_new_config(self):
        for path in (self.poses, self.gyro, self.export / "metadata.json", self.export_manifest,
                     self.raw_events, self.camera / "session.json", self.camera / "complete.json"):
            with self.subTest(path=path.name):
                original = path.read_bytes()
                path.unlink()
                with self.assertRaises(PreflightError):
                    self.rebuild()
                path.write_bytes(original)

    def test_gyro_from_another_raw_session_is_rejected_even_with_new_config(self):
        metadata_path = self.export / "metadata.json"
        for field in ("source", "source_capture"):
            with self.subTest(field=field):
                changed = dict(self.export_metadata)
                changed[field] = str(self.root / "different-session/lidar/raw")
                metadata_path.write_text(json.dumps(changed))
                with self.assertRaises(PreflightError):
                    self.rebuild()
                metadata_path.write_text(json.dumps(self.export_metadata))
        self.estimate["gyro_source"] = str(self.root / "unrelated/gyro.csv")
        with self.assertRaises(PreflightError):
            self.rebuild()

    def test_camera_uuid_must_match_mac_session(self):
        for value in ("aaaaaaaa-bbbb-4ccc-8ddd-eeeeeeeeeeee", "not-a-uuid", None, 7):
            with self.subTest(uuid=value):
                changed = dict(self.camera_manifest, mac_session_id=value)
                (self.camera / "session.json").write_text(json.dumps(changed))
                with self.assertRaises(PreflightError):
                    self.rebuild()
        (self.camera / "session.json").write_text(json.dumps(self.camera_manifest))
        self.session_document.pop("session_id")
        with self.assertRaises(PreflightError):
            self.rebuild()

    def test_export_clock_and_complete_markers_must_match(self):
        metadata_path = self.export / "metadata.json"
        for field, value in (("clock_source", 1), ("clock_source", False),
                             ("capture_complete", False), ("schema", "other")):
            with self.subTest(field=field, value=value):
                metadata_path.write_text(json.dumps(dict(self.export_metadata, **{field: value})))
                with self.assertRaises(PreflightError):
                    self.rebuild()
        metadata_path.write_text(json.dumps(self.export_metadata))
        marker_path = self.camera / "complete.json"
        original = json.loads(marker_path.read_text())
        for field, value in (("complete", False), ("pose_log_complete", False),
                             ("pose_samples", 0), ("pose_samples_dropped", 1)):
            with self.subTest(field=field, value=value):
                marker_path.write_text(json.dumps(dict(original, **{field: value})))
                with self.assertRaises(PreflightError):
                    self.rebuild()

    def test_pose_file_input_is_supported_and_legacy_hash_only_config_is_rejected(self):
        self.estimate["pose_source"] = str(self.poses)
        value = self.rebuild()
        self.assertEqual(preview.validate_preview(self.config, 1100), value)
        value["sources"] = {k: v for k, v in value["sources"].items()
                            if k in ("candidate", "session", "catalog")}
        self.config.write_text(json.dumps(value))
        with self.assertRaises(PreflightError):
            preview.validate_preview(self.config, 1100)

    def test_rejected_fit_never_becomes_preview(self):
        for field, value in (("reasons", ["weak motion"]), ("status", "rejected"),
                             ("clock_alignment_verified", True), ("automatic_activation_allowed", True)):
            with self.subTest(field=field):
                previous = self.estimate[field]
                self.estimate[field] = value
                with self.assertRaises(PreflightError):
                    self.rebuild()
                self.estimate[field] = previous

    def test_invalid_uncertainty_rotation_and_transform(self):
        for uncertainty in (-1, True, 50000001):
            self.estimate["empirical_uncertainty_ns"] = uncertainty
            self.rebuild()
            with self.subTest(uncertainty=uncertainty), self.assertRaises(PreflightError):
                preview.validate_preview(self.config, 1100)
        self.estimate["empirical_uncertainty_ns"] = 16667771
        for matrix in ([-1,0,0,0,1,0,0,0,1], [2,0,0,0,1,0,0,0,1], [float("nan")]*9):
            self.profile["lidar_to_camera"]["rotation_matrix_row_major"] = matrix
            self.rebuild()
            with self.subTest(matrix=matrix), self.assertRaises(PreflightError):
                preview.validate_preview(self.config, 1100)

    def test_cli_requires_explicit_opt_in_and_excludes_strict_and_camera_off(self):
        for args in (["--rgb-preview"], ["--rgb-preview-config", "a.json"],
                     ["--rgb-preview", "--rgb-preview-config", "a.json", "--without-camera"],
                     ["--rgb-preview", "--rgb-preview-config", "a.json", "--camera-alignment", "b.json"]):
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                runner.arguments(args)
        args = runner.arguments(["--rgb-preview", "--rgb-preview-config", "a.json"])
        self.assertTrue(args.rgb_preview)


if __name__ == "__main__":
    unittest.main()
