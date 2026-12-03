"""Display-only RGB for a measured iPhone/LiDAR mount.

Fixed clock estimates expire 15 minutes after motion capture. The portable
mount preset uses its pinned iOS profile and estimates time from new motion.
"""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import time
import uuid

from preflight import PreflightError

ROOT = Path(__file__).resolve().parents[2]
CATALOG = ROOT / "apps/ios/ATLASViewer/ATLASViewer/Resources/iphone-mid360-calibrations.json"
MAX_AGE_S = 900
MOUNT_SCHEMA = "atlas.fusion.continuous_mount.v1"
# Pins the reviewed phone/clock and archived evidence as well as the bundle
# catalog. Another mount must undergo a separate review before becoming a preset.
MOUNT_DIGEST = "194d81024dc85404c3531253a22fc2925fa1c6003b55a2eec49f969e190c98cf"


def read_document(path):
    try:
        value = json.loads(Path(path).read_text())
        if not isinstance(value, dict):
            raise ValueError("se requiere un objeto JSON")
        return value
    except (OSError, ValueError) as error:
        raise PreflightError(f"RGB provisional: no se pudo leer {path}: {error}") from error


def source(path):
    path = Path(path).resolve()
    digest = hashlib.sha256()
    try:
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    except OSError as error:
        raise PreflightError(f"RGB provisional: falta una fuente de la medición: {path}") from error
    return {"path": str(path), "sha256": digest.hexdigest()}


def check_source(record):
    if not isinstance(record, dict) or source(record.get("path", "")) != record:
        raise PreflightError("RGB provisional: cambió una fuente de la medición")


def _source_path(value):
    if not isinstance(value, str) or not value:
        raise PreflightError("RGB provisional: falta la ruta de una fuente")
    path = Path(value)
    return (path if path.is_absolute() else ROOT / path).resolve()


def capture_sources(estimate, session, session_path):
    """Bind both estimator inputs to one completed camera/raw capture.

    These hashes freeze existing evidence; they do not certify the empirical fit.
    The raw event hash also detects a replaced capture behind an unchanged export.
    """
    session_root = Path(session_path).resolve().parent
    camera_root = (session_root / "camera").resolve()
    poses = _source_path(estimate.get("pose_source"))
    if poses == camera_root:
        poses /= "poses.jsonl"
    if poses != (camera_root / "poses.jsonl").resolve():
        raise PreflightError("RGB provisional: las poses no pertenecen a la sesión")
    camera_manifest_path = camera_root / "session.json"
    camera_manifest = read_document(camera_manifest_path)
    complete_path = camera_root / "complete.json"
    complete = read_document(complete_path)
    try:
        mac_id = uuid.UUID(session["session_id"])
        camera_id = uuid.UUID(camera_manifest["mac_session_id"])
    except (KeyError, ValueError, TypeError, AttributeError) as error:
        raise PreflightError("RGB provisional: falta un UUID de sesión válido en Mac/cámara") from error
    if mac_id != camera_id or camera_manifest.get("pose_file") != "poses.jsonl":
        raise PreflightError("RGB provisional: el manifiesto de cámara pertenece a otra sesión")
    if (complete.get("complete") is not True or complete.get("pose_log_complete") is not True
            or type(complete.get("pose_samples")) is not int or complete["pose_samples"] <= 0
            or complete.get("pose_samples_dropped") != 0):
        raise PreflightError("RGB provisional: el registro de poses está incompleto")

    gyro = _source_path(estimate.get("gyro_source"))
    if gyro.name != "gyro.csv":
        raise PreflightError("RGB provisional: se requiere gyro.csv del exportador")
    metadata_path = gyro.parent / "metadata.json"
    metadata = read_document(metadata_path)
    raw = (session_root / "lidar/raw").resolve()
    if (metadata.get("schema") != "atlas.calibration.raw_export.v1"
            or metadata.get("capture_complete") is not True
            or _source_path(metadata.get("source")) != raw
            or _source_path(metadata.get("source_capture")) != raw):
        raise PreflightError("RGB provisional: el gyro no fue exportado del crudo de esta sesión")
    if (type(metadata.get("clock_source")) is not int
            or metadata["clock_source"] != estimate.get("lidar_clock_source")):
        raise PreflightError("RGB provisional: el reloj del exportador no coincide con la estimación")
    return {"poses": source(poses), "camera_session": source(camera_manifest_path),
            "camera_complete": source(complete_path), "gyro": source(gyro),
            "export_metadata": source(metadata_path),
            "export_manifest": source(gyro.parent / "source_manifest.txt"),
            "raw_capture": source(raw / "events.atlas")}


def _integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise PreflightError(f"RGB provisional: {name} fuera de rango")
    return value


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def build_config(candidate_path, session_path, profile_id, catalog=None):
    estimate = read_document(candidate_path)
    session = read_document(session_path)
    # Mirror the iOS bundle order. Freeze only the catalog supplying this
    # profile so that installing a new mount preserves previous configurations.
    catalogs = ([catalog] if catalog is not None else
                [CATALOG, *sorted(CATALOG.parent.glob(f"{CATALOG.stem}-*.json"))])
    for catalog in catalogs:
        profiles = read_document(catalog).get("profiles", [])
        profile = next((p for p in profiles if p.get("id") == profile_id), None)
        if profile is not None:
            break
    else:
        raise PreflightError("RGB provisional: perfil no encontrado")
    if (estimate.get("status") != "candidate_requires_review" or estimate.get("reasons") != []
            or estimate.get("clock_alignment_verified") is not False
            or estimate.get("automatic_activation_allowed") is not False):
        raise PreflightError("RGB provisional: se requiere una estimación empírica sin rechazos")
    measured_sources = capture_sources(estimate, session, session_path)
    try:
        measured = datetime.fromisoformat(session["capturing_started_utc"]).timestamp()
        device = session["camera"]["device"]
        if session["camera"]["state"] != "copied" or not isinstance(device, str) or not device:
            raise ValueError("cámara incompleta")
        clock = {0: "unsynchronized", 1: "ptp", 2: "gps"}[estimate["lidar_clock_source"]]
        transform = profile["lidar_to_camera"]
    except (KeyError, TypeError, ValueError) as error:
        raise PreflightError("RGB provisional: faltan datos de captura/perfil") from error
    return dict(schema_version=1, mode="display_only_unverified", clock_alignment_verified=False,
                spatial_calibration_verified=False, automatic_activation_allowed=False,
                phone_to_lidar_offset_ns=estimate["phone_to_lidar_offset_ns"],
                clock_uncertainty_ns=estimate["empirical_uncertainty_ns"], lidar_clock=clock,
                maximum_time_error_ns=50_000_000, measured_at_unix_s=measured,
                valid_until_unix_s=measured + MAX_AGE_S, device=device, profile_id=profile_id,
                expected_rotation=transform["rotation_matrix_row_major"],
                expected_translation=transform["translation_m"],
                sources={"candidate": source(candidate_path), "session": source(session_path),
                         "catalog": source(catalog), **measured_sources})


def build_mount_preset(config_path):
    """Review-time export. Verify the full historical capture before detaching its manifest."""
    old = validate_preview(config_path, time.time(), continuous=True)
    records = dict(old["sources"])
    catalog = records.pop("catalog")
    profile = next(p for p in read_document(catalog["path"])["profiles"] if p["id"] == old["profile_id"])
    provenance = profile["preview_provenance"]
    proposal = ROOT / provenance["source_path"]
    records["spatial_proposal"] = source(proposal)
    report = read_document(proposal)
    if (records["spatial_proposal"]["sha256"] != provenance["source_sha256"]
            or report["lidar_to_camera"] != profile["lidar_to_camera"]
            or profile["verified"] is not False or report["verified"] is not False
            or report["quality_gates_passed"] is not False):
        raise PreflightError("RGB provisional: el informe espacial no coincide con el perfil revisado")
    check_source(report["source"])
    records["spatial_observations"] = report["source"]
    records["historical_config"] = source(config_path)

    def portable(record):
        return {"path": Path(record["path"]).relative_to(ROOT).as_posix(), "sha256": record["sha256"]}

    return dict(schema=MOUNT_SCHEMA, device=old["device"], lidar_clock=old["lidar_clock"],
                profile_id=profile["id"], catalog=portable(catalog), clock_alignment_verified=False,
                spatial_calibration_verified=False, automatic_activation_allowed=False,
                held_out=report["validation_all_pairs"],
                archived_sources={name: portable(record) for name, record in records.items()})


def _validate_mount_preset(path, config, continuous):
    if not continuous:
        raise PreflightError("Este montaje sólo admite sincronización continua; no contiene un desfase para el reloj fijo")
    digest = hashlib.sha256(json.dumps(config, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    if digest != MOUNT_DIGEST:
        raise PreflightError("RGB provisional: cambió el preset revisado del montaje (SHA-256)")
    # Archived paths are audit references. Runtime reads only the iOS bundle
    # catalog, which supplies the exact extrinsics sent with camera images.
    catalog = ROOT / config["catalog"]["path"]
    try:
        data = catalog.read_bytes()
    except OSError as error:
        raise PreflightError(f"RGB provisional: no se pudo leer el catálogo iOS del montaje: {catalog}") from error
    if hashlib.sha256(data).hexdigest() != config["catalog"]["sha256"]:
        raise PreflightError("RGB provisional: cambió el catálogo iOS del montaje (SHA-256 del perfil)")
    profile = next(p for p in json.loads(data)["profiles"] if p["id"] == config["profile_id"])
    transform = profile["lidar_to_camera"]
    return dict(schema_version=2, mode="continuous_display_only_unverified",
                continuous_time_sync=True, clock_alignment_verified=False,
                spatial_calibration_verified=False, automatic_activation_allowed=False,
                initial_alignment="await_fresh_shared_motion", maximum_time_error_ns=50_000_000,
                device=config["device"], lidar_clock=config["lidar_clock"], profile_id=profile["id"],
                expected_rotation=transform["rotation_matrix_row_major"], expected_translation=transform["translation_m"],
                quality=dict(verified=profile["verified"], held_out=config["held_out"],
                             **profile["preview_provenance"]),
                spatial_source_config=source(path), catalog=config["catalog"],
                archived_sources=config["archived_sources"])


def validate_preview(path, now, continuous=False):
    if path is None:
        return None
    config = read_document(path)
    if config.get("schema") == MOUNT_SCHEMA:
        return _validate_mount_preset(path, config, continuous)
    try:
        sources = config["sources"]
        for record in sources.values():
            check_source(record)
        expected = build_config(sources["candidate"]["path"], sources["session"]["path"],
                                config["profile_id"], sources["catalog"]["path"])
        if config != expected:
            raise PreflightError("RGB provisional: configuración distinta de las fuentes medidas")
        _integer(config["schema_version"], 1, 1, "schema_version")
        _integer(config["phone_to_lidar_offset_ns"], -(2**63), 2**63-1, "offset")
        _integer(config["clock_uncertainty_ns"], 0, 50_000_000, "incertidumbre")
        if (not _finite(now) or not _finite(config["measured_at_unix_s"])
                or (not continuous and not config["measured_at_unix_s"] <= now < config["valid_until_unix_s"])):
            raise PreflightError("RGB provisional caducado: repetir la medición de movimiento (vigencia 15 min)")
        rotation, translation = config["expected_rotation"], config["expected_translation"]
        if (len(rotation) != 9 or len(translation) != 3
                or not all(_finite(x) for x in rotation + translation)
                or sum(x*x for x in translation) > 4):
            raise PreflightError("RGB provisional: transformación inválida")
        rows = [rotation[i:i+3] for i in (0, 3, 6)]
        for i in range(3):
            for j in range(3):
                if abs(sum(a*b for a,b in zip(rows[i], rows[j])) - (i == j)) > 1e-4:
                    raise PreflightError("RGB provisional: rotación no ortonormal")
        a,b,c,d,e,f,g,h,i = rotation
        if abs(a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g)-1) > 1e-4:
            raise PreflightError("RGB provisional: rotación impropia")
    except (KeyError, TypeError, ValueError, OSError) as error:
        raise PreflightError(f"RGB provisional: fuentes/configuración inválidas: {error}") from error
    if continuous:
        # Freeze spatial/device provenance, but never reuse the historical clock
        # offset or turn an old motion recording into a fresh synchronization.
        return dict(schema_version=2, mode="continuous_display_only_unverified",
                    continuous_time_sync=True, clock_alignment_verified=False,
                    spatial_calibration_verified=False, automatic_activation_allowed=False,
                    maximum_time_error_ns=50_000_000, device=config["device"],
                    profile_id=config["profile_id"], lidar_clock=config["lidar_clock"],
                    expected_rotation=config["expected_rotation"],
                    expected_translation=config["expected_translation"],
                    spatial_source_config=source(path), sources=config["sources"],
                    initial_alignment="await_fresh_shared_motion")
    return config


def preview_arguments(config, now):
    if config.get("continuous_time_sync"):
        return ["--rgb-preview-continuous-sync",
                "--rgb-preview-lidar-clock", config["lidar_clock"],
                "--rgb-preview-rotation", ",".join(str(x) for x in config["expected_rotation"]),
                "--rgb-preview-translation", ",".join(str(x) for x in config["expected_translation"])]
    remaining = math.floor(config["valid_until_unix_s"] - now)
    if not 1 <= remaining <= MAX_AGE_S:
        raise PreflightError("RGB provisional caducado durante el arranque")
    return ["--rgb-preview-offset-ns", str(config["phone_to_lidar_offset_ns"]),
            "--rgb-preview-uncertainty-ns", str(config["clock_uncertainty_ns"]),
            "--rgb-preview-lidar-clock", config["lidar_clock"],
            "--rgb-preview-valid-for-s", str(remaining),
            "--rgb-preview-rotation", ",".join(str(x) for x in config["expected_rotation"]),
            "--rgb-preview-translation", ",".join(str(x) for x in config["expected_translation"])]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--session", type=Path, required=True, help="session.json del movimiento")
    parser.add_argument("--profile", required=True)
    parser.add_argument("--continuous", action="store_true",
                        help="Preparar el montaje para sincronización continua con movimiento nuevo, incluso después de 15 min.")
    parser.add_argument("--output", type=Path, required=True, help="Archivo NUEVO")
    args = parser.parse_args()
    try:
        result = build_config(args.candidate, args.session, args.profile)
        now = time.time()
        if now < result["measured_at_unix_s"]:
            raise PreflightError("La fecha de la medición está en el futuro")
        if not args.continuous and now >= result["valid_until_unix_s"]:
            raise PreflightError("La medición tiene más de 15 minutos; usa --continuous para sincronizar en la próxima sesión")
        # Opening exclusively preserves previous config/certificates.
        with args.output.open("x") as stream:
            json.dump(result, stream, indent=2, allow_nan=False)
            stream.write("\n")
        print(args.output)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(2, f"ATLAS: {error}\n")


if __name__ == "__main__":
    main()
