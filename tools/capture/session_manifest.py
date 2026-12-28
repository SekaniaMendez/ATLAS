"""Portable index for the files produced by a single ATLAS capture."""

import csv
import errno
import json
import math
import os
from pathlib import Path
import shutil
import tempfile

if __package__:
    from .laz_export import export_laz
else:
    from laz_export import export_laz


def save_configs(session, **sources):
    """Keep the exact acquisition settings even if the checkout or rig changes."""
    folder = session / "config"
    folder.mkdir()
    for name, source in sources.items():
        if source is not None:
            shutil.copyfile(source, folder / (name + ".json"))


def verify_trajectory(path):
    columns = ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")
    with path.open(encoding="ascii", newline="") as stream:
        reader = csv.DictReader(stream)
        if not {"timestamp_ns", *columns}.issubset(reader.fieldnames or ()):
            raise ValueError("Cabecera inválida en trayectoria.csv.")
        count = 0
        for row in reader:
            if (not row["timestamp_ns"] or not row["timestamp_ns"].isdigit()
                    or not all(row[name] and math.isfinite(float(row[name])) for name in columns)):
                raise ValueError("Pose inválida en trayectoria.csv.")
            count += 1
        if not count:
            raise ValueError("La trayectoria no contiene poses.")


def cloud_path(session, session_id):
    """Name the delivery independently of the session's parent directory."""
    # Bound even a long, user-supplied --output name to fit a single filename.
    return Path.home() / "Dev" / "PC_DATA" / f"{session.name[:50]}-{session_id[:8]}.laz"


def prepare_cloud_path(session, session_id):
    path = cloud_path(session, session_id)
    path.parent.mkdir(parents=True, exist_ok=True)
    if os.path.lexists(path):
        raise FileExistsError(f"El destino ya existe: {path}")
    # Catch storage permission errors before starting any recording.
    with tempfile.TemporaryFile(dir=path.parent):
        pass
    return path


def keep_session_cloud(published, local):
    """Keep the v2 session portable without storing the points twice on one volume."""
    try:
        os.link(published, local)
    except OSError as error:
        if error.errno not in (errno.EXDEV, errno.ENOTSUP):
            raise
        # An external --output volume may not support links to PC_DATA.
        target = local.open("xb")
        try:
            with target, published.open("rb") as source:
                shutil.copyfileobj(source, target)
        except OSError:
            local.unlink(missing_ok=True)
            raise


def finalize_cloud(session, path, *, fusion=False, preview_points=None):
    """Check the capture sources and publish a verified cloud for Hephaestus."""
    directory = session / "lidar" if fusion else session
    with (directory / "raw/events.atlas").open("rb") as raw:
        if raw.read(8) != b"ATLCAP01":
            raise ValueError("Cabecera ATLCAP01 inválida en el RAW.")
    try:
        verify_trajectory(directory / "trayectoria.csv")
    except csv.Error as error:
        raise ValueError(f"CSV de trayectoria ilegible: {error}") from error

    # The exporter validates every vertex before publishing. Never substitute
    # the iPhone subset, which omits uncolored points and may be downsampled.
    colors = directory / "modelo_completo_rgb.ply" if preview_points is not None else None
    summary = export_laz(directory / "mediciones.ply", path,
                         color_source=colors, expected_preview_points=preview_points)
    summary["published_path"] = str(path)
    print(f"LAZ verificado: {path} · {summary['points']} puntos · {summary['colored_points']} con RGB",
          flush=True)
    keep_session_cloud(path, session / "mediciones.laz")
    return summary


def write_manifest(session, report, *, fusion=False):
    lidar = Path("lidar") if fusion else Path(".")

    def file(relative):
        path = session / relative
        if path.is_file() and path.stat().st_size > 0:
            return str(relative)
        return None

    state = report["state"]
    if state in ("recorded", "complete"):
        status = "complete"
    elif state in ("starting", "capturing"):
        status = "capturing"
    elif state == "cancelled":
        status = "cancelled"
    else:
        status = "partial"

    source = file(lidar / "mediciones.ply")
    cloud = None
    if report.get("laz_export") and file("mediciones.laz"):
        cloud = {"path": "mediciones.laz", "format": "laz", "units": "m", "frame": "slam_local",
                 "las_version": "1.4", "point_format": 7, **report["laz_export"]}
    if status == "complete" and not cloud:
        raise ValueError("Falta mediciones.laz verificado para cerrar la sesión.")
    events = file(lidar / "raw/events.atlas")
    poses = file(lidar / "trayectoria.csv")
    camera = None
    if report.get("requested_camera"):
        camera = {"status": report["camera"]["state"],
                  "manifest": file("camera/session.json"), "completion": file("camera/complete.json"),
                  "poses": file("camera/poses.jsonl"), "frame": "arkit_local",
                  "clock": "iphone_monotonic", "rgb_associations": file(lidar / "rgb_archive.sqlite")}
    gnss = None
    if report.get("requested_gnss"):
        gnss = {"raw": file("gnss/raw.jsonl"), "fixes": file("gnss/fixes.csv"),
                "manifest": file("gnss/session.json"), "clock": "gps_utc",
                "coordinates": "datum_and_height_reference_per_fix"}
    document = {
        "schema": "atlas-session", "version": 2, "status": status,
        "session_id": report["session_id"],
        "started_utc": report["started_utc"], "finished_utc": report.get("finished_utc"),
        "capture_report": "session.json",
        "raw": {"path": events, "format": "ATLCAP01", "frame": "sensor_native",
                "clock": "source_per_event", "arrival_clock": "host_monotonic_relative_ns"} if events else None,
        "point_cloud": cloud,
        "source_ply": source,
        "trajectory": {"path": poses, "frame": "slam_local", "units": "m", "clock": "lidar_ns"} if poses else None,
        "slam_report": file(lidar / "slam_session.txt"),
        "calibration": {"livox_config": file("config/livox.json"),
                        "camera": file("camera/calibration.json"),
                        "rgb_profile": file("config/rgb_profile.json"),
                        "camera_alignment": file("config/camera_alignment.json"),
                        "georeference": file("config/georeference.json")},
        "camera": camera, "gnss": gnss, "semantic_status": file("semantic/status.json"),
        "semantic_filter": file("semantic/filter-summary.json"),
    }
    if report.get("rgb_multiview"):
        document["rgb_multiview"] = report["rgb_multiview"]
    destination = session / "atlas-session.json"
    temporary = destination.with_suffix(".tmp")
    temporary.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(destination)
