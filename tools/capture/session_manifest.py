"""Portable index for the files produced by a single ATLAS capture."""

import csv
import json
import math
from pathlib import Path
import shutil


def save_configs(session, **sources):
    """Keep the exact acquisition settings even if the checkout or rig changes."""
    folder = session / "config"
    folder.mkdir()
    for name, source in sources.items():
        if source is not None:
            shutil.copyfile(source, folder / (name + ".json"))


def verify_point_cloud(path):
    """Validate the ASCII vertex stream emitted by VoxelSlamEngine::ply in bounded memory."""
    with path.open("rb") as stream:
        if stream.readline(1024).strip() != b"ply" or stream.readline(1024).strip() != b"format ascii 1.0":
            raise ValueError("El archivo mediciones.ply carece de cabecera PLY ASCII.")
        count = 0
        properties = []
        for _ in range(256):
            fields = stream.readline(1024).split()
            if fields == [b"end_header"]:
                break
            if fields[:2] == [b"element", b"vertex"] and len(fields) == 3:
                count = int(fields[2])
            elif fields[:1] == [b"property"] and len(fields) == 3:
                properties.append(fields[2])
        else:
            raise ValueError("Cabecera PLY incompleta.")
        if count <= 0 or properties[:3] != [b"x", b"y", b"z"]:
            raise ValueError("El PLY necesita vértices con coordenadas XYZ.")
        read = 0
        for line in stream:
            fields = line.split()
            if len(fields) != len(properties) or not all(math.isfinite(float(v)) for v in fields):
                raise ValueError("Registro de vértice PLY inválido.")
            read += 1
        if read != count:
            raise ValueError(f"PLY incompleto: se declararon {count} vértices y se leyeron {read}.")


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


def verify_slam_capture(directory):
    with (directory / "raw/events.atlas").open("rb") as raw:
        if raw.read(8) != b"ATLCAP01":
            raise ValueError("Cabecera ATLCAP01 inválida en el RAW.")
    verify_point_cloud(directory / "mediciones.ply")
    try:
        verify_trajectory(directory / "trayectoria.csv")
    except csv.Error as error:
        raise ValueError(f"CSV de trayectoria ilegible: {error}") from error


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

    points = file(lidar / "mediciones.ply")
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
        "schema": "atlas-session", "version": 1, "status": status,
        "session_id": report["session_id"],
        "started_utc": report["started_utc"], "finished_utc": report.get("finished_utc"),
        "capture_report": "session.json",
        "raw": {"path": events, "format": "ATLCAP01", "frame": "sensor_native",
                "clock": "source_per_event", "arrival_clock": "host_monotonic_relative_ns"} if events else None,
        "point_cloud": {"path": points, "format": "ply", "units": "m", "frame": "slam_local"} if points else None,
        "trajectory": {"path": poses, "frame": "slam_local", "units": "m", "clock": "lidar_ns"} if poses else None,
        "slam_report": file(lidar / "slam_session.txt"),
        "calibration": {"livox_config": file("config/livox.json"),
                        "camera": file("camera/calibration.json"),
                        "rgb_profile": file("config/rgb_profile.json"),
                        "camera_alignment": file("config/camera_alignment.json"),
                        "georeference": file("config/georeference.json")},
        "camera": camera, "gnss": gnss, "semantic_status": file("semantic/status.json"),
    }
    destination = session / "atlas-session.json"
    temporary = destination.with_suffix(".tmp")
    temporary.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(destination)
