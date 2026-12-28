"""Registrar cámara en el marco métrico de la nube. Sin elevación de visor."""
import csv
import json

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from multiview_clock import anchors, synchronize


def trajectory(path):
    fields = ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")
    with path.open(encoding="ascii", newline="") as stream:
        records = list(csv.DictReader(stream))
    if len(records) < 2:
        raise ValueError("Faltan poses LiDAR.")
    origin = int(records[0]["timestamp_ns"])
    t = np.array([(int(r["timestamp_ns"])-origin)*1e-9 for r in records])
    segments = np.array([int(r["segment_id"]) for r in records])
    pose = np.array([[float(r[f]) for f in fields] for r in records])
    if not np.isfinite(pose).all() or not np.all(np.diff(t) > 0):
        raise ValueError("La trayectoria no es finita o cronológica.")
    if not np.allclose(np.linalg.norm(pose[:, 3:], axis=1), 1., atol=.001):
        raise ValueError("Cuaterniones no unitarios en la trayectoria.")
    return origin, t, segments, pose


def images(directory):
    count = json.loads((directory/"complete.json").read_text())["keyframes"]
    times, good, rotations = [], [], []
    for seq in range(count):
        row = json.loads((directory/f"{seq:08}.json").read_text())
        if row["sequence"] != seq or row["image"] != f"{seq:08}.jpg":
            raise ValueError(f"Secuencia de foto incoherente en {seq}.")
        times.append(round(row["timestamp_s"]*1e9))
        good.append(row["tracking_state"] == "normal")
        rotations.append(np.reshape(row["world_from_camera_row_major"], (4, 4))[:3, :3])
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Las fotos no están ordenadas por tiempo.")
    return times, np.array(good), Rotation.from_matrix(np.stack(rotations))


def world_from_camera(t, segments, pose, when, profile):
    # El perfil de vista previa usa los ejes nativos de ARKit, con -Z hacia delante.
    camera_from_lidar = np.eye(4)
    camera_from_lidar[:3, :3] = np.reshape(profile["expected_rotation"], (3, 3))
    camera_from_lidar[:3, 3] = profile["expected_translation"]
    r = camera_from_lidar[:3, :3]
    if (not np.isfinite(camera_from_lidar).all() or np.linalg.det(r) <= 0 or
            not np.allclose(r.T @ r, np.eye(3), atol=1e-4)):
        raise ValueError("El perfil RGB no contiene una transformación rígida.")
    right = np.searchsorted(t, when)
    valid = (right > 0) & (right < len(t))
    right = right.clip(1, len(t)-1)
    valid &= (segments[right] == segments[right-1]) & (t[right] - t[right-1] <= .150)
    matrices = np.tile(np.eye(4), (len(when), 1, 1))
    if valid.any():
        rotate = Slerp(t, Rotation.from_quat(pose[:, 3:]))
        matrices[valid, :3, :3] = rotate(when[valid]).as_matrix()
        for axis in range(3):
            matrices[valid, axis, 3] = np.interp(when[valid], t, pose[:, axis])
        matrices[valid] = matrices[valid] @ np.linalg.inv(camera_from_lidar)
    return matrices, valid, segments[right]


def make_registry(session, report, path):
    origin, t, segments, pose = trajectory(session/"lidar/trayectoria.csv")
    times, tracked, phone = images(session/"camera")
    query, supported, info = synchronize(anchors(session/"lidar/rgb_archive.sqlite"), times, origin)
    matrices, valid, segment = world_from_camera(t, segments, pose, query, report["rgb_preview"])
    valid &= tracked & supported
    # Los giros relativos deben concordar aunque cambien los orígenes de los dos mapas.
    pairs = valid[:-1] & valid[1:] & (np.diff(query) < .5) & (np.diff(segment) == 0)
    if pairs.sum() < 3:
        raise ValueError("No hay suficientes poses consecutivas con reloj y trayectoria fiables.")
    camera = Rotation.from_matrix(matrices[:, :3, :3])
    def delta(rot):
        return rot[:-1][pairs].inv() * rot[1:][pairs]
    error = np.rad2deg((delta(phone).inv()*delta(camera)).magnitude())
    info["rotation_p95_deg"] = float(np.percentile(error, 95))
    if info["rotation_p95_deg"] > 2.:
        raise ValueError("Los giros de ARKit no concuerdan con la trayectoria y el perfil RGB.")
    bad = np.flatnonzero(pairs)[error > 2.]
    valid[bad] = valid[bad+1] = False
    if valid.sum() < 2:
        raise ValueError("Faltan fotos registradas.")
    np.savez_compressed(path, seq=np.arange(len(times)), M=matrices, valid=valid, session=session.name)
    return dict(info, photos=len(times), valid=int(valid.sum()), spatially_verified=False)
