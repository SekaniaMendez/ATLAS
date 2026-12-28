"""Asociar la hora de cada medición a su punto sin suponer un orden del mapa."""
from contextlib import closing
from dataclasses import dataclass
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial import cKDTree


@dataclass
class Timeline:
    seq: np.ndarray
    times: np.ndarray
    eyes: np.ndarray

    def nearest(self, stamps):
        right = self.times.searchsorted(stamps).clip(1, len(self.times)-1)
        later = abs(self.times[right]-stamps) < abs(self.times[right-1]-stamps)
        return np.where(later, right, right-1)


def timeline(camera, poses):
    ordered = sorted(poses, key=lambda pair: pair[0])
    keys = np.asarray([k for k, _ in ordered], np.int64)
    if keys[-1] > np.iinfo(np.uint32).max:
        raise ValueError("Secuencia de JPEG fuera del rango admitido.")
    times = []
    for k in keys:
        meta = json.loads((Path(camera)/f"{k:08}.json").read_text())
        times.append(float(meta["timestamp_s"]))
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Se requieren fotos en orden temporal estricto.")
    return Timeline(keys, np.asarray(times), np.asarray([p[:3, 3] for _, p in ordered]))


def anchors(camera, xyz, intensity, clock):
    """La tabla conserva el representante métrico exacto antes del redondeo LAS."""
    path = Path(camera).parent/"lidar/rgb_archive.sqlite"
    stamp = np.full(len(xyz), np.nan)
    if not path.is_file():
        return stamp
    wal = path.with_name(path.name+"-wal")
    if wal.exists() and wal.stat().st_size:
        raise ValueError("La base RGB aún está en uso.")
    uri = path.resolve().as_uri()+"?mode=ro&immutable=1"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        names = {r[1] for r in db.execute("pragma table_info(rgb_colors)")}
        if not {"x", "y", "z", "reflectivity", "camera_timestamp_ns"} <= names:
            return stamp
        meta = dict(db.execute("select key, value from metadata"))
        if meta.get("timestamps") != "uint64 little-endian blobs" or meta.get("schema_version") != "1":
            raise ValueError("Formato de marcas temporales de ATLAS desconocido.")
        tree = cKDTree(xyz)
        cur = db.execute("select x,y,z,reflectivity,camera_timestamp_ns from rgb_colors")
        while rows := cur.fetchmany(65536):
            data = np.array([(x,y,z,r,int.from_bytes(t,"little")*1.e-9) for x,y,z,r,t in rows])
            distance, ids = tree.query(data[:, :3], distance_upper_bound=.00087)
            keep = np.flatnonzero(np.isfinite(distance))
            idx = ids[keep]
            dt = data[keep, 4]
            match = ((np.max(abs(xyz[idx]-data[keep,:3]), axis=1) <= .0005001)
                     & (intensity[idx] == data[keep,3])
                     & (abs(clock.times[clock.nearest(dt)]-dt) <= .11))
            stamp[idx[match]] = dt[match]
    return stamp
