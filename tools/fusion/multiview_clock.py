"""Reloj relativo a partir de pares de tiempo provisionales de la propia captura."""
from contextlib import closing
import sqlite3

import numpy as np


def anchors(path):
    # No modificar el WAL ni ignorar transacciones de una base en uso.
    wal = path.with_name(path.name + "-wal")
    if wal.exists() and wal.stat().st_size:
        raise ValueError("El archivo de asociaciones RGB todavía tiene transacciones sin consolidar.")
    totals = {}
    uri = path.resolve().as_uri() + "?mode=ro&immutable=1"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        meta = dict(db.execute("SELECT key, value FROM metadata"))
        if meta.get("timestamps") != "uint64 little-endian blobs" or meta.get("schema_version") != "1":
            raise ValueError("Formato desconocido de las asociaciones RGB.")
        for p, t in db.execute("SELECT camera_timestamp_ns,lidar_point_timestamp_ns FROM rgb_colors"):
            if len(p) != 8 or len(t) != 8:
                raise ValueError("Marca de tiempo inválida en el archivo RGB.")
            exposure = int.from_bytes(p, "little")
            count, total = totals.get(exposure, (0, 0))
            totals[exposure] = count + 1, total + int.from_bytes(t, "little") - exposure
    # Cada foto pesa lo mismo. Un retorno puede diferir varias decenas de ms de su foto.
    return sorted((stamp, round(total / count)) for stamp, (count, total) in totals.items() if count >= 5)


def synchronize(pairs, phone_ns, lidar_origin):
    """Ajuste provisional. Excluir huecos de sincronía y no extrapolar."""
    if len(pairs) < 12:
        raise ValueError("Muy pocas asociaciones temporales de cámara y LiDAR.")
    start, offset = pairs[0]
    t = np.array([(s - start)*1e-9 for s, _ in pairs])
    lag = np.array([(d - offset)*1e-9 for _, d in pairs])
    if t[-1] < 2. or not (np.diff(t) > 0).all():
        raise ValueError("Cobertura temporal insuficiente para estimar el reloj.")
    # Una estimación de deriva en grabaciones breves amplificaría el error por retorno.
    slope, bias = 0., np.median(lag)
    if t[-1] >= 90:
        slope, bias = np.polyfit(t, lag, 1)
        for _ in range(4):
            diff = lag - (slope*t + bias)
            weight = 1 / np.sqrt(1 + (diff/.015)**2)
            slope, bias = np.polyfit(t, lag, 1, w=weight)
    residual = np.abs(lag - (slope*t + bias))
    p95 = np.percentile(residual, 95)
    if abs(slope) > .0005 or p95 > .025:
        raise ValueError("Dispersión o deriva excesiva en las asociaciones de reloj RGB.")
    # Restar el origen entero antes de convertir a segundos.
    seconds = np.array([(int(s) - start)*1e-9 for s in phone_ns])
    lidar = (start + offset - int(lidar_origin))*1e-9 + bias + seconds*(1+slope)
    reliable = t[residual <= .025]
    right = np.searchsorted(reliable, seconds, side="right")
    ok = (right > 0) & (right < len(reliable))
    right = right.clip(1, len(reliable)-1)
    ok &= reliable[right] - reliable[right-1] <= 10.
    info = dict(method="rgb_archive_provisional", clock_verified=False, clock_anchors=len(t),
                drift_ppm=float(slope*1e6), residual_p95_ms=float(p95*1000))
    return lidar, ok, info
