"""Evidencia geométrica de paso por la huella y movimiento de una máscara."""
import cv2
import numpy as np


def groups(rows, gap=3.):
    cluster = []
    for row in rows:
        if cluster and row["t"]-cluster[-1]["t"] > gap:
            yield cluster
            cluster = []
        cluster.append(row)
    if cluster:
        yield cluster


def travel(group):
    return np.linalg.norm(np.ptp([r["camera"] for r in group], axis=0))


def crossings(points, trajectory):
    """La cámara debe atravesar el interior de la huella, no solo rozar un borde."""
    if len(points) < 100:
        return []
    xy = np.ascontiguousarray(points[:, :2], "f")
    hull = cv2.convexHull(xy)
    if cv2.contourArea(hull) < .5:
        return []
    lo, hi = points.min(axis=0), points.max(axis=0)
    keys, ts, eyes = trajectory
    near = np.flatnonzero(((eyes > lo) & (eyes < hi)).all(axis=1))
    inside = [dict(seq=int(keys[i]), t=float(ts[i]), camera=eyes[i].tolist())
              for i in near if cv2.pointPolygonTest(hull, tuple(eyes[i, :2]), True) > .25]
    return [g for g in groups(inside, 1.) if len(g) >= 3 and travel(g) >= .30]


def moving(rows):
    """Desplazamiento horizontal continuo de una detección frente a la huella LiDAR.

    Al compensar la pose y usar solo desplazamientos cortos de la cámara,
    se reduce la ambigüedad de paralaje. No se enlazan identidades entre visitas.
    """
    usable = (r for r in rows if not r["clipped"] and r["share"] >= .45
              and r["margin"] > .15 and r["fraction"] >= .25 and r["score"] >= .25)
    for group in groups(usable, 1.5):
        for i in range(len(group)-4):
            window = group[i:i+5]
            if travel(window) > .75 or window[-1]["t"]-window[0]["t"] < .5:
                continue
            scores = np.array([r["score"] for r in window])
            if max(scores[0], scores[-1]) < .80 or abs(scores[-1]-scores[0]) < .25:
                continue
            shifts = np.array([r["shift"] for r in window])
            vector = shifts[-1]-shifts[0]
            size = np.linalg.norm(vector[:2])
            if size < .65 or abs(vector[2]) > .30:
                continue
            along = (shifts[:, :2]-shifts[0, :2]) @ (vector[:2]/size)
            if np.all(np.diff(along) > .04) and np.max(np.diff(along)) < size*.5:
                return window
    return []
