"""Consistencia temporal por instancia a partir de máscaras y geometría registrada."""
from collections import defaultdict

import numpy as np

from .track_geometry import crossings, groups, moving, travel
from .track_masks import sample_masks

# Evitar confundir un giro del operador o detecciones perdidas con una nueva visita.
VISIT_GAP_S = 45.


def clear(r):
    return r["area"] >= .009 and r["margin"] >= .08 and r["z"] <= 13


def hit(r):
    return clear(r) and r["score"] >= .70 and r["fraction"] >= .4


def miss(r):
    return clear(r) and r["score"] <= .12 and r["share"] >= .55


def decide(key, rows, crossings, stamps, trajectory):
    """Un solo fallo de segmentación nunca justifica quitar información de color."""
    keys, times, _ = trajectory
    supported = [r for g in groups(filter(hit, rows)) if len(g) >= 2 for r in g]
    occupied = [r["t"] for r in supported]
    records = dict(instance_id=int(key), observations=len(rows), supported=len(occupied),
                   anchors=len(stamps), evidence=[], rejected=0)
    if occupied:
        records["occupied"] = [supported[0]["seq"], supported[-1]["seq"]]
    if len(stamps):
        occupied.extend([float(stamps.min()), float(stamps.max())])
    status = "stable" if supported and np.ptp(occupied) >= VISIT_GAP_S else "limited"
    rejected = np.zeros(len(times), bool)
    vacancy = []
    for g in groups(filter(miss, rows), 2.):
        if len(g) >= 3:
            status = "uncertain"
            if travel(g) >= .8:
                vacancy.append(("multi_view", g))
    for g in crossings:
        nearby = [r for r in rows if g[0]["t"]-5 <= r["t"] <= g[-1]["t"]+5]
        if sum(clear(r) and r["score"] < .30 for r in nearby) >= 2:
            vacancy.append(("camera_inside", g))
    sides = set()
    for reason, g in vacancy:
        start, end = g[0]["t"], g[-1]["t"]
        records["evidence"].append(dict(reason=reason, seq=[g[0]["seq"], g[-1]["seq"]],
                                        frames=len(g), baseline_m=round(float(travel(g)), 3)))
        if len(supported) >= 3 and end + VISIT_GAP_S < min(occupied):
            sides.add("arrival")
        elif len(supported) >= 3 and start - VISIT_GAP_S > max(occupied):
            sides.add("departure")
        else:
            sides.add("uncertain")
    if len(sides) == 1 and "uncertain" not in sides:
        status, = sides
        # El momento exacto del cambio no está observado. Separar por proximidad
        # temporal a la última evidencia de ambos estados.
        if status == "arrival":
            cutoff = (max(g[-1]["t"] for _, g in vacancy) + min(occupied)) / 2
            rejected = times < cutoff
        else:
            cutoff = (min(g[0]["t"] for _, g in vacancy) + max(occupied)) / 2
            rejected = times > cutoff
        records["cutoff_s"] = cutoff
    elif sides:
        status = "uncertain"
    elif window := moving(rows):
        status = "motion"
        weak = [r for r in window if r["score"] < .70]
        rejected = (times >= weak[0]["t"]) & (times <= weak[-1]["t"])
        records["evidence"].append(dict(reason="mask_shift",
                                        seq=[window[0]["seq"], window[-1]["seq"]]))
    records.update(status=status, rejected=int(rejected.sum()))
    return keys[rejected], records


def detect(xyz, instances, camera, poses, masks, session_id, *, stamps=None):
    """Devolver las secuencias descartadas por instancia y un informe auditable."""
    labels = np.asarray(instances)
    if labels.shape != (len(xyz),) or labels.dtype.kind not in "iu" or np.any(labels < 0):
        raise ValueError("Una etiqueta de instancia no negativa por punto.")
    if stamps is not None and np.shape(stamps) != labels.shape:
        raise ValueError("Se requiere una marca temporal por punto.")
    use = labels != 0
    labels, pos = labels[use], np.asarray(xyz)[use]
    anchors = np.full(len(pos), np.nan) if stamps is None else np.asarray(stamps)[use]
    poses = list(poses)
    times, rows = sample_masks(pos, labels, camera, poses, masks, session_id)
    grouped = defaultdict(list)
    for row in sorted(rows, key=lambda r: r["t"]):
        grouped[row["id"]].append(row)
    trajectory = (np.array(list(times)), np.array(list(times.values())),
                  np.array([pose[:3, 3] for _, pose in poses]))
    reject, reports = {}, []
    for key in np.unique(labels):
        where = labels == key
        inside = crossings(pos[where], trajectory)
        ts = anchors[where & np.isfinite(anchors)]
        bad, info = decide(key, grouped[key], inside, ts, trajectory)
        if len(bad):
            reject[int(key)] = bad
        reports.append(info)
    return reject, reports
