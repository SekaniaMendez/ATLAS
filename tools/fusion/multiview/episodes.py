"""Cambios de apariencia entre visitas. No asignan identidad ni prueban movimiento."""
import numpy as np


def conflicts(rows, base, stamps, times):
    """Separar grupos por punto y por pausas, sin confundir exposición con cambio de color."""
    # Orden de JPEG garantizado por collect. El agrupamiento estable lo conserva.
    order = rows["id"].argsort(kind="stable")
    point = rows["id"][order]-base
    t = times[order]
    first = np.r_[0, np.flatnonzero((point[1:] != point[:-1]) | (np.diff(t) > 8.))+1]
    total = np.diff(np.r_[first, len(rows)])
    key = point[first]
    count = np.bincount(key, minlength=len(stamps))
    repeat = (count[key] > 1) & (total >= 3)
    if not repeat.any():
        return np.zeros(len(rows), bool)
    # El instante del representante LiDAR prima sobre una visita más larga.
    dist = np.maximum(0., np.maximum(t[first]-stamps[key], stamps[key]-t[first+total-1]))
    anchor = (dist <= 2.) & repeat
    priority = total + anchor*len(rows)
    priority[~repeat] = 0
    best = np.zeros(len(stamps), np.int64)
    np.maximum.at(best, key, priority)
    reference = np.full(len(stamps), len(first), np.int64)
    selected = (priority == best[key]) & repeat
    np.minimum.at(reference, key[selected], np.flatnonzero(selected))
    ref = reference[key].clip(max=len(first)-1)
    # Sin ancla, exigir una visita tres veces más larga para no arbitrar empates.
    eligible = repeat & (anchor[ref] | (~np.isfinite(stamps[key]) & (total[ref] >= 3*total)))
    if not eligible.any():
        return np.zeros(len(rows), bool)
    mean = np.empty((len(first), 3), np.float32)
    spread = np.zeros(len(first), np.float32)
    for i in range(3):
        c = rows["rgb"][order, i].astype(np.float32)
        mean[:, i] = np.add.reduceat(c, first, dtype=np.float64)/total
        spread += np.add.reduceat(c*c, first, dtype=np.float64)/total-mean[:, i]**2
    # Confirmar un salto de cromaticidad y dos intervalos estables.
    chroma = mean/(mean.sum(axis=1, keepdims=True)+15)
    chroma_gap = np.max(abs(chroma-chroma[ref]), axis=1)
    difference = np.mean(abs(mean-mean[ref]), axis=1)
    steady = (spread < 3*32**2) & (spread[ref] < 3*32**2)
    bad = eligible & steady & (difference >= 45.) & (chroma_gap >= .105)
    result = np.empty(len(rows), bool)
    result[order] = np.repeat(bad, total)
    return result
