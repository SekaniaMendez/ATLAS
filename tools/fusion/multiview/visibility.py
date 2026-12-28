"""Contrastar posiciones ocupadas con rayos posteriores o anteriores que las cruzan."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import connected_components

CELL = .32
GAP = 15.


def free_space(xyz, labels, origins, stamps, size):
    """Cada rayo acaba en un retorno LiDAR. No es prueba de vacío detrás del retorno."""
    lower, upper = np.full(size, np.inf), np.full(size, -np.inf)
    np.minimum.at(lower, labels, stamps)
    np.maximum.at(upper, labels, stamps)
    grid = np.floor(xyz/CELL).astype(np.int64)
    before, after = np.zeros(size, int), np.zeros(size, int)
    # Orden lineal disperso para no reservar un volumen cúbico en recorridos extensos.
    lo = np.minimum(grid.min(axis=0), np.floor(origins.min(axis=0)/CELL).astype(int))-2
    hi = np.maximum(grid.max(axis=0), np.floor(origins.max(axis=0)/CELL).astype(int))+2
    shape = hi-lo+1
    keys = np.ravel_multi_index((grid-lo).T, shape)
    values, index = np.unique(keys, return_index=True)
    step = CELL*.55
    for i in range(0, len(xyz), 8192):
        group = slice(i,i+8192)
        org = origins[group]
        direction = xyz[group]-org
        distance = np.linalg.norm(direction, axis=1)
        length = np.maximum(0, np.floor((np.minimum(distance-.65, 16.)-.6)/step)).astype(int)
        samples = np.repeat(np.arange(len(org)), length)
        offsets = np.arange(len(samples))-np.repeat(np.cumsum(length)-length, length)
        t = (.6+offsets*step)/distance[samples]
        points = (org[samples]+direction[samples]*t[:, None])/CELL
        # Sólo atravesar el interior del vóxel. No votar dos veces por rayo.
        hit = np.flatnonzero(np.sum((points-np.floor(points)-.5)**2, axis=1) < .27**2)
        key = np.ravel_multi_index((np.floor(points[hit]).astype(int)-lo).T, shape)
        loc = np.searchsorted(values, key).clip(max=len(values)-1)
        good = values[loc] == key
        cells = labels[index[loc[good]]]
        when = stamps[group][samples[hit[good]]]
        before += np.bincount(cells[when < lower[cells]-GAP], minlength=size)
        after += np.bincount(cells[when > upper[cells]+GAP], minlength=size)
    return lower, upper, before, after


def regions(xyz, stamps, clock):
    """Retener sólo contradicciones agrupadas y con varias medidas de superficie."""
    points = np.flatnonzero(np.isfinite(stamps))
    if not len(points):
        return None
    grid, labels = np.unique(np.floor(xyz/CELL).astype(np.int32), axis=0, return_inverse=True)
    labels = labels.ravel()
    group = labels[points]
    times = stamps[points]
    origins = clock.eyes[clock.nearest(times)]
    low, high, before, after = free_space(xyz[points], group, origins, times, len(grid))
    n = np.bincount(group, minlength=len(grid))
    code = np.zeros(len(grid), np.uint8)
    events = []
    for side, votes in enumerate((before, after), 1):
        suspect = np.flatnonzero((votes >= 2) & (n >= 3) & (high-low < 120.))
        if len(suspect) < 8:
            continue
        tree = cKDTree(grid[suspect])
        graph = tree.sparse_distance_matrix(tree, max_distance=2., output_type='coo_matrix')
        _, component = connected_components(graph, directed=False)
        for i in np.flatnonzero(np.bincount(component) >= 8):
            idx = suspect[component == i]
            shape = grid[idx]
            # Una fila en el suelo o el canto de una fachada no bastan.
            if np.any(np.ptp(shape, axis=0) < [2, 2, 1]):
                continue
            code[idx] |= side
            events.append(dict(candidate="arrival" if side == 1 else "departure",
                               cells=len(idx), rays=int(votes[idx].sum()),
                               center_m=((shape.mean(axis=0)+.5)*CELL).tolist()))
    return labels, code, low, high, events
