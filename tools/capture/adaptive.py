"""Choose ATLAS 50 mm roots eligible for one extra octree level."""

import json
from pathlib import Path

import numpy as np

NEIGHBORS = 16
RADIUS_MM = 200
REFERENCE_HALF_SIZE_M = 0.30


def reference_boxes(directory):
    """Use only structural anchors with repeated support in this session's frame."""
    path = Path(directory) / "referencias.json"
    if not path.exists():
        return []
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != "atlas_structural_references_v1" or data.get("local_only") is not True:
        raise ValueError("Se requieren referencias estructurales en el marco local de ATLAS.")
    boxes = []
    for frame in data["frames"]:
        if frame.get("independent_observations", 0) < 3:
            continue
        origin = np.asarray(frame["origin_m"], dtype=float)
        if origin.shape != (3,) or not np.all(np.isfinite(origin)):
            raise ValueError("Referencia con origen local inválido.")
        boxes.append(np.r_[origin - REFERENCE_HALF_SIZE_M, origin + REFERENCE_HALF_SIZE_M])
    return boxes


def read_yolo_detail(session, path, report):
    """The live guide observes the uncorrected map. Never reuse it in a different frame."""
    if (report.get("loop_closure") != "false" or int(report.get("live_loop_closures", 0))
            or int(report.get("live_loop_partial_closures", 0))):
        raise ValueError("Las celdas YOLO requieren el marco local sin corrección de trayectoria.")
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"Falta la evidencia 3D de YOLO en {path}. Omite --yolo-detail para continuar sin ella.")
    data = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(data, dict) or data.get("schema") != "atlas_yolo_detail_v1"
            or data.get("session") != Path(session).resolve().name
            or data.get("frame") != "slam_local_uncorrected"):
        raise ValueError("El detalle YOLO no corresponde a esta sesión o marco local.")
    cells = data.get("cells_50mm")
    if (not isinstance(cells, list) or len(cells) > 100_000 or type(data.get("limited")) is not bool
            or any(not isinstance(p, list) or len(p) != 3 or
                   any(type(v) is not int or not -(2**31)//50 <= v <= (2**31-1)//50 for v in p)
                   for p in cells)):
        raise ValueError("Celdas de detalle YOLO inválidas.")
    return np.unique(np.asarray(cells, dtype=np.int32).reshape(-1, 3), axis=0), data["limited"]


def _structure(xyz):
    """Test for a supported surface change, excluding lines, isolated spikes and flat noise."""
    from scipy.spatial import cKDTree

    detail = np.zeros(len(xyz), dtype=np.uint8)
    if len(xyz) < NEIGHBORS:
        return detail
    tree = cKDTree(xyz)
    for start in range(0, len(xyz), 32768):
        chunk = xyz[start:start + 32768]
        distance, ids = tree.query(chunk, k=NEIGHBORS, distance_upper_bound=RADIUS_MM, workers=2)
        enough = np.flatnonzero(np.isfinite(distance[:, -1]))
        if not len(enough):
            continue
        patch = xyz[ids[enough]]
        patch -= patch.mean(axis=1, keepdims=True)
        values, vectors = np.linalg.eigh(patch.transpose(0, 2, 1) @ patch / NEIGHBORS)
        # Ascending eigenvalues in mm². A large smallest eigenvalue alone
        # could come from a single stray return near a flat wall.
        low, middle = values[:, 0], values[:, 1]
        candidate = ((middle >= 25**2) & (low >= 15**2) &
                     (low > .08 * middle) & (low < .7 * middle))
        # On a crease the height varies systematically with position along
        # the plane. Screen out unstructured thickness using correlations
        # with three centered quadratic terms in the two tangent directions.
        signed, u, v = (patch @ vectors).transpose(2, 0, 1)
        supported = ((signed > 8).sum(axis=1) >= 3) & ((signed < -8).sum(axis=1) >= 3)
        coherent = np.zeros(len(low), dtype=bool)
        for term in (u * u, v * v, u * v):
            term -= term.mean(axis=1, keepdims=True)
            corr2 = (term * signed).sum(axis=1) ** 2
            coherent |= corr2 > .55**2 * (term * term).sum(axis=1) * (signed * signed).sum(axis=1)
        detail[start + enough[candidate & supported & coherent]] = 1
    return detail


def priorities(xyz_mm, regions=(), *, yolo_cells=()):
    """Return 0 ordinary, 1 geometry, 2 explicit area, 3 YOLO-only, in original point order.

    Use one seed per occupied root so repeated samples cannot vote for their
    own refinement. All records within the same root receive the same rank.
    """
    xyz = np.asarray(xyz_mm)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.dtype.kind not in "iu":
        raise ValueError("Se requieren coordenadas XYZ en milímetros enteros.")
    boxes = []
    for bounds in regions:
        box = np.asarray(bounds, dtype=float)
        if box.shape != (6,) or not np.isfinite(box).all() or np.any(box[:3] > box[3:]):
            raise ValueError("La zona de detalle necesita tres mínimos y tres máximos finitos.")
        # A box selects whole roots, including the root containing the upper limit.
        boxes.append(np.floor(np.nextafter(box * 20., np.inf)))
    roots = np.ascontiguousarray(xyz // 50)
    keys = roots.view(np.dtype((np.void, roots.dtype.itemsize * 3))).reshape(-1)
    unique, first, owner = np.unique(keys, return_index=True, return_inverse=True)
    levels = _structure(xyz[first].astype(np.float64))
    if boxes:
        cells = roots[first]
        for box in boxes:
            inside = ((cells >= box[:3]) & (cells <= box[3:])).all(axis=1)
            levels[inside] = 2
    if len(yolo_cells):
        # Search the existing sorted root index. Never create a root from a prediction.
        requested = np.ascontiguousarray(yolo_cells, dtype=roots.dtype).view(keys.dtype).reshape(-1)
        pos = np.searchsorted(unique, requested)
        valid = pos < len(unique)
        pos = pos[valid][unique[pos[valid]] == requested[valid]]
        levels[pos[levels[pos] == 0]] = 3
    return levels[owner.reshape(-1)]
