"""Procesar todas las fotos con memoria limitada. Cada índice aparece a lo sumo una vez por foto."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from .projection import Tiles, photo

BLOCK = 65536


def cameras(path, session_id):
    with np.load(path, allow_pickle=False) as table:
        if str(table["session"]) != session_id:
            raise ValueError("El registro de cámaras es de otra sesión.")
        seq, valid, poses = table["seq"], table["valid"], table["M"]
        excluded = table["excluded"] if "excluded" in table else []
    if (seq.ndim != 1 or seq.dtype.kind not in "iu" or valid.shape != seq.shape or
            valid.dtype.kind != "b" or poses.shape != (len(seq), 4, 4) or
            len(np.unique(seq)) != len(seq) or np.any(seq < 0)):
        raise ValueError("Formato inválido o secuencias duplicadas en el registro.")
    keep = valid & ~np.isin(seq, excluded)
    p = poses[keep]
    rot = p[:, :3, :3]
    if (len(p) < 2 or not np.isfinite(p).all() or not np.allclose(p[:, 3], [0, 0, 0, 1]) or
            not np.allclose(np.linalg.det(rot), 1, atol=1e-4) or
            not np.allclose(rot.transpose(0, 2, 1) @ rot, np.eye(3), atol=1e-4)):
        raise ValueError("Se requieren dos o más poses rígidas de cámara a mundo.")
    return list(zip(seq[keep].tolist(), p))


def distribute(folder, arrays):
    rows = np.concatenate(arrays)
    if not len(rows):
        return
    groups = rows["id"] // BLOCK
    order = np.argsort(groups, kind="stable")
    cursor = 0
    for i, count in enumerate(np.bincount(groups)):
        if count:
            with (folder/f"{i}.bin").open("ab") as fp:
                rows[order[cursor:cursor+count]].tofile(fp)
            cursor += count


def collect(xyz, camera, poses, folder, workers=3, progress=None, *, temporal=False):
    tiles = Tiles(xyz)
    total = used = near = 0

    def read(pair):
        return photo(tiles, camera, *pair, temporal=temporal)

    with ThreadPoolExecutor(max_workers=workers) as pool:
        for start in range(0, len(poses), 32):
            part = poses[start:start+32]
            samples = list(pool.map(read, part))
            total += sum(len(x) for x in samples)
            near += sum(int(x["near"].sum()) for x in samples)
            used += sum(len(x) > 0 for x in samples)
            distribute(Path(folder), samples)
            if progress and (start % 320 == 0 or start+len(part) == len(poses)):
                progress(f"RGB multivista · {start+len(part)}/{len(poses)} fotos · {total} observaciones")
    if not total:
        raise ValueError("No se encontraron observaciones visibles.")
    return dict(frames=len(poses), frames_used=used, observations=total, near_observations=near)
