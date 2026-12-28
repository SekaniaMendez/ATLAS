"""Muestrear la silueta visible de una instancia en la máscara del JPEG nativo."""
import json
from pathlib import Path

import cv2
import numpy as np

from .projection import Tiles, project


def features(label, ids, xy, depth, planes, pose, meta, count):
    """Usar el mejor solapamiento individual, sin sumar objetos contiguos."""
    h, w = planes.shape[1:]
    x, y = xy[ids].T
    hit = planes[:, y, x].mean(axis=1)
    best = hit.argmax()
    mask = planes[best]
    a, b = np.percentile(x, [1, 99]).astype(int)
    c, d = np.percentile(y, [1, 99]).astype(int)
    area = (b-a+1)*(d-c+1)
    if area < .004*w*h:
        return
    matched = mask[c:d+1, a:b+1].sum()
    moments = cv2.moments(mask, binaryImage=True)
    pixels = max(1, moments["m00"])
    z = float(np.median(depth[ids]))
    k = meta["intrinsics_row_major"]
    mx, my = moments["m10"]/pixels, moments["m01"]/pixels
    dx = (mx-x.mean())*meta["width"]/w/k[0]
    dy = (my-y.mean())*meta["height"]/h/k[4]
    # Residuo en metros en un plano a la profundidad del objeto.
    shift = (pose[:3, :2] @ [dx, -dy])*z
    margin = min(x.mean()/w, y.mean()/h, 1-x.mean()/w, 1-y.mean()/h)
    clipped = bool(mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any())
    return dict(id=int(label), seq=int(meta["sequence"]), t=float(meta["timestamp_s"]),
                z=z, share=len(ids)/count, area=area/(w*h), margin=margin,
                score=float(hit[best]), fraction=float(matched/pixels), clipped=clipped,
                shift=shift.tolist(), camera=pose[:3, 3].tolist())


def frame(tiles, instances, counts, meta, pose, planes):
    ids, u, v, z = project(tiles, pose, meta)
    labels = instances[ids]
    h, w = planes.shape[1:]
    xy = np.column_stack([u*(w/meta["width"]), v*(h/meta["height"])]).astype(int)
    for key, n in zip(*np.unique(labels, return_counts=True)):
        if n < 60:
            continue
        sample = features(key, np.flatnonzero(labels == key), xy, z, planes, pose, meta, counts[key])
        if sample is not None:
            yield sample


def sample_masks(xyz, labels, camera, poses, masks, session_id):
    """Ausencia de archivo o de máscaras no equivale a una plaza vacía."""
    times, samples = {}, []
    with np.load(masks, allow_pickle=False) as archive:
        config = json.loads(str(archive["config"]))
        if config["session"] != session_id:
            raise ValueError("Las máscaras son de otra sesión de ATLAS.")
        if not len(labels):
            return times, samples
        tiles = Tiles(xyz)
        counts = {k: int(n) for k, n in zip(*np.unique(labels, return_counts=True))}
        for seq, pose in poses:
            path = Path(camera)/f"{seq:08}.json"
            meta = json.loads(path.read_text())
            if meta["sequence"] != seq or not np.isfinite(meta["timestamp_s"]):
                raise ValueError(f"Foto o instante incompatible en {path}")
            times[int(seq)] = float(meta["timestamp_s"])
            if str(seq) not in archive:
                continue
            packed = archive[str(seq)]
            width = int(config["size"])
            height = round(width*meta["height"]/meta["width"])
            if (packed.dtype != np.uint8 or packed.ndim != 3 or
                    packed.shape[1:] != (height, (width+7)//8)):
                raise ValueError(f"Resolución de máscara incorrecta en {seq}")
            if len(packed):
                planes = np.unpackbits(packed, axis=2, count=width)
                samples.extend(frame(tiles, labels, counts, meta, pose, planes))
    return times, samples
