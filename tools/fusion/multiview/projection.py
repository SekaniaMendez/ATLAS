"""Proyección en el JPEG nativo con prueba de primera superficie por profundidad."""
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import minimum_filter

NEAR, LIMIT = 9., 16.
OBS = np.dtype([("id", "<u4"), ("rgb", "u1", 3), ("near", "?")])
TIMED = np.dtype(OBS.descr + [("seq", "<u4")])


class Tiles:
    """Índice de cubos de un metro para probar solo puntos del campo visual."""

    def __init__(self, xyz):
        self.xyz = np.asarray(xyz, dtype=np.float32)
        cells = np.floor(self.xyz).astype(np.int64)
        cells -= cells.min(axis=0)
        keys = np.ravel_multi_index(cells.T, cells.max(axis=0)+1)
        self.order = keys.argsort()
        self.start = np.flatnonzero(np.r_[True, np.diff(keys[self.order]) != 0])
        self.count = np.diff(np.r_[self.start, len(keys)])
        self.centers = np.floor(self.xyz[self.order[self.start]]) + .5

    def candidates(self, pose, k, width, height):
        x, y, z = local(self.centers, pose)
        fx, fy, cx, cy = k
        inside = ((z > -.5) & (z < LIMIT+1) &
                  (np.abs(x) < 1+(z+1)*max(cx, width-cx)/fx) &
                  (np.abs(y) < 1+(z+1)*max(cy, height-cy)/fy))
        count = self.count[inside]
        offsets = self.start[inside] - (np.cumsum(count)-count)
        return self.order[np.repeat(offsets, count) + np.arange(count.sum())]


def local(xyz, pose):
    v = np.einsum("ij,jk->ik", xyz - pose[:3, 3], pose[:3, :3])
    v[:, 1:] *= -1  # cámara OpenGL a OpenCV
    return v.T


def sample(image, u, v):
    a, b = u.astype(int), v.astype(int)
    x, y = (u-a)[:, None], (v-b)[:, None]
    top = (1-x)*image[b, a] + x*image[b, a+1]
    bottom = (1-x)*image[b+1, a] + x*image[b+1, a+1]
    return np.rint((1-y)*top + y*bottom).astype(np.uint8)[:, ::-1]


def project(tiles, pose, meta):
    w, h = int(meta["width"]), int(meta["height"])
    mat = np.asarray(meta["intrinsics_row_major"], dtype=float).reshape(3, 3)
    k = fx, fy, cx, cy = mat[0, 0], mat[1, 1], mat[0, 2], mat[1, 2]
    if min(w, h) < 10 or min(fx, fy) <= 0 or not np.all(np.isfinite(mat)):
        raise ValueError("Intrínsecos de cámara inválidos.")
    ids = tiles.candidates(pose, k, w, h)
    x, y, z = local(tiles.xyz[ids], pose.astype(np.float32))
    keep = (z > .4) & (z < LIMIT)
    ids, z = ids[keep], z[keep]
    u = fx*x[keep]/z + cx
    v = fy*y[keep]/z + cy
    valid = (u >= 0) & (v >= 0) & (u < w) & (v < h)
    ids, u, v, z = ids[valid], u[valid], v[valid], z[valid]
    depth = np.full((240, 320), np.inf, np.float32)
    row, col = (v*(240/h)).astype(int), (u*(320/w)).astype(int)
    np.minimum.at(depth, (row, col), z)
    front = minimum_filter(depth, size=3)[row, col]
    good = (z <= front+.12+.022*z) & (u >= 3) & (u < w-4) & (v >= 3) & (v < h-4)
    return ids[good], u[good], v[good], z[good]


def photo(tiles, camera, seq, pose, *, temporal=False):
    stem = Path(camera)/f"{seq:08}"
    meta = json.loads(stem.with_suffix(".json").read_text())
    if meta["sequence"] != seq or meta["image"] != f"{seq:08}.jpg":
        raise ValueError(f"Secuencia de foto inconsistente en {stem}.")
    ids, u, v, z = project(tiles, pose, meta)
    rows = np.empty(len(ids), TIMED if temporal else OBS)
    if temporal:
        rows["seq"] = seq
    if len(ids):
        image = cv2.imread(str(stem.with_suffix(".jpg")), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if image is None or image.shape[:2] != (meta["height"], meta["width"]):
            raise ValueError(f"JPEG ilegible o de tamaño incorrecto en {stem}.")
        rows["id"], rows["near"], rows["rgb"] = ids, z < NEAR, sample(image, u, v)
    return rows
