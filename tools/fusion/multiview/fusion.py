"""Fusionar observaciones en RGB lineal. La reflectividad y el RGB directo se conservan."""
import numpy as np

from .batches import BLOCK
from .projection import OBS, TIMED

X = np.arange(256, dtype=np.float32)/255.
LINEAR = np.where(X <= .04045, X/12.92, ((X+.055)/1.055)**2.4)
CHUNK = 200_000


def srgb(values):
    x = np.clip(values, 0., 1.)
    y = np.where(x <= .0031308, 12.92*x, 1.055*x**(1/2.4)-.055)
    return np.rint(y*255.).astype(np.uint8)


def robust(ids, rgb, size):
    """Mismas tres pasadas que el piloto de Hephaestus, sin ajuste de exposición."""
    previous = None
    for _ in range(3):
        total = np.zeros((size, 3))
        precision = np.zeros_like(total)
        for i in range(0, len(ids), CHUNK):
            ix, raw = ids[i:i+CHUNK], rgb[i:i+CHUNK]
            values = LINEAR[raw]
            weight = np.where((raw <= 3) | (raw >= 250), .01, 1.).astype(np.float32)
            if previous is not None:
                expected = previous[ix]
                residual = (values-expected)/(.02+.2*expected)
                weight /= 1.+np.mean(residual**2, axis=1, keepdims=True)
            for channel in range(3):
                w = weight[:, channel]
                precision[:, channel] += np.bincount(ix, w, minlength=size)
                total[:, channel] += np.bincount(ix, w*values[:, channel], minlength=size)
        previous = (total / np.maximum(precision, 1e-12)).astype(np.float32)
    return srgb(previous)


def combine(folder, sources, progress=None, *, temporal=None):
    """Dos vistas cercanas. El respaldo a mayor distancia sólo rellena huecos."""
    size = len(sources)
    rgb = np.zeros((size, 3), np.uint8)
    views = np.zeros(size, np.uint32)
    extended = np.zeros(size, bool)
    for start in range(0, size, BLOCK):
        path = folder/f"{start//BLOCK}.bin"
        if not path.exists():
            continue
        rows = np.fromfile(path, TIMED if temporal is not None else OBS)
        if temporal is not None:
            rows = rows[temporal.mask(rows, start, min(size, start+BLOCK))]
        segment = slice(start, start+BLOCK)
        source = sources[segment]
        ix = rows["id"].astype(np.int64)-start
        count = np.bincount(ix, minlength=len(source))
        close = np.bincount(ix[rows["near"]], minlength=len(source))
        primary = (close >= 2) & (source != 1)
        fallback = (close < 2) & (count >= 3) & (source == 0)
        take = (primary[ix] & rows["near"]) | fallback[ix]
        views[segment] = np.where(primary, close, np.where(fallback, count, 0))
        extended[segment] = fallback
        rgb[segment] = robust(ix[take], rows["rgb"][take], len(source))
        if progress:
            progress(f"Fusión RGB · {start+len(source)}/{size} puntos")
    return rgb, views, extended
