"""Publicación independiente del LAZ de campo. Ningún destino se sobrescribe."""
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
import hashlib
import os

import laspy
import numpy as np

from .projection import LIMIT, NEAR


def verify(path, expected):
    """Comparar la cabecera geométrica y todos los bytes de los registros de puntos."""
    cursor = 0
    with laspy.open(path) as reader:
        h = reader.header
        if (not h.are_points_compressed or h.point_count != len(expected.points)
                or not np.array_equal(h.scales, expected.header.scales)
                or not np.array_equal(h.offsets, expected.header.offsets)
                or h.point_format != expected.point_format):
            raise RuntimeError("Cabecera LAZ incorrecta tras la fusión.")
        for block in reader.chunk_iterator(65536):
            original = expected.points.array[cursor:cursor+len(block)]
            if original.tobytes() != block.array.tobytes():
                raise RuntimeError("Registros alterados al escribir el LAZ.")
            cursor += len(block)
    if cursor != len(expected.points):
        raise RuntimeError("Número de puntos incorrecto tras la escritura.")


def prepare(folder, stack):
    folder.mkdir(parents=True, exist_ok=True)
    return Path(stack.enter_context(TemporaryDirectory(dir=folder, prefix=".rgb-")))


def publish(las, output, rgb, views, extended, measurements, stats):
    valid = views > 0
    before = las.has_color == 1
    recovered = valid & ~before
    count = len(before)
    las.add_extra_dim(laspy.ExtraBytesParams(name="rgb_views", type=np.uint32,
                                            description="JPEGs fused; 0=original point"))
    las.rgb_views = views
    for i, name in enumerate(("red", "green", "blue")):
        las[name][valid] = rgb[valid, i].astype(np.uint16)*257
    las.has_color[valid] = 1
    las.color_source[valid] = 2  # La calibración espacial sigue siendo provisional.
    result = dict(stats, points=count, before=int(before.sum()), measured=int(valid.sum()),
                  recovered=int(recovered.sum()), extended_recovered=int(extended.sum()),
                  retained=int((before & ~valid).sum()), after=int(las.has_color.sum()),
                  missing=int((las.has_color == 0).sum()), depth_m=[NEAR, LIMIT])
    if result["after"] != result["before"]+result["recovered"]:
        raise RuntimeError("El recuento de puntos coloreados es inconsistente.")
    with ExitStack() as stack:
        temporary = prepare(output.parent, stack)/"cloud.laz"
        las.write(temporary)
        verify(temporary, las)
        with temporary.open("rb") as stream:
            result["sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
        if measurements is not None:
            pixels = prepare(measurements.parent, stack)/"measurements.npz"
            ids = np.flatnonzero(valid)
            dtype = np.int32 if count <= np.iinfo(np.int32).max else np.int64
            np.savez_compressed(pixels, ids=ids.astype(dtype), rgb=rgb[valid],
                                views=views[valid], extended=extended[valid])
        os.link(temporary, output)
        if measurements is not None:
            try:
                os.link(pixels, measurements)
            except OSError:
                if os.path.samefile(temporary, output):
                    output.unlink()
                raise
    return result
