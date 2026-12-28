"""Make a separate COPC 1.0 octree from a verified ATLAS LAZ, offline.

The source must fit in RAM. Each LAS record is assigned to one node, without
changing its coordinates or attributes. Only the order of records changes.
See https://copc.io/ for the info VLR and hierarchy entry layouts.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile

import laspy
import numpy as np

_INFO = struct.Struct("<5dQQ2d88x")
_ENTRY = struct.Struct("<4iQii")
_GRID = 64
_LEAF_POINTS = 16_384


def _point_priorities(records, header, priority, regions):
    """Use the supplied per-record priorities or classify once in local millimetres."""
    if priority is None:
        if __package__:
            from .adaptive import priorities
        else:
            from adaptive import priorities
        xyz = np.empty((len(records), 3), dtype=np.int32)
        for axis, field in enumerate("XYZ"):
            values = records[field]
            if header.scales[axis] != .001 or header.offsets[axis] != 0:
                values = np.rint((values * header.scales[axis] + header.offsets[axis]) * 1000)
                if values.min() < -(2**31) or values.max() >= 2**31:
                    raise ValueError("Las coordenadas superan el rango local en milímetros.")
            xyz[:, axis] = values
        priority = priorities(xyz, regions=regions)
    priority = np.asarray(priority)
    if (priority.shape != (len(records),) or priority.dtype.kind not in "iu"
            or priority.min() < 0 or priority.max() > 2):
        raise ValueError("Se requiere una prioridad de 0, 1 o 2 por medición en orden de origen.")
    return priority.astype(np.uint8, copy=False)


def _representatives(cells, halves, ranks):
    """Retain the usual representative plus at most one per uncovered priority subcell."""
    n = len(cells)
    dtype = np.int32 if n <= np.iinfo(np.int32).max else np.int64
    order = np.arange(n, dtype=dtype)
    first = np.full(_GRID ** 3, n, dtype=dtype)
    np.minimum.at(first, cells, order)
    occupied = first < n
    selected = first[occupied]
    if halves is None:
        return selected, 0

    # Allocate eight slots only for occupied cells, not a full 128³ grid in
    # every node. A priority box beats automatic detail, ties use source order.
    first[occupied] = np.arange(len(selected), dtype=dtype) * 8
    slots = first[cells] + halves
    best = np.full(len(selected) * 8, n, dtype=dtype)
    order[ranks == 0] = n
    order[ranks == 2] -= n  # Negative scores precede all automatic samples.
    np.minimum.at(best, slots, order)
    best[slots[selected]] = n  # Already covered by a general representative.
    extra = best[best < n] % n
    return np.concatenate((selected, extra)), len(extra)


def _nodes(records, header, indices, minimum, width, key, priority=None):
    """Promote samples in the current node, then recurse only on unused records."""
    level, *position = key
    if len(indices) <= _LEAF_POINTS or width <= header.scales.min() or level >= 30:
        yield key, indices, 0
        return

    cells = np.zeros(len(indices), dtype=np.int32)
    octants = np.zeros(len(indices), dtype=np.uint8)
    ranks = priority[indices] if priority is not None else None
    halves = np.zeros(len(indices), dtype=np.uint8) if ranks is not None and ranks.any() else None
    grid = 2 * _GRID if halves is not None else _GRID
    for axis, field in enumerate("XYZ"):
        xyz = records[field][indices] * header.scales[axis] + header.offsets[axis]
        coord = ((xyz - minimum[axis]) * (grid / width)).astype(np.int32)
        np.clip(coord, 0, grid - 1, out=coord)
        if halves is not None:
            halves |= (coord & 1).astype(np.uint8) << axis
            coord >>= 1
        cells += coord * (_GRID ** axis)
        octants |= (coord >= _GRID // 2).astype(np.uint8) << axis
    del xyz, coord
    selected, extra = _representatives(cells, halves, ranks)
    del cells, halves, ranks
    yield key, indices[selected], extra
    octants[selected] = 8  # Already assigned to this node.
    del selected

    width /= 2
    for octant in range(8):
        child = indices[octants == octant]
        if len(child):
            bits = np.array([(octant >> axis) & 1 for axis in range(3)])
            child_key = (level + 1, *(2 * np.array(position) + bits))
            yield from _nodes(records, header, child, minimum + bits * width, width, child_key, priority)


def _write_copc(source, stage, *, adaptive=False, priority=None, regions=()):
    try:
        import lazrs
    except ImportError as error:
        raise RuntimeError("Para generar COPC instala el complemento laspy[lazrs].") from error

    with laspy.open(source) as reader:
        h = reader.header
        if (str(h.version) != "1.4" or h.point_format.id != 7 or not h.are_points_compressed
                or not {"has_color", "color_source"}.issubset(h.point_format.extra_dimension_names)
                or h.vlrs.get_by_id("copc") or h.number_of_evlrs or h.extra_header_bytes
                or not h.point_count or not np.all(np.isfinite(h.scales) & (h.scales > 0))
                or not np.all(np.isfinite([h.mins, h.maxs, h.offsets])) or np.any(h.mins > h.maxs)):
            raise ValueError("Se requiere una nube LAZ original de ATLAS, LAS 1.4 formato 7.")
        records = reader.read().points.array
        header = reader.header.copy()

    if adaptive:
        priority = _point_priorities(records, header, priority, regions)

    center = (header.mins + header.maxs) / 2
    width = float(np.max(header.maxs - header.mins) + 2 * header.scales.max())
    spacing = width / _GRID
    # laspy reads COPC but does not write it. Keep its LAS header and Extra
    # Bytes, replacing only the compressor and adding the two COPC records.
    header.vlrs.extract("LasZipVlr")
    codec = lazrs.LazVlr.new_for_compression(7, header.point_format.num_extra_bytes, True)
    header.vlrs.append(laspy.vlrs.known.LasZipVlr(codec.record_data()))
    info = laspy.VLR("copc", 1, "COPC info", bytes(_INFO.size))
    header.vlrs.insert(0, info)
    digest = hashlib.sha256()
    nodes = []
    promotions = 0
    with stage.open("w+b") as stream:
        header.write_to(stream)
        compressor = lazrs.LasZipCompressor(stream, codec)
        for key, indices, extra in _nodes(records, header, np.arange(len(records)),
                                          center - width / 2, width, (0, 0, 0, 0), priority):
            promotions += extra
            if nodes:
                compressor.finish_current_chunk()
            chunk = records[indices].view(np.uint8)
            digest.update(chunk)
            compressor.compress_many(chunk)
            nodes.append((key, len(indices)))
        compressor.done()
        header.start_of_first_evlr = stream.tell()
        header.number_of_evlrs = 1

        stream.seek(header.offset_to_point_data)
        chunks = lazrs.read_chunk_table(stream, codec)
        offset = stream.tell()  # First chunk follows the 8-byte LAZ table pointer.
        page = bytearray()
        for (key, count), (n, size) in zip(nodes, chunks, strict=True):
            if n != count or size <= 0:
                raise ValueError("La tabla LAZ no coincide con la jerarquía COPC.")
            page.extend(_ENTRY.pack(*key, offset, size, count))
            offset += size

        stream.seek(header.start_of_first_evlr)
        hierarchy = laspy.VLR("copc", 1000, "COPC hierarchy", page)
        laspy.vlrs.vlrlist.VLRList([hierarchy]).write_to(stream, as_extended=True)
        info.record_data = _INFO.pack(*center, width / 2, spacing, stream.tell() - len(page),
                                      len(page), records["gps_time"].min(), records["gps_time"].max())
        stream.seek(0)
        header.write_to(stream, ensure_same_size=True)
    return header, digest.digest(), len(nodes), max(key[0] for key, _ in nodes) + 1, promotions


def _verify_copc(path, expected, digest):
    with laspy.CopcReader.open(path) as reader:
        header = reader.header
        if (header.point_format != expected.point_format or header.point_count != expected.point_count
                or not np.array_equal(header.scales, expected.scales)
                or not np.array_equal(header.offsets, expected.offsets)):
            raise ValueError("La cabecera COPC difiere del LAZ original.")
        points = reader.query()
        if len(points) != expected.point_count or hashlib.sha256(points.array).digest() != digest:
            raise ValueError("La consulta COPC difiere de los puntos escritos.")


def export_copc(source: Path, destination: Path, *, adaptive=False, priority=None, regions=()) -> dict:
    """Write a lossless index, optionally showing extra detail in coarse views.

    A supplied priority vector already includes any regions, in LAZ record order.
    extra_promotions counts records moved up inside nodes, not new measurements.
    """
    adaptive = adaptive or priority is not None or len(regions) > 0
    destination = Path(destination)
    if not destination.name.lower().endswith(".copc.laz"):
        raise ValueError("El destino debe terminar en .copc.laz.")
    if os.path.lexists(destination):
        raise FileExistsError(f"El destino ya existe: {destination}")
    with tempfile.TemporaryDirectory(prefix=".atlas-copc-", dir=destination.parent) as temporary:
        stage = Path(temporary) / destination.name
        header, digest, nodes, levels, promotions = _write_copc(
            Path(source), stage, adaptive=adaptive, priority=priority, regions=regions)
        _verify_copc(stage, header, digest)
        report = dict(points=header.point_count, scale_m=float(header.scales[0]),
                      bytes=stage.stat().st_size, nodes=nodes, levels=levels)
        if adaptive:
            report["extra_promotions"] = promotions
        os.link(stage, destination)
    return report


def query_copc(path: Path, *, bounds=None, resolution=None):
    """Read an inclusive (xmin, ymin, zmin, xmax, ymax, zmax) box and/or LOD in metres."""
    if resolution is not None and (not np.isfinite(resolution) or resolution <= 0):
        raise ValueError("La resolución debe ser positiva y finita.")
    if bounds is not None:
        box = np.asarray(bounds, dtype=float)
        if box.shape != (6,) or not np.all(np.isfinite(box)) or np.any(box[:3] > box[3:]):
            raise ValueError("La caja debe contener tres mínimos y tres máximos finitos.")
    with laspy.CopcReader.open(Path(path)) as reader:
        if bounds is None:
            return reader.query(resolution=resolution)
        # laspy rounds both limits to the nearest LAS integer. Snap inwards
        # to avoid including a point just outside a sub-millimetre boundary.
        header = reader.header
        low = np.maximum(np.nextafter(box[:3], -np.inf), header.mins)
        high = np.minimum(np.nextafter(box[3:], np.inf), header.maxs)
        if np.any(low > high):
            return laspy.ScaleAwarePointRecord.empty(header=header)
        first = np.ceil(np.nextafter((low - header.offsets) / header.scales, -np.inf))
        last = np.floor(np.nextafter((high - header.offsets) / header.scales, np.inf))
        if np.any(first > last):
            return laspy.ScaleAwarePointRecord.empty(header=header)
        # Include both nodes of a numerically ambiguous split plane. The
        # quarter-step padding leaves laspy's final integer filter unchanged.
        region = laspy.copc.Bounds((first - 0.25) * header.scales + header.offsets,
                                   (last + 0.25) * header.scales + header.offsets)
        return reader.query(bounds=region, resolution=resolution)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Crear una copia COPC de un LAZ ATLAS.")
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--adaptive", action="store_true", help="Prioriza detalle geométrico en las vistas parciales.")
    parser.add_argument("--detail-box", type=float, nargs=6, action="append", default=[],
                        metavar=("XMIN", "YMIN", "ZMIN", "XMAX", "YMAX", "ZMAX"),
                        help="Caja prioritaria en metros. Se puede repetir y activa el modo adaptativo.")
    args = parser.parse_args()
    print(json.dumps(export_copc(args.source, args.destination, adaptive=args.adaptive,
                                 regions=args.detail_box), indent=2))
