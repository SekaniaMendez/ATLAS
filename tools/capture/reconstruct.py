"""Densify a closed ATLAS session from the original RAW and accepted poses."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import laspy
import numpy as np

if __package__:
    from .adaptive import priorities, read_yolo_detail, reference_boxes
    from .laz_export import CHUNK_POINTS, SCALE_M, _verify_laz, export_laz
    from .atlas_ply import read_header, read_points
else:
    from adaptive import priorities, read_yolo_detail, reference_boxes
    from laz_export import CHUNK_POINTS, SCALE_M, _verify_laz, export_laz
    from atlas_ply import read_header, read_points


ROOT = Path(__file__).resolve().parents[2]


def _seeds(source, ply, target):
    """Check all original XYZ and reflectivities before combining two sources."""
    with laspy.open(source) as reader, ply.open(encoding="ascii") as stream:
        header = reader.header
        count, cols = read_header(stream)
        if (header.point_count != count or str(header.version) != "1.4"
                or header.point_format.id != 7 or not header.are_points_compressed
                or not np.all(header.scales == SCALE_M) or np.any(header.offsets)
                or not header.global_encoding.synthetic_return_numbers
                or set(header.point_format.extra_dimension_names) != {"has_color", "color_source"}
                or header.vlrs.get_by_id("copc") or cols < 4):
            raise ValueError("Se requiere el LAZ original de ATLAS de la misma sesión.")
        digest = hashlib.sha256()
        seen = 0
        for points in reader.chunk_iterator(CHUNK_POINTS):
            data = read_points(stream, len(points), cols)
            xyz = np.column_stack((points.X, points.Y, points.Z))
            if (not np.array_equal(xyz, np.rint(data[:, :3] / SCALE_M))
                    or not np.array_equal(points.intensity, data[:, 3])):
                raise ValueError("Las mediciones del LAZ y el PLY de la sesión no coinciden.")
            xyz.astype(np.int32, copy=False).tofile(target)
            digest.update(points.array)
            seen += len(points)
        if seen != count or stream.readline(1):
            raise ValueError("Recuento inconsistente en los archivos de origen.")
    return count, digest.digest()


def _merge(source, additions, stage, base_count, original_digest, *, ranks=None):
    """Preserve the original point records and append uncolored real returns."""
    columns = 5 if ranks is not None else 4
    if additions.stat().st_size % (4 * columns):
        raise ValueError("Registro de reconstrucción incompleto.")
    original = hashlib.sha256()
    digest = hashlib.sha256()
    count = 0
    with laspy.open(source) as reader, additions.open("rb") as raw:
        header = reader.header.copy()
        with laspy.open(stage, "w", header=header, do_compress=True) as writer:
            for points in reader.chunk_iterator(CHUNK_POINTS):
                original.update(points.array)
                digest.update(points.array)
                writer.write_points(points)
                count += len(points)
            if original.digest() != original_digest or count != base_count:
                raise ValueError("La nube original cambió durante la reconstrucción.")
            while True:
                data = np.fromfile(raw, dtype=np.int32, count=columns * CHUNK_POINTS).reshape(-1, columns)
                if not len(data):
                    break
                if data[:, 3].min() < 0 or data[:, 3].max() > 255:
                    raise ValueError("Reflectividad fuera de rango.")
                if ranks is not None:
                    if data[:, 4].min() < 0 or data[:, 4].max() > 3:
                        raise ValueError("Prioridad de detalle fuera de rango.")
                    ranks.append(data[:, 4].astype(np.uint8))
                points = laspy.ScaleAwarePointRecord.zeros(len(data), header=header)
                points.X, points.Y, points.Z = data[:, :3].T
                points.intensity = data[:, 3]
                points.return_number[:] = points.number_of_returns[:] = 1
                writer.write_points(points)
                digest.update(points.array)
                count += len(points)
    _verify_laz(stage, count, digest.digest())
    return count


def reconstruct(session, destination, *, source=None, executable=None, copc=False,
                adaptive=True, regions=(), references=True, yolo_detail=None):
    """Save derivatives to new paths only. No changes to session or PC_DATA."""
    session, destination = Path(session), Path(destination)
    directory = session / "lidar" if (session / "lidar").is_dir() else session
    executable = Path(executable or ROOT / "build/mac-release/apps/atlas_dense")
    ply = directory / "mediciones.ply"
    indexed = destination.with_suffix(".copc.laz")
    if destination.suffix.lower() != ".laz" or destination.name.lower().endswith(".copc.laz"):
        raise ValueError("Indica un destino nuevo terminado en .laz para la nube densa.")
    for path in (destination, indexed) if copc else (destination,):
        if os.path.lexists(path):
            raise FileExistsError(f"El destino ya existe: {path}")
    if not executable.is_file():
        raise FileNotFoundError(f"Compila el ejecutable atlas_dense. Falta {executable}")
    if not (directory / "raw/events.atlas").is_file():
        raise FileNotFoundError(f"Falta raw/events.atlas en {directory}")
    report = dict(line.split("=", 1) for line in (directory / "slam_session.txt").read_text().splitlines()
                  if "=" in line)
    if not adaptive and (len(regions) or yolo_detail):
        raise ValueError("Las zonas de detalle y YOLO requieren el modo adaptativo.")
    boxes = reference_boxes(directory) if adaptive and references else []
    yolo_cells, limited = (), False
    if yolo_detail:
        path = session / "semantic/detail.json" if yolo_detail is True else yolo_detail
        yolo_cells, limited = read_yolo_detail(session, path, report)
    ranks = None
    start = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix=".atlas-dense-", dir=destination.parent) as tmp:
        stage = Path(tmp) / destination.name
        additions = Path(tmp) / "additional.bin"
        if source is None:
            source = session / "mediciones.laz"
            if not source.exists():
                # Sessions prior to LAZ delivery kept a PLY and sometimes a
                # separate RGB file with *only* colored points. Never zip it by row.
                source = Path(tmp) / "base.laz"
                color = directory / "modelo_completo_rgb.ply"
                export_laz(ply, source, color_source=color if color.is_file() else None)
        with tempfile.TemporaryFile(dir=tmp) as seeds, additions.open("wb") as extra:
            count, original_digest = _seeds(source, ply, seeds)
            seeds.seek(0)
            command = [str(executable.resolve()), str(directory)]
            if adaptive:
                xyz = np.fromfile(seeds, dtype=np.int32).reshape(-1, 3)
                ranks = [priorities(xyz, regions=[*boxes, *regions], yolo_cells=yolo_cells)]
                seeds.seek(0)
                np.column_stack((xyz, ranks[0])).tofile(seeds)
                del xyz
                seeds.seek(0)
                command.append("--adaptive")
            run = subprocess.run(command, stdin=seeds, stdout=extra,
                                 stderr=subprocess.PIPE, text=True)
            if run.returncode:
                raise RuntimeError(run.stderr.strip() or f"atlas_dense terminó con código {run.returncode}.")
        stats = {k: json.loads(v) for k, v in (pair.split("=") for pair in run.stderr.split())}
        if adaptive:
            if yolo_detail and "yolo_added" not in stats:
                raise RuntimeError("Recompila atlas_dense para usar --yolo-detail.")
            stats.update(reference_boxes=len(boxes), user_boxes=len(regions),
                         yolo_requested_cells=len(yolo_cells), yolo_limited=limited,
                         added_12_5mm=stats["geometry_added"] + stats["region_added"] + stats.get("yolo_added", 0))
            stats["added_25mm"] = stats["added"] - stats["added_12_5mm"]
        total = _merge(source, additions, stage, count, original_digest, ranks=ranks)
        if total - count != stats["added"]:
            raise ValueError("No coinciden las mediciones añadidas.")
        result = dict(source_points=count, points=total, adaptive=adaptive, **stats, bytes=stage.stat().st_size,
                      source_fatal_error=report.get("fatal_error") == "1",
                      dense_seconds=time.perf_counter() - start)
        os.link(stage, destination)
    if copc:
        if __package__:
            from .copc_export import export_copc
        else:
            from copc_export import export_copc
        start = time.perf_counter()
        priority = np.concatenate(ranks) if adaptive else None
        if yolo_detail:
            # The COPC preview treats all automatic detail alike. Explicit boxes keep precedence.
            priority[priority == 3] = 1
        result["copc"] = export_copc(destination, indexed, adaptive=adaptive, priority=priority)
        result["copc_seconds"] = time.perf_counter() - start
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Densifica una sesión cerrada sin modificar los originales.")
    parser.add_argument("session", type=Path, help="Carpeta de la sesión ATLAS o de fusión")
    parser.add_argument("destination", type=Path, help="Nuevo archivo .laz")
    parser.add_argument("--source", type=Path, help="LAZ original si está fuera de la sesión")
    parser.add_argument("--executable", type=Path, help="Ruta a atlas_dense compilado")
    parser.add_argument("--copc", action="store_true", help="Genera también una copia .copc.laz")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--adaptive", dest="adaptive", action="store_true", default=True,
                      help="Refina geometría y referencias a 12,5 mm donde hay evidencia (predeterminado).")
    mode.add_argument("--uniform", dest="adaptive", action="store_false", help="Usa solo el nivel de 25 mm.")
    parser.add_argument("--detail-box", dest="regions", action="append", nargs=6, type=float, default=[],
                        metavar=("XMIN", "YMIN", "ZMIN", "XMAX", "YMAX", "ZMAX"),
                        help="Prioriza una caja en metros locales. Se puede repetir.")
    parser.add_argument("--no-references", dest="references", action="store_false",
                        help="Omite las zonas automáticas de referencias.json.")
    parser.add_argument("--yolo-detail", nargs="?", const=True, type=Path, metavar="ARCHIVO",
                        help="Usa las celdas 3D multivista de semantic/detail.json o un archivo de la misma sesión.")
    args = parser.parse_args()
    print(json.dumps(reconstruct(**vars(args)), indent=2))
