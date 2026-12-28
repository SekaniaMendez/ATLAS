"""Publish measured ATLAS SLAM points as a compressed, local LAS 1.4 cloud."""

from contextlib import nullcontext
import hashlib
import os
from pathlib import Path
import tempfile

if __package__:
    from .atlas_ply import FIELDS, read_header, read_points
else:
    from atlas_ply import FIELDS, read_header, read_points

CHUNK_POINTS = 65_536
SCALE_M = 0.001


def check_laz_dependencies():
    """Keep the capture supervisor importable for diagnostics without NumPy."""
    try:
        import laspy
        import numpy
        if not laspy.LazBackend.detect_available():
            raise ImportError("falta un compresor LAZ")
    except (ImportError, OSError, AttributeError) as error:
        raise RuntimeError(
            'Para guardar LAZ en el Python activo, ejecuta '
            'python -m pip install numpy "laspy[lazrs,laszip]==2.7.0". '
            f'Detalle: {error}'
        ) from error


def _write_laz(stream, colors, path, expected_preview_points):
    import laspy
    import numpy as np

    count, columns = read_header(stream)
    if colors and (read_header(colors) != (count, len(FIELDS)) or columns < 4):
        raise ValueError("El PLY de color debe incluir todos los puntos y su reflectividad.")

    header = laspy.LasHeader(point_format=7, version="1.4")
    header.system_identifier = "ATLAS SLAM local (metres)"
    header.scales = np.full(3, SCALE_M)
    # A SLAM representative has no original pulse grouping. Mark the numbering
    # as synthetic, keeping the measured XYZ and the local, unreferenced frame.
    header.global_encoding.synthetic_return_numbers = True
    header.global_encoding.wkt = True
    header.add_extra_dims([
        laspy.ExtraBytesParams(name="has_color", type=np.uint8, description="1=valid RGB, including black"),
        laspy.ExtraBytesParams(name="color_source", type=np.uint8, description="0=none,1=direct,2=provisional"),
    ])
    colored = provisional = observed = 0
    digest = hashlib.sha256()
    with laspy.open(path, "w", header=header, do_compress=True) as writer:
        for start in range(0, count, CHUNK_POINTS):
            size = min(CHUNK_POINTS, count - start)
            data = read_points(stream, size, columns)
            if columns < len(FIELDS):
                data = np.pad(data, ((0, 0), (0, len(FIELDS) - columns)))
            source = data[:, 7].astype(np.uint8)
            if colors:
                preview = read_points(colors, size, len(FIELDS))
                # Compare before rounding to millimetres. Never transfer color
                # between different returns, even within the same LAS cell.
                if not np.array_equal(data[:, :4], preview[:, :4]):
                    raise ValueError("El PLY de color difiere en posición, reflectividad u orden.")
                observed += int(np.count_nonzero(preview[:, 7]))
                take = (source == 0) & (preview[:, 7] == 1)
                data[take, 4:7] = preview[take, 4:7]
                source[take] = 2
                provisional += int(take.sum())

            # Zero offset preserves the SLAM origin. Never wrap LAS int32 coordinates.
            xyz = np.rint(data[:, :3] / SCALE_M)
            if xyz.min() < -(2**31) or xyz.max() >= 2**31:
                raise ValueError("Coordenadas fuera del rango LAS local de 1 mm.")
            points = laspy.ScaleAwarePointRecord.zeros(size, header=header)
            points.X, points.Y, points.Z = xyz.T
            points.return_number[:] = 1
            points.number_of_returns[:] = 1
            points.intensity = data[:, 3]
            points["color_source"] = source
            points["has_color"] = source != 0
            colored += int(np.count_nonzero(source))
            data[source == 0, 4:7] = 0
            points.red, points.green, points.blue = (data[:, 4:7] * 257).T
            digest.update(points.array.tobytes())
            writer.write_points(points)
        if stream.readline(1) or (colors and colors.readline(1)):
            raise ValueError("El PLY contiene más registros que los declarados.")
    if expected_preview_points is not None and observed != expected_preview_points:
        raise ValueError("El número de puntos con RGB difiere entre las dos exportaciones de cámara.")
    return dict(points=count, colored_points=colored, provisional_colored_points=provisional,
                scale_m=SCALE_M, bytes=path.stat().st_size), digest.digest()


def _verify_laz(path, count, expected_digest):
    import laspy

    digest = hashlib.sha256()
    actual = 0
    with laspy.open(path) as reader:
        header = reader.header
        if (not header.are_points_compressed or header.point_count != count
                or header.point_format.id != 7 or str(header.version) != "1.4"
                or not header.global_encoding.synthetic_return_numbers
                or header.number_of_points_by_return[0] != count
                or not all(header.scales == SCALE_M) or any(header.offsets != 0)):
            raise ValueError("Cabecera LAZ inválida tras la escritura.")
        for points in reader.chunk_iterator(CHUNK_POINTS):
            digest.update(points.array.tobytes())
            actual += len(points)
    if actual != count or digest.digest() != expected_digest:
        raise ValueError("La lectura del LAZ difiere de los puntos escritos.")


def export_laz(source: Path, destination: Path, *, color_source: Path | None = None,
               expected_preview_points: int | None = None) -> dict:
    """Publish only after a full readback. Preserve inputs and any existing output."""
    check_laz_dependencies()
    destination = Path(destination)
    if destination.suffix.lower() != ".laz":
        raise ValueError("El destino debe ser un archivo .laz.")
    if os.path.lexists(destination):
        raise FileExistsError(f"El destino ya existe: {destination}")
    with tempfile.TemporaryDirectory(prefix=".atlas-laz-", dir=destination.parent) as temporary:
        stage = Path(temporary) / destination.name
        try:
            with Path(source).open(encoding="ascii") as stream, (
                Path(color_source).open(encoding="ascii") if color_source else nullcontext()
            ) as colors:
                report, digest = _write_laz(stream, colors, stage, expected_preview_points)
            _verify_laz(stage, report["points"], digest)
        except (OSError, ValueError, RuntimeError):
            raise
        except Exception as error:
            # Backends have distinct exception classes for codec failures.
            raise RuntimeError(f"No se pudo generar y verificar el LAZ: {error}") from error
        os.link(stage, destination)
    return report
