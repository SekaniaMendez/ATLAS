"""Color multivista opcional al cerrar una sesión, sin afectar la captura en vivo."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os

import laspy
import numpy as np

from .batches import cameras, collect
from .fusion import combine
from .publish import publish


def validate_input(las):
    required = {"red", "green", "blue", "has_color", "color_source"}
    names = set(las.point_format.dimension_names)
    if not required <= names or "rgb_views" in names:
        raise ValueError("Se requiere la nube de ATLAS original sin fusión multivista previa.")
    if not 0 < len(las.points) <= np.iinfo(np.uint32).max:
        raise ValueError("La nube está vacía o excede el rango de índices.")
    if (np.any(las.color_source > 2) or np.any(las.has_color > 1) or
            np.any((las.color_source != 0) != (las.has_color == 1))):
        raise ValueError("Los indicadores originales de RGB no coinciden.")


def colorize(source, output, camera, registry, *, session_id, work=None, workers=3,
             measurements=None, progress=None, temporal=False, masks=None):
    """Escribe un derivado independiente tras verificar sus campos y su recuento."""
    output = Path(output)
    if output.suffix.lower() != ".laz" or not 1 <= workers <= 16:
        raise ValueError("Se requiere salida .laz y de 1 a 16 hilos.")
    if measurements is not None:
        measurements = Path(measurements)
        if measurements.suffix.lower() != ".npz":
            raise ValueError("Las mediciones para el visor deben terminar en .npz.")
    for path in (output, measurements):
        if path is not None and os.path.lexists(path):
            raise FileExistsError(f"El destino ya existe: {path}")
    poses = cameras(registry, session_id)
    las = laspy.read(source)
    validate_input(las)
    if masks is not None and not temporal:
        raise ValueError("El análisis de máscaras requiere RGB temporal.")
    selection = None
    if temporal:
        from .temporal import Filter
        if progress:
            progress("RGB temporal · contrastando las pasadas con las mediciones LiDAR")
        poses.sort(key=lambda pair: pair[0])
        selection = Filter(las, camera, poses, masks, session_id)
    with TemporaryDirectory(dir=work, prefix="atlas-fotos-") as folder:
        stats = collect(las.xyz, camera, poses, folder, workers, progress, temporal=temporal)
        rgb, views, extended = combine(Path(folder), np.asarray(las.color_source), progress,
                                       temporal=selection)
    if temporal:
        stats.update(temporal=selection.stats, mode="temporal")
    if not np.any(views):
        raise ValueError("No hay puntos elegibles con observaciones multivista.")
    return publish(las, output, rgb, views, extended, measurements, stats)
