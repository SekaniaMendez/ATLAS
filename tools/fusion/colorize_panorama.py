"""Color an ATLAS measurement cloud from one registered equirectangular photograph."""

import argparse
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def read_measurements(path):
    with path.open('rb') as source:
        if source.readline().strip() != b'ply' or source.readline().strip() != b'format ascii 1.0':
            raise ValueError('Usa la nube PLY ASCII de mediciones de ATLAS.')
        count = None
        properties = []
        for _ in range(256):
            fields = source.readline(1024).split()
            if fields == [b'end_header']:
                break
            if fields[:1] == [b'comment']:
                continue
            if fields[:2] == [b'element', b'vertex'] and len(fields) == 3 and count is None:
                count = int(fields[2])
            elif fields[:1] == [b'property'] and len(fields) == 3 and count is not None:
                properties.append(fields[2])
            else:
                raise ValueError('Se esperaba un PLY con un único elemento de tipo vértice.')
        else:
            raise ValueError('Cabecera PLY incompleta.')
        if count is None or count <= 0 or len(set(properties)) != len(properties):
            raise ValueError('La nube no declara vértices o contiene propiedades repetidas.')
        if not {b'x', b'y', b'z'}.issubset(properties):
            raise ValueError('Faltan las coordenadas XYZ de los vértices.')
        columns = [properties.index(axis) for axis in (b'x', b'y', b'z')]
        xyz = np.loadtxt(source, usecols=columns, ndmin=2, comments=None)
    if xyz.shape != (count, 3) or not np.isfinite(xyz).all():
        raise ValueError('Las coordenadas XYZ no coinciden con la cabecera PLY o no son finitas.')
    return xyz


def camera_pose(alignment, width, height):
    center = np.asarray(alignment['center_m'], dtype=float)
    references = alignment['references']
    pixels = np.asarray([reference['pixel'] for reference in references], dtype=float)
    points = np.asarray([reference['map_m'] for reference in references], dtype=float)
    if (center.shape != (3,) or pixels.shape != (len(references), 2)
            or points.shape != (len(references), 3) or len(references) < 2
            or not all(np.isfinite(values).all() for values in (center, pixels, points))):
        raise ValueError('Indica el centro XYZ y al menos dos pares de referencias de foto y mapa.')
    if np.any(pixels < 0) or np.any(pixels >= [width, height]):
        raise ValueError('Una referencia cae fuera de la foto 360.')

    azimuth = 2 * np.pi * ((pixels[:, 0] + 0.5) / width - 0.5)
    elevation = np.pi * (0.5 - (pixels[:, 1] + 0.5) / height)
    photo_rays = np.column_stack((np.cos(elevation) * np.sin(azimuth),
                                  np.sin(elevation), -np.cos(elevation) * np.cos(azimuth)))
    map_rays = points - center
    lengths = np.linalg.norm(map_rays, axis=1)
    if np.any(lengths == 0):
        raise ValueError('Una referencia coincide con el centro de la cámara.')
    map_rays /= lengths[:, None]
    covariance = photo_rays.T @ map_rays
    if np.linalg.matrix_rank(covariance) < 2:
        raise ValueError('Elige referencias en direcciones distintas y no opuestas.')
    rotation, _ = Rotation.align_vectors(photo_rays, map_rays)
    dots = np.einsum('ij,ij->i', rotation.apply(map_rays), photo_rays)
    return center, rotation, np.degrees(np.arccos(np.clip(dots, -1.0, 1.0)))


def color_samples(xyz, image, center, rotation):
    height, width = image.shape[:2]
    rays = rotation.apply(xyz - center)
    radial = np.hypot(rays[:, 0], rays[:, 2])
    distance = np.hypot(radial, rays[:, 1])
    u = (0.5 + np.arctan2(rays[:, 0], -rays[:, 2]) / (2 * np.pi)) % 1.0
    v = 0.5 - np.arctan2(rays[:, 1], radial) / np.pi

    # Compare radial depths in angular cells of roughly 0.7 degrees.
    columns, rows = min(width, 512), min(height, 256)
    column = (u * columns + 0.5).astype(int) % columns
    row = (v * rows).astype(int).clip(0, rows - 1)
    cells = column + columns * row
    nearest = np.full(columns * rows, np.inf)
    away_from_center = distance > 0
    np.minimum.at(nearest, cells[away_from_center], distance[away_from_center])
    visible = away_from_center & (distance <= nearest[cells] + 0.05)
    ix = np.flatnonzero(visible)
    x = (u[ix] * width).astype(int) % width
    y = (v[ix] * height).astype(int).clip(0, height - 1)
    return ix, image[y, x, ::-1]


def write_viewer_map(path, xyz, point_indices, rgb):
    count = len(point_indices)
    if count == 0:
        raise ValueError('No quedaron puntos con color para exportar.')
    # The saved-map viewer accepts at most eight million valid RGB vertices.
    viewer_count = min(count, 8_000_000)
    selected = np.arange(viewer_count, dtype=np.int64) * count // viewer_count
    points = xyz[point_indices[selected]]
    if np.max(np.abs(points)) > np.finfo(np.float32).max:
        raise ValueError('La nube supera el rango de coordenadas del visor.')
    vertices = np.empty(len(selected), dtype=[('xyz', '<f4', (3,)), ('rgb', 'u1', (3,)), ('valid', 'u1')])
    vertices['xyz'], vertices['rgb'], vertices['valid'] = points, rgb[selected], 1
    header = (f'ply\nformat binary_little_endian 1.0\nelement vertex {len(vertices)}\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\n'
              'property uchar has_color\nend_header\n')
    with NamedTemporaryFile(dir=path.parent, delete=False) as staging:
        try:
            staging.write(header.encode('ascii'))
            staging.flush()
            vertices.tofile(staging)
            staging.close()
            os.link(staging.name, path)
        finally:
            Path(staging.name).unlink()
    return len(vertices)


def colorize(panorama, measurements, alignment_path, output):
    if panorama.suffix.lower() not in {'.jpg', '.jpeg'}:
        raise ValueError('Exporta primero la foto de Insta360 Studio como JPG 360°.')
    image = cv2.imread(str(panorama), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None or image.shape[1] != 2 * image.shape[0]:
        raise ValueError('Se necesita un JPG equirectangular completo con proporción 2:1.')
    height, width = image.shape[:2]
    alignment = json.loads(alignment_path.read_text(encoding='utf-8'))
    center, rotation, errors = camera_pose(alignment, width, height)
    xyz = read_measurements(measurements)
    indices, rgb = color_samples(xyz, image, center, rotation)
    written = write_viewer_map(output, xyz, indices, rgb)
    return {'map_points': len(xyz), 'visible_points': len(indices), 'exported_points': written,
            'reference_rms_deg': math.sqrt(np.mean(errors ** 2)), 'reference_max_deg': float(errors.max())}


def main():
    parser = argparse.ArgumentParser(description='Colorea mediciones LiDAR con una foto 360° de la misma escena.')
    parser.add_argument('panorama', type=Path, help='JPG 360° exportado de Insta360 Studio')
    parser.add_argument('measurements', type=Path, help='PLY ASCII de mediciones ATLAS')
    parser.add_argument('alignment', type=Path, help='JSON con centro y correspondencias de la foto')
    parser.add_argument('output', type=Path, help='Nuevo mapa RGB binario para ATLAS Viewer')
    args = parser.parse_args()
    try:
        result = colorize(args.panorama, args.measurements, args.alignment, args.output)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f'No se pudo colorear la nube: {error}\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
