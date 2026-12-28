"""Prepare an ATLAS route for adaptive remeshing and transfer its photographic materials."""
import argparse
import hashlib
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

if __package__:
    from .apply_photo_patches import Route
    from .pack_photo_sectors import write_glb
else:
    from apply_photo_patches import Route
    from pack_photo_sectors import write_glb


def map_positions(gltf):
    return np.column_stack((gltf[:, 0], -gltf[:, 2], gltf[:, 1])).astype('<f4', copy=False)


def gltf_positions(world):
    return np.column_stack((world[:, 0], world[:, 2], -world[:, 1])).astype('<f4', copy=False)


def base_arrays(route):
    points, faces = [], []
    offset = 0
    for _, position, _, indices, _ in route.parts:
        points.append(map_positions(position))
        faces.append(indices.astype('<i4') + offset)
        offset += len(position)
    return np.concatenate(points), np.concatenate(faces)


def prepare(route, destination):
    points, faces = base_arrays(route)
    with TemporaryDirectory(dir=destination.parent) as temporary:
        staged = Path(temporary) / 'base.npz'
        np.savez(staged, p=points, f=faces)
        os.link(staged, destination)
    print(f'{len(faces):,} caras en coordenadas SLAM')


def material_groups(route, geometry):
    """Check the surface mapping, then group child triangles by their original material."""
    p, f = geometry['p'], geometry['f']
    parent, bary = geometry['parent'], geometry['bary']
    if (p.ndim != 2 or p.shape[1] != 3 or f.ndim != 2 or f.shape[1] != 3
            or parent.shape != (len(f),) or bary.shape != (len(f), 3, 3) or not len(f)):
        raise ValueError('Dimensiones incompatibles para p, f, parent o bary')
    if f.dtype.kind not in 'iu' or parent.dtype.kind not in 'iu':
        raise ValueError('Se esperaban índices enteros de caras y vértices')
    counts = np.array([len(part[3]) for part in route.parts])
    total = int(counts.sum())
    if f.min() < 0 or f.max() >= len(p) or parent.min() < 0 or parent.max() >= total:
        raise ValueError('Índice fuera de la superficie original o adaptada')
    if not np.isfinite(p).all() or not np.isfinite(bary).all():
        raise ValueError('Coordenadas no finitas')
    if bary.min() < -1e-5 or not np.allclose(bary.sum(axis=2), 1., atol=1e-5, rtol=0):
        raise ValueError('Coordenada baricéntrica fuera del triángulo padre')
    # Barycentric area measures topology independently of the new vertex positions.
    u = bary[:, 1, 1:] - bary[:, 0, 1:]
    v = bary[:, 2, 1:] - bary[:, 0, 1:]
    areas = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
    if areas.min() <= 0 or not np.allclose(np.bincount(parent, weights=areas, minlength=total),
                                             1., atol=1e-4, rtol=0):
        raise ValueError('La subdivisión invirtió, duplicó o perdió área de caras originales')
    if 'base_faces_sha256' in geometry:
        _, base_faces = base_arrays(route)
        if hashlib.sha256(base_faces.tobytes()).hexdigest() != str(geometry['base_faces_sha256']):
            raise ValueError('La subdivisión procede de otra malla base')
    limits = np.r_[0, np.cumsum(counts)]
    material = np.searchsorted(limits[1:], parent, side='right')
    order = np.argsort(material, kind='stable')
    starts = np.r_[0, np.cumsum(np.bincount(material, minlength=len(counts)))]
    return p, f, parent, bary, limits[:-1], [order[a:b] for a, b in zip(starts[:-1], starts[1:])]


def textured_parts(route, p, f, parent, bary, offsets, groups):
    for (name, _, uv, source_faces, image), first, rows in zip(route.parts, offsets, groups):
        corners = source_faces[parent[rows] - first]
        tex = np.einsum('tcr,trd->tcd', bary[rows], uv[corners]).astype('<f4').reshape(-1, 2)
        # A position may lie on two UV islands of this material. Weld only equal UVs.
        ids = f[rows].astype('<u4').ravel()
        pairs = np.column_stack((ids, tex.view('<u4')))
        _, first_row, inverse = np.unique(pairs, axis=0, return_index=True, return_inverse=True)
        yield (name, gltf_positions(p[ids[first_row]]), tex[first_row],
               inverse.reshape(-1, 3).astype('<u4'), route.view(image))


def verify(output, source, p, f, parent, bary, offsets, groups):
    result = Route(output)
    for field in ('scenes', 'nodes', 'materials', 'textures'):
        if result.doc[field] != source.doc[field]:
            raise ValueError(f'Se alteró la estructura de {field}')
    for old, new, offset, rows in zip(source.parts, result.parts, offsets, groups):
        _, _, uv, faces, image = old
        _, positions, new_uv, new_faces, new_image = new
        if source.view(image) != result.view(new_image):
            raise ValueError('Cambió el contenido de una textura fotográfica')
        if not np.array_equal(map_positions(positions)[new_faces], p[f[rows]].astype('<f4')):
            raise ValueError('La geometría exportada difiere de la superficie adaptada')
        expected = np.einsum('tcr,trd->tcd', bary[rows], uv[faces[parent[rows] - offset]])
        if not np.allclose(new_uv[new_faces], expected, rtol=0, atol=1e-6):
            raise ValueError('La asignación fotográfica difiere de las UV originales')


def export(route, geometry, destination):
    with np.load(geometry, allow_pickle=False) as data:
        mapping = material_groups(route, data)
    with TemporaryDirectory(dir=destination.parent) as temporary:
        staged = Path(temporary) / 'route.glb'
        write_glb(textured_parts(route, *mapping), staged)
        verify(staged, route, *mapping)
        os.link(staged, destination)
    print(f'{destination}: {len(route.parts)} materiales verificados')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    base = commands.add_parser('prepare', help='Extraer XYZ y caras del GLB en el marco del LiDAR')
    base.add_argument('route', type=Path)
    base.add_argument('destination', type=Path)
    out = commands.add_parser('export', help='Transferir UV originales y validar el GLB texturizado')
    out.add_argument('route', type=Path)
    out.add_argument('geometry', type=Path)
    out.add_argument('destination', type=Path)
    args = parser.parse_args()
    args.destination.parent.mkdir(parents=True, exist_ok=True)
    route = Route(args.route)
    if args.command == 'prepare':
        prepare(route, args.destination)
    else:
        export(route, args.geometry, args.destination)


if __name__ == '__main__':
    main()
