"""Project the original sector photographs onto an existing adaptive ATLAS route."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import numpy as np

from .check_photo_patch_views import Cameras, cv2, o3d, patch_source_frames, project
from .apply_photo_patches import Route
from .export_adaptive_route import gltf_positions, map_positions
from .pack_photo_sectors import write_glb


PROBES = np.array([[1/3, 1/3, 1/3], [.70, .15, .15], [.15, .70, .15], [.15, .15, .70]], dtype='f4')


def visibility(scene, cam, points, triangles):
    xyz = np.einsum('ij,tjk->tik', PROBES, points[triangles]).reshape(-1, 3)
    eye = gltf_positions(cam[None])[0]
    direction = xyz - eye
    rays = np.column_stack((np.broadcast_to(eye, direction.shape), direction)).astype('f4')
    t = scene.cast_rays(o3d.core.Tensor(rays), nthreads=3)['t_hit'].numpy()
    distance = np.linalg.norm(direction, axis=1)
    return (np.abs(t - 1.) * distance < .012 + .002 * distance).reshape(-1, len(PROBES)).all(1)


def image_tile(path, previous, expected):
    """Use native photographic detail with only the measured broad colour correction."""
    image = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None or (image.shape[1], image.shape[0]) != expected:
        raise ValueError(f'La resolución de la foto no coincide con los intrínsecos: {path}')
    spread = (min(96, previous.shape[1]), min(72, previous.shape[0]))
    old = cv2.resize(previous, spread, interpolation=cv2.INTER_AREA).astype('i2')
    reference = cv2.resize(image, spread, interpolation=cv2.INTER_AREA).astype('i2')
    correction = np.clip(old-reference, -25, 25)
    fine = cv2.resize(correction, expected, interpolation=cv2.INTER_LINEAR)
    return np.clip(np.add(image, fine, dtype=np.int16), 0, 255).astype('u1')


def mesh_part(name, points, texture_coords, faces, jpeg):
    used, inverse = np.unique(faces, return_inverse=True)
    return name, points[used], texture_coords[used].astype('<f4'), inverse.reshape(-1, 3).astype('<u4'), jpeg


def sector_meshes(route, item, donors, camera, session, native_tile, original_tile, stats):
    name, p, old_uv, faces, image_id = item
    columns, rows = min(len(donors), 2), (len(donors)+1)//2
    old_w, old_h = original_tile
    w, h = native_tile
    pad = 6
    stride = np.array([w+2*pad, h+2*pad])
    dims = np.array([columns, rows])*stride
    cell = np.floor(old_uv*[columns, rows]).astype('i4')
    membership = cell[:, 0] + columns*cell[:, 1]
    owner = membership[faces[:, 0]]
    if owner.min() < 0 or owner.max() >= len(donors) or np.any(membership[faces] != owner[:, None]):
        raise ValueError(f'Un triángulo cruza distintas fotos del atlas {name}')
    previous = cv2.imdecode(np.frombuffer(route.view(image_id), dtype='u1'), cv2.IMREAD_COLOR)
    if previous.shape[:2] != (rows*(old_h+6), columns*(old_w+6)):
        raise ValueError(f'No coincide la disposición de los atlas para {name}')
    atlas = np.zeros((dims[1], dims[0], 3), np.uint8)
    projected = old_uv.copy()
    accepted = np.zeros(len(faces), bool)
    mapp = map_positions(p)
    for index, seq in enumerate(donors):
        take = np.flatnonzero(owner == index)
        if not len(take):
            continue
        ids, inverse = np.unique(faces[take], return_inverse=True)
        k, width, height = camera.calibration(seq)
        if (width, height) != (w, h):
            raise ValueError(f'Resolución de cámara variable en {name}')
        pose = camera.poses[seq]
        uv, depth = project(mapp[ids], pose, k)
        on_photo = (depth > .15) & (uv[:, 0] >= 0) & (uv[:, 0] <= w-1) & (uv[:, 1] >= 0) & (uv[:, 1] <= h-1)
        candidate = take[on_photo[inverse.reshape(-1, 3)].all(1)]
        if not len(candidate):
            continue
        passed = candidate[visibility(route.scene, pose[:3, 3], p, faces[candidate])]
        if not len(passed):
            continue
        accepted[passed] = True
        x, y = index % columns, index // columns
        corner = np.array([x, y])*stride
        projected[ids] = (uv + .5 + corner + pad)/dims
        a, b = x*(old_w+6)+3, y*(old_h+6)+3
        previous_tile = previous[b:b+old_h, a:a+old_w]
        native = image_tile(session/'camera'/f'{seq:08}.jpg', previous_tile, (w, h))
        tile = cv2.copyMakeBorder(native, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
        a, b = corner
        atlas[b:b+stride[1], a:a+stride[0]] = tile
        stats['source_faces'][int(seq)] += len(passed)
    if accepted.any():
        ok, encoded = cv2.imencode('.jpg', atlas, [cv2.IMWRITE_JPEG_QUALITY, 93])
        if not ok:
            raise ValueError('Error al codificar la textura nativa.')
        yield mesh_part(name, p, projected, faces[accepted], encoded.tobytes()), accepted
    if not accepted.all():
        yield mesh_part('reserva-'+name, p, old_uv, faces[~accepted], route.view(image_id)), ~accepted


def digest_triangles(p, f):
    return hashlib.sha256(p[f].tobytes()).digest()


def reproject(session, adaptive, report_path, verified_report, destination):
    if os.path.lexists(destination):
        raise FileExistsError(destination)
    cv2.setNumThreads(1)
    measured = json.loads((adaptive/'vistas.json').read_text())
    report = json.loads(report_path.read_text())
    verified = json.loads(verified_report.read_text())
    if (report['session'] != json.loads((session/'session.json').read_text())['session_id']
            or measured['session'] != session.name or verified['sesion'] != session.name):
        raise ValueError('El manifiesto de sectores o las vistas no corresponden a la sesión.')
    reserved = {r['seq'] for group in ('photographs', 'route_full_frame_checks') for r in measured[group]}
    inherited = set(verified['excluded_source_frames'])
    for path in (verified_report.parent/'propuestas').glob('*/patch.json'):
        cfg = json.loads(path.read_text())
        if cfg['name'] in verified.get('aplicados', ()):
            inherited.update(patch_source_frames(cfg))
    if reserved & inherited:
        raise ValueError('Una foto de auditoría ya fue fuente de la textura anterior.')
    sectors = {int(row['sector']):row['frames'] for row in report['sectors']}
    donors = {f for group in sectors.values() for f in group}
    if reserved & donors:
        raise ValueError('Hay fotos reservadas entre los donantes originales del atlas.')
    route = Route(adaptive/'recorrido.glb')
    camera = Cameras(session, adaptive)
    if not donors or not donors <= set(camera.poses):
        raise ValueError('Falta una pose válida para los donantes originales del atlas.')
    _, w, h = camera.calibration(min(donors))
    native_tile = (w, h)
    stats = dict(source_faces=Counter(), total_faces=0, projected_faces=0, protected_faces=0,
                 unconfirmed_visibility_faces=0, total_area_m2=0., projected_area_m2=0., protected_materials=[])
    expected = {}
    def parts():
        for i, item in enumerate(route.parts):
            name, p, uv, faces, image = item
            pp = p[faces]
            areas = np.linalg.norm(np.cross(pp[:, 1]-pp[:, 0], pp[:, 2]-pp[:, 0]), axis=1)*.5
            stats['total_area_m2'] += float(areas.sum(dtype='f8'))
            stats['total_faces'] += len(faces)
            sn = re.fullmatch(r'sector-(\d+)', name)
            frames = sectors.get(int(sn.group(1)), []) if sn else []
            if sn and int(sn.group(1)) not in sectors:
                raise ValueError(f'El manifiesto no describe {name}')
            if not frames:
                stats['protected_faces'] += len(faces)
                stats['protected_materials'].append(name)
                expected[name] = digest_triangles(p, faces)
                yield name, p, uv, faces, route.view(image)
                continue
            for part, mask in sector_meshes(route, item, frames, camera, session, native_tile, report['photo_tile_px'], stats):
                nm = part[0]
                if nm == name:
                    stats['projected_faces'] += int(mask.sum())
                    stats['projected_area_m2'] += float(areas[mask].sum(dtype='f8'))
                else:
                    stats['unconfirmed_visibility_faces'] += int(mask.sum())
                expected[nm] = digest_triangles(p, faces[mask])
                yield part
            if (i+1)%40 == 0:
                print(f'Sectores {i+1}/{len(route.parts)} · {stats["projected_faces"]:,} caras reproyectadas', flush=True)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.nativa-', dir=destination.parent) as tmp:
        out = Path(tmp)/'entrega'
        out.mkdir()
        model = out/'recorrido.glb'
        write_glb(parts(), model)
        check = Route(model)
        if (len(check.parts) != len(expected) or any(digest_triangles(p, f) != expected[n]
                for n, p, uv, f, image in check.parts) or sum(len(q[3]) for q in check.parts) != stats['total_faces']):
            raise ValueError('La geometría exportada difiere de la malla adaptativa.')
        stats.update(session=session.name, source_frames=sorted(stats['source_faces']),
                     reserved_frames=sorted(reserved), inherited_source_frames=sorted(inherited),
                     native_tile_px=native_tile, previous_tile_px=report['photo_tile_px'],
                     visibility='Four interior rays per triangle on adaptive mesh',
                     color='Original native pixels with the previous broad colour correction, capped at 25 levels per channel.',
                     exact_triangle_geometry_verified=True,
                     projected_face_percent=100*stats['projected_faces']/stats['total_faces'],
                     projected_area_percent=100*stats['projected_area_m2']/stats['total_area_m2'])
        (out/'reproyeccion.json').write_text(json.dumps(stats, indent=2)+'\n')
        provenance = {key:report[key] for key in ('session','photo_tile_px','sectors')}
        (out/'sectores-fuente.json').write_text(json.dumps(provenance, indent=2)+'\n')
        if os.path.lexists(destination):
            raise FileExistsError(destination)
        out.rename(destination)
    print(f'{destination} · {stats["projected_face_percent"]:.1f}% caras, {stats["projected_area_percent"]:.1f}% área',flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('session','adaptive','sector_report','verified_report','new_destination'):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    reproject(args.session, args.adaptive, args.sector_report, args.verified_report, args.new_destination)
