"""Reconstruct photographic sectors from the measured SLAM map and registered camera frames."""
import argparse
import json
from pathlib import Path
import sys
import tempfile
import time

import cv2
import numpy as np
from scipy.spatial import cKDTree, Delaunay, QhullError

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.fusion.replay_photo_sectors import clock_samples, select_frames
from tools.refinement.poses import PoseTrack

TILE_WIDTH = 960
PIXEL_STEP = 16
RANGE_M = 14.
VIEWS_PER_SECTOR = 4
FINE_CELL_M = .16


def read_map(path):
    with path.open('rb') as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PLY incompleto.")
            header.append(line.strip())
            if header[-1] == b'end_header':
                break
        if b'format ascii 1.0' not in header:
            raise ValueError("Se requiere mediciones.ply ASCII de ATLAS.")
        count = int(next(line.split()[-1] for line in header if line.startswith(b'element vertex ')))
        data = np.loadtxt(stream, usecols=(0, 1, 2), dtype='f4', ndmin=2, max_rows=count)
    if len(data) != count or count < 3 or not np.isfinite(data).all():
        raise ValueError("Nube medida incompleta o con coordenadas no finitas.")
    return data


def local_planes(points):
    """Project only low-residual planar neighborhoods, moving a vertex at most 15 mm."""
    result = points.copy()
    normals = np.zeros_like(points)
    if len(points) < 16:
        return result, normals
    tree = cKDTree(points)
    for start in range(0, len(points), 32_768):
        sl = slice(start, start + 32_768)
        q = points[sl]
        ds, ids = tree.query(q, k=16, workers=3)
        neighbors = points[ids]
        mean = neighbors.mean(axis=1)
        offsets = neighbors - mean[:, None]
        cov = np.swapaxes(offsets, 1, 2) @ offsets
        eig, vec = np.linalg.eigh(cov)
        n = vec[:, :, 0]
        distance = np.sum((q - mean) * n, axis=1)
        ok = ((ds[:, -1] < .30) & (eig[:, 1] > .002) & (eig[:, 0] < .095 * eig[:, 1]) &
              (np.abs(distance) <= .015))
        result[sl][ok] -= n[ok] * distance[ok, None]
        normals[sl][ok] = n[ok]
    return result, normals


def keyframes(frames, excluded):
    chosen = []
    for frame in frames:
        sequence = int(frame[-1]['sequence'])
        if sequence in excluded:
            continue
        if chosen and frame[2] == chosen[-1][2]:
            last = chosen[-1]
            if (np.linalg.norm(frame[3] - last[3]) < .47 and
                    (last[4].inv() * frame[4]).magnitude() < .27 and
                    frame[0] - last[0] < 4_000_000_000):
                continue
        chosen.append(frame)
    return chosen


def spatial_keys(cells, direction, limits):
    return (((cells[:, 0] * limits[1] + cells[:, 1]) * limits[2] + cells[:, 2]) * 6 +
            direction).astype(np.int64)


def score_groups(keys, area, quality):
    uniq, inverse = np.unique(keys, return_inverse=True)
    areas = np.bincount(inverse, weights=area)
    confidence = np.bincount(inverse, weights=quality * area) / np.maximum(areas, 1e-10)
    return uniq, np.float32(confidence * areas ** .4)


def winners(records):
    keys = np.concatenate([r[0] for r in records])
    values = np.concatenate([r[1] for r in records])
    owners = np.repeat(np.arange(len(records), dtype='i4'), [len(r[0]) for r in records])
    order = np.lexsort((-values, keys))
    keys = keys[order]
    first = np.r_[True, keys[:-1] != keys[1:]]
    return keys[first], owners[order[first]]


def project_view(points, normals, tree, frame, calibration, minimum, limits):
    _, _, _, position, rotation, meta = frame
    w, h = meta['width'], meta['height']
    K = np.asarray(meta['intrinsics_row_major']).reshape(3, 3)
    R, t = calibration
    sensor_to_world = rotation.as_matrix()
    camera_to_world = sensor_to_world @ R.T
    origin = position - camera_to_world @ t
    # A sphere enclosing the truncated camera frustum reduces per-view memory.
    max_x = max(K[0, 2], w - K[0, 2]) / K[0, 0]
    max_y = max(K[1, 2], h - K[1, 2]) / K[1, 1]
    d = .5 * RANGE_M * (1 + max_x**2 + max_y**2)
    local = tree.query_ball_point(origin - d * camera_to_world[:, 2], d + .1, return_sorted=False)
    if len(local) < 3:
        return None
    idx = np.asarray(local, dtype='i4')
    camera = (points[idx] - origin) @ camera_to_world
    depth = -camera[:, 2]
    keep = (depth > .35) & (depth <= RANGE_M)
    idx, camera, depth = idx[keep], camera[keep], depth[keep]
    if len(idx) < 3:
        return None
    xy = np.column_stack((K[0, 0] * camera[:, 0] / depth + K[0, 2],
                          K[1, 2] - K[1, 1] * camera[:, 1] / depth))
    inside = (xy[:, 0] >= 2) & (xy[:, 1] >= 2) & (xy[:, 0] < w - 2) & (xy[:, 1] < h - 2)
    idx, xy, depth = idx[inside], xy[inside], depth[inside]
    if len(idx) < 3:
        return None

    grid_width = (w + PIXEL_STEP - 1) // PIXEL_STEP
    grid_height = (h + PIXEL_STEP - 1) // PIXEL_STEP
    grid = (xy / PIXEL_STEP).astype(int)
    cell = grid[:, 1] * grid_width + grid[:, 0]
    zbuf = np.full(grid_width * grid_height, np.inf)
    np.minimum.at(zbuf, cell, depth)
    # Select a measured point per image cell near its centre on the first visible surface.
    delta = xy / PIXEL_STEP - grid - .5
    cost = (delta * delta).sum(1) + .8 * (depth - zbuf[cell])
    cost[depth > zbuf[cell] + .04 + .004 * depth] = np.inf
    costs = np.full_like(zbuf, np.inf)
    np.minimum.at(costs, cell, cost)
    take = np.flatnonzero(cost == costs[cell])
    _, first = np.unique(cell[take], return_index=True)
    take = take[first]
    if len(take) < 6:
        return None
    idx, xy, depth = idx[take], xy[take], depth[take]
    p = points[idx]
    try:
        faces = Delaunay(xy).simplices
    except QhullError:
        return None
    pa, pb, pc = p[faces[:, 0]], p[faces[:, 1]], p[faces[:, 2]]
    ab, ac = pb - pa, pc - pa
    n = np.cross(ab, ac)
    length = np.linalg.norm(n, axis=1)
    n /= np.maximum(length[:, None], 1e-8)
    centers = (pa + pb + pc) / 3
    ray = origin - centers
    distance = np.linalg.norm(ray, axis=1)
    incidence = np.einsum('ij,ij->i', ray, n) / np.maximum(distance, 1e-5)
    reverse = incidence < 0
    faces[reverse] = faces[reverse, ::-1]
    n[reverse] *= -1
    incidence = abs(incidence)
    depths = depth[faces]
    z = depths.mean(axis=1)
    edge2 = np.maximum.reduce([(ab * ab).sum(1), (ac * ac).sum(1), ((pb - pc)**2).sum(1)])
    edge_limit = np.minimum(.39, .135 + .022 * z)
    projected = xy[faces]
    projected_edge = np.roll(projected, 1, axis=1) - projected
    uv_center = projected.mean(axis=1)
    raster_c = (uv_center / PIXEL_STEP).astype(int)
    front = zbuf[raster_c[:, 1] * grid_width + raster_c[:, 0]]
    ok = ((edge2 < edge_limit**2) & (length > .075 * edge2) & (incidence > .16) &
          (np.sum(projected_edge**2, axis=2).max(1) < (4.25 * PIXEL_STEP)**2) &
          (z < front + .065 + .008 * z))
    # Where the map supplies a stable local surface, reject triangles cutting across it.
    support = normals[idx[faces]]
    normal_agreement = abs(np.einsum('nkj,nj->nk', support, n))
    reliable = (support**2).sum(axis=2) > .5
    ok &= np.sum(reliable & (normal_agreement < .56), axis=1) < 2
    if np.count_nonzero(ok) < 3:
        return None
    faces, n, centers, area = faces[ok], n[ok], centers[ok], .5 * length[ok]
    dominant = np.argmax(abs(n), axis=1)
    direction = 2 * dominant + (n[np.arange(len(n)), dominant] > 0)
    cells = np.floor((centers - minimum) / FINE_CELL_M).astype('i8')
    fine = spatial_keys(cells, direction, limits)
    coarse = spatial_keys(cells // 4, direction, limits)
    margin = np.min(np.minimum(uv_center[ok], [w, h] - uv_center[ok]) / [w, h], axis=1)
    quality = incidence[ok] ** 1.3 * np.clip(5 * margin + .3, .35, 1) / (distance[ok] + .5) ** 1.1
    return idx, np.float32((xy + .5) / [w, h]), np.int32(faces), fine, coarse, area, quality


def write_sector(output, number, patches):
    height, width = patches[0][3].shape[:2]
    columns, rows = min(2, len(patches)), (len(patches) + 1) // 2
    pad = 3
    atlas = np.zeros((rows * (height + 2 * pad), columns * (width + 2 * pad), 3), np.uint8)
    vertices, faces, coords = [], [], []
    offset = 0
    for i, (p, f, uv, image, _) in enumerate(patches):
        x, y = (i % columns) * (width + 2 * pad), (i // columns) * (height + 2 * pad)
        atlas[y:y + height + 2 * pad, x:x + width + 2 * pad] = cv2.copyMakeBorder(
            image, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
        vertices.append(p)
        faces.append(f + offset)
        pixel = np.clip(uv * [width, height], [.5, .5], [width - .5, height - .5])
        coords.append((pixel + [x + pad, y + pad]) / [atlas.shape[1], atlas.shape[0]])
        offset += len(p)
    stem = output / f'sector-{number}'
    if not cv2.imwrite(str(stem.with_suffix('.jpg')), atlas, [cv2.IMWRITE_JPEG_QUALITY, 90]):
        raise OSError("No se pudo escribir el atlas.")
    np.savez_compressed(stem.with_suffix('.npz'), p=np.vstack(vertices).astype('f4'),
                        f=np.vstack(faces).astype('i4'), uv=np.vstack(coords).astype('f4'))
    return {'sector': number, 'frames': [p[4] for p in patches], 'triangles': sum(map(len, faces))}


def reconstruct(session, destination, excluded):
    start = time.monotonic()
    manifest = json.loads((session / 'session.json').read_text())
    camera = session / 'camera'
    metadata = json.loads((camera / 'session.json').read_text())
    if metadata['mac_session_id'] != manifest['session_id']:
        raise ValueError("La cámara y el mapa pertenecen a sesiones distintas.")
    cal = json.loads((camera / 'calibration.json').read_text())
    ext = cal['lidarToCamera']
    matrix = np.array(ext['rotationMatrixRowMajor']).reshape(3, 3)
    calibration = (matrix, np.asarray(ext['translationM']))
    track = PoseTrack.read(session / 'lidar/trayectoria.csv')
    if len(np.unique(track.segments)) != 1:
        raise ValueError("El mapa PLY carece de segmento por vértice. Se requieren mapas por segmento para esta sesión.")
    frames, info = select_frames(session, track, clock_samples(session / 'lidar/rgb_archive.sqlite'))
    frames = keyframes(frames, excluded)
    if not frames or destination.exists():
        raise ValueError("Se requiere una secuencia válida y un directorio de salida nuevo.")
    destination.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(prefix='.atlas-superficies-', dir=destination.parent) as tmp:
        scratch = Path(tmp)
        output = scratch / 'surfaces'
        output.mkdir()
        raw_map = read_map(session / 'lidar/mediciones.ply')
        points, normals = local_planes(raw_map)
        del raw_map
        tree = cKDTree(points)
        minimum = points.min(0) - FINE_CELL_M
        limits = np.ceil((points.max(0) - minimum) / FINE_CELL_M).astype('i8') + 2
        print(f'{len(points)} puntos, {len(frames)} vistas, mapa preparado en {time.monotonic()-start:.1f} s', flush=True)
        coarse_records, fine_records = [], []
        pose_info = []
        tile_shape = None
        for i, frame in enumerate(frames):
            result = project_view(points, normals, tree, frame, calibration, minimum, limits)
            if result is None:
                continue
            idx, uv, faces, fine, coarse, area, quality = result
            meta = frame[-1]
            path = camera / f"{int(meta['sequence']):08}.jpg"
            image = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_2)
            if image is None:
                raise ValueError(f"JPEG ilegible: {path}")
            tile = cv2.resize(image, (TILE_WIDTH, round(TILE_WIDTH * meta['height'] / meta['width'])),
                              interpolation=cv2.INTER_AREA)
            if tile_shape is not None and tile_shape != tile.shape:
                raise ValueError("Cambio de relación de aspecto en las fotos de esta sesión.")
            tile_shape = tile.shape
            gray = cv2.cvtColor(tile, cv2.COLOR_BGR2GRAY)
            lap = cv2.Laplacian(gray, cv2.CV_32F)
            sharp = np.clip(np.sqrt(np.mean(lap * lap)) / 13, .72, 1.15)
            quality *= sharp
            coarse_records.append(score_groups(coarse, area, quality))
            uniq, inv = np.unique(fine, return_index=True)
            _, scores = score_groups(fine, area, quality)
            fine_records.append((uniq, scores, coarse[inv]))
            j = len(pose_info)
            np.savez(scratch / f'{j}.npz', idx=idx, uv=uv, f=faces, fine=fine)
            pose_info.append((int(meta['sequence']), frame[0], path))
            if (i + 1) % 100 == 0:
                print(f'Proyección {i+1}/{len(frames)} tras {time.monotonic()-start:.1f} s', flush=True)
        if not pose_info:
            raise ValueError("El mapa y las fotos carecen de superficies visibles compatibles.")
        coarse_keys, coarse_view = winners(coarse_records)
        ranking = []
        for j, (keys, scores, coarse) in enumerate(fine_records):
            favorite = coarse_view[np.searchsorted(coarse_keys, coarse)] == j
            ranking.append((keys, scores * np.where(favorite, 1.65, 1.)))
        fine_keys, view = winners(ranking)
        patches, sectors, saved_times = [], [], []
        map_points_used = np.zeros(len(points), dtype=bool)
        for j, (sequence, timestamp, path) in enumerate(pose_info):
            with np.load(scratch / f'{j}.npz') as data:
                owned = view[np.searchsorted(fine_keys, data['fine'])] == j
                if not owned.any():
                    continue
                f = data['f'][owned]
                used, remap = np.unique(f, return_inverse=True)
                mapped = data['idx'][used]
                vertices, uv = points[mapped], data['uv'][used]
                map_points_used[mapped] = True
            image = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_2)
            tile = cv2.resize(image, (tile_shape[1], tile_shape[0]), interpolation=cv2.INTER_AREA)
            patches.append((vertices, remap.reshape(-1, 3), uv, tile, sequence))
            saved_times.append(timestamp)
            if len(patches) == VIEWS_PER_SECTOR:
                sectors.append(write_sector(output, len(sectors) + 1, patches))
                patches = []
        if patches:
            sectors.append(write_sector(output, len(sectors) + 1, patches))
        info.update(session=manifest['session_id'], excluded_frames=sorted(excluded),
                    input_map_points=len(points), stable_plane_points=int(np.count_nonzero(np.any(normals != 0, axis=1))),
                    measured_vertices_used=int(map_points_used.sum()), projected_keyframes=len(frames),
                    meshable_views=len(pose_info), saved_views=len(saved_times),
                    photo_tile_px=[tile_shape[1], tile_shape[0]], max_depth_m=RANGE_M, fine_cell_m=FINE_CELL_M,
                    spatial_calibration_verified=bool(cal.get('verified')), clock_alignment_verified=False,
                    view_span_s=round((saved_times[-1] - saved_times[0]) * 1e-9, 3),
                    triangles=sum(s['triangles'] for s in sectors), sectors=sectors,
                    elapsed_seconds=round(time.monotonic() - start, 2))
        (output / 'report.json').write_text(json.dumps(info, ensure_ascii=False, indent=2))
        output.rename(destination)
        print(f"{len(sectors)} sectores, {info['triangles']} triángulos, {len(saved_times)} fotos, "
              f"{info['elapsed_seconds']} s", flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('new_output', type=Path)
    parser.add_argument('--exclude-frames', nargs='*', type=int, default=[],
                        help='Secuencias reservadas que no podrán aportar textura.')
    opts = parser.parse_args()
    cv2.setNumThreads(1)
    reconstruct(opts.session, opts.new_output, set(opts.exclude_frames))
