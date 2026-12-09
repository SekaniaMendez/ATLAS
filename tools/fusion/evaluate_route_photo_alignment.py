"""Screen planar regions of a textured survey for repeatable local photo registration."""
import argparse
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path
import tempfile

if __package__:
    from .continuous_route_mesh import cv2, np, o3d, project, load_surface
else:
    from continuous_route_mesh import cv2, np, o3d, project, load_surface


def frame_rays(uv, pose, k):
    local = np.column_stack(((uv[:, 0] - k[0, 2]) / k[0, 0],
                             (k[1, 2] - uv[:, 1]) / k[1, 1], -np.ones(len(uv))))
    directions = np.einsum('ij,nj->ni', pose[:3, :3], local)
    return np.c_[np.broadcast_to(pose[:3, 3], directions.shape), directions].astype('f4')


def first_hits(scene, rays):
    return scene.cast_rays(o3d.core.Tensor(rays), nthreads=2)['t_hit'].numpy().copy()


def fit_plane(points, rng):
    if len(points) < 25:
        return None
    samples = points[rng.integers(0, len(points), (80, 3))]
    normals = np.cross(samples[:, 1] - samples[:, 0], samples[:, 2] - samples[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    offsets = np.einsum('ij,ij->i', normals, samples[:, 0])
    distances = np.abs(np.einsum('nj,kj->kn', points, normals) - offsets[:, None])
    distances[np.linalg.norm(normals, axis=1) < .99] = np.inf
    support = distances[np.argmax((distances < .035).sum(1))] < .035
    if support.sum() < max(22, len(points) * .42):
        return None
    selected = points[support]
    center = selected.mean(0)
    _, spans, vectors = np.linalg.svd(selected - center, full_matrices=False)
    if spans[1] < .12:
        return None
    normal = vectors[-1]
    return normal, float(normal @ center)


def mutual_matches(left, right):
    if left is None or right is None or min(len(left), len(right)) < 2:
        return np.empty((0, 2), dtype=int)
    matcher = cv2.FlannBasedMatcher(dict(algorithm=1, trees=4), dict(checks=45))
    def ratio(a, b):
        matches = matcher.knnMatch(a, b, k=2)
        return {m.queryIdx: m.trainIdx for m, n in matches if m.distance < .73 * n.distance}
    forward, reverse = ratio(left, right), ratio(right, left)
    return np.asarray([(i, j) for i, j in forward.items() if reverse.get(j) == i],
                      dtype=int).reshape(-1, 2)


def supported_correction(source, predicted, observed, rect):
    # Duplicates with different SIFT orientations must not cross the spatial holdout.
    _, distinct = np.unique(np.rint(source).astype(int), axis=0, return_index=True)
    u, predicted, observed = source[distinct], predicted[distinct], observed[distinct]
    block = np.floor(u / 60).astype(int)
    group = (block[:, 0] + 2 * block[:, 1]) % 4
    fit, screen, test = group <= 1, group == 2, group == 3
    if fit.sum() < 12 or screen.sum() < 6 or test.sum() < 6:
        return 'few_marks', {}
    h, valid = cv2.findHomography(u[fit], observed[fit], cv2.USAC_MAGSAC, 2.5)
    if h is None or valid.sum() < max(10, .68 * fit.sum()):
        return 'poor_fit', {}
    hull = cv2.convexHull(u[fit][valid.ravel() != 0].astype('f4'))
    span = np.asarray(rect[2:]) - rect[:2]
    if cv2.contourArea(hull) < .08 * np.prod(span):
        return 'narrow_support', {}
    def errors(mask):
        local = cv2.perspectiveTransform(u[mask, None].astype('f4'), h)[:, 0]
        before = np.linalg.norm(predicted[mask] - observed[mask], axis=1)
        after = np.linalg.norm(local - observed[mask], axis=1)
        return before, after
    before, after = errors(screen)
    if (np.median(before) - np.median(after) < 1.5 or np.median(after) > min(.72*np.median(before), 4.)
            or np.quantile(after, .8) > np.quantile(before, .8)):
        return 'no_clear_validation_gain', {}
    before, after = errors(test)
    return 'screened', dict(train=int(fit.sum()), validation=int(screen.sum()), test=int(test.sum()),
                            native_px_test_before=round(float(np.median(before)), 2),
                            native_px_test_after=round(float(np.median(after)), 2),
                            test_before=before.tolist(), test_after=after.tolist(),
                            reference_to_neighbor_H=h.tolist(), training_hull_px=hull[:, 0].tolist())


def evaluate(session, route, output):
    if output.exists():
        raise FileExistsError(output)
    cv2.setNumThreads(1)
    cv2.setRNGSeed(12)
    rng = np.random.default_rng(831)
    camera = session / 'camera'
    with np.load(route / 'registro-camaras.npz') as reg:
        if str(reg['session']) != session.name:
            raise ValueError('Las poses y las fotos no pertenecen a la misma sesión.')
        mats = dict(zip(reg['seq'][reg['valid']], reg['M'][reg['valid']]))
    report_path = route / 'superficies-reproyectadas/report.json'
    if not report_path.exists():
        report_path = route / 'superficies/report.json'
    report = json.loads(report_path.read_text())
    if report['session'] != json.loads((session/'session.json').read_text())['session_id']:
        raise ValueError('Los sectores y la sesión tienen identificadores distintos.')
    groups = [s for s in report['sectors'] if s['frames']]
    all_ids = np.unique([i for group in groups for i in group['frames']])
    if not len(all_ids):
        raise ValueError('La malla carece de fotos fuente.')
    with tempfile.TemporaryDirectory() as scratch:
        surface = route / 'superficie-lidar.npz'
        if not surface.exists():
            surface = Path(scratch) / 'superficie.npz'
        vertices, faces, _, _ = load_surface(session, surface)
    scene = o3d.t.geometry.RaycastingScene(nthreads=2)
    scene.add_triangles(o3d.core.Tensor(vertices), o3d.core.Tensor(faces.astype('u4')))
    centers = np.stack([mats[i][:3, 3] for i in all_ids])
    axes = np.stack([mats[i][:3, 2] for i in all_ids])
    @lru_cache(maxsize=None)
    def metadata(seq):
        return json.loads((camera / f'{seq:08}.json').read_text())
    times = np.array([metadata(i)['timestamp_s'] for i in all_ids])
    detector = cv2.SIFT_create(2400, contrastThreshold=.025)
    @lru_cache(maxsize=12)
    def features(seq):
        image = cv2.imread(str(camera / f'{seq:08}.jpg'), cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if image is None:
            raise FileNotFoundError(camera / f'{seq:08}.jpg')
        kps, descriptors = detector.detectAndCompute(image, None)
        w, h = metadata(seq)['width'], metadata(seq)['height']
        pos = np.asarray([p.pt for p in kps], dtype=float).reshape(-1, 2)
        pos = (pos + .5) * [w/image.shape[1], h/image.shape[0]] - .5
        return pos, descriptors

    rows, accepted = [], []
    errors_before, errors_after = [], []
    for idx, group in enumerate(groups):
        ref = group['frames'][len(group['frames']) // 2]
        if idx == 0:
            ref = group['frames'][0]
        if idx == len(groups)-1:
            ref = group['frames'][-1]
        m = mats[ref]
        distance = np.linalg.norm(centers - m[:3, 3], axis=1)
        cosine = np.clip(np.einsum('ij,j->i', axes, m[:3, 2]), -1., 1.)
        dt = abs(times - metadata(ref)['timestamp_s'])
        candidate = np.flatnonzero((dt <= 35) & (distance >= .12) & (distance <= 2)
                                   & (cosine >= np.cos(np.deg2rad(38))))
        row = dict(sector=group['sector'], ref=int(ref), t_s=round(metadata(ref)['timestamp_s']-times[0], 2))
        rows.append(row)
        if not len(candidate):
            row['reason'] = 'no_viewpoint'
            continue
        score = abs(distance[candidate] - .55) + 2*(1-cosine[candidate]) + .003 * dt[candidate]
        other = int(all_ids[candidate[np.argmin(score)]])
        row.update(other=other, baseline_m=round(float(np.linalg.norm(m[:3, 3]-mats[other][:3, 3])), 2))
        u, desc = features(ref)
        v, desc2 = features(other)
        matches = mutual_matches(desc, desc2)
        if len(matches) < 30:
            row['reason'] = 'few_matches'
            continue
        u, v = u[matches[:, 0]], v[matches[:, 1]]
        k, k2 = (np.reshape(metadata(i)['intrinsics_row_major'], (3, 3)) for i in (ref, other))
        w, h = metadata(ref)['width'], metadata(ref)['height']
        rays = frame_rays(u, m, k)
        depth = first_hits(scene, rays)
        keep = np.isfinite(depth) & (depth > .4) & (depth < 14.)
        u, v = u[keep], v[keep]
        xyz = rays[keep, :3] + rays[keep, 3:] * depth[keep, None]
        predicted, dest_z = project(xyz, mats[other], k2)
        w2, h2 = metadata(other)['width'], metadata(other)['height']
        in_frame = ((predicted >= 1) & (predicted < [w2-1, h2-1])).all(1) & (dest_z > .4)
        u, v, xyz, predicted, dest_z = [p[in_frame] for p in (u, v, xyz, predicted, dest_z)]
        if not len(u):
            row['reason'] = 'no_covisibility'
            continue
        depth2 = first_hits(scene, frame_rays(predicted, mats[other], k2))
        vis = abs(depth2 - dest_z) < .04 + .005 * dest_z
        u, v, xyz, predicted = [p[vis] for p in (u, v, xyz, predicted)]
        grid_u, grid_v = np.meshgrid((np.arange(36)+.5)*w/36, (np.arange(24)+.5)*h/24)
        grid = np.c_[grid_u.ravel(), grid_v.ravel()]
        rays = frame_rays(grid, m, k)
        depth = first_hits(scene, rays)
        measured = np.isfinite(depth) & (depth > .4) & (depth < 14.)
        geom = rays[measured, :3] + rays[measured, 3:] * depth[measured, None]
        grid = grid[measured]
        reasons = Counter()
        for col in range(3):
            for line in range(2):
                rect = (col*w/3, line*h/2, (col+1)*w/3, (line+1)*h/2)
                def inside(points):
                    return ((points >= rect[:2]) & (points < rect[2:])).all(1)
                plane = fit_plane(geom[inside(grid)], rng)
                if plane is None:
                    reasons['insufficient_planarity'] += 1
                    continue
                n, b = plane
                mark = inside(u) & (np.abs(np.einsum('ij,j->i', xyz, n) - b) <= .05)
                status, info = supported_correction(u[mark], predicted[mark], v[mark], rect)
                reasons[status] += 1
                if status == 'screened':
                    errors_before.extend(info.pop('test_before'))
                    errors_after.extend(info.pop('test_after'))
                    info.update(sector=row['sector'], ref=int(ref), other=other, rect=list(rect),
                                plane_normal=n.tolist(), plane_offset_m=b)
                    accepted.append(info)
        row.update(regions=dict(reasons))
        if (idx+1) % 40 == 0:
            print(f'{idx+1}/{len(groups)} sectores, {len(accepted)} regiones aceptadas', flush=True)
    screened_sectors = {s['sector'] for s in accepted}
    gain = [s for s in accepted if s['native_px_test_after'] < s['native_px_test_before']]
    by_region = Counter()
    for s in rows:
        by_region.update(s.get('regions', {}))
    intervals = []
    for chunk in np.array_split(np.arange(len(rows)), min(5, len(rows))):
        ids = {rows[i]['sector'] for i in chunk}
        accepted_here = [s for s in accepted if s['sector'] in ids]
        intervals.append(dict(t0_s=rows[chunk[0]]['t_s'], t1_s=rows[chunk[-1]]['t_s'],
                              sectors=len(chunk), sectors_with_accepted=len(ids & screened_sectors),
                              accepted_regions=len(accepted_here),
                              improved_on_test=sum(s in gain for s in accepted_here)))
    med = lambda a: round(float(np.median(a)), 2) if len(a) else None
    summary = dict(sectors=len(rows), with_pair=sum('other' in s for s in rows),
                   checked_regions=sum(by_region.values()), by_region=dict(by_region),
                   accepted_regions=len(accepted), improved_on_test=len(gain),
                   sectors_with_accepted=len(screened_sectors), test_marks=len(errors_before),
                   median_native_px_before=med(errors_before), median_native_px_after=med(errors_after),
                   intervals=intervals)
    result = dict(session=str(session.name), method='One reference per nonempty texture sector. '
                  'Two photographs; one mutually ratio-tested SIFT match per pixel. Six candidate regions '
                  'per pair. Plane from visible mesh samples, co-visible geometry in both cameras. '
                  'Spatially disjoint blocks allocated 50% training, 25% screening, 25% untouched test. '
                  'The test ranks no models. Pixel errors describe photographs, not absolute geometry. '
                  'Each accepted H maps source native pixels to target native pixels and covers its training hull.',
                  summary=summary, accepted=accepted, sectors=rows)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as scratch:
        candidate = Path(scratch) / 'result.json'
        candidate.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
        output.hardlink_to(candidate)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('route', type=Path)
    parser.add_argument('output_json', type=Path)
    args = parser.parse_args()
    evaluate(args.session, args.route, args.output_json)
