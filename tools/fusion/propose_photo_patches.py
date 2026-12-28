"""Prepare localized photographic materials for independent validation on an ATLAS route."""
import argparse
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path
import tempfile

from PIL import Image
from scipy.ndimage import distance_transform_edt

if __package__:
    from .evaluate_route_photo_alignment import cv2, np, o3d, frame_rays, mutual_matches, project
    from .apply_photo_patches import GLB_TO_MAP, Route
    from .check_photo_patch_views import baseline_source_frames, patch_source_frames, external_reserves
else:
    from evaluate_route_photo_alignment import cv2, np, o3d, frame_rays, mutual_matches, project
    from apply_photo_patches import GLB_TO_MAP, Route
    from check_photo_patch_views import baseline_source_frames, patch_source_frames, external_reserves


def transform(points, matrix):
    pts = np.asarray(points, dtype='f4')
    return cv2.perspectiveTransform(pts.reshape(-1, 1, 2), matrix).reshape(pts.shape)


class Survey:
    def __init__(self, session, route, base):
        self.camera = session / 'camera'
        report_file = route / 'superficies-reproyectadas/report.json'
        if not report_file.exists():
            report_file = route / 'superficies/report.json'
        report = json.loads(report_file.read_text())
        if report['session'] != json.loads((session / 'session.json').read_text())['session_id']:
            raise ValueError('Las superficies pertenecen a una sesión distinta.')
        with np.load(route / 'registro-camaras.npz') as poses:
            if str(poses['session']) != session.name:
                raise ValueError('Las poses pertenecen a una sesión distinta.')
            self.poses = dict(zip(poses['seq'][poses['valid']], poses['M'][poses['valid']]))
            excluded = set(poses['excluded']) if 'excluded' in poses else set()
        external = external_reserves(route)
        excluded.update(external)
        excluded.update(report.get('excluded_frames', []))
        self.donors = sorted({i for s in report['sectors'] for i in s['frames']} - excluded)
        self.baseline_sources = set(baseline_source_frames(session, route, report))
        if base.parent.resolve() != route.resolve():
            for material in (base.parent/'materiales').glob('*/patch.json'):
                self.baseline_sources.update(patch_source_frames(json.loads(material.read_text())))
        self.controls = sorted(int(s) for s in set(self.poses) - self.baseline_sources - external)
        self.detector = cv2.SIFT_create(3600, contrastThreshold=.018)
        self.route = Route(base)
        self.sector_ids = [i for i, part in enumerate(self.route.parts) if part[0].startswith('sector-')]
        self.names = {part[0] for part in self.route.parts}
        self.camera_info = lru_cache(maxsize=1024)(self.camera_info)
        self.rgb = lru_cache(maxsize=10)(self.rgb)
        self.features = lru_cache(maxsize=24)(self.features)

    def camera_info(self, seq):
        data = json.loads((self.camera / f'{seq:08}.json').read_text())
        return np.array([data['width'], data['height']]), np.asarray(data['intrinsics_row_major']).reshape(3, 3)

    def rgb(self, seq):
        with Image.open(self.camera / f'{seq:08}.jpg') as image:
            return np.array(image.convert('RGB'))

    def features(self, seq):
        raw = cv2.imread(str(self.camera / f'{seq:08}.jpg'), cv2.IMREAD_REDUCED_GRAYSCALE_2 | cv2.IMREAD_IGNORE_ORIENTATION)
        if raw is None:
            raise FileNotFoundError(self.camera / f'{seq:08}.jpg')
        keys, descriptors = self.detector.detectAndCompute(raw, None)
        uv = np.array([k.pt for k in keys], dtype='f4').reshape(-1, 2)
        size, _ = self.camera_info(seq)
        return (uv + .5) * size / raw.shape[::-1] - .5, descriptors

    def predict(self, seq, xyz):
        return project(xyz, self.poses[seq], self.camera_info(seq)[1])

    def project_hull(self, hull, ref, normal, offset):
        rays = frame_rays(hull, self.poses[ref], self.camera_info(ref)[1])
        direction = np.einsum('ij,j->i', rays[:, 3:], normal)
        if (abs(direction) < .04).any():
            return None
        depth = (offset - rays[0, :3] @ normal) / direction
        if (depth < .35).any() or (depth > 16).any():
            return None
        return rays[:, :3] + rays[:, 3:] * depth[:, None]

    def training_views(self, region, hull, world):
        ref, other = region['ref'], region['other']
        pair_h = np.asarray(region['reference_to_neighbor_H'], dtype=float)
        views = {ref: np.eye(3), other: pair_h}
        def shift(seq, h):
            pred, _ = self.predict(seq, world)
            return np.median(transform(pred, np.linalg.inv(h)) - hull, axis=0)
        shifts = [np.zeros(2), shift(other, pair_h)]
        if np.linalg.norm(shifts[1]) > 68:
            return {}, None
        keys, desc = self.features(ref)
        select = np.array([cv2.pointPolygonTest(hull, tuple(point), False) >= 0 for point in keys], bool)
        if desc is None or select.sum() < 16:
            return views, np.mean(shifts, axis=0)
        keys, desc = keys[select], desc[select]
        sources = [seq for seq in self.donors if abs(seq-ref) < 175 and seq not in views]
        def baseline(seq):
            return np.linalg.norm(self.poses[seq][:3, 3] - self.poses[ref][:3, 3])
        for seq in sorted(sources, key=lambda s: abs(baseline(s)-.6)):
            if any(np.linalg.norm(self.poses[seq][:3, 3] - self.poses[s][:3, 3]) < .10 for s in views):
                continue
            pred, depth = self.predict(seq, world)
            size, _ = self.camera_info(seq)
            if np.min(depth) < .3 or ((pred.max(0) < .07*size) | (pred.min(0) > .93*size)).any():
                continue
            target_keys, target_desc = self.features(seq)
            near = ((target_keys > pred.min(0)-110) & (target_keys < pred.max(0)+110)).all(1)
            if target_desc is None or near.sum() < 16:
                continue
            matches = mutual_matches(desc, target_desc[near])
            if len(matches) < 16:
                continue
            u, v = keys[matches[:, 0]], target_keys[near][matches[:, 1]]
            _, ii = np.unique(np.rint(u), axis=0, return_index=True)
            u, v = u[ii], v[ii]
            if len(u) < 16:
                continue
            h, inliers = cv2.findHomography(u, v, cv2.USAC_MAGSAC, 2.5)
            if h is None or inliers.sum() < max(14, .6*len(u)):
                continue
            support = cv2.convexHull(u[inliers.ravel() != 0].astype('f4'))
            if cv2.contourArea(support) < .23 * cv2.contourArea(hull):
                continue
            offset = shift(seq, h)
            if np.linalg.norm(offset) < 50:
                shifts.append(offset)
                views[seq] = h
                if len(views) == 9:
                    break
        return views, np.median(shifts, axis=0)

    def control_views(self, ref, center):
        eye = self.poses[ref][:3, 3]
        axis = (center-eye) / np.linalg.norm(center-eye)
        candidates = []
        for seq in self.controls:
            if abs(ref-seq) > 180:
                continue
            p = self.poses[seq]
            delta = center-p[:3, 3]
            direction = delta/np.linalg.norm(delta)
            angle = np.rad2deg(np.arccos(np.clip(axis @ direction, -1, 1)))
            if not .8 <= angle <= 55 or np.linalg.norm(eye-p[:3, 3]) < .05 or -p[:3, 2] @ direction < .60:
                continue
            pixel, depth = self.predict(seq, center[None])
            size, _ = self.camera_info(seq)
            if depth[0] > .3 and ((pixel[0] >= size*.06) & (pixel[0] < size*.94)).all():
                candidates.append((seq, float(angle)))
        # Draw disjoint, angularly diverse controls without ever examining their photographs.
        selected = []
        for target in (6, 18, 10, 30, 3, 22, 13, 40):
            choices = [(seq, ang) for seq, ang in candidates
                       if all(abs(seq-i) >= 3 and np.linalg.norm(self.poses[seq][:3, 3]-self.poses[i][:3, 3]) >= .055
                              for i, _ in selected)]
            if not choices:
                break
            selected.append(min(choices, key=lambda q: abs(q[1]-target) + .012*abs(q[0]-ref)))
        selected.sort(key=lambda pair: pair[1])
        return selected

    def texture(self, bbox, transform_to_raw, views, plane, hull, offset):
        ref = next(iter(views))
        x0, y0, x1, y1 = bbox
        yy, xx = np.mgrid[y0:y1, x0:x1]
        raw = transform(np.stack([xx, yy], axis=2), transform_to_raw)
        def sample(seq, coords):
            return cv2.remap(self.rgb(seq), coords, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        anchor = sample(ref, raw).astype('f4')
        accum = anchor * 1.35
        weight = np.full(raw.shape[:2], 1.35, 'f4')
        for seq, h in views.items():
            if seq == ref:
                continue
            grid = transform(raw, h)
            size, _ = self.camera_info(seq)
            visible = ((grid > 1) & (grid < size-2)).all(2)
            color = sample(seq, grid).astype('f4')
            deviation = abs(color-anchor).max(axis=2)
            wt = np.exp(-(deviation/32.)**2)*visible
            accum += color * wt[:, :, None]
            weight += wt
        registered = accum/weight[:, :, None]
        # Reproject the actual previous material into the registered chart for a continuous perimeter.
        k = self.camera_info(ref)[1]
        rays = frame_rays((raw-offset).reshape(-1, 2), self.poses[ref], k)
        convert = GLB_TO_MAP[:3, :3].astype('f4')
        origin = rays[0, :3]
        glb_rays = np.einsum('nki,ij->nkj', rays.reshape(-1, 2, 3), convert).reshape(*xx.shape, 6)
        hit = self.route.scene.cast_rays(o3d.core.Tensor(glb_rays), nthreads=3)
        depth = hit['t_hit'].numpy()
        normal, plane_d = plane[:3], plane[3]
        denom = np.einsum('ij,j->i', rays[:, 3:], normal).reshape(xx.shape)
        distance = np.abs(origin@normal + plane_d + np.where(np.isfinite(depth), depth, 0)*denom)
        poly_mask = np.zeros(xx.shape, 'u1')
        cv2.fillConvexPoly(poly_mask, np.rint(hull-[x0,y0]).astype('i4'), 1)
        observed = np.isfinite(depth) & (distance < .055) & (poly_mask > 0)
        ids = hit['geometry_ids'].numpy()
        ordinary = np.isin(ids, self.sector_ids)
        if (observed & ~ordinary).sum() > max(12, observed.sum()*.005):
            return None, 'existing_reviewed_material'
        observed &= ordinary
        if observed.sum() < max(1800, poly_mask.sum()*.48):
            return None, 'little_visible_surface'
        distances = distance_transform_edt(np.pad(observed, 1))[1:-1, 1:-1]
        if distances.max() < 15:
            return None, 'narrow_surface'
        previous, _ = self.route.render_hits(hit)
        transition = np.clip((distances-6) / 58, 0, 1)
        alpha = (transition**2 * (3-2*transition))[:, :, None]
        result = np.rint(registered*alpha+previous*(1-alpha)).clip(0,255).astype('u1')
        return result, None


def overlapping(world, normal, footprints):
    # Compare grounded convex polygons in the dominant plane, even across distinct sector IDs.
    axes = np.delete(np.arange(3), np.argmax(abs(normal)))
    this_poly = cv2.convexHull(world[:, axes].astype('f4'))
    for other, n in footprints:
        if abs(normal@n) < .98 or abs((other.mean(0)-world.mean(0))@normal) > .08:
            continue
        that = cv2.convexHull(other[:, axes].astype('f4'))
        area, _ = cv2.intersectConvexConvex(this_poly, that)
        if area > .1 * min(cv2.contourArea(that), cv2.contourArea(this_poly)):
            return True
    return False


def propose(session, route, regions_path, destination, base=None):
    if destination.exists():
        raise FileExistsError(destination)
    regions = json.loads(regions_path.read_text())
    if regions['session'] != session.name:
        raise ValueError('Las regiones y las imágenes corresponden a diferentes recorridos.')
    cv2.setNumThreads(1)
    cv2.setRNGSeed(12)
    # An empty screening is a complete outcome, including on routes with no suitable planes.
    survey = Survey(session, route, base or route/'recorrido.glb') if regions['accepted'] else None
    donors = set(survey.donors) if survey else set()
    rejected = Counter()
    proposals, footprints = [], []
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        stage = Path(temp)/'propuestas'
        stage.mkdir()
        for region in sorted(regions['accepted'], key=lambda r: -r['train']):
            ref, other = region['ref'], region['other']
            name = f"auto-{ref}-{int(region['rect'][0])}-{int(region['rect'][1])}"
            if name in survey.names:
                rejected['existing_material'] += 1
                continue
            if not {ref, other} <= donors:
                rejected['excluded_training_frame'] += 1
                continue
            hull = np.asarray(region['training_hull_px'], dtype='f4')
            hull = hull.mean(0) + .88*(hull-hull.mean(0))
            normal = np.array(region['plane_normal'])
            b = region['plane_offset_m']
            plane = np.r_[normal, -b]
            world = survey.project_hull(hull, ref, normal, b)
            if world is None:
                rejected['grazing_or_out_of_range'] += 1
                continue
            if overlapping(world, normal, footprints):
                rejected['overlapping_proposal'] += 1
                continue
            controls = survey.control_views(ref, world.mean(0))
            if len(controls)<4:
                rejected['insufficient_independent_positions'] += 1
                continue
            views, off = survey.training_views(region, hull, world)
            if off is None:
                rejected['large_pose_disagreement'] += 1
                continue
            size, _ = survey.camera_info(ref)
            upright = np.array([[0., -1., size[1]-1], [1., 0., 0.], [0., 0., 1.]])
            poly = transform(hull, upright)
            bbox = np.r_[np.floor(poly.min(0)), np.ceil(poly.max(0))+1].astype(int)
            offset = np.eye(3)
            offset[:2, 2] = off
            pixels, reason = survey.texture(bbox, np.linalg.inv(upright), views, plane, poly, off)
            if pixels is None:
                rejected[reason] += 1
                continue
            folder = stage/name
            folder.mkdir()
            Image.fromarray(pixels).save(folder/'textura.png')
            screen = [s for s, angle in controls[::2]]
            confirmation = [s for s, angle in controls[1::2]]
            config = dict(name=name, ref_seq=ref, train_frames=list(views), center_world=world.mean(0).tolist(),
                          control_angles_deg={str(s): round(a, 2) for s,a in controls},
                          screen=screen, heldout=confirmation, texture='textura.png',
                          plane=plane.tolist(), depth_tolerance_m=.055, bbox=bbox.tolist(),
                          matrix=(upright@offset@np.linalg.inv(upright)).tolist(),
                          support_polygon=poly.tolist(), edge_feather_native_px=58, edge_margin_native_px=6)
            (folder/'patch.json').write_text(json.dumps(config, indent=2, allow_nan=False))
            footprints.append((world, normal))
            proposals.append(f'{name}/patch.json')
        (stage/'manifest.json').write_text(json.dumps(dict(session=session.name, patches=proposals,
                input_regions=len(regions['accepted']), rejected=dict(rejected)), indent=2, allow_nan=False))
        stage.rename(destination)
    print(f'{len(proposals)} propuestas de {len(regions["accepted"])} regiones', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('session', 'route', 'regions_json', 'destination'):
        parser.add_argument(field, type=Path)
    parser.add_argument('--base', type=Path, help='Malla GLB de ATLAS que se va a comparar y texturizar.')
    args = parser.parse_args()
    propose(args.session, args.route, args.regions_json, args.destination, args.base)
