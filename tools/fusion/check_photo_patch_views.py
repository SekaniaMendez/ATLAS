"""Compare real photographs from reserved viewpoints against two exported ATLAS meshes."""
import argparse
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

if __package__:
    from .continuous_route_mesh import cv2, o3d, PoseTrack, clock_samples, keyframes, select_frames, project
    from .evaluate_route_photo_alignment import frame_rays
    from .apply_photo_patches import GLB_TO_MAP, Route
else:
    from continuous_route_mesh import cv2, o3d, PoseTrack, clock_samples, keyframes, select_frames, project
    from evaluate_route_photo_alignment import frame_rays
    from apply_photo_patches import GLB_TO_MAP, Route


def patch_source_frames(config):
    used = set(config.get('train_frames', ()))
    used.update(config.get('train_geometry_frames', ()))
    used.update(config.get('excluded_source_frames', ()))
    for group in config.get('train_groups', ()):
        used.update(group)
    for key in ('ref_seq', 'canonical_photo_seq'):
        if key in config:
            used.add(config[key])
    return {int(seq) for seq in used}


def external_reserves(route):
    path = Path(route)/'reservas-externas.json'
    if not path.is_file():
        return set()
    values = json.loads(path.read_text())
    if not isinstance(values,list) or any(type(seq) != int or seq<0 for seq in values):
        raise ValueError('reservas-externas.json debe contener una lista de fotogramas.')
    return set(values)


def baseline_source_frames(session, route, report=None):
    """Exclude all potential RGB contributors, including neighbours with no owned triangles."""
    session, route = Path(session), Path(route)
    if report is None:
        r = route / 'superficies-reproyectadas' / 'report.json'
        if not r.is_file():
            r = route / 'superficies' / 'report.json'
        report = json.loads(r.read_text())
    if report.get('session') != json.loads((session / 'session.json').read_text())['session_id']:
        raise ValueError('Las fotos y los materiales de la malla provienen de sesiones distintas.')
    used = {int(seq) for sector in report['sectors'] for seq in sector['frames']}
    if 'texture_candidate_frames' in report:
        used.update(report['texture_candidate_frames'])
    else:
        frames, _ = select_frames(session, PoseTrack.read(session/'lidar/trayectoria.csv'),
                                  clock_samples(session/'lidar/rgb_archive.sqlite'))
        selected = keyframes(frames, set(report.get('excluded_frames', ())))
        used.update(int(f[-1]['sequence']) for f in selected)
    for obj in report.get('background_reprojection', {}).values():
        used.update(obj.get('donor_candidates', ()))
    used.update(report.get('excluded_source_frames', ()))
    detail_file = route/'detalles.json'
    if detail_file.exists():
        for detail in json.loads(detail_file.read_text()):
            used.update(patch_source_frames(detail))
            if 'metadata' in detail:
                info = json.loads((detail_file.resolve().parent/detail['metadata']).read_text())
                used.update(patch_source_frames(info))
                used.update(v['seq'] for v in info.get('views', ()) if 'seq' in v)
                if isinstance(info.get('frame'), dict) and 'seq' in info['frame']:
                    used.add(info['frame']['seq'])
    for material in (route / 'materiales').glob('*/patch.json'):
        used.update(patch_source_frames(json.loads(material.read_text())))
    previous = route/'comprobacion'/'resumen.json'
    if previous.exists():
        summary = json.loads(previous.read_text())
        if summary['sesion'] != session.name:
            raise ValueError('Los controles previos pertenecen a otra sesión.')
        used.update(summary.get('excluded_source_frames', ()))
        # Reports carry upstream sources too; this preserves provenance on repeated refinements.
        rounds = summary.get('rondas', ())
        if rounds:
            provenance = previous.parent / rounds[-1]['informe']
            used.update(json.loads(provenance.read_text())['excluded_source_frames'])
        applied = set(summary.get('aplicados', ()))
        for material in (previous.parent/'propuestas').glob('*/patch.json'):
            config = json.loads(material.read_text())
            if config['name'] in applied:
                used.update(patch_source_frames(config))
    return used


class Cameras:
    def __init__(self, session, route):
        self.folder = session / 'camera'
        with np.load(route / 'registro-camaras.npz') as archive:
            if str(archive['session']) != session.name:
                raise ValueError('El registro de cámaras pertenece a otra sesión.')
            valid = archive['valid']
            self.poses = dict(zip(archive['seq'][valid], archive['M'][valid]))

    @lru_cache(maxsize=None)
    def metadata(self, seq):
        item = json.loads((self.folder/f'{seq:08}.json').read_text())
        return item['intrinsics_row_major'], item['width'], item['height'], float(item['timestamp_s'])

    def timestamp(self, seq):
        return self.metadata(seq)[3]

    def calibration(self, seq):
        intrinsics, width, height, _ = self.metadata(seq)
        return np.reshape(intrinsics, (3, 3)), width, height

    @lru_cache(maxsize=4)
    def photo(self, seq):
        with Image.open(self.folder/f'{seq:08}.jpg') as image:
            return np.asarray(image.convert('RGB'))


def patch_region(world, pose, intrinsics, width, height):
    uv, z = project(world, pose, intrinsics)
    uv = uv[z > .15]
    if len(uv) < 3:
        return None
    low = np.maximum(np.floor(uv.min(axis=0)-40), (0, 0)).astype(int)
    high = np.minimum(np.ceil(uv.max(axis=0)+40), (width, height)).astype(int)
    if min(high-low) < 32:
        return None
    step = max(2, int(np.ceil(max(high-low)/480)))
    y, x = np.mgrid[low[1]:high[1]:step, low[0]:high[0]:step]
    return np.dstack((x, y)), step


def frame_score(models, component, world, camera, seq):
    before, after = models
    k, width, height = camera.calibration(seq)
    pose = camera.poses[seq]
    region = patch_region(world, pose, k, width, height)
    if region is None:
        return None
    grid, step = region
    rays = frame_rays(grid.reshape(-1, 2), pose, k).reshape(*grid.shape[:2], 2, 3)
    rays = np.einsum('...i,ij->...j', rays, GLB_TO_MAP[:3, :3]).astype('f4')
    rays = o3d.core.Tensor(rays.reshape(*grid.shape[:2], 6))
    hit = after.scene.cast_rays(rays, nthreads=2)
    owner = hit['geometry_ids'].numpy() == component
    if owner.sum() < 180:
        return None
    new, valid1 = after.render_hits(hit)
    old, valid0 = before.render_hits(before.scene.cast_rays(rays, nthreads=2))
    valid = valid0 & valid1
    size = max(2, round(10/step))
    center = cv2.erode(owner.astype('u1'), np.ones((2*size+1, 2*size+1), 'u1')).astype(bool)
    center &= valid
    rim = owner & ~center & valid
    if center.sum()<120 or rim.sum()<24:
        return None
    native = camera.photo(seq)
    # Sample the original at the same optical pose and footprint as both ray-traced images.
    scale = max(.65, step*.35)
    photo = cv2.remap(cv2.GaussianBlur(native, (0, 0), scale),
                      grid.astype('f4'), None, cv2.INTER_LINEAR)
    stack = [photo, old, new]
    smooth = [cv2.GaussianBlur(a.astype('f4'), (0, 0), 2.3) for a in stack]
    gray = [cv2.cvtColor(a, cv2.COLOR_RGB2GRAY) for a in smooth]
    detail = [a-cv2.GaussianBlur(a, (0, 0), 8) for a in gray]
    photo_signal = float(np.std(detail[0][center]))
    if photo_signal < 1:
        return None

    def errors(values, mask):
        return [float(np.mean(np.abs(a[mask]-values[0][mask]))) for a in values[1:]]

    # Compare discontinuities exactly at material boundaries with the edges in the actual photo.
    raw_gray = [cv2.cvtColor(a, cv2.COLOR_RGB2GRAY).astype('f4') for a in stack]
    boundary = []
    for axis in (0, 1):
        edge = np.diff(owner, axis=axis)
        if axis == 0:
            edge &= valid[1:] & valid[:-1]
        else:
            edge &= valid[:, 1:] & valid[:, :-1]
        gradients = [np.diff(a, axis=axis)[edge] for a in raw_gray]
        boundary.append(np.stack([np.abs(g-gradients[0]) for g in gradients[1:]]))
    jumps = np.concatenate(boundary, axis=1)
    if jumps.shape[1] < 16:
        return None
    off = ~cv2.dilate(owner.astype('u1'), np.ones((5, 5), 'u1')).astype(bool) & valid
    change = np.abs(new.astype('f4')-old.astype('f4')).mean(2)
    rec = dict(frame=int(seq), native_bounds=[*grid[0,0].tolist(), *np.minimum(grid[-1,-1]+step,[width,height]).tolist()],
               sample_step=step, center_pixels=int(center.sum()), rim_pixels=int(rim.sum()),
               boundary_edges=int(jumps.shape[1]), center_detail_mae=errors(detail, center),
               center_rgb_mae=errors(smooth, center), rim_rgb_mae=errors(smooth, rim),
               boundary_mae=jumps.mean(1).tolist(), boundary_p90=np.quantile(jumps, .9, axis=1).tolist(),
               outside_mean_rgb_change=float(change[off].mean()) if off.any() else None)
    card = [Image.fromarray(np.rot90(a, -1)).copy() for a in stack]
    return rec, card


def select_policy(rows):
    """Predetermined per-set gates; fit and confirmation are always evaluated independently."""
    if len(rows) < 2:
        return False, {'reason':'insufficient_views', 'views':len(rows)}
    def pairs(key):
        return np.array([v[key] for v in rows], float)
    detail, rgb = pairs('center_detail_mae'), pairs('center_rgb_mae')
    seam, rim = pairs('boundary_mae'), pairs('rim_rgb_mae')
    rd = (detail[:, 0]-detail[:, 1])/np.maximum(detail[:, 0], .5)
    rc = (rgb[:, 0]-rgb[:, 1])/np.maximum(rgb[:, 0], 1.)
    tests = dict(detail_gain=np.median(rd) >= .03, color_gain=np.median(rc) >= .01,
                 most_views=np.mean((rd>=0) & (rc>=-.015)) >= .5,
                 no_large_loss=not np.any((detail[:,1]>1.22*detail[:,0]+.6) |
                                          (rgb[:,1]>1.22*rgb[:,0]+2.5)),
                 boundary=np.median(seam[:,1]-seam[:,0]) <= 1.0 and
                          np.max(seam[:,1]-seam[:,0]) <= 3.,
                 transition=np.median(rim[:,1]-rim[:,0]) <= 1.5)
    summary = dict(views=len(rows), median_detail_gain_pct=round(100*float(np.median(rd)),2),
                   median_color_gain_pct=round(100*float(np.median(rc)),2),
                   median_boundary_mae=np.median(seam,axis=0).tolist(),
                   median_rim_mae=np.median(rim,axis=0).tolist(),
                   checks={k:bool(v) for k,v in tests.items()})
    return all(tests.values()), summary



def audit_strata(camera, world, ref, forbidden):
    """Group eligible positions in capture order before looking at either mesh's color."""
    center = world.mean(0)
    reference_range = np.linalg.norm(center-camera.poses[ref][:3,3])
    ids = np.array([int(s) for s in camera.poses if s not in forbidden], dtype=int)
    if not len(ids):
        return []
    ids.sort()
    poses = np.stack([camera.poses[s] for s in ids])
    delta = center-poses[:, :3, 3]
    ranges = np.linalg.norm(delta, axis=1)
    optical = np.einsum('ni,nij->nj', delta, poses[:, :3, :3])
    depth = -optical[:,2]
    valid = ((depth>.25) & (ranges<max(14., 2*reference_range)) &
             (np.abs(optical[:,0])<1.4*depth) & (np.abs(optical[:,1])<1.4*depth))
    clusters = []
    last = None
    for i in np.flatnonzero(valid):
        seq = int(ids[i])
        k,w,h = camera.calibration(seq)
        if (abs(k[0,0]*optical[i,0]/depth[i]+k[0,2]-w/2) > .49*w or
                abs(k[1,2]-k[1,1]*optical[i,1]/depth[i]-h/2) > .49*h):
            continue
        now = camera.timestamp(seq)
        pos = poses[i,:3,3]
        forward = -poses[i,:3,2]
        # Similar stationary bursts count once. A changed bearing or a later revisit gets a vote.
        if (last is None or now-last[0] > 2. or np.linalg.norm(pos-last[1])>.12
                or forward@last[2] < .9962):
            clusters.append([])
            last = (now, pos, forward)
        clusters[-1].append(seq)
    if not clusters:
        return []
    # Quantiles sample intermediate poses as well as endpoints; each stratum gets at most one vote.
    result = []
    for indices in np.array_split(np.arange(len(clusters)), min(12, len(clusters))):
        middle = float(np.median(indices))
        alternatives = []
        for i in sorted(indices, key=lambda v: abs(v-middle)):
            candidates = clusters[i]
            alternatives.append(candidates[len(candidates)//2])
        result.append(alternatives)
    return result


def audit(models, component, world, camera, reference, unavailable, rec):
    sets = audit_strata(camera, world, reference, unavailable)
    refpos = camera.poses[reference][:3,3]
    center = world.mean(0)
    refdir = center-refpos
    refdir /= np.linalg.norm(refdir)
    rows, pictures, bearings = [], [], []
    for stratum in sets:
        for seq in stratum:
            result = frame_score(models, component, world, camera, seq)
            if result is None:
                continue
            row, image = result
            pos = camera.poses[seq][:3,3]
            direction = center-pos
            direction /= np.linalg.norm(direction)
            angle = np.degrees(np.arccos(np.clip(direction@refdir,-1,1)))
            row.update(partition='audit',angle_deg=round(float(angle),2),
                       baseline_m=round(float(np.linalg.norm(pos-refpos)),3))
            rows.append(row)
            bearings.append(direction)
            pictures.append((row,image))
            break
    ok, stats = select_policy(rows)
    span = 0.
    if len(bearings)>1:
        dirs=np.array(bearings)
        span=float(np.degrees(np.arccos(np.clip((dirs@dirs.T).min(),-1,1))))
    stats.update(candidate_strata=len(sets), sampled_frames=[v['frame'] for v in rows],
                 view_direction_span_deg=round(span, 2))
    if len(rows)<3 or span<2:
        ok=False
        stats['reason']='insufficient_trajectory_coverage'
    rec['audit']=stats
    rec['views'].extend(rows)
    pictures.sort(key=lambda item:item[0]['angle_deg'])
    return ok, pictures[:1]+(pictures[-1:] if len(pictures)>1 else [])


def save_sheet(path, patch_name, views):
    if not views:
        return
    width, height = 330, 200
    image = Image.new('RGB', (width*3+32, 63+len(views)*(height+34)), '#f5f4ed')
    draw = ImageDraw.Draw(image)
    try:
        font = ImageFont.truetype('DejaVuSans.ttf', 16)
        title = ImageFont.truetype('DejaVuSans-Bold.ttf', 19)
    except OSError:
        font = ImageFont.load_default(size=16)
        title = ImageFont.load_default(size=19)
    draw.text((12, 6), patch_name, font=title, fill='#19383e')
    for col, label in enumerate(('Foto de control', 'Malla original', 'Malla con ajuste')):
        draw.text((12+width*col, 35), label, font=font, fill='#19383e')
    for row,(rec,images) in enumerate(views):
        y = 63+row*(height+34)
        text = f"Foto {rec['frame']}   ·   {rec['angle_deg']:.1f}° respecto a la cámara de referencia"
        draw.text((12,y), text, font=font, fill='#19383e')
        for col, im in enumerate(images):
            im.thumbnail((width-7, height))
            image.paste(im, (12+col*width+(width-7-im.width)//2, y+25))
    image.save(path, quality=90)


def validate(session, route, candidate, proposals, destination):
    if destination.exists():
        raise FileExistsError(destination)
    manifest = json.loads((proposals/'manifest.json').read_text())
    if manifest['session'] != session.name:
        raise ValueError('Las propuestas corresponden a otra sesión.')
    config_paths = [(proposals / name).resolve(strict=True) for name in manifest['patches']]
    if any(not path.is_relative_to(proposals.resolve()) for path in config_paths):
        raise ValueError('Material fuera del directorio de propuestas.')
    configs = [json.loads(path.read_text()) for path in config_paths]
    if len({c['name'] for c in configs}) != len(configs):
        raise ValueError('Nombres de materiales repetidos.')
    camera = Cameras(session, route)
    used = baseline_source_frames(session, route)
    used.update(manifest.get('excluded_source_frames', ()))
    for config in configs:
        used.update(patch_source_frames(config))
    external = external_reserves(route) | set(manifest.get('external_reserved_frames', ()))
    if used & external:
        raise ValueError('Una foto declarada como reserva externa ya contribuye a un material.')
    audit_forbidden = used | external
    for config in configs:
        audit_forbidden.update(config.get('screen', ()))
        audit_forbidden.update(config.get('heldout', ()))
    cv2.setNumThreads(1)
    models = Route(route/'recorrido.glb'), Route(candidate)
    node_ids = {part[0]:i for i,part in enumerate(models[1].parts)}
    patches = []
    accepted = []
    destination.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as scratch:
        output = Path(scratch)/'views'
        output.mkdir()
        for config in configs:
            name = config['name']
            rec = dict(name=name, accepted=False, views=[], training_frames=sorted(patch_source_frames(config)))
            patches.append(rec)
            if name not in node_ids:
                rec['reason'] = 'material_missing'
                continue
            component = node_ids[name]
            _, xyz, _, _, _ = models[1].parts[component]
            world = xyz @ GLB_TO_MAP[:3,:3].T
            center = world.mean(0)
            refpos = camera.poses[config['ref_seq']][:3,3]
            base_direction = center-refpos
            base_direction /= max(np.linalg.norm(base_direction),1e-9)
            recorded = []
            picture_rows = []
            verdicts = []
            assigned = set()
            for partition in ('screen', 'heldout'):
                sequence = list(map(int,config.get(partition, [])))
                if len(sequence) != len(set(sequence)) or (set(sequence) & assigned):
                    raise ValueError(f'Repeated control images for {name}')
                assigned.update(sequence)
                rows = []
                local_pictures = []
                reasons = Counter()
                for seq in sequence:
                    if seq in external:
                        reasons['external_reserved_frame'] += 1
                        continue
                    if seq in used:
                        reasons['training_frame'] += 1
                        continue
                    if seq not in camera.poses:
                        reasons['missing_pose'] += 1
                        continue
                    pos = camera.poses[seq][:3,3]
                    d = center-pos
                    d /= max(np.linalg.norm(d),1e-9)
                    angle = np.degrees(np.arccos(np.clip(base_direction @ d, -1, 1)))
                    if angle < 1 or np.linalg.norm(pos-refpos)<.04:
                        reasons['same_viewpoint_as_reference'] += 1
                        continue
                    if any(np.linalg.norm(pos-previous)<.04 for previous in recorded):
                        reasons['duplicate_viewpoint'] += 1
                        continue
                    result = frame_score(models, component, world, camera, seq)
                    if result is None:
                        reasons['insufficient_visible_detail'] += 1
                        continue
                    measurement, pictures = result
                    measurement.update(partition=partition, angle_deg=round(float(angle),2),
                                       baseline_m=round(float(np.linalg.norm(pos-refpos)),3))
                    rows.append(measurement)
                    recorded.append(pos)
                    local_pictures.append((measurement, pictures))
                ordered = sorted(local_pictures, key=lambda pair: pair[0]['angle_deg'])
                picture_rows.extend(ordered[:1])
                if len(ordered)>1:
                    picture_rows.append(ordered[-1])
                rec['views'].extend(rows)
                ok, stats = select_policy(rows)
                stats['skipped'] = dict(reasons)
                rec[partition] = stats
                verdicts.append(ok)
            if all(verdicts):
                audit_ok, audit_pictures = audit(models, component, world, camera, config['ref_seq'],
                                                 audit_forbidden, rec)
                picture_rows.extend(audit_pictures)
                if audit_ok:
                    accepted.append(name)
                    rec['accepted'] = True
                    rec['reason'] = 'confirmed'
                else:
                    rec['reason'] = 'trajectory_audit_failed'
            else:
                rec['reason'] = 'screen_failed' if not verdicts[0] else 'confirmation_failed'
            if picture_rows:
                save_sheet(output/(name+'.jpg'), name, picture_rows)
            print(name, rec['reason'], [r['views'] for r in (rec['screen'], rec['heldout'])], flush=True)
        result = dict(session=session.name, accepted=accepted, patches=patches,
                      source_frame_count=len(used), excluded_source_frames=sorted(used),
                      external_reserved_frames=sorted(external),
                      method='Measured on original native photographs against the same cameras in both GLBs. '
                             'All texture candidates, fitting images and declared source frames are excluded. '
                             'Spatially distinct control cameras were assigned to two groups before measuring quality. '
                             'Center, border, edge and color errors are mean absolute intensity differences on a 0–255 scale. '
                             'Positive gains denote lower error. Two views per initial group are required. '
                             'Qualifying materials then face a mandatory independent audit on time and viewpoint '
                             'strata. It requires three measured views and at least two degrees of angular diversity.')
        (output/'validacion.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
        output.rename(destination)
    return result


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('session','route','candidate_glb','proposals','output'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    validate(args.session,args.route,args.candidate_glb,args.proposals,args.output)
