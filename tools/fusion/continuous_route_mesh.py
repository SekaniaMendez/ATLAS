"""Build one supported LiDAR surface and assign coherent photographs without cutting holes at seams."""
import argparse
import json
import os
import subprocess
import importlib.util
from functools import lru_cache
from pathlib import Path
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
# ATLAS installs geometry and camera libraries in two Python environments.
# Prefer the active environment and load a missing module only from its matching Python minor.
version = f'python{sys.version_info.major}.{sys.version_info.minor}'
for module, env in [('open3d', 'structure-venv'), ('cv2', 'calibration-venv')]:
    if importlib.util.find_spec(module) is None:
        site_path = ROOT / 'build' / env / 'lib' / version / 'site-packages'
        if site_path.is_dir():
            sys.path.append(str(site_path))

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from tools.refinement.supported_route_surface import identity
from tools.fusion.refine_route_surfaces import (TILE_WIDTH, VIEWS_PER_SECTOR, keyframes, score_groups,
                                                spatial_keys, winners, write_sector)
from tools.fusion.replay_photo_sectors import clock_samples, select_frames
from tools.refinement.poses import PoseTrack

RANGE_M = 14.
DEPTH_WIDTH = 320


def load_surface(session, path):
    present = path.exists()
    if not present:
        # A single native thread in a clean process avoids conflicting OpenMP runtimes.
        geometry_python = ROOT / 'build/structure-venv/bin/python'
        native_env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1')
        subprocess.run([str(geometry_python if geometry_python.exists() else sys.executable),
                        str(ROOT / 'tools/refinement/supported_route_surface.py'), str(session), str(path)],
                       env=native_env, check=True)
    with np.load(path) as m:
        if 'identity' not in m or json.loads(str(m['identity'])) != identity(session):
            raise ValueError('La caché geométrica no corresponde a esta sesión, mapa, trayectoria y algoritmo.')
        return m['p'], m['f'], float(m['reconstruction_s']), present


def project(p, m, k):
    q = np.einsum('ij,jk->ik',p - m[:3, 3],m[:3, :3])
    z = -q[:, 2]
    zsafe = np.maximum(z, 1e-5)
    return np.column_stack((k[0, 0] * q[:, 0] / zsafe + k[0, 2],
                            k[1, 2] - k[1, 1] * q[:, 1] / zsafe)), z


def depth_image(scene, m, k, w, h):
    dw, dh = DEPTH_WIDTH, round(DEPTH_WIDTH * h / w)
    yy, xx = np.mgrid[:dh, :dw]
    local = np.stack((((xx + .5) * w / dw - .5 - k[0, 2]) / k[0, 0],
                      (k[1, 2] - (yy + .5) * h / dh + .5) / k[1, 1], -np.ones_like(xx)), axis=2)
    dirs = local @ m[:3, :3].T
    rays = np.dstack((np.broadcast_to(m[:3, 3], dirs.shape), dirs)).astype('f4')
    return scene.cast_rays(o3d.core.Tensor(rays), nthreads=4)['t_hit'].numpy().copy()


def make_matrix(frame, extrinsic):
    position, rotation = frame[3:5]
    m = np.eye(4)
    m[:3, :3] = rotation.as_matrix()
    m[:3, 3] = position
    return m @ np.linalg.inv(extrinsic)


def create(session, output, excluded, camera_poses, cache):
    start = time.monotonic()
    meta_path = session / 'camera'
    manifest = json.loads((session / 'session.json').read_text())
    if json.loads((meta_path / 'session.json').read_text())['mac_session_id'] != manifest['session_id']:
        raise ValueError('La cámara y la nube pertenecen a sesiones distintas.')
    track = PoseTrack.read(session / 'lidar/trayectoria.csv')
    if len(np.unique(track.segments)) != 1:
        raise ValueError('El PLY conjunto no distingue los segmentos de trayectoria.')
    frames, info = select_frames(session, track, clock_samples(session / 'lidar/rgb_archive.sqlite'))
    frames = keyframes(frames, excluded)
    if not frames:
        raise ValueError('Sin fotos asociadas a la trayectoria.')
    ext = json.loads((meta_path / 'calibration.json').read_text())['lidarToCamera']
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = np.reshape(ext['rotationMatrixRowMajor'], (3, 3))
    extrinsic[:3, 3] = ext['translationM']
    if camera_poses:
        with np.load(camera_poses) as poses:
            if str(poses['session']) != session.name:
                raise ValueError('El registro de cámara corresponde a otra sesión.')
            valid = poses['valid']
            corrected = dict(zip(poses['seq'][valid], poses['M'][valid]))
        matrices = np.stack([corrected[int(f[-1]['sequence'])] for f in frames])
    else:
        matrices = np.stack([make_matrix(f, extrinsic) for f in frames])
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    view_selection_seconds = time.monotonic() - start
    selected_at = time.monotonic()
    with tempfile.TemporaryDirectory(prefix='.atlas-surf-cache-', dir=output.parent) as geometry_temp:
        v, f, reconstruction_s, cache_hit = load_surface(session, cache or Path(geometry_temp) / 'surface.npz')
    geometry_seconds = time.monotonic() - selected_at
    maps = o3d.t.geometry.RaycastingScene(nthreads=4)
    maps.add_triangles(o3d.core.Tensor(v), o3d.core.Tensor(f.astype('u4')))
    center = v[f].mean(1)
    radius = np.linalg.norm(v[f] - center[:, None], axis=2).max(axis=1)
    normal = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = .5 * np.linalg.norm(normal, axis=1)
    normal /= np.maximum(2 * area[:, None], 1e-9)
    tree = cKDTree(center)
    block = np.floor((center - center.min(0)) / 1.3).astype('i8')
    dominant = np.argmax(abs(normal), axis=1)
    # Use unsigned orientation for the patch. Depth selects the visible side.
    coarse = spatial_keys(block, dominant, block.max(0) + 2)
    print(f'{len(v)} vértices y {len(f)} caras en la superficie métrica', flush=True)
    with tempfile.TemporaryDirectory(prefix='.atlas-superficie-', dir=output.parent) as temp:
        stage = Path(temp)
        dest = stage / 'final'
        dest.mkdir()
        groups = []
        ks, sizes = [], []
        for j, (frame, m) in enumerate(zip(frames, matrices)):
            info_image = frame[-1]
            k = np.reshape(info_image['intrinsics_row_major'], (3, 3))
            w, h = info_image['width'], info_image['height']
            ks.append(k)
            sizes.append((w, h))
            d = depth_image(maps, m, k, w, h)
            dw, dh = d.shape[1], d.shape[0]
            np.save(stage / f'd{j}.npy', d.astype('f4'))
            near = np.asarray(tree.query_ball_point(m[:3, 3], RANGE_M), dtype='i4')
            uv, z = project(center[near], m, k)
            screen_radius = radius[near] * max(k[0, 0], k[1, 1]) / np.maximum(z, .10)
            margins = np.min(np.minimum(uv + .5, [w - .5, h - .5] - uv), axis=1)
            inside = (margins > screen_radius + 1) & (z > .35)
            idx, uv, z = near[inside], uv[inside], z[inside]
            cell = np.floor((uv + .5) * [dw / w, dh / h]).astype(int)
            target = d[cell[:, 1], cell[:, 0]]
            ok = np.isfinite(target) & (abs(z - target) < .07 + .012 * z)
            idx, uv, z = idx[ok], uv[ok], z[ok]
            # The projected centre/radius is an approximation near grazing image borders.
            # Test the actual vertices before assigning a source to a boundary triangle.
            near_edge = np.min(np.minimum(uv, [w-1, h-1] - uv), axis=1) < 2.5 * radius[idx] * max(k[0,0], k[1,1]) / z
            if near_edge.any():
                corners, depths = project(v[f[idx[near_edge]]].reshape(-1,3), m, k)
                seen = (depths > .25) & np.all((corners >= 0) & (corners <= [w-1,h-1]), axis=1)
                keep = np.ones(len(idx), bool)
                keep[near_edge] = seen.reshape(-1,3).all(1)
                idx, uv, z = idx[keep], uv[keep], z[keep]
            direction = m[:3, 3] - center[idx]
            norm = np.linalg.norm(direction, axis=1)
            inc = abs(np.einsum('ij,ij->i', direction, normal[idx])) / np.maximum(norm, 1e-6)
            margin = np.min(np.minimum(uv, [w, h] - uv) / [w, h], axis=1)
            # Favor front-facing views with margin at the edge and useful photo resolution.
            quality = np.float32(inc**1.15 * np.clip(.35 + margin * 4, .35, 1) / (norm + .8)**.8)
            ok = quality > .004
            idx, quality = idx[ok], quality[ok]
            groups.append(score_groups(coarse[idx], area[idx], quality))
            np.savez(stage / f'c{j}.npz', id=idx, quality=quality)
            if (j + 1) % 150 == 0:
                print(f'Visibilidad {j+1}/{len(frames)} · {time.monotonic()-start:.1f} s', flush=True)
        keys, preferred = winners(groups)
        best = np.full(len(f), -1, dtype='f4')
        owners = np.full(len(f), -1, dtype='i4')
        for j in range(len(frames)):
            with np.load(stage / f'c{j}.npz') as c:
                idx = c['id']
                score = c['quality'] * np.where(preferred[np.searchsorted(keys, coarse[idx])] == j, 3.5, 1.)
                improve = score > best[idx]
                best[idx[improve]] = score[improve]
                owners[idx[improve]] = j
        texturing_at = time.monotonic()
        visibility_seconds = texturing_at - selected_at - geometry_seconds
        pose_position = matrices[:, :3, 3]
        pose_direction = matrices[:, :3, 2]

        @lru_cache(maxsize=30)
        def small(i):
            w, h = sizes[i]
            seq = int(frames[i][-1]['sequence'])
            path = meta_path / f'{seq:08}.jpg'
            image = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_2)
            if image is None:
                raise ValueError(f'Foto ilegible: {path}')
            return cv2.resize(image, (DEPTH_WIDTH, round(DEPTH_WIDTH*h/w)), interpolation=cv2.INTER_AREA)

        def fused_tile(j, tile):
            w, h = sizes[j]
            m, k = matrices[j], ks[j]
            depth = np.load(stage / f'd{j}.npy')
            yy, xx = np.where(np.isfinite(depth) & (depth < RANGE_M) & (depth > .35))
            dh, dw = depth.shape
            ray = np.column_stack((((xx + .5) * w / dw - .5 - k[0, 2]) / k[0, 0],
                                   (k[1, 2] - (yy + .5) * h / dh + .5) / k[1, 1], -np.ones(len(xx))))
            world = np.einsum('ij,kj->ik',ray * depth[yy, xx, None],m[:3, :3]) + m[:3, 3]
            reference = small(j)[yy, xx].astype('f4')
            samples = [reference]
            translations = np.linalg.norm(pose_position - pose_position[j], axis=1)
            angles = np.linalg.norm(pose_direction - pose_direction[j], axis=1)
            distance = translations + 1.4 * angles
            nearby = np.argsort(distance)
            for i in [i for i in nearby if i != j and translations[i] > .06 and distance[i] < 4.][:6]:
                uv, z = project(world, matrices[i], ks[i])
                wi, hi = sizes[i]
                dep = np.load(stage / f'd{i}.npy')
                hp, wp = dep.shape
                coords = (uv + .5) * [wp / wi, hp / hi] - .5
                valid = (z > .35) & (coords[:, 0] >= 0) & (coords[:, 0] < wp-1) & (coords[:, 1] >= 0) & (coords[:, 1] < hp-1)
                pix = np.clip(np.rint(coords).astype('i4'), [0, 0], [wp-1, hp-1])
                visible = valid & (abs(z - dep[pix[:, 1], pix[:, 0]]) < .065 + .012*z)
                sample = np.full(reference.shape, np.nan, 'f4')
                q = coords[visible]
                if len(q):
                    xy = np.floor(q).astype('i4')
                    a, b = np.transpose(q - xy, (1, 0))
                    x, y = xy.T
                    image = small(i)
                    sample[visible] = ((1-a)[:,None]*image[y,x] + a[:,None]*image[y,x+1])*(1-b)[:,None] + ((1-a)[:,None]*image[y+1,x] + a[:,None]*image[y+1,x+1])*b[:,None]
                samples.append(sample)
            if len(samples) < 3:
                return tile
            samples = np.stack(samples)
            consensus = np.nanmedian(samples, axis=0)
            count = np.isfinite(samples[:, :, 0]).sum(0)
            # Correct the low frequencies in the native photo; never paint an unseen texel from another surface.
            correction = np.zeros((dh,dw,3),'f4')
            correction[yy,xx] = np.clip(consensus-reference,-45,45) * (.68*np.clip((count-1)/3,0,1))[:,None]
            soft = cv2.resize(correction, (tile.shape[1],tile.shape[0]),interpolation=cv2.INTER_LINEAR)
            return np.clip(tile.astype('f4')+soft,0,255).astype('u1')

        patches, sectors, times = [], [], []
        for j, frame in enumerate(frames):
            selected = np.flatnonzero(owners == j)
            if not len(selected):
                continue
            used, inv = np.unique(f[selected], return_inverse=True)
            w, h = sizes[j]
            u, _ = project(v[used], matrices[j], ks[j])
            uv = np.float32((u + .5) / [w, h])
            seq = int(frame[-1]['sequence'])
            tile = cv2.imread(str(meta_path / f'{seq:08}.jpg'), cv2.IMREAD_REDUCED_COLOR_2)
            tile = cv2.resize(tile, (TILE_WIDTH, round(TILE_WIDTH*h/w)), interpolation=cv2.INTER_AREA)
            tile = fused_tile(j,tile)
            patches.append((v[used],inv.reshape(-1,3),uv,tile,seq))
            times.append(frame[0])
            if len(patches) == VIEWS_PER_SECTOR:
                sectors.append(write_sector(dest,len(sectors)+1,patches))
                patches = []
            if (j+1)%150==0:
                print(f'Textura {j+1}/{len(frames)} · {time.monotonic()-start:.1f} s', flush=True)
        if patches:
            sectors.append(write_sector(dest,len(sectors)+1,patches))
        if not sectors:
            raise ValueError('Ninguna superficie observada en las fotos.')
        info.update(session=manifest['session_id'],excluded_frames=sorted(excluded),
                    texture_candidate_frames=[int(f[-1]['sequence']) for f in frames],
                    pose_source=str(camera_poses) if camera_poses else 'SLAM + extrínseca',
                    supported_triangles=len(f),triangles=int((owners>=0).sum()),sectors=sectors,
                    saved_views=len(times),photo_tile_px=[TILE_WIDTH,round(TILE_WIDTH*sizes[0][1]/sizes[0][0])],
                    max_depth_m=RANGE_M,view_span_s=(times[-1]-times[0])*1e-9,
                    camera_selection_s=view_selection_seconds,geometry_s=geometry_seconds,
                    visibility_and_assignment_s=visibility_seconds,texture_and_export_s=time.monotonic()-texturing_at,
                    elapsed_seconds=time.monotonic()-start,geometry_cache_hit=cache_hit,geometry_reconstruction_s=reconstruction_s)
        (dest/'report.json').write_text(json.dumps(info,indent=2))
        dest.rename(output)
        print(info['triangles'],len(sectors),info['elapsed_seconds'],flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('new_output',type=Path)
    parser.add_argument('--exclude-frames',type=int,nargs='*',default=[])
    parser.add_argument('--camera-poses',type=Path,help='NPZ con seq y M world_from_ARKit_camera.')
    parser.add_argument('--geometry-cache',type=Path,help='Caché NPZ de la superficie recortada de esta sesión.')
    args=parser.parse_args()
    cv2.setNumThreads(1)
    create(args.session,args.new_output,set(args.exclude_frames),args.camera_poses,args.geometry_cache)
