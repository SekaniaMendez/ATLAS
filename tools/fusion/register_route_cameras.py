"""Anchor relative ARKit camera motion to the metric LiDAR trajectory in short windows."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.fusion.replay_photo_sectors import clock_samples
from tools.refinement.poses import PoseTrack


def bounded(vector, maximum):
    return vector * min(1., maximum / max(1e-10, np.linalg.norm(vector)))


def local_registration(arkit, source, times, valid, train, segment):
    refined = source.copy()
    for i in np.flatnonzero(valid):
        lo, hi = np.searchsorted(times, [times[i] - 3_000_000_000, times[i] + 3_000_000_000])
        neighbors = np.arange(lo, hi)
        neighbors = neighbors[train[neighbors] & (segment[neighbors] == segment[i])]
        if len(neighbors) < 4:
            continue
        # Each neighbor predicts the query camera pose in LiDAR world via an ARKit-relative motion.
        rotations = source[neighbors, :3, :3] @ arkit[neighbors, :3, :3].transpose(0, 2, 1)
        guesses = source[neighbors, :3, 3] + np.einsum(
            'nij,nj->ni', rotations, arkit[i, :3, 3] - arkit[neighbors, :3, 3])
        local_angles = Rotation.from_matrix(source[i, :3, :3].T @ rotations @ arkit[i, :3, :3]).as_rotvec()
        angle = np.median(local_angles, axis=0)
        position = np.median(guesses, axis=0)
        # A discontinuous ARKit world or a poorly constrained window retains its LiDAR pose.
        if (np.median(np.linalg.norm(local_angles - angle, axis=1)) > .07 or
                np.median(np.linalg.norm(guesses - position, axis=1)) > .12):
            continue
        refined[i, :3, :3] = source[i, :3, :3] @ Rotation.from_rotvec(bounded(angle, .07)).as_matrix()
        refined[i, :3, 3] += bounded(position - source[i, :3, 3], .13)
    return refined


def register(session, destination, excluded):
    camera = session / 'camera'
    if json.loads((camera / 'session.json').read_text())['mac_session_id'] != json.loads(
            (session / 'session.json').read_text())['session_id']:
        raise ValueError("El mapa y la cámara pertenecen a sesiones distintas.")
    records = [json.loads(p.read_text()) for p in sorted(camera.glob('[0-9]*.json'))]
    if not records:
        raise ValueError("Faltan poses ARKit.")
    seq = np.asarray([int(r['sequence']) for r in records])
    arkit = np.tile(np.eye(4), (len(records), 1, 1))
    tracked = np.zeros(len(records), dtype=bool)
    for i, record in enumerate(records):
        value = np.asarray(record.get('world_from_camera_row_major', []), dtype=float)
        if record.get('tracking_state') != 'normal' or value.size != 16:
            continue
        pose = value.reshape(4, 4)
        basis = pose[:3, :3]
        if (np.isfinite(pose).all() and np.allclose(basis.T @ basis, np.eye(3), atol=.001) and
                np.linalg.det(basis) > .99):
            arkit[i] = pose
            tracked[i] = True
    clock = np.asarray([round(r['timestamp_s'] * 1e9) for r in records], dtype=np.int64)
    if np.any(np.diff(clock) <= 0) or len(np.unique(seq)) != len(seq):
        raise ValueError("La secuencia de cámara contiene duplicados o tiempos desordenados.")
    knots, offsets = clock_samples(session / 'lidar/rgb_archive.sqlite')
    near = np.searchsorted(knots, clock).clip(1, len(knots)-1)
    clock_valid = np.minimum(abs(knots[near] - clock), abs(knots[near-1] - clock)) <= 10_000_000_000
    times = clock + np.interp(clock, knots, offsets).astype(np.int64)
    track = PoseTrack.read(session / 'lidar/trayectoria.csv')
    position, rotation, valid = track.sample(times)
    valid &= clock_valid & tracked
    segment = track.segments[(np.searchsorted(track.t, times, side='right')-1).clip(0, len(track.t)-1)]
    tr = json.loads((camera / 'calibration.json').read_text())['lidarToCamera']
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = np.array(tr['rotationMatrixRowMajor']).reshape(3, 3)
    extrinsic[:3, 3] = tr['translationM']
    source = np.tile(np.eye(4), (len(times), 1, 1))
    source[:, :3, 3], source[:, :3, :3] = position, rotation.as_matrix()
    source = source @ np.linalg.inv(extrinsic)
    train = valid & ~np.isin(seq, list(excluded))
    refined = local_registration(arkit, source, times, valid, train, segment)
    with destination.open('xb') as f:
        np.savez_compressed(f, seq=seq, M=refined, valid=valid, session=session.name,
                            excluded=np.asarray(sorted(excluded), dtype=int))
    print(f'{valid.sum()} poses válidas · {len(excluded)} secuencias excluidas como anclas.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('output_npz', type=Path)
    parser.add_argument('--exclude-frames', nargs='*', type=int, default=[])
    args = parser.parse_args()
    register(args.session, args.output_npz, set(args.exclude_frames))
