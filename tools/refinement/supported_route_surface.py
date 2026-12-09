"""Reconstruct a trimmed metric surface from an ATLAS SLAM map using Open3D."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from tools.refinement.poses import PoseTrack

GEOMETRY_VERSION = 'poisson9-v1'


def identity(session):
    with (session / 'lidar/mediciones.ply').open('rb') as f:
        map_digest = hashlib.file_digest(f, 'sha256').hexdigest()
    with (session / 'lidar/trayectoria.csv').open('rb') as f:
        path_digest = hashlib.file_digest(f, 'sha256').hexdigest()
    return {'session_id': json.loads((session / 'session.json').read_text())['session_id'],
            'cloud_sha256': map_digest, 'trajectory_sha256': path_digest, 'algorithm': GEOMETRY_VERSION}


def build(session, output):
    start = time.monotonic()
    source = identity(session)
    track = PoseTrack.read(session / 'lidar/trayectoria.csv')
    measured = np.asarray(o3d.io.read_point_cloud(str(session / 'lidar/mediciones.ply')).points, dtype='f4')
    if len(measured) < 16 or not np.isfinite(measured).all():
        raise ValueError('El mapa de puntos medidos está vacío o incompleto.')
    route_points = track.p[::10]
    route = cKDTree(route_points)
    distance, _ = route.query(measured, workers=4)
    nearby = measured[distance <= 16.]
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(nearby))
    cloud = cloud.voxel_down_sample(.065)
    cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=.35, max_nn=24))
    samples = np.asarray(cloud.points)
    n = np.asarray(cloud.normals)
    _, nearest = route.query(samples, workers=4)
    n[np.einsum('ij,ij->i', n, route_points[nearest] - samples) < 0] *= -1
    surface, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        cloud, depth=9, scale=1.09, linear_fit=False, n_threads=1)
    v = np.asarray(surface.vertices, dtype='f4')
    f = np.asarray(surface.triangles, dtype='i4')
    tree = cKDTree(nearby)
    d, _ = tree.query(v, workers=4)
    f = f[d[f].max(axis=1) < .18]
    centers = v[f].mean(1)
    cd, _ = tree.query(centers, workers=4)
    f = f[cd < .14]
    if not len(f):
        raise ValueError('La nube no aporta soporte para una superficie.')
    used, indices = np.unique(f, return_inverse=True)
    output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.atlas-geo-', dir=output.parent) as tmp:
        path = Path(tmp) / 'surface.npz'
        np.savez_compressed(path, p=v[used], f=indices.reshape(-1,3).astype('i4'),
                            identity=json.dumps(source,sort_keys=True),
                            reconstruction_s=time.monotonic()-start)
        if output.exists():
            raise FileExistsError(output)
        path.rename(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('new_cache',type=Path)
    args = parser.parse_args()
    build(args.session,args.new_cache)
