"""Refine measured interiors of a textured route without opening its patch boundaries.

A coarse triangle is kept unless independent times support a normal displacement.
Each new interior vertex is fitted from spatially balanced cells, then checked
on selection epochs. Audit epochs are used only after the mesh is frozen.
"""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np
import open3d as o3d

COARSE_CELL = .065 / 2
FINE_CELL = COARSE_CELL / 2
BATCH = 150000
RECORD = np.dtype([('face', 'i4'), ('epoch', 'i4'), ('point', 'i4'),
                   ('distance', 'f4'), ('center', 'f4'), ('child', 'u1'), ('local', 'f4')])
T = o3d.core.Tensor


def scene_for(p, f):
    scene = o3d.t.geometry.RaycastingScene(nthreads=4)
    scene.add_triangles(T(np.ascontiguousarray(p, dtype='f4')), T(np.ascontiguousarray(f, dtype='u4')))
    return scene


def projections(scene, points, epochs, normals, altitude):
    parts = []
    for start in range(0, len(points), BATCH):
        xyz = np.asarray(points[start:start+BATCH], dtype='f4')
        closest = scene.compute_closest_points(T(xyz), nthreads=4)
        face = closest['primitive_ids'].numpy().astype('i4')
        uv = closest['primitive_uvs'].numpy()
        bary = np.column_stack([1 - uv.sum(1), uv])
        signed = np.einsum('ij,ij->i', xyz - closest['points'].numpy(), normals[face])
        # A nearest point on an outer edge does not establish an interior surface.
        center = 3 * bary.min(1)
        keep = ((center > .035) & (altitude[face] > .022)
                & (np.abs(signed) < np.minimum(.055, .45 * altitude[face]))
                & (epochs[start:start+len(xyz)] % 5 != 4))
        idx = np.flatnonzero(keep)
        row = np.empty(len(idx), dtype=RECORD)
        j = np.argmin(bary[idx], axis=1)
        b = bary[idx]
        local = 3 * np.minimum.reduce([center[idx], b[np.arange(len(b)), (j+1)%3] - center[idx]/3,
                                       b[np.arange(len(b)), (j+2)%3] - center[idx]/3])
        row['face'], row['epoch'], row['point'] = face[idx], epochs[start+idx], start+idx
        row['distance'], row['center'], row['child'], row['local'] = signed[idx], center[idx], j, local
        parts.append(row)
    return np.concatenate(parts)


def spatial_samples(group, t, z, epoch, xyz, cell):
    """Equal weight across occupied cells and equal weight for each visit within a cell."""
    lo = xyz.min(0)
    indices = np.floor((xyz - lo) / cell).astype('int64')
    nx, ny, nz = indices.max(0) + 1
    span = int(nx) * int(ny) * int(nz)
    if span * (int(group.max())+1) > np.iinfo(np.int64).max:
        raise ValueError('Extent and cell size exceed voxel index range')
    key = group.astype('int64') * span + indices[:,0] + nx * (indices[:,1] + ny * indices[:,2])
    order = np.lexsort((epoch, key))
    keys, times = key[order], epoch[order]
    at = np.r_[0, 1 + np.flatnonzero((keys[1:] != keys[:-1]) | (times[1:] != times[:-1]))]
    counts = np.diff(np.r_[at, len(order)])
    vt = np.add.reduceat(t[order], at) / counts
    vz = np.add.reduceat(z[order], at) / counts
    visits = keys[at]
    starts = np.r_[0, 1 + np.flatnonzero(visits[1:] != visits[:-1])]
    nvisits = np.diff(np.r_[starts, len(visits)])
    return visits[starts] // span, np.add.reduceat(vt, starts) / nvisits, np.add.reduceat(vz, starts) / nvisits


def average(group, values, size, weight=None):
    if weight is None:
        return np.bincount(group, weights=values, minlength=size) / np.maximum(1, np.bincount(group, minlength=size))
    return (np.bincount(group, weights=values*weight, minlength=size)
            / np.maximum(1e-9, np.bincount(group, weights=weight, minlength=size)))


def estimate(rows, points, origins, amplitude_limit, cell, base=None):
    n = len(amplitude_limit)
    if not len(rows):
        return np.zeros(n, dtype='f4'), {'supported': 0, 'accepted': 0}
    g = rows['face'] if base is None else 3*rows['face'] + rows['child']
    t = rows['center'] if base is None else rows['local']
    z = rows['distance'] if base is None else rows['distance'] - base[rows['face']] * rows['center']
    ep = rows['epoch']
    tr = ep % 5 < 3
    va = ep % 5 == 3
    if not tr.any() or not va.any():
        return np.zeros(n, dtype='f4'), {'supported': 0, 'accepted': 0}
    q, v, d = spatial_samples(g[tr], t[tr], z[tr], ep[tr], points[rows['point'][tr]], cell)
    # Fit the barycentric hat function, with a robust second pass.
    def fit(w):
        return (np.bincount(q, weights=w*v*d, minlength=n)
                / np.maximum(.01, np.bincount(q, weights=w*v*v, minlength=n)))
    shift = fit(np.ones(len(d)))
    shift = fit(np.minimum(1, .006 / np.maximum(.0001, abs(d-shift[q]*v))))
    shift = np.clip(shift, -amplitude_limit, amplitude_limit).astype('f4')
    # A constant displacement shared by the entire facet indicates offset or
    # calibration drift. Refining a face should improve the shape within it.
    spatial_change = (average(q, d*v, n) - average(q, d, n)*average(q, v, n)) * np.sign(shift)
    train_loss = average(q, abs(d), n)
    train_gain = train_loss - average(q, abs(d-shift[q]*v), n)
    first = np.full(n, len(origins), 'i4')
    last = np.full(n, -1, 'i4')
    np.minimum.at(first, g[tr], ep[tr])
    np.maximum.at(last, g[tr], ep[tr])
    baseline = np.linalg.norm(origins[np.minimum(first, len(origins)-1)] - origins[np.maximum(last, 0)], axis=1)
    supported = ((last > first) & (baseline >= .08) & (np.bincount(q, minlength=n) >= 4)
                 & (abs(shift) >= .002) & (spatial_change > .00012)
                 & (train_gain > np.maximum(.0005, .08*train_loss)))
    # Selection uses other half-second intervals and cannot influence the fit.
    qv, tv, dv = spatial_samples(g[va], t[va], z[va], ep[va], points[rows['point'][va]], cell)
    control = average(qv, abs(dv), n)
    gain = control - average(qv, abs(dv-shift[qv]*tv), n)
    accepted = (supported & (np.bincount(qv, minlength=n) >= 3)
                & (gain >= np.maximum(.0006, .10*control)))
    return np.where(accepted, shift, 0), {'supported': int(supported.sum()), 'accepted': int(accepted.sum())}


def triangulate(p, f, normals, first, second):
    """Insert interior vertices, preserving the positions of all seam vertices."""
    points = [p]
    faces, parents, barys = [], [], []
    identity = np.eye(3, dtype='f4')
    k = len(p)
    def emit(ids, tri, weights):
        if len(ids):
            faces.append(tri)
            parents.append(ids)
            barys.append(np.broadcast_to(weights, (len(ids), 3, 3)))
    ids = np.flatnonzero(first == 0)
    emit(ids, f[ids], identity)
    ids = np.flatnonzero(first)
    centers = np.full(len(f), -1, dtype='i4')
    centers[ids] = np.arange(k, k+len(ids))
    c = np.full(3, 1/3, dtype='f4')
    points.append(p[f[ids]].mean(1) + normals[ids]*first[ids,None])
    k += len(ids)
    for j in range(3):
        a, b = (j+1)%3, (j+2)%3
        weights = np.array([identity[a], identity[b], c])
        displacement = second[ids*3+j]
        keep = ids[displacement == 0]
        emit(keep, np.column_stack([f[keep,a],f[keep,b],centers[keep]]), weights)
        detail = ids[displacement != 0]
        if not len(detail): continue
        local = weights.mean(0)
        coords = np.einsum('i,nij->nj', local, p[f[detail]])
        coords += normals[detail] * (first[detail]/3 + second[detail*3+j])[:,None]
        points.append(coords)
        new = np.arange(k, k+len(detail))
        k += len(detail)
        outer = [f[detail,a], f[detail,b], centers[detail]]
        for t in range(3):
            s = (t+1)%3
            emit(detail, np.column_stack([outer[t], outer[s], new]), np.array([weights[t], weights[s], local]))
    return (np.concatenate(points).astype('f4'), np.concatenate(faces).astype('i4'),
            np.concatenate(parents).astype('i4'), np.concatenate(barys).astype('f4'))


def distributions(before, after):
    if not len(before): return {'returns': 0}
    gain = before-after
    def summary(d):
        return {'mean_mm': float(1000*np.mean(d, dtype='f8')), 'median_mm': float(1000*np.median(d)),
                'p90_mm': float(1000*np.quantile(d, .90))}
    return {'returns': len(gain), 'before': summary(before), 'after': summary(after),
            'improved_gt_1mm': int((gain > .001).sum()), 'worsened_gt_1mm': int((gain < -.001).sum())}


def audit(scene, candidate, first, points, epochs):
    before, after, selected = [], [], []
    # Nearest distance to actual triangles includes lateral motion of the
    # closest surface point and potential changes near neighboring faces.
    for i in range(0, len(points), BATCH):
        pick = epochs[i:i+BATCH] % 5 == 4
        raw = points[i:i+BATCH][pick]
        if not len(raw): continue
        q = T(np.asarray(raw, dtype='f4'))
        old = scene.compute_closest_points(q, nthreads=4)
        d0 = np.linalg.norm(raw-old['points'].numpy(),axis=1)
        close = d0 <= .12
        before.append(d0[close])
        selected.append(first[old['primitive_ids'].numpy()[close]] != 0)
        after.append(candidate.compute_distance(q, nthreads=4).numpy()[close])
    if not before: return {'within_12cm_of_reference': {'returns': 0}, 'parents_refined': {'returns': 0}}
    a, b, mask = np.concatenate(before), np.concatenate(after), np.concatenate(selected)
    return {'within_12cm_of_reference': distributions(a,b), 'parents_refined': distributions(a[mask],b[mask])}


def build(base_file, raw, output):
    with np.load(base_file) as src:
        p = np.ascontiguousarray(src['p'], dtype='f4')
        f = np.ascontiguousarray(src['f'], dtype='i4')
    points, epochs, origins = [np.load(raw/name, mmap_mode='r') for name in ('xyz.npy','epoch.npy','origins.npy')]
    if len(points) != len(epochs) or not len(points) or epochs.min() < 0 or epochs.max() >= len(origins):
        raise ValueError('Invalid point or epoch array')
    a, b = p[f[:,1]]-p[f[:,0]], p[f[:,2]]-p[f[:,0]]
    cross = np.cross(a,b)
    area2 = np.linalg.norm(cross,axis=1)
    longest = np.maximum.reduce([np.linalg.norm(a,axis=1),np.linalg.norm(b,axis=1),np.linalg.norm(a-b,axis=1)])
    altitude = area2 / np.maximum(longest,1e-12)
    normals = cross / np.maximum(area2[:,None],1e-12)
    scene = scene_for(p,f)
    rows = projections(scene,points,epochs,normals,altitude)
    print(f'{len(rows):,} observations inside eligible base triangles',flush=True)
    first, coarse = estimate(rows,points,origins,np.minimum(.035,altitude*.21),COARSE_CELL)
    subrows = rows[first[rows['face']] != 0]
    child_bound = np.repeat(np.minimum(.014,altitude*.10),3)
    second, fine = estimate(subrows,points,origins,child_bound,FINE_CELL,first)
    out_p, out_f, parent, bary = triangulate(p,f,normals,first,second)
    candidate = scene_for(out_p,out_f)
    quality = audit(scene,candidate,first,points,epochs)
    changed = np.flatnonzero(first)
    deep = np.any(second.reshape(-1,3)[changed] != 0, axis=1)
    metrics = {'base_faces': len(f), 'adaptive_faces': len(out_f), 'coarse_cell_m': .065,
               'first_level': {'cell_m': COARSE_CELL, **coarse}, 'second_level': {'cell_m': FINE_CELL, **fine},
               'fit_epochs_mod5': [0,1,2], 'selection_epochs_mod5':[3], 'audit_epochs_mod5':[4],
               'raw_sample_count':len(points), 'support_observations':len(rows), 'audit': quality,
               'max_interior_shift_m':float(np.max(abs(first),initial=0)),
               'base_faces_only_first_level': int((~deep).sum()), 'base_faces_with_second_level':int(deep.sum()),
               'absolute_accuracy':False}
    output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        tmp = Path(tmp)
        np.savez_compressed(tmp/'geometria.npz',p=out_p,f=out_f,parent=parent,bary=bary,
                            base_faces_sha256=hashlib.sha256(f.tobytes()).hexdigest())
        np.savez_compressed(tmp/'centros.npz',xyz=p[f[changed]].mean(1),parent=changed,delta_m=abs(first[changed]),
                            level=np.where(deep,2,1), cell_m=np.where(deep,FINE_CELL,COARSE_CELL))
        (tmp/'metricas.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
        for name in ('geometria.npz','centros.npz','metricas.json'):
            (tmp/name).replace(output/name)
    print(json.dumps(metrics,indent=2),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base_file',type=Path)
    parser.add_argument('raw',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    build(args.base_file,args.raw,args.output)
