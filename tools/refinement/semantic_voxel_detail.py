"""Build sparse local LiDAR detail inside multiview semantic support. Coordinates in metres, Z-up."""
import argparse
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np


# Integer lattice at the finest resolution avoids inconsistent parent assignments for negative XYZ.
MIN_CELL_M = .00125
ROOT_UNITS = 32
MIN_BASELINE_M = .08
KEY_DTYPE = np.dtype([('x', '<i8'), ('y', '<i8'), ('z', '<i8')])


@dataclass
class LocalModel:
    anchor: np.ndarray
    axes: np.ndarray
    rep_index: int

    def tangent(self, xyz):
        return np.einsum('ni,ij->nj', xyz-self.anchor, self.axes)

    def residual(self, xyz):
        projected = np.einsum('nj,ij->ni', self.tangent(xyz), self.axes)
        return np.linalg.norm(xyz-self.anchor-projected, axis=1)


def fit(points, epochs, origins, cell_m):
    # Equal total weight per half-second observation so a dense burst cannot dominate the fit.
    frames, groups, counts = np.unique(epochs, return_inverse=True, return_counts=True)
    if len(points) < 12 or len(frames) < 3:
        return None
    positions = origins[frames]
    if np.max(np.linalg.norm(positions-positions[0], axis=1)) < MIN_BASELINE_M:
        return None
    weights = 1. / counts[groups.ravel()]
    anchor = np.average(points, weights=weights, axis=0)
    delta = points-anchor
    cov = np.einsum('ni,nj,n->ij', delta, delta, weights)/weights.sum()
    variance, axes = np.linalg.eigh(cov)
    if variance[-1] < (.12*cell_m)**2:
        return None
    # Cables can be supported by a locally one-dimensional locus.
    # A thin flat strip can be long as well. Its small thickness relative to
    # its width is evidence for a plane, even with an elongated footprint.
    linear = variance[1] < .04*variance[2] and variance[1] <= 6*max(variance[0], 1e-16)
    dimension = 1 if linear else 2
    axes = axes[:, -dimension:]
    rep_index = int(np.argmin(np.linalg.norm(delta, axis=1)))
    return LocalModel(anchor, axes, rep_index)


def project_children(parent, models, query):
    # Assign using tangent coordinates only: measured noise perpendicular to the
    # parent cannot select a closer child merely by crossing a voxel boundary.
    anchors = np.stack([model.anchor for model in models])
    distances = np.linalg.norm(parent.tangent(query)[:, None, :] - parent.tangent(anchors)[None, :, :], axis=2)
    near = np.argmin(distances, axis=1)
    residual = np.empty(len(query))
    for i, model in enumerate(models):
        mask = near == i
        residual[mask] = model.residual(query[mask])
    return residual


def temporal_error(values, epochs):
    return float(np.median([np.median(values[epochs == e]) for e in np.unique(epochs)]))


def grouped_indices(keys):
    keys = np.ascontiguousarray(keys, dtype='<i8')
    packed = keys.view(KEY_DTYPE).ravel()
    order = np.argsort(packed, kind='stable')
    for ids in np.split(order, np.flatnonzero(packed[order[1:]] != packed[order[:-1]])+1):
        if len(ids):
            yield keys[ids[0]], ids


def support_mask(points, rows, cell_m):
    keys = np.ascontiguousarray(np.floor(points.astype('f8')/cell_m), dtype='<i8')
    return np.isin(keys.view(KEY_DTYPE).ravel(), rows.view(KEY_DTYPE).ravel())


def region_rows(xyz, regions, block_size=150000):
    """Join each block to all semantic cells once per distinct grid spacing.

    Only return indices are spooled. Sorting each region's hits into acquisition
    order preserves the behavior of the original independent boolean masks,
    including points belonging to several regions.
    """
    grids = {}
    for i, roi in enumerate(regions):
        side = float(roi['cells_m'])
        rows = np.ascontiguousarray(roi['cells_xyz'], dtype='<i8').reshape(-1,3)
        if not np.isfinite(side) or side <= 0 or len(set(roi['observations'])) < 2 or not len(rows):
            raise ValueError('El soporte de la región debe estar confirmado por varias observaciones.')
        grids.setdefault(side,[]).append((i,rows.view(KEY_DTYPE).ravel()))
    indices = []
    for side, memberships in grids.items():
        keys = np.unique(np.concatenate([rows for _,rows in memberships]))
        membership = [(i,np.unique(np.searchsorted(keys,rows))) for i,rows in memberships]
        cells = keys.view('<i8').reshape(-1,3)
        indices.append((side,keys,cells.min(0),cells.max(0),membership))
    with tempfile.TemporaryDirectory(prefix='atlas-semantic-index-') as temp:
        paths = [Path(temp)/f'{i}.i8' for i in range(len(regions))]
        for start in range(0,len(xyz),block_size):
            points = np.asarray(xyz[start:start+block_size],dtype='f8')
            for side,keys,lower,upper,membership in indices:
                cells = np.floor(points/side).astype('<i8')
                inside = np.flatnonzero(np.all((cells >= lower) & (cells <= upper),axis=1))
                if not len(inside):
                    continue
                query = np.ascontiguousarray(cells[inside]).view(KEY_DTYPE).ravel()
                cell_id = np.minimum(np.searchsorted(keys,query),len(keys)-1)
                hit = keys[cell_id] == query
                if not np.any(hit):
                    continue
                cell_id = cell_id[hit]
                by_cell = inside[hit][np.argsort(cell_id,kind='stable')]+start
                offsets = np.r_[0,np.cumsum(np.bincount(cell_id,minlength=len(keys)))]
                for i, members in membership:
                    counts = offsets[members+1]-offsets[members]
                    ends = np.cumsum(counts)
                    if not ends[-1]:
                        continue
                    # Gather just this region's runs rather than expanding a
                    # block into every possible point/region pair in memory.
                    take = np.repeat(offsets[members]-(ends-counts),counts)+np.arange(ends[-1])
                    rows = np.sort(by_cell[take])
                    with paths[i].open('ab') as file:
                        rows.astype('<i8',copy=False).tofile(file)
        for path in paths:
            yield np.memmap(path,dtype='<i8',mode='r') if path.exists() else np.empty(0,dtype='<i8')


def finest_coverage(lattice, epochs):
    keys = np.ascontiguousarray(lattice, dtype='<i8').view(KEY_DTYPE).ravel()
    _, ids, counts = np.unique(keys, return_inverse=True, return_counts=True)
    visits = np.unique(np.column_stack((ids.ravel(), epochs)), axis=0)
    train = np.bincount(visits[visits[:,1]%5 < 3,0], minlength=len(counts))
    select = np.bincount(visits[visits[:,1]%5 == 3,0], minlength=len(counts))
    return {'occupied_cells':len(counts), 'max_returns_per_cell':int(counts.max(initial=0)),
            'cells_with_required_epochs':int(np.count_nonzero((train >= 3) & (select >= 2)))}


def verify_crop(regions, crop_hash, requested_hash, crop_file):
    if not crop_hash or crop_hash == requested_hash:
        return
    original = crop_file.read_bytes()
    if hashlib.sha256(original).hexdigest() != crop_hash:
        raise ValueError('El plan de recorte original no coincide con el registro de extracción.')
    boxes = [(np.array(r['min_m']), np.array(r['max_m'])) for r in json.loads(original)['regions']]
    for roi in regions:
        side = roi['cells_m']
        lo = np.asarray(roi['cells_xyz'],dtype='f8')*side
        hi = lo+side
        covered = np.zeros(len(lo),dtype=bool)
        for lower, upper in boxes:
            covered |= np.all((lo >= lower-1e-9) & (hi <= upper+1e-9), axis=1)
        if not covered.all():
            raise ValueError('Hay celdas fuera del recorte de retornos de la captura.')


def refine_region(points, epochs, origins):
    points = np.asarray(points, dtype='f8')
    lattice = np.floor(points/MIN_CELL_M).astype('i8')
    leaves = []
    attempts = Counter()
    accepted = Counter()
    reasons = Counter()
    audit = []

    def visit(indices, units):
        if units == 1:
            return False
        # At most 5 splits starting at 40 mm, restricted to observed octants.
        parent_width = units * MIN_CELL_M
        child_units = units // 2
        width = child_units * MIN_CELL_M
        attempts[width] += 1
        ep = epochs[indices]
        train = ep%5 < 3
        select = ep%5 == 3
        test = ep%5 == 4
        parent = fit(points[indices[train]], ep[train], origins, parent_width)
        if parent is None:
            reasons['insufficient_training'] += 1
            return False
        if sum(select) < 16 or len(np.unique(ep[select])) < 2:
            reasons['insufficient_validation'] += 1
            return False
        # Model resolution must be supported by sample scatter within child voxels.
        branches = []
        covered = np.zeros(len(ep), dtype=bool)
        for child_key, local in grouped_indices(lattice[indices]//child_units):
            train_ids = indices[local[train[local]]]
            model = fit(points[train_ids], epochs[train_ids], origins, width)
            if model is None:
                continue
            val_ids = indices[local[select[local]]]
            if len(val_ids) < 4 or len(np.unique(epochs[val_ids])) < 2:
                continue
            if np.quantile(model.residual(points[val_ids]), .75) > width*.20:
                continue
            branches.append((child_key, local, model, train_ids[model.rep_index]))
            covered[local] = True
        if len(branches) < 2 or covered[select].mean() < .80:
            reasons['insufficient_child_support'] += 1
            return False
        # Test every reserved selection return in the parent, including unsupported octants.
        selection = points[indices[select]]
        models = [item[2] for item in branches]
        old = temporal_error(parent.residual(selection), ep[select])
        new = temporal_error(project_children(parent, models, selection), ep[select])
        if old-new < max(.10*old, .035*width):
            reasons['no_reproducible_relief'] += 1
            return False
        accepted[width] += 1
        if test.any():
            q = points[indices[test]]
            audit.append((width, len(q), temporal_error(parent.residual(q), ep[test]),
                          temporal_error(project_children(parent, models, q), ep[test])))
        for child_key, local, model, rep in branches:
            if not visit(indices[local], child_units):
                leaves.append((child_key, width, points[rep], len(local), len(np.unique(ep[local]))))
        return True

    for _, indices in grouped_indices(lattice//ROOT_UNITS):
        visit(indices, ROOT_UNITS)
    def counts(counter):
        return {f'{k:.5f}': int(v) for k,v in sorted(counter.items(), reverse=True)}
    by_width = {}
    for width in accepted:
        rows = np.array([r[1:] for r in audit if r[0] == width])
        if len(rows):
            by_width[f'{width:.5f}'] = {'parents':len(rows),'returns':int(rows[:,0].sum()),
                     'median_parent_error_m':float(np.median(rows[:,1])),
                     'median_children_error_m':float(np.median(rows[:,2]))}
    return leaves, dict(inside_raw_returns=len(points), finest_lattice_coverage=finest_coverage(lattice,epochs),
                        attempted_splits_by_child_m=counts(attempts),
                        accepted_splits_by_child_m=counts(accepted), rejections=dict(reasons),
                        audit_by_child_m=by_width, leaf_count=len(leaves),
                        finest_observed_leaf_m=min((row[1] for row in leaves), default=None))


def build(regions_file, raw_dir, destination):
    if destination.exists():
        raise FileExistsError(destination)
    plan = regions_file.read_bytes()
    requested_hash = hashlib.sha256(plan).hexdigest()
    data = json.loads(plan)
    regions = data['regions']
    session = data['session']
    if data['frame'] != 'SLAM_Z_UP':
        raise ValueError('Se requiere el marco SLAM_Z_UP.')
    # No confirmed ROI gives an empty overlay without replaying the raw recording.
    provenance = {}
    if regions:
        provenance = json.loads((raw_dir/'resumen.json').read_text())
        if provenance['stride'] != 1 or provenance.get('sesion_captura') != session:
            raise ValueError('Se requieren retornos sin decimación de la misma captura.')
        if data.get('session_id') and data['session_id'] != provenance.get('session'):
            raise ValueError('El identificador de la captura difiere del plan YOLO.')
        verify_crop(regions,provenance.get('regions_sha256'),requested_hash,raw_dir/'regiones-extraccion.json')
        xyz, epochs, origins = [np.load(raw_dir/n, mmap_mode='r') for n in ('xyz.npy','epoch.npy','origins.npy')]
        if len(xyz) != len(epochs) or (len(epochs) and (epochs.min()<0 or epochs.max()>=len(origins))):
            raise ValueError('Épocas de retornos incompatibles con la trayectoria.')
    layers, reports = [], []
    low, high, held_xyz, held_epoch, held_leaf = [], [], [], [], []
    for index, ids in enumerate(region_rows(xyz,regions) if regions else ()):
        roi = regions[index]
        side = float(roi['cells_m'])
        local_xyz = np.asarray(xyz[ids], dtype='f8')
        local_epoch = epochs[ids]
        leaves, stats = refine_region(local_xyz, local_epoch, origins)
        # Retain disjoint acquisition times for testing a future local mesh
        # patch against the actual triangles. The point count is restricted
        # to the final supported leaves and the semantic cell containing it.
        by_width = {}
        for i, (key, width, point, _, _) in enumerate(leaves, start=len(layers)):
            semantic_lo = np.floor(point/side)*side
            lower = np.maximum(key*width,semantic_lo)
            upper = np.minimum((key+1)*width,semantic_lo+side)
            by_width.setdefault(width,{})[tuple(key)] = (i, lower, upper)
            low.append(lower)
            high.append(upper)
        reserved = np.flatnonzero(local_epoch%5 >= 3)
        for width, lookup in by_width.items():
            for key, rows in grouped_indices(np.floor(local_xyz[reserved]/width)):
                item = lookup.get(tuple(key))
                if item is None:
                    continue
                leaf_index, lower, upper = item
                sel = reserved[rows]
                sel = sel[np.all((local_xyz[sel] >= lower) & (local_xyz[sel] < upper),axis=1)]
                held_xyz.extend(local_xyz[sel])
                held_epoch.extend(local_epoch[sel])
                held_leaf.extend([leaf_index]*len(sel))
        layers.extend((index,*leaf) for leaf in leaves)
        reports.append({'id':roi['id'],'class_name':roi['class_name'],**stats})
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        result=Path(tmp)/'detalle'
        result.mkdir()
        rep=np.array([t[3] for t in layers],dtype='<f8').reshape(-1,3)
        sizes=np.array([t[2] for t in layers],dtype='<f8')
        np.savez_compressed(result/'detalle.npz',xyz=rep,cell_m=sizes,
             ijk=np.array([t[1] for t in layers],dtype='i8').reshape(-1,3),
             region=np.array([t[0] for t in layers],dtype='i4'),
             support_min=np.asarray(low,dtype='<f8').reshape(-1,3), support_max=np.asarray(high,dtype='<f8').reshape(-1,3),
             held_xyz=np.asarray(held_xyz,dtype='<f8').reshape(-1,3),held_epoch=np.asarray(held_epoch,dtype='i4'),
             held_leaf=np.asarray(held_leaf,dtype='i4'),
             return_count=np.array([t[4] for t in layers],dtype='i4'),
             epoch_count=np.array([t[5] for t in layers],dtype='i4'))
        with (result/'detalle.ply').open('w') as f:
            f.write(f'ply\nformat ascii 1.0\ncomment ATLAS measured semantic overlay metres Z up\nelement vertex {len(rep)}\n')
            f.write('property double x\nproperty double y\nproperty double z\nproperty double cell_size_m\nend_header\n')
            np.savetxt(f, np.column_stack([rep,sizes]), fmt='%.9f')
        report = {'session':session, 'root_cell_m':ROOT_UNITS*MIN_CELL_M, 'min_allowed_m':MIN_CELL_M,
                  'lattice_origin_m':[0,0,0], 'fit_mod_5':[0,1,2], 'selection_mod_5':[3], 'audit_mod_5':[4],
                  'output':'One observed training return per supported final voxel, local overlay in SLAM Z-up.',
                  'region_count':len(regions),'points':len(rep),'regions':reports,
                  'raw_sha256':provenance.get('raw_sha256'),
                  'raw_crop_sha256':provenance.get('regions_sha256'),
                  'regions_sha256':requested_hash}
        (result/'metricas.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        if destination.exists():
            raise FileExistsError(destination)
        result.rename(destination)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('regiones_json',type=Path)
    parser.add_argument('retornos_locales',type=Path)
    parser.add_argument('destino',type=Path)
    args=parser.parse_args()
    print(json.dumps(build(args.regiones_json,args.retornos_locales,args.destino),indent=2),flush=True)
