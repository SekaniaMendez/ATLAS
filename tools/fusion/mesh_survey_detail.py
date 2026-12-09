"""Insert held-return-validated LiDAR detail into the photographed ATLAS surface."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np
from shapely.geometry import Polygon

from ..structure.planar_support import triangulate_polygon
from .export_adaptive_route import Route, base_arrays, export
from ..refinement.adaptive_route_surface import T, scene_for


IDENTITY = np.eye(3)


def closest(scene, points):
    result = scene.compute_closest_points(T(np.ascontiguousarray(points, dtype='f4')), nthreads=4)
    uv = result['primitive_uvs'].numpy().astype('f8')
    return (result['primitive_ids'].numpy(), result['points'].numpy(),
            np.column_stack((1-uv.sum(axis=1), uv)))


def local_patch(tri, outer_bary, bary, rep, low, high):
    """Construct a compact linear hat over the original face in its own UV domain."""
    q = bary @ tri
    outer = outer_bary @ tri
    # Clip in barycentric space so sloped faces and anisotropic bounds use the
    # entire measured footprint. Every cut retains the polygon winding.
    inner = outer_bary.copy()
    for axis in range(3):
        for bound, sign in ((low[axis],1), (high[axis],-1)):
            distance = ((inner @ tri[:,axis])-bound)*sign
            clipped = []
            for j, current in enumerate(inner):
                a, b = distance[j-1], distance[j]
                if (a < 0 < b) or (b < 0 < a):
                    clipped.append(inner[j-1]+(current-inner[j-1])*(a/(a-b)))
                if b >= 0:
                    clipped.append(current)
            if len(clipped) < 3:
                return None
            inner = np.asarray(clipped)
    inner = bary+.94*(inner-bary)
    ring = inner @ tri
    diff = np.roll(ring,-1,axis=0)-ring
    inradius = np.min(np.linalg.norm(np.cross(diff,q-ring),axis=1)/np.maximum(np.linalg.norm(diff,axis=1),1e-12))
    if inradius < 2e-5 or np.linalg.norm(rep-q) > 2*inradius:
        return None
    # A constrained triangulation preserves the old face edges and puts no
    # lifted vertex in the flat annulus. Its parameterization is barycentric.
    annulus = Polygon(outer_bary[:,1:], holes=[inner[:,1:]])
    if not annulus.is_valid:
        return None
    coords, flat, _ = triangulate_polygon(annulus)
    if not len(flat):
        return None
    weights = np.vstack((outer_bary,inner,bary))
    lookup = {tuple(w[1:]):i for i,w in enumerate(weights)}
    flat = np.array([lookup[tuple(c[:2])] for c in coords], dtype=int)[flat]
    ring_ids = np.arange(3,3+len(ring))
    hats = np.column_stack((ring_ids,np.roll(ring_ids,-1),np.full(len(ring),len(weights)-1)))
    triangles = np.vstack((flat,hats))
    # glTF stores float32. Collapse or inversion after rounding disqualifies
    # this leaf while still allowing the other regions to be exported.
    charts = weights[triangles,1:].astype('f4').astype('f8')
    u, v = charts[:,1]-charts[:,0], charts[:,2]-charts[:,0]
    area = u[:,0]*v[:,1]-u[:,1]*v[:,0]
    vertices = np.vstack((outer,ring,rep))
    xyz = vertices[triangles].astype('f4').astype('f8')
    if np.any(area <= 0) or np.any(np.linalg.norm(np.cross(xyz[:,1]-xyz[:,0],xyz[:,2]-xyz[:,0]),axis=1) <= 1e-13):
        return None
    return vertices, weights, triangles, len(flat)


def epoch_gain(old, new, epochs):
    unique, counts = np.unique(epochs,return_counts=True)
    if not len(unique):
        return {'returns':0,'epochs':0}
    def balanced(values):
        return float(np.mean([np.mean(values[epochs == t]) for t in unique]))*1000
    return {'returns':int(counts.sum()),'epochs':len(unique),'base_mean_mm':balanced(old),
            'candidate_mean_mm':balanced(new),'gain_mm':balanced(old-new),
            'improved_gt_0_05mm':int(np.count_nonzero(old-new > .00005)),
            'worsened_gt_0_05mm':int(np.count_nonzero(new-old > .00005))}


def evaluate(vertices, triangles, held, epochs, original_distance, width):
    if len(held):
        scene = scene_for(vertices,triangles)
        _, foot, _ = closest(scene,held)
        candidate_distance = np.linalg.norm(held-foot,axis=1)
    else:
        candidate_distance = np.empty(0)
    sel = epochs%5 == 3
    val = epochs%5 == 4
    selection = epoch_gain(original_distance[sel], candidate_distance[sel], epochs[sel])
    confirmation = epoch_gain(original_distance[val], candidate_distance[val], epochs[val])
    result = {'selection':selection,'confirmation':confirmation}
    if selection['epochs'] < 2 or selection['returns'] < 4 or confirmation['returns'] < 2:
        return 'insufficient_held_returns', result
    # Compare against the photographed GLB itself, weighting acquisition times equally.
    if (selection['gain_mm'] < max(.05,3*width,.05*selection['base_mean_mm'])
            or selection['improved_gt_0_05mm'] < 2):
        return 'selection_did_not_improve_mesh', result
    if confirmation['gain_mm'] < .02:
        return 'confirmation_did_not_improve_mesh', result
    return 'accepted', result


def integrate(p, f, layer):
    reps = layer['xyz']
    if not len(reps):
        return None, [], {}
    required = {'support_min','support_max','held_xyz','held_leaf','held_epoch'}
    if not required.issubset(layer):
        return None, [{'leaf':i,'status':'missing_validation_evidence'} for i in range(len(reps))], {}
    scene = scene_for(p,f)
    faces, _, barys = closest(scene,reps)
    held, epochs = layer['held_xyz'],layer['held_epoch']
    if len(held):
        held_faces, feet, _ = closest(scene,held)
        distances = np.linalg.norm(held-feet,axis=1)
    else:
        held_faces, distances = np.empty(0,dtype=int), np.empty(0)
    changed, extra, decisions = {}, [], []
    for i, (face, rep, bary) in enumerate(zip(faces, reps, barys)):
        tri = p[f[face]].astype('f8')
        q = bary @ tri
        width = layer['cell_m'][i]
        low, high = layer['support_min'][i],layer['support_max'][i]
        distance = np.linalg.norm(rep-q)
        log = {'leaf':i, 'face':int(face),'cell_m':float(width),'offset_mm':1000*float(distance)}
        decisions.append(log)
        if (np.any(bary <= 1e-5) or distance > width*.5 or distance < .00005
                or not np.all((np.minimum(rep,q) > low) & (np.maximum(rep,q) < high))):
            log['status'] = 'edge_offset_or_projection_outside_support'
            continue
        pieces = changed.get(face, [(f[face], IDENTITY, True)])
        # Find a still-coplanar triangle that can contain the entire new patch.
        # The annulus of any earlier patch remains coplanar.
        loc = next((j for j, (_, basis, flat) in enumerate(pieces)
                    if flat and np.min(np.linalg.solve(basis.T,bary)) > 1e-5), None)
        if loc is None:
            log['status'] = 'overlapping_or_edge_patch'
            continue
        outer_ids, outer_bary, _ = pieces[loc]
        candidate = local_patch(tri,outer_bary,bary,rep,low,high)
        if candidate is None:
            log['status'] = 'insufficient_width_for_offset'
            continue
        vertices, weights, triangles, flat_count = candidate
        # Where previous patches exist, only compare returns whose nearest point
        # lies in this still-flat subtriangle. A neighboring face cannot vote.
        relevant = (layer['held_leaf'] == i) & (held_faces == face)
        rows = np.flatnonzero(relevant)
        if loc != 0 or face in changed:
            sub = scene_for(vertices[:3],np.array([[0,1,2]]))
            if len(rows):
                _, _, local_bary = closest(sub,held[rows])
                rows = rows[local_bary.min(axis=1) > 1e-5]
        status, metrics = evaluate(vertices,triangles,held[rows],epochs[rows],distances[rows],width)
        log.update(status=status, **metrics)
        if status != 'accepted':
            continue
        k = len(p)+len(extra)
        extra.extend(vertices[3:])
        indices = np.r_[outer_ids, np.arange(k,k+len(vertices)-3)]
        children = [(indices[ids], weights[ids], j < flat_count) for j, ids in enumerate(triangles)]
        changed[face] = pieces[:loc]+children+pieces[loc+1:]
    if not extra:
        return None, decisions, {}
    keep = np.ones(len(f),dtype=bool)
    keep[list(changed)] = False
    parents = [np.flatnonzero(keep)]
    faces = [f[keep]]
    barys = [np.broadcast_to(IDENTITY,(keep.sum(),3,3))]
    for face, pieces in changed.items():
        parents.append(np.full(len(pieces),face))
        faces.append(np.stack([row[0] for row in pieces]))
        barys.append(np.stack([row[1] for row in pieces]))
    geometry = {'p':np.vstack((p,extra)).astype('f4'),'f':np.vstack(faces).astype('i4'),
                'parent':np.concatenate(parents).astype('i4'),'bary':np.concatenate(barys).astype('f4')}
    # Re-evaluate every retained return, including points on adjacent facets,
    # against the entire frozen surface and all accepted patches together.
    _, final_feet, _ = closest(scene_for(geometry['p'],geometry['f']),held)
    final = np.linalg.norm(held-final_feet,axis=1)
    total = {}
    for group, residue in (('selection',3),('confirmation',4)):
        rows = epochs%5 == residue
        total[group] = epoch_gain(distances[rows],final[rows],epochs[rows])
    return geometry, decisions, total


def run(base_glb, capa_dir, out_glb):
    base_glb, capa_dir, out_glb = map(Path,(base_glb,capa_dir,out_glb))
    out_report = out_glb.with_suffix('.json')
    if out_glb.exists() or out_report.exists():
        raise FileExistsError(f'Existing output: {out_glb} / {out_report}')
    with np.load(capa_dir/'detalle.npz',allow_pickle=False) as layer:
        # Empty object masks avoid loading the large geometry or the source JPEGs.
        if len(layer['xyz']):
            route = Route(base_glb)
            p, f = base_arrays(route)
            mapping, decisions, total = integrate(p,f,dict(layer))
        else:
            mapping, decisions, total = None, [], {}
    accepted = sum(row['status'] == 'accepted' for row in decisions)
    source = base_glb.resolve()
    parent = out_glb.parent.resolve()
    # A temporary delivery directory may be renamed after this function returns.
    base_ref = str(source.relative_to(parent)) if source.is_relative_to(parent) else str(source)
    with source.open('rb') as source_file:
        base_digest = hashlib.file_digest(source_file,'sha256').hexdigest()
    report = {'base':base_ref,'base_sha256':base_digest,'base_bytes':source.stat().st_size,
              'layer':os.path.relpath(capa_dir.resolve(),parent),'accepted':accepted,
              'candidates':len(decisions),'byte_identical_to_base':mapping is None,
              'held_return_distances_full_mesh':total,'leaves':decisions}
    out_glb.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out_glb.parent) as temp:
        folder = Path(temp)
        glb = folder/'result.glb'
        if mapping is None:
            try:
                os.link(base_glb,glb)
            except OSError:
                shutil.copyfile(base_glb,glb)
        else:
            np.savez(folder/'mapping.npz',**mapping)
            export(route,folder/'mapping.npz',glb)
        metadata = folder/'report.json'
        metadata.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        os.link(metadata,out_report)
        try:
            os.link(glb,out_glb)
        except Exception:
            out_report.unlink()
            raise
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base_glb',type=Path)
    parser.add_argument('capa_dir',type=Path)
    parser.add_argument('out_glb',type=Path)
    args = parser.parse_args()
    print(json.dumps(run(args.base_glb,args.capa_dir,args.out_glb),indent=2))
