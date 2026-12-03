"""Fit and independently screen a local photographic material on an existing adaptive surface."""
import argparse
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

from .compare_adaptive_views import Cameras, Route, ROT, cv2, frame_rays, o3d, project
from .check_photo_patch_views import frame_score, select_policy
from .pack_photo_sectors import write_glb


def camera_sets(camera, scene, target, excluded):
    # Rank by geometric overlap, then spread viewpoints with spatial farthest-point sampling.
    seqs = np.array([s for s in sorted(camera.poses) if s not in excluded])
    matrices = np.stack([camera.poses[s] for s in seqs])
    delta = target - matrices[:, :3, 3]
    optical = np.einsum('ni,nij->nj', delta, matrices[:, :3, :3])
    distance = np.linalg.norm(delta, axis=1)
    k, w, h = camera.calibration(seqs[0])
    front = -optical[:, 2]
    uv = np.stack((k[0, 0]*optical[:, 0], -k[1, 1]*optical[:, 1]), axis=1) / np.maximum(front[:, None], .01) + k[:2, 2]
    margin = np.minimum(uv / (w,h), 1-uv/(w,h)).min(1)
    ix = np.flatnonzero((front > .45) & (distance < 7) & (margin > .10))
    center = matrices[ix, :3, 3]
    rays = np.column_stack((np.einsum("nj,jk->nk",center,ROT), np.einsum("nj,jk->nk",target-center,ROT))).astype('f4')
    hits = scene.cast_rays(o3d.core.Tensor(rays), nthreads=2)['t_hit'].numpy()
    ix = ix[abs(hits-1) * distance[ix] < .08]
    if len(ix) < 10:
        raise ValueError('Insufficient independently visible photographs')
    ix = ix[distance[ix] <= min(7., np.percentile(distance[ix], 30)*1.9)]
    rating = (.5 + margin[ix]) / np.sqrt(distance[ix])
    selected = [int(np.argmax(rating))]
    pos = matrices[ix, :3, 3]
    for _ in range(min(27,len(ix)-1)):
        separation = np.linalg.norm(pos[:, None]-pos[selected], axis=2).min(1)
        q = int(np.argmax(separation * rating))
        if separation[q] < .065:
            break
        selected.append(q)
    ordered = [int(s) for s in seqs[ix[selected]]]
    if len(ordered) < 10:
        raise ValueError('Insufficient distinct camera positions')
    # One sequence per position. Split before looking at the photographs.
    return ordered[::3] + ordered[2::3], ordered[1::3]


def as_glb_rays(ray):
    return np.einsum('...ij,jk->...ik',ray.reshape(*ray.shape[:-1],2,3),ROT).astype('f4').reshape(ray.shape)


def remap(image, uv):
    return cv2.remap(image,uv.astype('f4'),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)


def project_card(camera, scene, seq, xyz):
    k, w, h = camera.calibration(seq)
    m = camera.poses[seq]
    flat = xyz.reshape(-1,3)
    uv, z = project(flat,m,k)
    rays = np.column_stack((np.broadcast_to(np.einsum("j,jk->k",m[:3,3],ROT),flat.shape),np.einsum("nj,jk->nk",flat-m[:3,3],ROT))).astype('f4')
    hit = scene.cast_rays(o3d.core.Tensor(rays),nthreads=3)['t_hit'].numpy()
    seen = (z>.2) & ((uv >= 1) & (uv < [w-2,h-2])).all(1)
    seen &= abs(hit-1)*np.linalg.norm(flat-m[:3,3], axis=1)<.045
    return remap(camera.photo(seq),uv.reshape(*xyz.shape[:2],2)), seen.reshape(xyz.shape[:2])


def gray(image):
    return cv2.cvtColor(image,cv2.COLOR_RGB2GRAY)


def blur(image, sigma):
    return cv2.GaussianBlur(image.astype('f4'),(0,0),sigma)


def propose(session, adaptive, provenance, out):
    plan = json.loads((adaptive/'vistas.json').read_text())
    if plan['session'] != session.name:
        raise ValueError('Survey mismatch')
    blocked = {v['seq'] for group in ('photographs','route_full_frame_checks') for v in plan[group]}
    blocked.update(json.loads(provenance.read_text())['excluded_source_frames'])
    reserved = {int(v['seq']) for group in ('photographs','route_full_frame_checks') for v in plan[group]}
    # Keep immediate temporal neighbours of final photos outside fit and confirmation.
    for f in reserved:
        blocked.update(range(f-1,f+2))
    route = Route(adaptive/'recorrido.glb')
    camera = Cameras(session,adaptive)
    target = np.array(plan['target_map_m'])
    train,check = camera_sets(camera,route.scene,target,blocked)
    anchor = train[0]
    k,w,h = camera.calibration(anchor)
    m = camera.poses[anchor]
    uv,z = project(target[None],m,k)
    width = int(np.clip(k[0,0]*1.25/z[0],400,850))
    height = int(np.clip(k[1,1]*1.2/z[0],400,750))
    x,y = np.clip(np.rint(uv[0]-[width/2,height/2]).astype(int),(0,0),(w-width,h-height))
    yy,xx = np.mgrid[:height,:width]
    grid = np.stack((xx,yy), axis=2).astype('f4')
    rays = frame_rays((grid+[x,y]).reshape(-1,2),m,k).reshape(height,width,6)
    hit = route.scene.cast_rays(o3d.core.Tensor(as_glb_rays(rays)),nthreads=3)
    dep = hit['t_hit'].numpy()
    xyz = rays[:,:,:3]+rays[:,:,3:]*np.where(np.isfinite(dep),dep,0)[:,:,None]
    mask = np.isfinite(dep) & (np.linalg.norm(xyz-target,axis=2)<1.25)
    anchor_rgb = camera.photo(anchor)[y:y+height,x:x+width].copy()
    ref = gray(anchor_rgb)
    warped = []
    flows = []
    used = []
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    dis.setFinestScale(1)
    for seq in train:
        if seq == anchor:
            rgb, visible = anchor_rgb, mask
            flow = np.zeros_like(grid)
        else:
            rgb, visible = project_card(camera,route.scene,seq,xyz)
            visible &= mask
            if visible.sum() < mask.sum()*.25:
                continue
            # Support both displacement directions; only consistent features vote.
            to = gray(rgb)
            to[~visible] = ref[~visible]
            flow = dis.calc(ref,to,None)
            reverse = dis.calc(to,ref,None)
            consistent = np.linalg.norm(flow+remap(reverse,grid+flow),axis=2)<1.8
            consistent &= np.linalg.norm(flow,axis=2)<40
            visible &= consistent
        warped.append((rgb,visible))
        flows.append(np.where(visible[:,:,None],flow,np.nan))
        used.append(seq)
    if len(used) < 4:
        raise ValueError('Insufficient angular support for local alignment')
    # Same surface point under different camera poses: align a single donor's fine
    # detail to the median position instead of averaging unregistered edges.
    fields = np.stack(flows)
    fields[0,~mask] = 0
    flow = np.nanmedian(fields,axis=0)
    weights = np.zeros(grid.shape[:2],'f4')
    total = np.zeros_like(anchor_rgb,'f4')
    for (image,ok), field in zip(warped,flows):
        uv = grid + np.nan_to_num(field) - flow
        weight = remap(ok.astype('f4'),uv) * np.isfinite(field[:,:,0])
        total += remap(image,uv).astype('f4')*weight[:,:,None]
        weights += weight
    fine = remap(anchor_rgb,grid-flow).astype('f4')
    multiview = np.where(weights[:,:,None]>1,total/np.maximum(weights[:,:,None],1),fine)
    texture = np.clip(fine + blur(multiview-fine,4),0,255).astype('u1')
    # Keep unsupported locations tied to a real photographed sample.
    texture[weights<2] = anchor_rgb[weights<2]
    out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'material.npz',texture=texture,mask=mask,origin=np.array([x,y]))
    config = dict(session=session.name,anchor=anchor,target=target.tolist(),used=used,confirmation=check,
                  final_reserved=sorted(reserved),crop_xywh=[int(x),int(y),width,height],
                  median_shift_pixels=float(np.median(np.linalg.norm(flow,axis=2)[mask])),
                  p90_shift_pixels=float(np.percentile(np.linalg.norm(flow,axis=2)[mask],90)))
    (out/'material.json').write_text(json.dumps(config,indent=2))
    print(json.dumps(config),flush=True)


def validate(session, adaptive, native, work):
    config = json.loads((work/'material.json').read_text())
    camera = Cameras(session,adaptive)
    model = Route(native)
    seq = config['anchor']
    pose = camera.poses[seq]
    k,w,h = camera.calibration(seq)
    x,y,width,height = config['crop_xywh']
    with np.load(work/'material.npz') as data:
        tex = data['texture']
        mask = data['mask']
    target = np.array(config['target'])
    selected = []
    total_area = 0.
    parts = []
    for name,pos,uv,faces,jpeg in model.parts:
        world = np.einsum("nj,kj->nk",pos,ROT)
        keep = np.ones(len(faces),bool)
        if name.startswith(('sector-','reserva-sector-')):
            near = np.flatnonzero(np.linalg.norm(world[faces].mean(1)-target,axis=1)<1.15)
            if len(near):
                corners = world[faces[near]]
                center = corners.mean(1)
                probes = np.concatenate((corners,center[:,None,:]),axis=1)
                flat = probes.reshape(-1,3)
                projected,z = project(flat,pose,k)
                projected -= [x,y]
                inside = ((projected >= 12) & (projected < [width-12,height-12])).all(1) & (z>.15)
                pixel = np.clip(np.rint(projected).astype(int),[0,0],[width-1,height-1])
                inside &= mask[pixel[:,1],pixel[:,0]]
                rays = np.column_stack((np.broadcast_to(np.einsum("j,jk->k",pose[:3,3],ROT),flat.shape),np.einsum("nj,jk->nk",flat-pose[:3,3],ROT))).astype('f4')
                t = model.scene.cast_rays(o3d.core.Tensor(rays),nthreads=2)['t_hit'].numpy()
                inside &= abs(t-1)*np.linalg.norm(flat-pose[:3,3],axis=1)<.035
                accepted = inside.reshape(-1,4).all(1)
                indexes = near[accepted]
                keep[indexes] = False
                selected.extend(pos[faces[indexes]])
                corners = corners[accepted]
                total_area += float(np.linalg.norm(np.cross(corners[:,1]-corners[:,0],corners[:,2]-corners[:,0]),axis=1).sum()*.5)
        if keep.any():
            parts.append((name,pos,uv,faces[keep],model.view(jpeg)))
    if not len(selected):
        raise ValueError('No visible original faces inside the photographic chart')
    positions, inv = np.unique(np.asarray(selected).reshape(-1,3),axis=0,return_inverse=True)
    world = np.einsum("nj,kj->nk",positions,ROT)
    uv = ((project(world,pose,k)[0]-[x,y]+.5)/[width,height]).astype('<f4')
    faces = inv.reshape(-1,3).astype('<u4')
    # Blend the colour at the actual outer boundary against the very same native mesh.
    yy,xx = np.mgrid[:height,:width]
    grid = np.dstack((xx+x,yy+y)).astype('f4')
    hit = model.scene.cast_rays(o3d.core.Tensor(as_glb_rays(frame_rays(grid.reshape(-1,2),pose,k).reshape(height,width,6))),nthreads=3)
    native_rgb,_ = model.render_hits(hit)
    footprint = np.zeros((height,width),'u1')
    pixel = np.rint(uv*[width,height]-.5).astype('i4')
    for polygon in pixel[faces]:
        cv2.fillConvexPoly(footprint,polygon,1)
    alpha = np.clip((distance_transform_edt(footprint)-1)/24,0,1)[:,:,None]
    blended = np.rint(native_rgb*(1-alpha)+tex*alpha).astype('u1')
    stream = io.BytesIO()
    Image.fromarray(blended).save(stream,'JPEG',quality=97,subsampling=0)
    component = len(parts)
    parts.append(('registro-local-canonico',positions,uv,faces,stream.getvalue()))
    dest = work/'variante.glb'
    write_glb(parts,dest)
    after = Route(dest)
    rows = []
    for s in config['confirmation']:
        score = frame_score((model,after),component,world,camera,s)
        if score is not None:
            rows.append(score[0])
    approved, summary = select_policy(rows)
    result = dict(session=session.name,area_m2=total_area,faces=len(selected),accepted=bool(approved),
                  metrics=summary,rows=rows,training=config['used'],confirmation=config['confirmation'],
                  untouched_final_photos=config['final_reserved'])
    (work/'seleccion.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='rows'}),flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step',choices=['propose','validate'])
    for name in ('session','adaptive','input','work'):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    if args.step == 'propose':
        propose(args.session,args.adaptive,args.input,args.work)
    else:
        validate(args.session,args.adaptive,args.input,args.work)
