"""Render aligned views of two ATLAS meshes and compare them with unused source photos."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree

if __package__:
    from .check_photo_patch_views import Cameras, GLB_TO_MAP, Route, cv2, frame_rays, o3d, project, patch_source_frames
else:
    from check_photo_patch_views import Cameras, GLB_TO_MAP, Route, cv2, frame_rays, o3d, project, patch_source_frames


VIEW_WIDTH, VIEW_HEIGHT = 480, 320
SIZE = (VIEW_WIDTH, VIEW_HEIGHT)
ROT = GLB_TO_MAP[:3, :3]


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


def choose_views(rows, positions, target):
    """Choose a near camera then two directions spread across the same surface."""
    directions = unit(positions[rows] - target)
    distances = np.linalg.norm(positions[rows] - target, axis=1)
    first = np.argmin(abs(distances - np.quantile(distances, .3)))
    selected = [first]
    while len(selected) < min(len(rows), 3):
        dots = np.einsum('ij,kj->ik', directions, directions[selected])
        angles = np.arccos(np.clip(dots, -1, 1)).min(axis=1)
        angles[selected] = -np.inf
        selected.append(int(np.argmax(angles)))
    return rows[selected], directions[selected]


def intersect(model, origin, target):
    ray = np.column_stack((origin @ ROT, (target - origin) @ ROT)).astype('f4')
    return model.scene.cast_rays(o3d.core.Tensor(ray), nthreads=2)['t_hit'].numpy()


def select_target(camera, reserved, model, xyz, movement):
    seqs = np.array(sorted(set(camera.poses) - reserved))
    if not len(seqs):
        raise ValueError('Se necesitan cámaras distintas de las usadas para las texturas.')
    # Spread visibility probes along long trajectories; use each camera in short ones.
    seqs = seqs[::max(1, len(seqs)//1600)]
    poses = np.stack([camera.poses[s] for s in seqs])
    pos = poses[:, :3, 3]
    has_accepted = len(xyz) > 0
    if not has_accepted:
        # If geometry was kept intact select a measured surface in a typical route view.
        for index in np.argsort(abs(np.arange(len(seqs)) - len(seqs)/2)):
            endpoint = pos[index] - poses[index, :3, 2]
            depth = intersect(model, pos[index:index+1], endpoint)[0]
            if np.isfinite(depth) and .4 <= depth <= 12:
                xyz = (pos[index] - depth*poses[index, :3, 2])[None]
                movement = np.zeros(1)
                break
        else:
            raise ValueError('Ninguna cámara reservada observa geometría de referencia.')
    tree = cKDTree(xyz)
    keys, ids = np.unique(np.floor(xyz/.32).astype(int), axis=0, return_inverse=True)
    ids = ids.ravel()
    by_cell = np.bincount(ids, weights=np.minimum(movement, .05))
    candidates = np.argsort(-by_cell, kind='stable')[:80]
    intr, width, height = camera.calibration(seqs[0])
    best = None
    for cell in candidates:
        members = np.flatnonzero(ids == cell)
        center = np.average(xyz[members], weights=movement[members]+1e-4, axis=0)
        target = xyz[members[np.argmin(np.linalg.norm(xyz[members] - center, axis=1))]]
        optical = np.einsum('ni,nij->nj', target-pos, poses[:, :3, :3])
        depth = -optical[:,2]
        dist = np.linalg.norm(target-pos, axis=1)
        ix = np.flatnonzero((depth>.35) & (dist<12) &
                             (abs(optical[:,0])*intr[0,0] < .42*width*depth) &
                             (abs(optical[:,1])*intr[1,1] < .42*height*depth))
        if not len(ix):
            continue
        hit = intersect(model, pos[ix], target)
        ix = ix[abs(hit-1)*dist[ix] < .075]
        if not len(ix):
            continue
        near = dist[ix].min()
        ix = ix[dist[ix] < min(9., 2.2*near+1.2)]
        if not len(ix):
            continue
        selected, directions = choose_views(ix, pos, target)
        span = float(np.degrees(np.arccos(np.clip(directions @ directions.T, -1, 1))).max())
        support = tree.query_ball_point(target, .38)
        strength = np.minimum(movement[support],.05).sum()
        score = (1+min(55.,span)/55)*min(1., len(ix)/3)*(strength+1e-7)/max(near, 1.)**.7
        if best is None or score > best[0]:
            best = score, target, seqs[selected], len(support) if has_accepted else 0, span
    if best is None:
        raise ValueError('No se encontró una zona de las celdas aceptadas visible desde una cámara reservada.')
    return best[1:]


def photograph_grid(seq, target, camera, width_m):
    pose = camera.poses[seq]
    k,w,h = camera.calibration(seq)
    uv, depth = project(target[None], pose, k)
    # The saved phone image is rotated clockwise to display it upright.
    center = np.array([h-1-uv[0,1], uv[0,0]])
    crop_width = np.clip(k[1,1]*width_m/depth[0], 140, min(h,w*VIEW_WIDTH/VIEW_HEIGHT)*.94)
    step = crop_width/VIEW_WIDTH
    half = .5*step*np.array(SIZE)
    center = np.clip(center, half, np.array([h,w])-1-half)
    y,x = np.mgrid[:VIEW_HEIGHT,:VIEW_WIDTH]
    px = center[0] + (x+.5-VIEW_WIDTH/2)*step
    py = center[1] + (y+.5-VIEW_HEIGHT/2)*step
    grid = np.stack((py,h-1-px), axis=2).astype('f4')
    native_rays = frame_rays(grid.reshape(-1,2),pose,k).reshape(VIEW_HEIGHT,VIEW_WIDTH,2,3)
    rays = np.einsum('...i,ij->...j', native_rays, ROT).astype('f4').reshape(VIEW_HEIGHT,VIEW_WIDTH,6)
    source = camera.photo(seq)
    if step > 1.2:
        source = cv2.GaussianBlur(source,(0,0),step*.45)
    photo = cv2.remap(source,grid,None,cv2.INTER_LINEAR)
    return photo, rays, grid


def virtual_rays(target, anchor, angle, width_m, size=SIZE):
    outward = unit(anchor-target)
    right = np.cross([0,0,1.],outward)
    if np.linalg.norm(right)<1e-6:
        right = np.array([1.,0.,0.])
    right = unit(right)
    theta = np.deg2rad(angle)
    outward = np.cos(theta)*outward + np.sin(theta)*right
    distance = np.linalg.norm(target-anchor)
    eye = target + distance*outward
    forward = -outward
    right = unit(np.cross(forward,[0,0,1.]))
    up = unit(np.cross(right,forward))
    width,height = size
    yy,xx = np.mgrid[:height,:width]
    fx = distance*width/width_m
    directions = forward+(xx+.5-width/2)[:,:,None]/fx*right-(yy+.5-height/2)[:,:,None]/fx*up
    map_rays = np.einsum('...i,ij->...j', directions, ROT)
    return np.dstack((np.broadcast_to(eye@ROT,directions.shape),map_rays)).astype('f4'), eye


def choose_orbit(target, camera, seqs, width_m, models):
    """Keep the focus in front of the camera even around parked cars or narrow aisles."""
    best = None
    for span in (25,18,12):
        for scale in (1.,.75,.5):
            for seq in seqs:
                anchor = target+(camera.poses[seq][:3,3]-target)*scale
                support = []
                center_visible = True
                for angle in (-span,0,span):
                    rays,eye = virtual_rays(target,anchor,angle,width_m,size=(15,11))
                    distance = np.linalg.norm(eye-target)
                    for model in models:
                        hit = model.scene.cast_rays(o3d.core.Tensor(rays),nthreads=2)['t_hit'].numpy()
                        center_visible &= abs(hit[5,7]-distance) < .12
                        support.append(np.mean(abs(hit[3:8,4:11]-distance)<.5))
                rank = (bool(center_visible), min(support), span, scale)
                if best is None or rank>best[0]:
                    best = rank, anchor, [ -span,0,span ], int(seq), scale
                if center_visible and min(support) >= .82:
                    return best[1:]
    return best[1:]


def render_pair(models, rays):
    data = []
    ray_tensor = o3d.core.Tensor(rays)
    for model in models:
        hit = model.scene.cast_rays(ray_tensor, nthreads=3)
        rgb, valid = model.render_hits(hit)
        data.append((rgb, valid, hit['t_hit'].numpy().copy()))
    common = data[0][1] & data[1][1]
    difference = np.zeros_like(data[0][2])
    difference[common] = (data[1][2][common] - data[0][2][common])*np.linalg.norm(rays[:,:,3:][common],axis=1)
    return data, common, difference


def depth_colors(diff, common, silhouette):
    """Depth change blue for nearer, ochre for farther, separate silhouette changes."""
    out = np.empty((*diff.shape,3),dtype='u1')
    out[:] = [30,35,40]
    value = np.minimum(abs(diff)/.02,1.)[...,None]
    neutral, negative, positive = np.array([231,231,224]), np.array([27,114,176]), np.array([206,90,28])
    colors = neutral*(1-value) + np.where(diff[...,None]<0,negative,positive)*value
    out[common] = colors[common].astype('u1')
    out[silhouette] = [111,78,136]
    return out


def route_audit(camera, taken, models):
    """Full-frame checks at eight uniformly spaced indices among valid unused cameras."""
    seq = np.array(sorted(set(camera.poses)-set(taken)))
    selected = np.unique(np.rint(np.linspace(0,len(seq)-1,min(8,len(seq)))).astype(int))
    results = []
    for index in selected:
        frame = int(seq[index])
        k,width,height = camera.calibration(frame)
        w = 320
        h = round(w*height/width)
        yy,xx = np.mgrid[:h,:w]
        uv = np.dstack(((xx+.5)*width/w-.5,(yy+.5)*height/h-.5))
        rays = frame_rays(uv.reshape(-1,2),camera.poses[frame],k).reshape(h,w,2,3)
        rays = np.einsum('...i,ij->...j',rays,ROT).astype('f4').reshape(h,w,6)
        images,common,diff = render_pair(models,rays)
        photo = cv2.resize(camera.photo(frame),(w,h),interpolation=cv2.INTER_AREA)
        changed = common & (abs(diff)>.002)
        # Both meshes are sampled along precisely the same rays. Compare their RGB
        # differences against the original separately from a coverage increase or loss.
        def errors(mask):
            if not mask.any():
                return None
            return [round(float(np.abs(img[0][mask].astype('f4')-photo[mask]).mean()),3) for img in images]
        results.append(dict(seq=frame,pixels=w*h,common_pixels=int(common.sum()),
                            changed_common_pixels=int(changed.sum()),
                            visible_pixels=[int(img[1].sum()) for img in images],
                            mean_rgb_error_common=errors(common),mean_rgb_error_changed=errors(changed)))
    return results


def context_photo(native, grid):
    image = Image.fromarray(native).transpose(Image.Transpose.ROTATE_270)
    native_height = native.shape[0]
    left, right = native_height-1-grid[:,:,1].max(), native_height-1-grid[:,:,1].min()
    top, bottom = grid[:,:,0].min(), grid[:,:,0].max()
    draw = ImageDraw.Draw(image)
    draw.rectangle((left,top,right,bottom),outline='black',width=12)
    draw.rectangle((left,top,right,bottom),outline='#ffce58',width=6)
    image.thumbnail(SIZE, Image.Resampling.LANCZOS)
    canvas = Image.new('RGB',SIZE,'#233033')
    canvas.paste(image,((VIEW_WIDTH-image.width)//2,(VIEW_HEIGHT-image.height)//2))
    return np.array(canvas)


def font(size, bold=False):
    names = ['DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf',
             '/System/Library/Fonts/Supplemental/Arial Bold.ttf' if bold
             else '/System/Library/Fonts/Supplemental/Arial.ttf']
    for name in names:
        try:
            return ImageFont.truetype(name,size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


def sheet(title, columns, rows, footer, dest):
    margin,gap,top,label = 16,7,78,152
    width = margin*2+label+len(columns)*(VIEW_WIDTH+gap)-gap
    page = Image.new('RGB',(width, top+len(rows)*(VIEW_HEIGHT+gap)+44),'#f4f3ee')
    d = ImageDraw.Draw(page)
    d.text((margin,11),title,font=font(26,True),fill='#1b3639')
    for j,head in enumerate(columns):
        d.text((margin+label+j*(VIEW_WIDTH+gap), 50),head,font=font(18),fill='#304e51')
    for i,(name,pics) in enumerate(rows):
        y = top+i*(VIEW_HEIGHT+gap)
        d.multiline_text((margin,y+12),name,font=font(18,True),fill='#1b3639',spacing=4)
        for j,img in enumerate(pics):
            page.paste(Image.fromarray(img),(margin+label+j*(VIEW_WIDTH+gap),y))
    d.text((margin,page.height-34),footer,font=font(16),fill='#304e51')
    page.save(dest,quality=92,subsampling=0)


def run(args):
    short_name = args.label
    metadata = json.loads(args.source_report.read_text())
    if metadata.get('sesion') != args.session.name or 'excluded_source_frames' not in metadata:
        raise ValueError('La procedencia de fotos no identifica la captura o las fuentes de textura.')
    excluded = set(metadata['excluded_source_frames'])
    # Some final reviewed materials have additional training frames beyond the base texture.
    for source in (args.source_report.parent/'propuestas').glob('*/patch.json'):
        config = json.loads(source.read_text())
        if config.get('name') in metadata.get('aplicados',()):
            excluded.update(patch_source_frames(config))
    camera = Cameras(args.session,args.register.parent)
    models = [Route(args.base),Route(args.adaptive)]
    with np.load(args.centers) as source:
        points = source['xyz']
        delta = abs(source['delta_m'])
    target, seqs, neighbors, span = select_target(camera,excluded,models[0],points,delta)
    width_m = .90
    anchor,angles,anchor_seq,anchor_scale = choose_orbit(target,camera,seqs,width_m,models)
    args.output.mkdir(parents=True,exist_ok=True)
    virtual = [[],[],[]]
    report = dict(session=args.session.name,target_map_m=target.tolist(),accepted_faces_in_38cm=neighbors,
                  view_width_m=width_m,virtual_anchor_seq=anchor_seq,virtual_standoff_scale=anchor_scale,photo_direction_span_deg=round(span,2),excluded_source_count=len(excluded),
                  virtual=[],photographs=[])
    for angle in angles:
        rays, eye = virtual_rays(target,anchor,angle,width_m)
        data,valid,diff = render_pair(models,rays)
        for row,(im,_,_) in zip(virtual,data):
            row.append(im)
        virtual[-1].append(depth_colors(diff,valid,data[0][1]^data[1][1]))
        report['virtual'].append(dict(angle_deg=angle,eye_map_m=eye.tolist(),common_pixel_count=int(valid.sum()),
                                      over_2mm_pixels=int((abs(diff)>.002).sum())))
    sheet('Levantamiento '+short_name+'  ·  giro alrededor de una zona', [f'{a:+}°' if a else '0°' for a in angles],
          list(zip(['Malla anterior','Malla\nadaptativa','Cambio de\nprofundidad'],virtual)),
          'Azul = superficie más cercana a la cámara. Naranja = más lejana. Color máximo a 2 cm. Violeta = cambia la silueta. Gris oscuro = sin superficie.',
          args.output/'otros-angulos.jpg')
    photos = [[],[],[],[]]
    for s in seqs:
        source,rays,grid = photograph_grid(s,target,camera,width_m)
        data,valid,diff = render_pair(models,rays)
        imgs = [source,data[0][0],data[1][0]]
        for row,img in zip(photos,[context_photo(camera.photo(s),grid),*imgs]):
            row.append(img)
        changed = valid & (abs(diff)>.002)
        def color_error(mask):
            if not mask.any():
                return None
            return [round(float(np.abs(img[mask].astype('f4')-source[mask]).mean()),3) for img in imgs[1:]]
        report['photographs'].append(dict(seq=int(s),native_bounds_px=[grid.min(axis=(0,1)).tolist(),grid.max(axis=(0,1)).tolist()],
                                     common_pixels=int(valid.sum()),changed_common_pixels=int(changed.sum()),
                                     coverage_percent=[round(100*float(d[1].mean()),2) for d in data],
                                     mean_rgb_error_common=color_error(valid),mean_rgb_error_changed=color_error(changed)))
    sheet('Levantamiento '+short_name+'  ·  comparación con fotografías', [f'Foto {s}' for s in seqs],
          list(zip(['Foto completa','Fotografía\nreservada','Malla anterior','Malla\nadaptativa'],photos)),
          'Cada columna usa la posición e intrínsecos de una foto que no aportó textura. Los tres recortes tienen el mismo encuadre dentro de cada columna.',
          args.output/'fotos-reservadas.jpg')
    report['route_full_frame_checks'] = route_audit(camera,excluded | set(seqs.tolist()),models)
    (args.output/'vistas.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('session','register','source_report','base','adaptive','centers','output'):
        parser.add_argument(name,type=Path)
    parser.add_argument('--label',required=True)
    run(parser.parse_args())
