"""Compare two textures on the same mesh using the exact cameras saved by the canvas trial."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

if __package__:
    from .compare_adaptive_views import (Cameras, ROT, Route, SIZE, context_photo, cv2, frame_rays,
                                         o3d, photograph_grid, sheet, virtual_rays)
else:
    from compare_adaptive_views import (Cameras, ROT, Route, SIZE, context_photo, cv2, frame_rays,
                                        o3d, photograph_grid, sheet, virtual_rays)


def area(image, size):
    return cv2.resize(image, size, interpolation=cv2.INTER_AREA)


def render(models, rays, samples):
    """Box-filter RGB and surface coverage from the supersampled ray grid, in bounded strips."""
    height, width = rays.shape[:2]
    size = width // samples, height // samples
    outputs, masks = [], []
    for model in models:
        rgb = np.zeros((size[1], size[0], 3), dtype=np.uint8)
        coverage = np.zeros((size[1], size[0]), dtype=bool)
        for y in range(0, size[1], 64):
            stop = min(size[1], y + 64)
            batch = np.ascontiguousarray(rays[samples*y:samples*stop], dtype='f4')
            hit = model.scene.cast_rays(o3d.core.Tensor(batch), nthreads=4)
            image, mask = model.render_hits(hit)
            tile = size[0], stop-y
            rgb[y:stop] = area(image, tile)
            coverage[y:stop] = area(mask.astype('f4'), tile) >= .99999
        outputs.append(rgb)
        masks.append(coverage)
    return outputs, masks


def uv_rays(camera, seq, grid):
    k, _, _ = camera.calibration(seq)
    rows = frame_rays(grid.reshape(-1, 2), camera.poses[seq], k)
    return np.einsum('...i,ij->...j', rows.reshape(*grid.shape[:2],2,3), ROT).astype('f4').reshape(*grid.shape[:2],6)


def magnified_grid(grid, samples):
    """Preserve the pixel footprint of the saved affine crop, including its clockwise orientation."""
    h, w = grid.shape[:2]
    iy, ix = np.mgrid[:h*samples, :w*samples].astype('f4')
    dx, dy = grid[0,-1]-grid[0,0], grid[-1,0]-grid[0,0]
    return (grid[0,0] + (((ix+.5)/samples-.5)/(w-1))[...,None]*dx
            + (((iy+.5)/samples-.5)/(h-1))[...,None]*dy).astype('f4')


def roi_render(models, camera, seq, grid, samples):
    fine = magnified_grid(grid, samples)
    pictures, masks = render(models, uv_rays(camera, seq, fine), samples)
    ref = cv2.remap(camera.photo(seq), fine, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return area(ref,(grid.shape[1],grid.shape[0])), pictures, masks


def score(photo, images, masks):
    common = masks[0] & masks[1]
    # Keep Gaussian bands and 2 px edge matching away from the no-data/background border.
    valid = cv2.erode(common.astype('u1'), np.ones((13,13),'u1'), borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
    result = dict(valid_pixels=[int(x.sum()) for x in masks], common_pixels=int(common.sum()),
                  scored_pixels=int(valid.sum()))
    if valid.sum() < 32:
        return result
    reference, *renders = [cv2.cvtColor(img,cv2.COLOR_RGB2GRAY).astype('f4') for img in [photo,*images]]
    def bands(gray):
        smooth = cv2.GaussianBlur(gray,(0,0),1.)
        return gray - smooth, smooth - cv2.GaussianBlur(gray,(0,0),2.)
    ref_bands = bands(reference)
    def gradient(gray):
        gx = cv2.Sobel(gray,cv2.CV_32F,1,0)
        gy = cv2.Sobel(gray,cv2.CV_32F,0,1)
        direction = np.rint(np.arctan2(gy,gx)*(8/np.pi)).astype('i4') % 16
        return cv2.magnitude(gx,gy),direction
    mag, ref_direction = gradient(reference)
    high_threshold = max(60.,float(np.percentile(mag[valid],85)))
    def contours(gray):
        return cv2.Canny(gray.astype('u1'),.5*high_threshold,high_threshold,L2gradient=True).astype(bool) & valid
    ref_edges = contours(reference)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5,5))
    def matches(queries, query_direction, targets, target_direction):
        count = 0
        for angle in range(16):
            target = targets & (np.minimum((target_direction-angle)%16,(angle-target_direction)%16)<=1)
            nearby = cv2.dilate(target.astype('u1'),kernel).astype(bool)
            count += int((queries & (query_direction==angle) & nearby).sum())
        return count
    values = []
    for gray, color in zip(renders,images):
        detail = np.mean([np.abs(a[valid]-b[valid]).mean() for a,b in zip(ref_bands,bands(gray))])
        rgb = np.abs(photo[valid].astype('f4')-color[valid]).mean()
        edges = contours(gray)
        _, direction = gradient(gray)
        matched = matches(edges,direction,ref_edges,ref_direction)
        matched_ref = matches(ref_edges,ref_direction,edges,direction)
        precision = matched / max(1,int(edges.sum()))
        recall = matched_ref / max(1,int(ref_edges.sum()))
        f1 = 2 * precision * recall / max(1e-12, precision+recall)
        values.append(dict(rgb_mae=float(rgb),detail_mae=float(detail),
                           matched_edges=matched,model_edges=int(edges.sum()),
                           matched_reference_edges=matched_ref,reference_edges=int(ref_edges.sum()),
                           edge_f1=float(f1) if ref_edges.any() else None))
    result['before'], result['after'] = values
    return result


def aggregate(rows):
    used = [r for r in rows if 'before' in r]
    if not used:
        return {'views': 0}
    result = {'views':len(used), 'scored_pixels':sum(r['scored_pixels'] for r in used)}
    for metric in ('rgb_mae','detail_mae','edge_f1'):
        rows = [r for r in used if r['before'][metric] is not None and r['after'][metric] is not None]
        if not rows:
            continue
        old, new = np.array([[r['before'][metric],r['after'][metric]] for r in rows]).T
        sign = 1 if metric == 'edge_f1' else -1
        relative = sign*(new-old)/np.maximum(1e-8,old)
        result[metric] = {'median_before':float(np.median(old)), 'median_after':float(np.median(new)),
                          'median_gain_pct':float(100*np.median(relative)),
                          'improved_views':int((sign*(new-old)>1e-6).sum()), 'evaluated_views':len(rows)}
    return result


def matched_cameras(session, adaptive, candidate, output, label, sources=None):
    saved = json.loads((adaptive/'vistas.json').read_text())
    if saved['session'] != session.name:
        raise ValueError('Los encuadres guardados y la sesión son distintos.')
    physical = [r['seq'] for key in ('photographs','route_full_frame_checks') for r in saved[key]]
    if len(set(physical)) != len(physical):
        raise ValueError('Los grupos de control deben ser disjuntos.')
    if sources:
        metadata = json.loads(sources.read_text())
        contributors = set(metadata['source_frames']) | set(metadata.get('inherited_source_frames', ()))
        if set(physical) & contributors or not set(physical).issubset(metadata['reserved_frames']):
            raise ValueError('Una foto reservada figura entre las fuentes o falta del registro de reserva.')
    output.mkdir(parents=True, exist_ok=True)
    models = [Route(adaptive/'recorrido.glb'), Route(candidate)]
    camera = Cameras(session,adaptive)
    target = np.array(saved['target_map_m'])
    width = saved['view_width_m']
    anchor = target + saved['virtual_standoff_scale']*(camera.poses[saved['virtual_anchor_seq']][:3,3]-target)
    virtual = [[],[]]
    audit = dict(session=saved['session'], target_map_m=target.tolist(), view_width_m=width,
                 supersampling={'virtual':2,'local_photos':2,'full_frame':3,'native_center_crop':2},
                 local_photo_size_px=list(SIZE),full_frame_width_px=320,
                 comparisons='adaptive with previous texture, adaptive reprojected',
                 detail_metric='Mean absolute luminance error in two bands: I-G1(I), G1(I)-G2(I). Sigma in output pixels.',
                 edge_metric='Canny strong-edge F1; common threshold uses reference Sobel p85 (floor 60), distance 2 pixels and direction within one of 16 polarity-aware bins. Not a count of double edges.',
                 erosion_radius_px=6,source_exclusion_checked=bool(sources),virtual=[],photographs=[],native_crops=[],route_full_frame_checks=[])
    for view in saved['virtual']:
        angle = view['angle_deg']
        rays, eye = virtual_rays(target, anchor, angle, width, size=(SIZE[0]*2,SIZE[1]*2))
        if not np.allclose(eye,view['eye_map_m'],atol=1e-6,rtol=0):
            raise ValueError('La cámara virtual difiere del ensayo anterior.')
        images, masks = render(models,rays,2)
        for row, image in zip(virtual,images):
            row.append(image)
        audit['virtual'].append(dict(angle_deg=angle,eye_map_m=eye.tolist(),visible_pixels=[int(m.sum()) for m in masks]))
    sheet('Levantamiento '+label+'  ·  misma geometría desde tres ángulos',
          [f"{r['angle_deg']:+}°" if r['angle_deg'] else '0°' for r in saved['virtual']],
          list(zip(['Textura\nanterior','Fotos\nreproyectadas'],virtual)),
          'Las tres cámaras reproducen los encuadres del ensayo del lienzo. Cada columna comparte los mismos rayos de cámara.',output/'otros-angulos.jpg')
    photos = [[],[],[],[]]
    native = [[],[],[]]
    for previous in saved['photographs']:
        seq = previous['seq']
        _, _, grid = photograph_grid(seq,target,camera,width)
        bounds = [grid.min(axis=(0,1)).tolist(),grid.max(axis=(0,1)).tolist()]
        if not np.allclose(bounds,previous['native_bounds_px'],atol=.001,rtol=0):
            raise ValueError('El recorte reservado cambió.')
        reference, images, masks = roi_render(models,camera,seq,grid,2)
        for row,img in zip(photos,[context_photo(camera.photo(seq),grid),reference,*images]):
            row.append(img)
        audit['photographs'].append(dict(seq=seq,native_bounds_px=bounds,**score(reference,images,masks)))
        # Original sensor pixels, centered in the same crop; tested independently from the 480 px sheet.
        _, w, h = camera.calibration(seq)
        center = np.round((grid[0,0]+grid[-1,-1])*.5)
        center = np.clip(center,[80,119],[w-80,h-121])
        yy,xx = np.mgrid[-80:80,-120:120]
        detail_grid = np.dstack((center[0]+yy,center[1]-xx)).astype('f4')
        reference, images, masks = roi_render(models,camera,seq,detail_grid,2)
        # A native photograph is the original sample on this integer grid.
        reference = camera.photo(seq)[detail_grid[:,:,1].astype(int),detail_grid[:,:,0].astype(int)]
        for row,img in zip(native,[reference,*images]):
            row.append(cv2.resize(img,SIZE,interpolation=cv2.INTER_NEAREST))
        audit['native_crops'].append(dict(seq=seq,center_native_xy=center.tolist(),native_size_px=[240,160],**score(reference,images,masks)))
    names = [f"Foto {r['seq']}" for r in saved['photographs']]
    sheet('Levantamiento '+label+'  ·  comparación con las fotografías reservadas',names,
          list(zip(['Foto completa','Fotografía\nreservada','Textura\nanterior','Fotos\nreproyectadas'],photos)),
          'La referencia es la foto original. Las dos texturas se evalúan desde esa cámara y sobre la misma geometría.',output/'fotos-reservadas.jpg')
    sheet('Levantamiento '+label+'  ·  detalle de los mismos tres recortes',names,
          list(zip(['Fotografía\nreservada','Textura\nanterior','Fotos\nreproyectadas'],native)),
          'Se muestran 240 × 160 píxeles de la fotografía original en el centro de cada encuadre. Ampliación al doble para lectura.',output/'detalle.jpg')
    for previous in saved['route_full_frame_checks']:
        seq = previous['seq']
        _, w, h = camera.calibration(seq)
        ww = 320
        hh = round(ww*h/w)
        yy,xx = np.mgrid[:hh*3,:ww*3].astype('f4')
        grid = np.dstack(((xx+.5)*w/(3*ww)-.5,(yy+.5)*h/(3*hh)-.5))
        images, masks = render(models,uv_rays(camera,seq,grid),3)
        reference = area(camera.photo(seq),(ww,hh))
        audit['route_full_frame_checks'].append(dict(seq=seq,size_px=[ww,hh],**score(reference,images,masks)))
    audit['summary'] = {key:aggregate(audit[key]) for key in ('photographs','native_crops','route_full_frame_checks')}
    (output/'comparacion.json').write_text(json.dumps(audit,indent=2,allow_nan=False)+'\n')
    print(json.dumps(audit['summary'],indent=2),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('session','adaptive','candidate','output'):
        parser.add_argument(name,type=Path)
    parser.add_argument('--nombre',required=True)
    parser.add_argument('--fuentes',type=Path)
    args = parser.parse_args()
    matched_cameras(args.session,args.adaptive,args.candidate,args.output,args.nombre,args.fuentes)
