"""Evaluate incremental outlet geometry on independently traced, unpublished photographs."""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from tools.fusion.live_multiview_surface import LiveSurfaceAccumulator


def read(path):
    return json.loads(path.read_text())


def save(path, doc):
    path.write_text(json.dumps(doc,indent=2,ensure_ascii=False,allow_nan=False)+"\n")


def projected(surface, matrix):
    v=np.asarray(surface['vertices_m']).reshape(-1,3)
    homogeneous=np.column_stack([v,np.ones(len(v))]) @ np.asarray(matrix).T
    if np.any(homogeneous[:,2]<=0):
        raise ValueError('Geometría detrás de la cámara de prueba')
    return homogeneous[:,:2]/homogeneous[:,2:]


def signed_distances_to_wall(frames, fixture):
    """Independent check on a local background ring, excluding the outlet mask in each view."""
    rings=[];origins=[]
    for f in frames:
        outlets=[o for o in f['objects'] if o['class_name']=='electrical outlet']
        if not outlets:continue
        poly=np.asarray(max(outlets,key=lambda o:o['confidence'])['polygon'],np.float32)
        points=np.fromfile(fixture/'sectores-foto'/f"sector-{f['sector']}"/(f['view']+'.pts'),dtype='<f4').reshape(-1,5)
        distance=np.asarray([cv2.pointPolygonTest(poly,tuple(map(float,xy)),True) for xy in points[:,:2]])
        _,_,w,h=cv2.boundingRect(poly)
        rings.extend(points[(distance < -3)&(distance>-max(w,h)),2:])
        origins.append(f['camera_position_m'])
    xyz=np.asarray(rings)
    rng=np.random.default_rng(1)
    best=None
    for _ in range(1500):
        a,b,c=xyz[rng.choice(len(xyz),3,replace=False)];n=np.cross(b-a,c-a)
        if np.linalg.norm(n)<1e-8:continue
        n/=np.linalg.norm(n)
        if abs(n[2])>.5:continue
        hit=abs((xyz-a)@n)<.012
        if best is None or hit.sum()>best.sum():best=hit
    origin=xyz[best].mean(0)
    normal=np.linalg.svd(xyz[best]-origin,full_matrices=False)[2][-1]
    normal*=np.sign((np.mean(origins,0)-origin)@normal)
    result={'ring_returns':len(xyz),'inliers':int(best.sum()),'tolerance_m':.012,
            'normal':normal.tolist(),'center_m':origin.tolist(),
            'residual_p90_m':float(np.percentile(abs((xyz[best]-origin)@normal),90))}
    return lambda p:(p-origin)@normal,result


def geometry_scores(surface, annotations, matrices):
    rows={}
    for seq, polygon in annotations.items():
        reference=np.asarray(polygon,np.float32)
        uv=projected(surface,matrices[seq]);faces=np.asarray(surface['triangles']).reshape(-1,3)
        mask=np.zeros((1440,1920),np.uint8);pred=np.zeros_like(mask)
        cv2.fillPoly(mask,[np.rint(reference).astype(np.int32)],1)
        for tri in faces:
            cv2.fillConvexPoly(pred,np.rint(uv[tri]).astype(np.int32),1)
        overlap=int(cv2.countNonZero(pred&mask));a=int(cv2.countNonZero(pred));b=int(cv2.countNonZero(mask))
        rows[seq]={'inside_fraction':overlap/a if a else None,'silhouette_coverage':overlap/b,
                   'silhouette_iou':overlap/(a+b-overlap),'reference_px':b,'observed_mesh_px':a}
    return rows


def ply(path,surface):
    vertices=surface['vertices_m'];triangles=surface['triangles']
    with path.open('w') as f:
        f.write(f'ply\nformat ascii 1.0\ncomment Local SLAM metres, observed patches only\nelement vertex {len(vertices)}\nproperty float x\nproperty float y\nproperty float z\nelement face {len(triangles)}\nproperty list uchar int vertex_indices\nend_header\n')
        for v in vertices:f.write(' '.join(map(str,v))+'\n')
        for t in triangles:f.write('3 '+' '.join(map(str,t))+'\n')


def picture(output,session,reference,matrices,single,accumulated,best_seq):
    # Only overlays are transformed. Both sides use exactly the same crop of each independent photograph.
    keys=list(reference)
    selected=[keys[0],keys[len(keys)//2],keys[-1]]
    W=370;H=260
    board=Image.new('RGB',(W*3,2*(H+32)+46),'#172825');d=ImageDraw.Draw(board)
    try:
        header=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',18)
        textfont=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',15)
    except OSError:
        header=textfont=ImageFont.load_default()
    for row,model in enumerate([single,accumulated]):
        for col,seq in enumerate(selected):
            ref=np.asarray(reference[seq]);uv=projected(model,matrices[seq])
            im=cv2.imread(str(session/'camera'/f'{int(seq):08d}.jpg'),cv2.IMREAD_COLOR|cv2.IMREAD_IGNORE_ORIENTATION)
            if im is None:raise FileNotFoundError(seq)
            src=np.ascontiguousarray(np.rot90(im,-1))
            def upright(v):return np.stack([1439-v[:,1],v[:,0]],axis=1)
            r=upright(ref);v=upright(uv);center=(r.min(0)+r.max(0))*.5
            extent=max((r[:,0].max()-r[:,0].min())*1.65,(r[:,1].max()-r[:,1].min())*W/H*1.65)
            s=W/extent
            M=np.float32([[s,0,W*.5-center[0]*s],[0,s,H*.5-center[1]*s]])
            crop=cv2.warpAffine(src,M,(W,H));line=np.rint(r*s+M[:,2]).astype(np.int32)
            cv2.polylines(crop,[line],True,(58,224,127),1,cv2.LINE_AA)
            pixel=np.rint(v*s+M[:,2]).astype(np.int32)
            fill=crop.copy()
            for tri in model['triangles']:
                cv2.fillConvexPoly(fill,pixel[tri],(235,174,23))
            crop=cv2.addWeighted(fill,.44,crop,.56,0)
            for tri in model['triangles']:cv2.polylines(crop,[pixel[tri]],True,(251,201,56),1,cv2.LINE_AA)
            x=col*W;y=row*(H+32)
            if row==0:
                returns=projected({'vertices_m':model.get('returns_m',[])},matrices[seq])
                for px,py in np.rint(upright(returns)*s+M[:,2]).astype(int):
                    cv2.circle(crop,(px,py),4,(30,64,86),-1,cv2.LINE_AA)
                    cv2.circle(crop,(px,py),2,(42,209,255),-1,cv2.LINE_AA)
            title=f"{'Una vista '+str(best_seq) if not row else 'Acumulación'} · foto reservada {seq}"
            d.text((x+8,y+5),title,font=header,fill='white')
            board.paste(Image.fromarray(cv2.cvtColor(crop,cv2.COLOR_BGR2RGB)),(x,y+32))
    d.text((10,2*(H+32)+12),'Contorno manual en verde. Retornos de una vista en amarillo. Malla parcial acumulada en turquesa.',font=textfont,fill='white')
    board.save(output,quality=94)


def main(args):
    fixture,output=args.fixture,args.output
    frames=read(fixture/'vistas.json')['frames'];by_seq={f['seq']:f for f in frames}
    records=args.replay/'observados'/'observaciones'
    surfaces=args.replay/'observados'/'superficies'
    # If more than one object is supported this sector requires explicit selection.
    models=list(surfaces.glob("*.json"))
    if len(models)!=1: raise ValueError(f'Encontradas {len(models)} superficies; revise la identidad')
    final=read(models[0]);annotations=read(output/'referencias-reservadas.json')['polygons']
    assert not set(map(int,annotations)).intersection(by_seq)
    seen_training={r['seq'] for r in read(ROOT/'build/ensayo-tomas-tableros/local/manifest.json')['frames']}
    assert not set(map(int,annotations)).intersection(seen_training)
    matrices=read(fixture/'proyecciones-originales.json');singles=[];detections=[]
    for f in frames:
        record=read(records/f"{f['sector']}-{f['view']}-rgb.json")
        objects=record['observations']
        detections.append(dict(f,objects=objects))
        if not record.get('surface_inputs'):continue
        attempt=LiveSurfaceAccumulator().observe_prepared(record['segment'],record['view'],record['sector'],
                                                         record['surface_inputs'],record['camera_position_m'])
        valid=[s for s in attempt if s]
        if valid:
            best=max(valid,key=lambda s:(s['mesh_area_m2'],len(s['triangles']),s['unique_points']))
            singles.append((f['seq'],best))
    best_seq,best=max(singles,key=lambda item:(item[1]['mesh_area_m2'],len(item[1]['triangles']),item[1]['unique_points']))
    last=dict(singles)[7016]
    signed,wall=signed_distances_to_wall(detections,fixture)
    stages=[]
    for f in frames:
        state=read(args.replay/'estados'/f"{f['seq']}.json")
        latest=state['latest']
        surface=next((s for s in state.get('surfaces',[]) if s.get('id')==final['id']),None)
        stages.append(dict(seq=f['seq'],view=f['view'],inference_ms=latest['inference_ms'],
                           geometry_publication_ms=latest['geometry_and_publication_ms'],
                           independent_views=surface['views'] if surface else 0,
                           triangles=surface['triangle_count'] if surface else 0))
    summary={}
    for label,model in [('single_7016',last),('best_single',best),('accumulated',final)]:
        scores=geometry_scores(model,annotations,matrices)
        precision=[s['inside_fraction'] for s in scores.values() if s['inside_fraction'] is not None]
        v=np.asarray(model['vertices_m']).reshape(-1,3)
        summary[label]={k:model.get(k) for k in ['id','views','observations','raw_returns','unique_points','foreground_points','supported_views','mesh_area_m2','view_span_deg','voxel_m','edge_limit_m']}
        summary[label].update(triangles=len(model['triangles']),vertices=len(v),heldout=scores,
                              mean_inside_fraction=float(np.mean(precision)) if precision else None,
                              mean_visible_coverage=float(np.mean([s['silhouette_coverage'] for s in scores.values()])),
                              wall_offset_range_m=np.percentile(signed(v),[0,50,100]).tolist() if len(v) else None)
    report=dict(range=[6826,7041],published_views=len(frames),training_disjoint_holdout_sequences=list(map(int,annotations)),
                best_single_sequence=best_seq,single_selection='Highest measured mesh area, then triangle count and occupied voxels.',
                hypotheses_tested='Live ROI only. Held-out manually traced full visible outlet silhouettes; all five frames absent from geometry fusion and previous model training.',
                settings='Provisional camera-to-LiDAR synchronization and extrinsic calibration. Local XYZ in SLAM metres; no independent 3D control.',
                single_view_results=[dict(seq=n,returns=s['raw_returns'],unique_points=s['unique_points'],triangles=len(s['triangles']),
                                          area_m2=s['mesh_area_m2']) for n,s in singles],
                metrics=summary,wall_reference=wall,guidance=final['guidance'],pending_back=final['pending_back'])
    report['stages']=stages
    report['timing_ms']={key:dict(zip(('min','median','max'),np.percentile([s[key] for s in stages],[0,50,100]).tolist()))
                         for key in ('inference_ms','geometry_publication_ms')}
    save(output/'comparacion.json',report)
    save(output/'superficie-acumulada.json',final)
    ply(output/'frente-observado.ply',final)
    picture(output/'comparacion-reservada.jpg',args.session,annotations,matrices,best,final,best_seq)
    print({k:(s['triangles'],s['mean_visible_coverage'],s['mean_inside_fraction']) for k,s in summary.items()})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('fixture','replay','output','session'):parser.add_argument(name,type=Path)
    main(parser.parse_args())
