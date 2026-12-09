"""Validate independent measurements without using them as hidden pose priors."""
import argparse,json,math
from pathlib import Path
import numpy as np

TEMPLATE={'schema':'atlas_independent_controls_v1','frames':[{'id':'ref_001','origin_m':[0,0,0],'axes_columns':[[1,0,0],[0,1,0],[0,0,1]],'wall_normal':[1,0,0],'wall_offset_m':0,'physical_reference_identified':False,'local_only':True}],'measurements':[{'id':'check_001','type':'point_to_reference','reference_frame_id':'ref_001','metric':'distance_to_origin','point':{'coordinate_frame':'map','xyz_m':None},'measured_distance_m':None,'tolerance_m':.02,'note':'Replace point/reference with identified physical features and enter an independent tape/laser measurement. No value is fabricated.'}]}

def vector(value):
    v=np.asarray(value,dtype=float)
    if v.shape!=(3,) or not np.isfinite(v).all():raise ValueError('Control coordinate must contain three finite metres')
    return v

def validate_controls(config,reference_frames=None,refined_reference_frames=None,refined_map=False):
    if config is None:return {'status':'unknown','before_status':'unknown','after_status':'unknown','reason':'no_independent_measurements','controls':[],'pose_adjusted':False}
    if isinstance(config,(str,Path)):config=json.loads(Path(config).read_text())
    def frames(value):
        if value is None:return {}
        if isinstance(value,(str,Path)):value=json.loads(Path(value).read_text())
        values=value.get('frames',[]) if isinstance(value,dict) else value
        return {f['id']:f for f in values}
    original=frames(reference_frames)
    for fid,local in frames(config).items():
        if fid in original:
            original[fid]=dict(original[fid],physical_reference_identified=local.get('physical_reference_identified',original[fid].get('physical_reference_identified',False)))
        else:original[fid]=local
    refined=frames(refined_reference_frames);results=[]
    def evaluate(m,point,frame):
        origin=vector(frame['origin_m']);axes=np.column_stack([vector(v) for v in frame['axes_columns']])
        if not np.allclose(axes.T@axes,np.eye(3),atol=1e-6) or np.linalg.det(axes)<.99999:raise ValueError('Reference axes must be right-handed orthonormal columns')
        p=vector(point['xyz_m']);system=point.get('coordinate_frame')
        if system=='reference':p=axes@p+origin
        elif system!='map':raise ValueError('Point coordinate_frame must explicitly be map or reference')
        metric=m.get('metric','distance_to_origin')
        if metric=='distance_to_origin':return float(np.linalg.norm(p-origin))
        if metric=='perpendicular_distance_to_plane':
            normal=vector(frame['wall_normal']);length=float(np.linalg.norm(normal));offset=frame['wall_offset_m']
            if length<1e-9 or not math.isfinite(offset):raise ValueError('Invalid reference plane')
            return abs(float(normal@p+offset))/length
        if metric=='height_difference':return abs(float((p-origin)[2]))  # Map Z, never the wall-frame normal.
        raise ValueError('Unknown control metric')
    for m in config.get('measurements',[]):
        item={'id':m.get('id'),'status':'unknown','before_status':'unknown','after_status':'unknown'};measured=m.get('measured_distance_m')
        if measured is None or not m.get('point') or m['point'].get('xyz_m') is None:item['reason']='missing_independent_measurement_or_point';results.append(item);continue
        if isinstance(measured,bool) or not isinstance(measured,(int,float)) or not math.isfinite(measured) or measured<0:raise ValueError('Invalid independently measured distance')
        tolerance=m.get('tolerance_m',.02)
        if isinstance(tolerance,bool) or not isinstance(tolerance,(int,float)) or not math.isfinite(tolerance) or tolerance<=0:raise ValueError('Invalid control tolerance')
        fid=m.get('reference_frame_id');frame=original.get(fid)
        if frame is None:raise ValueError('Unknown reference frame')
        before=evaluate(m,m['point'],frame);identified=frame.get('physical_reference_identified',False);item.update(measured_distance_m=measured,tolerance_m=tolerance,before_distance_m=before,before_error_m=before-measured,before_within_tolerance=abs(before-measured)<=tolerance,before_status=('pass' if abs(before-measured)<=tolerance else 'fail') if identified else 'unknown')
        afterframe=refined.get(fid) if refined_map else refined.get(fid,frame)
        if not identified:item['reason']='virtual_reference_not_identified_physically'
        elif m.get('refined_point') is None:item['reason']='corresponding_point_not_identified_in_refined_map'
        elif afterframe is None:item['reason']='reference_not_transformed_to_refined_map'
        else:
            after=evaluate(m,m['refined_point'],afterframe);item.update(after_distance_m=after,after_error_m=after-measured,after_within_tolerance=abs(after-measured)<=tolerance,after_status='pass' if abs(after-measured)<=tolerance else 'fail')
        if m.get('metric')=='height_difference':item['height_axis']='map_Z; requires gravity-aligned SLAM, not wall-frame Z'
        item['status']=item['after_status'];results.append(item)
    def overall(key):return 'fail' if any(r[key]=='fail' for r in results) else 'unknown' if not results or any(r[key]=='unknown' for r in results) else 'pass'
    return {'status':overall('after_status'),'before_status':overall('before_status'),'after_status':overall('after_status'),'controls':results,'pose_adjusted':False,'georeferenced':False,'limitation':'A single scalar distance cannot determine a6DoF pose or establish global survey accuracy.'}

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--input',type=Path);parser.add_argument('--output',type=Path);parser.add_argument('--template',type=Path);parser.add_argument('--references',type=Path);parser.add_argument('--refined-references',type=Path);parser.add_argument('--refined-map',action='store_true');args=parser.parse_args()
    if args.template:
        with args.template.open('x') as f:json.dump(TEMPLATE,f,indent=2);f.write('\n')
        return
    result=validate_controls(args.input,args.references,args.refined_references,args.refined_map)
    if args.output:
        with args.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
