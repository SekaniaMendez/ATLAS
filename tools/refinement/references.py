"""Move local reference frames consistently with an optimized pose graph."""
from copy import deepcopy
from pathlib import Path
import json
import numpy as np
from .controls import vector

def load_frames(value):
    if value is None:return []
    if isinstance(value,(str,Path)):value=json.loads(Path(value).read_text())
    frames=value.get('frames') if isinstance(value,dict) else value
    if not isinstance(frames,list):raise ValueError('References must contain a frames list')
    ids=[f.get('id') for f in frames]
    if any(not isinstance(i,str) or not i for i in ids) or len(set(ids))!=len(ids):raise ValueError('Reference IDs must be unique nonempty strings')
    return frames

def transform_references(value,baseline,refined):
    output=[]
    for source in load_frames(value):
        f=deepcopy(source);timestamp=f.get('confirmed_timestamp_ns')
        if isinstance(timestamp,bool) or not isinstance(timestamp,int):raise ValueError('Reference requires confirmed_timestamp_ns to transform safely: '+f['id'])
        t=np.array([timestamp],dtype=np.int64);oldp,oldr,valid=baseline.sample(t);newp,newr,newvalid=refined.sample(t)
        if not valid[0] or not newvalid[0]:raise ValueError('Reference timestamp lies outside continuous trajectory: '+f['id'])
        r=newr[0]*oldr[0].inv();translation=newp[0]-r.apply(oldp[0]);origin=vector(f['origin_m']);axes=np.column_stack([vector(v) for v in f['axes_columns']])
        if not np.allclose(axes.T@axes,np.eye(3),atol=1e-6) or np.linalg.det(axes)<.99999:raise ValueError('Invalid reference coordinate axes')
        f['origin_m']=(r.apply(origin)+translation).tolist();f['axes_columns']=r.apply(axes.T).tolist()
        if 'wall_normal' in f:
            normal=r.apply(vector(f['wall_normal']));offset=float(f['wall_offset_m'])
            if not np.isfinite(offset) or np.linalg.norm(normal)<1e-9:raise ValueError('Invalid reference wall plane')
            f['wall_normal']=normal.tolist();f['wall_offset_m']=float(offset-normal@translation)
        f.update(coordinate_frame='refined_SLAM_local_metres_Z_up',local_only=True,refinement_anchor_timestamp_ns=timestamp,source_reference_id=source['id'],refinement_transform_applied=True)
        output.append(f)
    return {'schema':'atlas_refined_reference_frames_v1','frames':output,'georeferenced':False,'method':'C(t)=refined_world_from_sensor(t)*inverse(original_world_from_sensor(t)); t=confirmed_timestamp_ns','limitation':'Each persistent frame is anchored at its confirmation timestamp; it is not re-estimated from a global bundle of wall observations.'}
