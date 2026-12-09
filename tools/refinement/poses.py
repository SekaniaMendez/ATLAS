from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

class PoseTrack:
    def __init__(self,times,positions,quaternions,segments=None,max_gap_s=.25):
        self.t=np.asarray(times,dtype=np.int64);self.p=np.asarray(positions,dtype=float);q=np.asarray(quaternions,dtype=float)
        self.segments=np.zeros(len(self.t),dtype=int) if segments is None else np.asarray(segments,dtype=int)
        if len(self.t)<2 or self.p.shape!=(len(self.t),3) or q.shape!=(len(self.t),4) or not np.isfinite(self.p).all() or not np.isfinite(q).all() or np.any(np.diff(self.t)<=0):raise ValueError('Invalid trajectory')
        if np.max(abs(np.linalg.norm(q,axis=1)-1))>1e-4:raise ValueError('Invalid trajectory rotations')
        self.r=Rotation.from_quat(q);self.seconds=(self.t-self.t[0])*1e-9;self.slerp=Slerp(self.seconds,self.r);self.max_gap_ns=int(max_gap_s*1e9)
    @classmethod
    def read(cls,path):
        a=np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8')
        return cls(a['timestamp_ns'],np.column_stack([a[c] for c in ('x_m','y_m','z_m')]),np.column_stack([a[c] for c in ('qx','qy','qz','qw')]),a['segment_id'])
    def sample(self,times):
        t=np.asarray(times,dtype=np.int64);idx=np.clip(np.searchsorted(self.t,t,side='right')-1,0,len(self.t)-2)
        valid=(t>=self.t[0])&(t<=self.t[-1])&((self.t[idx+1]-self.t[idx])<=self.max_gap_ns)&(self.segments[idx]==self.segments[idx+1])
        clipped=np.clip(t,self.t[0],self.t[-1]);alpha=(clipped-self.t[idx])/(self.t[idx+1]-self.t[idx]);p=self.p[idx]+alpha[:,None]*(self.p[idx+1]-self.p[idx]);r=self.slerp((clipped-self.t[0])*1e-9)
        return p,r,valid
    def matrices(self,indices=None):
        indices=np.arange(len(self.t)) if indices is None else np.asarray(indices);out=np.tile(np.eye(4),(len(indices),1,1));out[:,:3,:3]=self.r[indices].as_matrix();out[:,:3,3]=self.p[indices];return out
    def write(self,path):
        q=self.r.as_quat()
        with Path(path).open('w') as f:
            f.write('timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw,segment_id\n')
            for t,p,r,s in zip(self.t,self.p,q,self.segments):f.write(f'{int(t)},'+','.join(f'{v:.12g}' for v in [*p,*r])+f',{int(s)}\n')

def keyframe_indices(track,distance=.5,angle=.25,seconds=5.,maximum=512):
    selected=[0]
    for i in range(1,len(track.t)):
        j=selected[-1]
        if np.linalg.norm(track.p[i]-track.p[j])>=distance or (track.r[j].inv()*track.r[i]).magnitude()>=angle or (track.t[i]-track.t[j])*1e-9>=seconds:selected.append(i)
    if selected[-1]!=len(track.t)-1:selected.append(len(track.t)-1)
    if len(selected)>maximum:raise ValueError('Keyframe budget exceeded; increase spacing or maximum explicitly')
    return np.asarray(selected)

def apply_keyframe_corrections(track,indices,optimized):
    original=track.matrices(indices);correction=optimized@np.linalg.inv(original);t=track.t[indices];r=Rotation.from_matrix(correction[:,:3,:3]);secs=(t-t[0])*1e-9;allsecs=(track.t-t[0])*1e-9
    cr=Slerp(secs,r)(allsecs);cp=np.column_stack([np.interp(allsecs,secs,correction[:,k,3]) for k in range(3)])
    return PoseTrack(track.t,cr.apply(track.p)+cp,(cr*track.r).as_quat(),track.segments,track.max_gap_ns*1e-9)
