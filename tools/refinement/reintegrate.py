"""Disk-partitioned consensus of actual per-point transformed RAW observations."""
from pathlib import Path
import json,shutil,time
import numpy as np
from scipy.spatial import cKDTree
from .raw_capture import CaptureReader

OBS=np.dtype([('key','<i4',(3,)),('xyz','<f4',(3,)),('origin','<f4',(3,)),('epoch','<u4'),('reflectivity','u1')])
OUT=np.dtype([('xyz','<f4',(3,)),('reflectivity','u1'),('observations','<u4')])

def hashes(keys):
    k=keys.astype(np.int64).view(np.uint64)
    return (k[:,0]*np.uint64(73856093))^(k[:,1]*np.uint64(19349663))^(k[:,2]*np.uint64(83492791))

def robust_voxels(rows,min_observations=3,min_baseline=.08):
    if not len(rows):return np.empty(0,dtype=OUT),{}
    k=rows['key'];order=np.lexsort((rows['epoch'],k[:,2],k[:,1],k[:,0]));a=rows[order]
    # Multiple packets in the same0.2s observation are only one independent vote.
    same=np.r_[False,(np.diff(a['epoch'])==0)&np.all(np.diff(a['key'],axis=0)==0,axis=1)];a=a[~same]
    boundaries=np.r_[0,np.flatnonzero(np.any(np.diff(a['key'],axis=0),axis=1))+1,len(a)];accepted=[];stats={'candidate_voxels':len(boundaries)-1,'too_few_observations':0,'insufficient_view_baseline':0,'inconsistent_observations':0}
    for start,end in zip(boundaries[:-1],boundaries[1:]):
        group=a[start:end]
        if len(group)<min_observations or int(group['epoch'].max())-int(group['epoch'].min())<min_observations-1:stats['too_few_observations']+=1;continue
        origin=group['origin'].astype(float)
        if np.max(np.linalg.norm(origin-origin[0],axis=1))<min_baseline:stats['insufficient_view_baseline']+=1;continue
        xyz=group['xyz'];median=np.median(xyz,axis=0);distance=np.linalg.norm(xyz-median,axis=1);inliers=distance<=.025
        if inliers.sum()<min_observations or inliers.mean()<.7:stats['inconsistent_observations']+=1;continue
        # Choose an actual transformed observation nearest the robust median;
        # do not synthesize extra samples or tessellate unmeasured surfaces.
        inlier_origins=origin[inliers]
        if np.max(np.linalg.norm(inlier_origins-inlier_origins[0],axis=1))<min_baseline:stats['insufficient_view_baseline']+=1;continue
        inlier_indices=np.flatnonzero(inliers);representative=int(inlier_indices[np.argmin(distance[inliers])]);accepted.append((xyz[representative],group['reflectivity'][representative],int(inliers.sum())))
    out=np.empty(len(accepted),dtype=OUT)
    for i,(xyz,refl,count) in enumerate(accepted):out[i]=(xyz,refl,count)
    stats['accepted_voxels']=len(out);return out,stats

def partition_reduce(path,max_bytes,depth=0,**kwargs):
    if path.stat().st_size<=max_bytes:
        yield robust_voxels(np.fromfile(path,dtype=OBS),**kwargs);return
    if depth>=5:raise ValueError('Partition memory budget exceeded; increase partition count or budget explicitly')
    children=[path.with_name(path.name+f'.{i}') for i in range(8)];files=[p.open('wb') for p in children]
    try:
        with path.open('rb') as source:
            while True:
                rows=np.fromfile(source,dtype=OBS,count=100000)
                if not len(rows):break
                bins=(hashes(rows['key'])>>np.uint64(7+depth*3))&np.uint64(7)
                for i,f in enumerate(files):rows[bins==i].tofile(f)
    finally:
        for f in files:f.close()
    for child in children:yield from partition_reduce(child,max_bytes,depth+1,**kwargs)

def write_ply(binary,path,count):
    with path.open('w') as out:
        out.write(f'ply\nformat ascii 1.0\ncomment ATLAS robust RAW observations; local metres; no invented samples\nelement vertex {count}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar reflectivity\nproperty uint observations\nend_header\n')
        with binary.open('rb') as source:
            while True:
                rows=np.fromfile(source,dtype=OUT,count=100000)
                if not len(rows):break
                values=np.c_[rows['xyz'],rows['reflectivity'],rows['observations']];np.savetxt(out,values,fmt=['%.7f','%.7f','%.7f','%d','%d'])

def reintegrate(raw,baseline_track,refined_track,support_map,destination,*,voxel=.025,min_observations=3,min_baseline=.08,support_radius=.075,view_mask='all',clock=0):
    destination=Path(destination);work=destination/'partitions';work.mkdir(exist_ok=False);paths=[work/f'{i:03d}.bin' for i in range(128)];files=[p.open('wb') for p in paths];tree=cKDTree(support_map);reader=CaptureReader(raw);stats={'pose_unavailable_points':0,'outside_stable_map_envelope':0,'partition_observations':0,'voxel_size_m':voxel,'minimum_distinct_temporal_observations':min_observations,'minimum_viewpoint_translation_m':min_baseline,'stable_map_support_radius_m':support_radius,'view_mask':view_mask};last=time.monotonic()
    sector=(lambda p:p[:,0]<=0) if view_mask=='cable-front' else None
    try:
        for points,times,refl in reader.batches(clock=clock,sector=sector):
            position,rotation,valid=baseline_track.sample(times);stats['pose_unavailable_points']+=int((~valid).sum());points=points[valid];times=times[valid];refl=refl[valid];position=position[valid];rotation=rotation[valid]
            original=rotation.apply(points)+position;inside=tree.query(original,workers=1,distance_upper_bound=support_radius)[0]<=support_radius;stats['outside_stable_map_envelope']+=int((~inside).sum());points=points[inside];times=times[inside];refl=refl[inside]
            if not len(points):continue
            origin,rot,valid=refined_track.sample(times);assert valid.all();world=rot.apply(points)+origin;key=np.floor(world/voxel)
            if np.any(abs(key)>np.iinfo(np.int32).max):raise ValueError('Coordinate range exceeds voxel index bounds')
            epoch=((times-baseline_track.t[0])//200000000).astype(np.uint32);key=key.astype(np.int32)
            # Deterministic real sample nearest each cell center in this batch.
            distance=np.sum((world-(key+.5)*voxel)**2,axis=1);order=np.lexsort((distance,epoch,key[:,2],key[:,1],key[:,0]));k=key[order];e=epoch[order];first=np.r_[True,np.any(np.diff(k,axis=0)!=0,axis=1)|(np.diff(e)!=0)];idx=order[first]
            rows=np.empty(len(idx),dtype=OBS);rows['key']=key[idx];rows['xyz']=world[idx];rows['origin']=origin[idx];rows['epoch']=epoch[idx];rows['reflectivity']=refl[idx];bucket=hashes(rows['key'])&np.uint64(127)
            for i,f in enumerate(files):rows[bucket==i].tofile(f)
            stats['partition_observations']+=len(rows)
            if time.monotonic()-last>20:
                print(f'RAW reintegration: {reader.stats["raw_points"]:,} points read, {stats["partition_observations"]:,} retained observations',flush=True);last=time.monotonic()
                if shutil.disk_usage(destination).free<1024**3:raise OSError('Less than1GiB free; stopped without changing RAW')
    finally:
        for f in files:f.close()
    stats['raw_reader']=dict(reader.stats,sha256=reader.sha256);binary=destination/'observed_points.bin';count=0
    with binary.open('wb') as f:
        for path in paths:
            for accepted,partial in partition_reduce(path,64*1024*1024,min_observations=min_observations,min_baseline=min_baseline):
                accepted.tofile(f);count+=len(accepted)
                for k,v in partial.items():stats[k]=stats.get(k,0)+v
    write_ply(binary,destination/'map_refined.ply',count);stats['output_points']=count
    stats['limitations']=['Poses interpolate between accepted trajectory timestamps; no interpolation across segment/gap boundaries.','Stable-map envelope retains regions already supported by the temporal SLAM canvas; this does not recover structures absent from that map.','Robust multi-observation selection is geometric, not neural semantic motion recognition.','Voxel size is a sampling resolution, not a claim of measurement accuracy.']
    (destination/'reintegration.json').write_text(json.dumps(stats,indent=2)+'\n');shutil.rmtree(work);return stats
