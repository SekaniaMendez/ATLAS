#!/usr/bin/env python3
"""Conservative offline loop validation, SE3 correction and raw reintegration."""
from pathlib import Path
import argparse,hashlib,json,os,sys,time,shutil
import numpy as np
from scipy.spatial import cKDTree
from .raw_capture import CaptureReader
from .poses import PoseTrack,keyframe_indices,apply_keyframe_corrections
from .loops import cloud,detect_loops,optimize_graph
from .reintegrate import reintegrate
from .controls import validate_controls
from .references import transform_references,load_frames
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/structure'))
from cloud_io import load_cloud

def file_hash(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        while chunk:=f.read(1024*1024):h.update(chunk)
    return h.hexdigest()

def make_keyframes(raw,track,indices,destination,view_mask='all',clock=0):
    destination.mkdir(exist_ok=False);times=track.t[indices];poses=track.matrices(indices);half_window=200000000;paths=[destination/f'{i:04d}.npz' for i in range(len(indices))];active={};written=set();reader=CaptureReader(raw);last=time.monotonic();raw_stats={}
    def save(i):
        values=active.pop(i,[])
        if values:
            points=np.concatenate(values);p=cloud(points,.08);points=np.asarray(p.points)
            if len(points)>8000:points=points[np.linspace(0,len(points)-1,8000,dtype=int)]
        else:points=np.empty((0,3))
        np.savez_compressed(paths[i],points=points.astype(np.float32),pose=poses[i],timestamp_ns=times[i]);written.add(i)
    sector=(lambda p:p[:,0]<=0) if view_mask=='cable-front' else None
    for local,t,refl in reader.batches(clock=clock,sector=sector):
        right=np.clip(np.searchsorted(times,t),0,len(times)-1);left=np.maximum(right-1,0);nearest=np.where(abs(times[left]-t)<abs(times[right]-t),left,right);choose=abs(times[nearest]-t)<=half_window
        local=local[choose];t=t[choose];nearest=nearest[choose]
        if len(local):
            pos,rot,valid=track.sample(t);world=rot.apply(local)+pos
            for i in np.unique(nearest[valid]):
                keep=valid&(nearest==i);relative=np.einsum('nj,ji->ni',world[keep]-poses[i,:3,3],poses[i,:3,:3]);active.setdefault(int(i),[]).append(relative)
            latest=int(t.max())
            for i in list(active):
                if times[i]+half_window<latest:save(i)
        if time.monotonic()-last>20:print(f'Keyframes: {len(written)}/{len(indices)} saved; {reader.stats["raw_points"]:,} RAW points checked',flush=True);last=time.monotonic()
    for i in range(len(indices)):
        if i not in written:save(i)
    raw_stats=dict(reader.stats,sha256=reader.sha256,metadata=reader.metadata)
    (destination/'manifest.json').write_text(json.dumps({'raw':raw_stats,'window_half_seconds':.2,'voxel_m':.08,'max_points_per_keyframe':8000,'count':len(paths),'times_ns':times.tolist(),'poses':poses.tolist()},indent=2)+'\n');return paths,raw_stats

def compare_clouds(before,after):
    # Reference consistency only: the baseline is not surveyed ground truth.
    before_sample=before[np.linspace(0,len(before)-1,min(150000,len(before)),dtype=int)]
    after_sample=after[np.linspace(0,len(after)-1,min(150000,len(after)),dtype=int)]
    b=cKDTree(after).query(before_sample,workers=1)[0];a=cKDTree(before).query(after_sample,workers=1)[0]
    return {'baseline_points':len(before),'refined_points':len(after),'baseline_to_refined_median_m':float(np.median(b)),'baseline_to_refined_p95_m':float(np.quantile(b,.95)),'baseline_within_10cm_of_refined_fraction':float(np.mean(b<.1)),'refined_to_baseline_p95_m':float(np.quantile(a,.95)),'not_ground_truth':True,'interpretation':'Distances describe consistency with the previous map, not an accuracy improvement or survey certification.'}

def run(args):
    output=args.output.resolve()
    if output.exists():raise ValueError('Output directory already exists; originals are never overwritten')
    if not np.isfinite(args.voxel_m) or args.voxel_m<.02 or args.voxel_m>.10:raise ValueError('Voxel resolution must be between2cm and10cm')
    if args.min_observations<3:raise ValueError('At least three temporal observations are required')
    if not 1<=args.max_loop_candidates<=200:raise ValueError('Loop candidate budget must be1..200')
    if not np.isfinite(args.min_view_baseline_m) or not .03<=args.min_view_baseline_m<=2:raise ValueError('Viewpoint baseline must be3cm..2m')
    if not np.isfinite(args.support_radius_m) or not .025<=args.support_radius_m<=.2:raise ValueError('Stable support radius must be2.5cm..20cm')
    track=PoseTrack.read(args.trajectory)
    if len(np.unique(track.segments))!=1:raise ValueError('Refinement requires one continuous trajectory segment; split captures explicitly')
    baseline,metadata=load_cloud(args.map)
    if shutil.disk_usage(output.parent if output.parent.exists() else ROOT).free<4*1024**3:raise OSError('At least4GiB free scratch space is required')
    output.mkdir(parents=True,exist_ok=False)
    config=vars(args).copy();config={k:str(v) if isinstance(v,Path) else v for k,v in config.items()};(output/'configuration.json').write_text(json.dumps(config,indent=2)+'\n');start=time.monotonic();status={'status':'running','source_raw':str(args.raw.resolve()),'source_map':str(args.map.resolve()),'source_trajectory':str(args.trajectory.resolve()),'source_map_sha256':metadata['source_sha256'],'source_trajectory_sha256':file_hash(args.trajectory),'originals_modified':False,'source_module_sha256':{p.name:file_hash(p) for p in sorted(Path(__file__).parent.glob('*.py'))}}
    try:
        indices=keyframe_indices(track);poses=track.matrices(indices);print(f'Offline refinement: {len(track.t)} poses, {len(indices)} keyframes',flush=True)
        paths,rawstats=make_keyframes(args.raw,track,indices,output/'keyframes',args.view_mask,args.clock_source);status['raw_validation']=rawstats
        loops,reports=detect_loops(track.t[indices],poses,paths,args.max_loop_candidates);optimized,graph=optimize_graph(poses,loops);(output/'loops.json').write_text(json.dumps({'candidates':reports,'accepted_edges':loops,'pose_graph':graph},indent=2)+'\n')
        refined=apply_keyframe_corrections(track,indices,optimized) if graph['optimized'] else track;refined.write(output/'trajectory_refined.csv')
        refined_references=None
        if args.references is not None:
            refined_references=transform_references(args.references,track,refined)
            refined_references.update(source_references_sha256=file_hash(args.references),source_trajectory_sha256=status['source_trajectory_sha256'],refined_trajectory_sha256=file_hash(output/'trajectory_refined.csv'))
            (output/'references_refined.json').write_text(json.dumps(refined_references,indent=2)+'\n')
        integration=reintegrate(args.raw,track,refined,baseline,output,voxel=args.voxel_m,min_observations=args.min_observations,min_baseline=args.min_view_baseline_m,support_radius=args.support_radius_m,view_mask=args.view_mask,clock=args.clock_source)
        if integration['raw_reader']['sha256']!=rawstats['sha256']:raise ValueError('RAW changed between validation and reintegration')
        if integration['output_points']<3:raise ValueError('Too few multi-observation points survived; inspect retention diagnostics')
        import open3d as o3d
        after=np.asarray(o3d.io.read_point_cloud(str(output/'map_refined.ply')).points);comparison=compare_clouds(baseline,after);controls=validate_controls(args.controls,args.references,refined_references,refined_map=graph['optimized'])
        (output/'comparison.json').write_text(json.dumps({'geometry_consistency':comparison,'independent_controls':controls,'pose_graph':graph},indent=2)+'\n')
        status.update(status='complete',elapsed_seconds=time.monotonic()-start,pose_graph=graph,reintegration=integration,independent_controls_status=controls['status'],source_raw_sha256=rawstats['sha256'],limitations=['No neural network is used.','No external accuracy claim without independent controls.','Reintegration interpolates accepted poses per point; intra-scan high-frequency gyro motion is not re-estimated by this pipeline.','A loop is accepted only after held-out reciprocal multi-region geometry and neighboring-view verification.','The original temporal SLAM map provides a conservative static-support envelope.'])
        print(f'Refinement complete: {integration["output_points"]:,} points, {len(loops)} validated loop edges; controls {controls["status"]}',flush=True)
        return status
    except BaseException as error:
        status.update(status='interrupted' if isinstance(error,KeyboardInterrupt) else 'failed',error=str(error),elapsed_seconds=time.monotonic()-start);raise
    finally:(output/'refinement_report.json').write_text(json.dumps(status,indent=2)+'\n')

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--raw',required=True,type=Path);parser.add_argument('--trajectory',required=True,type=Path);parser.add_argument('--map',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);parser.add_argument('--controls',type=Path);parser.add_argument('--references',type=Path);parser.add_argument('--voxel-m',type=float,default=.025);parser.add_argument('--min-observations',type=int,default=3);parser.add_argument('--min-view-baseline-m',type=float,default=.08);parser.add_argument('--support-radius-m',type=float,default=.075);parser.add_argument('--max-loop-candidates',type=int,default=40);parser.add_argument('--view-mask',choices=['all','cable-front'],default='all');parser.add_argument('--clock-source',type=int,choices=[0,1,2],default=0)
    args=parser.parse_args()
    try:run(args)
    except (ValueError,OSError,RuntimeError) as error:print('ATLAS refinement: '+str(error),file=sys.stderr);return 1
    except KeyboardInterrupt:print('Interrupted; original RAW remains intact.',file=sys.stderr);return 130
    return 0
if __name__=='__main__':raise SystemExit(main())
