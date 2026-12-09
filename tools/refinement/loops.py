"""Conservative local revisit validation; this is not unrestricted place recognition."""
from collections import OrderedDict
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix


def cloud(points,voxel=.08):
    p=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(points,dtype=float)))
    if voxel:p=p.voxel_down_sample(voxel)
    p.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=.30,max_nn=30));return p

def transform(points,T):return np.einsum('nj,ij->ni',points,T[:3,:3])+T[:3,3]

def pair_metrics(a,b,T,limit=.15,holdout=False):
    moved=transform(a,T);mask_a=np.arange(len(a))%3==0 if holdout else np.ones(len(a),dtype=bool);mask_b=np.arange(len(b))%3==0 if holdout else np.ones(len(b),dtype=bool)
    query=moved[mask_a];dist,idx=cKDTree(b).query(query,workers=1);back=cKDTree(moved).query(b[mask_b],workers=1)[0];good=dist<limit
    if good.sum()<80:return {'accepted':False,'reason':'too_few_correspondences','overlap_forward':float(good.mean()),'overlap_reverse':float(np.mean(back<limit))}
    # Held-out source samples are compared to the full observed target surface,
    # not to an artificially thinned target. The reverse direction reserves
    # different queries too. Point-plane errors measure surface consistency;
    # Euclidean distances still bound correspondence range.
    bp=cloud(b,0);normal=np.asarray(bp.normals)[idx[good]];normal_cov=np.einsum('ni,nj->ij',normal,normal)/len(normal);normal_eig=np.linalg.eigvalsh(normal_cov)
    x=query[good];plane_error=abs(np.einsum('ni,ni->n',x-b[idx[good]],normal));scale=max(float(np.median(np.linalg.norm(x,axis=1))),1.);J=np.c_[np.cross(x,normal)/scale,normal];eigen=np.linalg.eigvalsh(np.einsum('ni,nj->ij',J,J)/len(J));regions=len(np.unique(np.floor(x/1.),axis=0))
    result={'overlap_forward':float(good.mean()),'overlap_reverse':float(np.mean(back<limit)),'inlier_rmse_m':float(np.sqrt(np.mean(plane_error**2))),'inlier_p90_m':float(np.quantile(plane_error,.9)),'euclidean_inlier_rmse_m':float(np.sqrt(np.mean(dist[good]**2))),'support_regions_1m':regions,'normal_eigenvalues':normal_eig.tolist(),'observability_ratio':float(eigen[0]/max(eigen[-1],1e-12)),'heldout_queries':holdout,'validation_residual':'point_to_plane_on_measured_target_with_15cm_neighbor_bound'}
    reason=('low_reciprocal_overlap' if min(result['overlap_forward'],result['overlap_reverse'])<.45 else 'large_holdout_residual' if result['inlier_rmse_m']>.025 or result['inlier_p90_m']>.04 else 'spatially_concentrated_support' if regions<6 else 'single_plane_or_parallel_structure' if normal_eig[0]<.018 else 'unobservable_geometry' if result['observability_ratio']<.0005 else None)
    return dict(result,accepted=reason is None,reason=reason or 'validated_holdout_geometry')

def icp(a,b,initial):
    reg=o3d.pipelines.registration;T=initial.copy()
    for voxel,distance,iterations in ((.16,.35,35),(.08,.18,30),(.05,.10,25)):
        ca,cb=cloud(a,voxel),cloud(b,voxel)
        estimate=reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=distance))
        result=reg.registration_icp(ca,cb,distance,T,estimate,reg.ICPConvergenceCriteria(relative_fitness=1e-6,relative_rmse=1e-6,max_iteration=iterations));T=result.transformation.copy()
    return T

def validate_pair(a,b,initial):
    if min(len(a),len(b))<300:return {'accepted':False,'reason':'insufficient_scan_support'},initial
    # Fit and evaluate disjoint deterministic subsets. Neighbor verification is
    # separately required by detect_loops, so one moving door cannot suffice.
    ia=np.arange(len(a))%3;ib=np.arange(len(b))%3
    forward=icp(a[ia!=0],b[ib!=0],initial);reverse=icp(b[ib!=0],a[ia!=0],np.linalg.inv(initial));cycle=reverse@forward
    delta=forward@np.linalg.inv(initial);move=float(np.linalg.norm(delta[:3,3]));angle=float(Rotation.from_matrix(delta[:3,:3]).magnitude());cycle_t=float(np.linalg.norm(cycle[:3,3]));cycle_r=float(Rotation.from_matrix(cycle[:3,:3]).magnitude())
    metrics=pair_metrics(a,b,forward,holdout=True);metrics.update(correction_translation_m=move,correction_rotation_rad=angle,reciprocal_translation_m=cycle_t,reciprocal_rotation_rad=cycle_r)
    if move>.30 or angle>.10:metrics.update(accepted=False,reason='correction_exceeds_conservative_prior')
    elif cycle_t>.035 or cycle_r>.025:metrics.update(accepted=False,reason='nonreciprocal_alignment')
    return metrics,forward

def detect_loops(times,poses,paths,max_candidates=40,minimum_separation_s=30.):
    positions=poses[:,:3,3];travel=np.r_[0,np.cumsum(np.linalg.norm(np.diff(positions,axis=0),axis=1))];pairs=[]
    for j in range(len(poses)):
        dist=np.linalg.norm(positions[:j]-positions[j],axis=1)
        eligible=np.flatnonzero((dist<2.)&((times[j]-times[:j])*1e-9>minimum_separation_s)&(travel[j]-travel[:j]>4.))
        for i in sorted(eligible,key=lambda i:dist[i])[:2]:pairs.append((float(dist[i]),int(i),j))
    pairs.sort();selected=[]
    for distance,i,j in pairs:
        if any(abs(i-a)<3 and abs(j-b)<3 for _,a,b in selected):continue
        selected.append((distance,i,j))
        if len(selected)>=max_candidates:break
    cache=OrderedDict()
    def load(i):
        if i not in cache:
            cache[i]=np.load(paths[i])['points'].astype(float)
            if len(cache)>10:cache.popitem(last=False)
        else:cache.move_to_end(i)
        return cache[i]
    reports=[];edges=[]
    for attempt,(distance,i,j) in enumerate(selected,1):
        initial=np.linalg.inv(poses[i])@poses[j];metrics,T=validate_pair(load(j),load(i),initial);record=dict(i=i,j=j,time_separation_s=float((times[j]-times[i])*1e-9),initial_distance_m=distance,**metrics)
        if metrics['accepted']:
            neighbor_results=[];accepted_neighbor=False
            # The same world correction must independently explain another pair
            # of scans, not merely fit the original moving object twice.
            world_delta=poses[i]@T@np.linalg.inv(poses[j])
            for direction in (-1,1):
                ni,nj=i+direction,j+direction
                if min(ni,nj)<0 or max(ni,nj)>=len(poses):continue
                neighbor_initial=np.linalg.inv(poses[ni])@poses[nj];m,nT=validate_pair(load(nj),load(ni),neighbor_initial)
                if m['accepted']:
                    nworld=poses[ni]@nT@np.linalg.inv(poses[nj]);difference=nworld@np.linalg.inv(world_delta);m['world_correction_difference_m']=float(np.linalg.norm(difference[:3,3]));m['world_correction_difference_rad']=float(Rotation.from_matrix(difference[:3,:3]).magnitude());accepted_neighbor=m['world_correction_difference_m']<.06 and m['world_correction_difference_rad']<.03
                neighbor_results.append(m)
                if accepted_neighbor:break
            record['neighbor_checks']=neighbor_results
            if not accepted_neighbor:record.update(accepted=False,reason='not_confirmed_by_neighbor_views')
        if record['accepted']:edges.append({'i':i,'j':j,'measurement':T.tolist(),'kind':'loop','translation_sigma_m':.04,'rotation_sigma_rad':.02})
        record['transform_source_j_to_target_i']=T.tolist();reports.append(record)
        print(f'Loop {attempt}/{len(selected)} {i}←{j}: {record["reason"]}',flush=True)
    return edges,reports

def optimize_graph(poses,loops):
    n=len(poses);edges=[{'i':i,'j':i+1,'measurement':(np.linalg.inv(poses[i])@poses[i+1]).tolist(),'kind':'odometry','translation_sigma_m':.025,'rotation_sigma_rad':.012} for i in range(n-1)]+loops
    if not loops:return poses.copy(),{'optimized':False,'reason':'no_validated_loop','loop_count':0,'anchor_node':0}
    base_rot=Rotation.from_matrix(poses[:,:3,:3]);base_t=poses[:,:3,3]
    def nodes(x):
        v=np.vstack([np.zeros(6),x.reshape(-1,6)]);r=Rotation.from_rotvec(v[:,:3])*base_rot;t=base_t+v[:,3:];return r,t
    measurements=Rotation.from_matrix(np.array([e['measurement'] for e in edges])[:,:3,:3]);translation=np.array([e['measurement'] for e in edges])[:,:3,3];ii=np.array([e['i'] for e in edges]);jj=np.array([e['j'] for e in edges]);rs=np.array([e['rotation_sigma_rad'] for e in edges]);ts=np.array([e['translation_sigma_m'] for e in edges])
    def residual(x):
        r,t=nodes(x);relative=r[ii].inv()*r[jj];er=(measurements.inv()*relative).as_rotvec()/rs[:,None];et=(r[ii].inv().apply(t[jj]-t[ii])-translation)/ts[:,None];return np.c_[er,et].ravel()
    sparsity=lil_matrix((6*len(edges),6*(n-1)),dtype=int)
    for k,e in enumerate(edges):
        for vertex in (e['i'],e['j']):
            if vertex:sparsity[6*k:6*k+6,6*(vertex-1):6*vertex]=1
    solution=least_squares(residual,np.zeros(6*(n-1)),jac_sparsity=sparsity.tocsr(),loss='soft_l1',f_scale=1.,max_nfev=100,ftol=1e-6,xtol=1e-6,gtol=1e-6)
    r,t=nodes(solution.x);result=poses.copy();result[:,:3,:3]=r.as_matrix();result[:,:3,3]=t;shift=np.linalg.norm(t-base_t,axis=1);angle=(r*base_rot.inv()).magnitude();res=residual(solution.x).reshape(-1,6);odom=res[:n-1];loops_r=res[n-1:]
    accepted=bool(solution.success and shift.max()<.5 and angle.max()<.15 and np.max(np.linalg.norm(odom[:,3:]*.025,axis=1))<.06 and np.max(np.linalg.norm(loops_r[:,3:]*.04,axis=1))<.10)
    info={'optimized':accepted,'reason':'validated_SE3_pose_graph' if accepted else 'global_optimization_rejected','solver_success':bool(solution.success),'solver_message':solution.message,'loop_count':len(loops),'anchor_node':0,'max_translation_correction_m':float(shift.max()),'max_rotation_correction_rad':float(angle.max()),'cost_before':float(np.sum(residual(np.zeros_like(solution.x))**2)/2),'cost_after':float(np.sum(res**2)/2),'max_odometry_translation_change_m':float(np.max(np.linalg.norm(odom[:,3:]*.025,axis=1)))}
    return (result if accepted else poses.copy()),info
