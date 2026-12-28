"""Rebuild a reviewed cylindrical patch from the survey RAW, source JPEGs and saved photo registration."""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.fusion.replay_photo_sectors import clock_samples
from tools.refinement.poses import PoseTrack
from tools.refinement.raw_capture import CaptureReader


def raw_region(session, seed, stride):
    track = PoseTrack.read(session / "lidar/trayectoria.csv")
    settings = dict(line.split("=", 1) for line in (session / "lidar/slam_session.txt").read_text().splitlines()
                    if "=" in line)
    active = np.linalg.norm(track.p - seed[:3], axis=1) < 12.
    radius = max(.20, seed[3] * 1.7 + .07)
    reader = CaptureReader(session / "lidar/raw")
    chunks, stamps, cropped = [], [], []
    index, size = 0, 0

    def flush():
        nonlocal size
        pts = np.concatenate(chunks)
        ts = np.concatenate(stamps)
        chunks.clear()
        stamps.clear()
        size = 0
        xyz = np.column_stack([pts[k] for k in ("x", "y", "z")])
        tag = pts["tag"]
        ok = (np.isfinite(xyz).all(1) & ((tag & 3) != 2) & (((tag >> 2) & 3) != 2)
              & (((tag >> 4) & 3) != 2) & ((xyz**2).sum(1) > .85**2))
        if not ok.any():
            return
        centers, rotations, valid = track.sample(ts[ok])
        world = (rotations.apply(xyz[ok]) + centers)[valid]
        keep = np.all(abs(world-seed[:3]) < [radius, radius, 1.5], axis=1)
        cropped.append(world[keep].astype(np.float32))

    for stamp, clock, packet in reader.records():
        if clock != int(settings["clock_source"]):
            raise ValueError("El reloj del RAW difiere del de la trayectoria.")
        while index+1 < len(track.t) and track.t[index+1] < stamp:
            index += 1
        if active[index] and len(packet):
            part = packet[::stride]
            chunks.append(part)
            stamps.append(stamp + part["offset"].astype(np.int64))
            size += len(part)
            if size >= 60_000:
                flush()
    if size:
        flush()
    if not cropped:
        raise ValueError("El recorrido no aportó retornos dentro de la región.")
    return np.concatenate(cropped), reader.sha256


def fit_shell(points, seed, kind):
    z0 = seed[2]
    fit_points = points[abs(points[:, 2]-z0) < .34]
    if kind == "vessel":
        # The scan includes the column behind the tank. Fit only the observed forward arc
        # of the marked straight height band before the base and shoulder change radius.
        delta = fit_points[:, :2] - seed[:2]
        front = abs(np.arctan2(delta[:, 1], delta[:, 0])) < np.deg2rad(95)
        fit_points = fit_points[front & (fit_points[:, 2] > -.805) & (fit_points[:, 2] < -.486)]
    model = np.r_[seed[:2], seed[3], 0., 0.]

    def residual(params, xyz):
        axes = params[:2] + (xyz[:, 2:]-z0) * params[3:]
        return np.linalg.norm(xyz[:, :2]-axes, axis=1) - params[2]

    for tolerance in (.035, .024, .018, .015):
        band = fit_points[abs(residual(model, fit_points)) < tolerance]
        delta = band[:, :2] - model[:2] - (band[:, 2:]-z0)*model[3:]
        angle = np.mod(np.arctan2(delta[:, 1], delta[:, 0]), 2*np.pi)
        bins = (np.floor((band[:, 2]-z0+2)/.10).astype(int)*36
                + np.floor(angle/np.deg2rad(10)).astype(int))
        keys, sizes = np.unique(bins, return_counts=True)
        keys = keys[sizes >= max(1, len(points)//30000)]
        if len(keys) < 9:
            raise ValueError("Apoyo RAW insuficiente para repetir el ajuste.")
        median = np.stack([np.median(band[bins == key], axis=0) for key in keys])
        model = least_squares(residual, model, args=(median,),
                              bounds=(np.r_[seed[:2]-.12,.03,-.22,-.22],
                                      np.r_[seed[:2]+.12,.55,.22,.22]),
                              loss="soft_l1", f_scale=.005).x
    return model


def cameras(session, frame_ids):
    camera_dir = session / "camera"
    track = PoseTrack.read(session / "lidar/trayectoria.csv")
    knots, offsets = clock_samples(session / "lidar/rgb_archive.sqlite")
    cal = json.loads((camera_dir / "calibration.json").read_text())["lidarToCamera"]
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = np.asarray(cal["rotationMatrixRowMajor"]).reshape(3,3)
    extrinsic[:3, 3] = cal["translationM"]
    result = []
    for i in frame_ids:
        meta = json.loads((camera_dir / f"{i:08d}.json").read_text())
        phone = int(meta["timestamp_s"]*1e9)
        lidar = phone + int(np.interp(phone, knots, offsets))
        pos, rot, valid = track.sample(np.array([lidar],dtype=np.int64))
        if not valid[0] or meta["tracking_state"] != "normal":
            raise ValueError(f"Sin pose fiable para {i}.")
        world = np.eye(4)
        world[:3, :3] = rot.as_matrix()[0]
        world[:3, 3] = pos[0]
        pose = world @ np.linalg.inv(extrinsic) @ np.diag([1.,-1.,-1.,1.])
        image = cv2.imread(str(camera_dir / f"{i:08d}.jpg"))
        if image is None:
            raise FileNotFoundError(camera_dir / f"{i:08d}.jpg")
        result.append((pose,np.asarray(meta["intrinsics_row_major"]).reshape(3,3),image))
    return result


def projected(world, pose, K):
    local = (world - pose[:3, 3]) @ pose[:3, :3]
    homogeneous = local @ K.T
    return homogeneous[..., :2] / homogeneous[..., 2:], local[..., 2]


def rebuild(session, proposals, recipe, destination):
    kind, z0 = recipe["kind"], recipe["zref"]
    candidate = next(c for c in proposals if c["rank"] == recipe["rank"])
    seed = np.array([*candidate["center_m"], candidate["radius_m"]])
    if abs(seed[2]-z0) > .05 or np.linalg.norm(np.array(recipe["model"][:2])-seed[:2]) > .15:
        raise ValueError("La propuesta no coincide con la ubicación revisada.")
    points, sha = raw_region(session, seed, 5 if kind == "pipe" else 3)
    if recipe.get("source", sha) != sha:
        raise ValueError("La captura RAW no corresponde a la receta.")
    model = fit_shell(points, seed, kind)
    start,end = recipe["z_range"]
    profile = (np.array([[start,model[2]],[end,model[2]]]) if kind == "pipe"
               else np.array(recipe["radius_profile_z_m"]))
    if kind == "vessel":
        profile[np.isclose(profile[:,1],recipe["model"][2]),1] = model[2]

    def surface(angle, height):
        radius = np.interp(height, profile[:,0], profile[:,1])
        axis = model[:2] + (height[...,None]-z0)*model[3:]
        xy = axis + radius[...,None] * np.stack([np.cos(angle), np.sin(angle)],axis=-1)
        return np.concatenate([xy,height[...,None]],axis=-1)

    tex_w, tex_h = (360,700) if kind == "pipe" else (512,540)
    theta = np.linspace(-np.pi,np.pi,tex_w,endpoint=False)+np.pi/tex_w
    angle,height = np.meshgrid(theta,np.linspace(end,start,tex_h))
    world = surface(angle,height)
    views = recipe["views"] if kind=="pipe" else [recipe["frame"]]
    source_cameras = cameras(session,[v["seq"] for v in views])
    colors,weights = [],[]
    for index, ((pose,K,img),view) in enumerate(zip(source_cameras,views)):
        uv,depth = projected(world,pose,K)
        bearing = np.arctan2(pose[1,3]-model[1],pose[0,3]-model[0])
        incidence = np.cos(angle-bearing)
        if kind == "pipe":
            if "width_scale" in view:
                normal = np.asarray(view["normal"])
                transverse = uv @ normal
                center = (transverse.max(1)+transverse.min(1))*.5
                uv += normal*(transverse-center[:,None])[...,None]*(view["width_scale"]-1)
            uv += view["offset"]
            weight = np.where(incidence > (.16 if index==0 else .5),incidence*(3./view["dist"])**1.3,0.)
            if index:
                weight[(height>2.23)&(height<2.78)]=0.
        else:
            rings,zs = np.meshgrid(np.linspace(-np.pi,np.pi,120,endpoint=False),np.linspace(start,end,60))
            projected_rings = projected(surface(rings,zs),pose,K)[0]
            up = projected_rings[-1].mean(0)-projected_rings[0].mean(0)
            up /= np.linalg.norm(up)
            right = np.array([up[1],-up[0]])
            frac = (height-start)/(end-start)
            shift = (1-frac)*view["center_shift_bottom"]+frac*view["center_shift_top"]
            uv += shift[...,None]*view["width_px"]*right + view["axis_offset_px"]*up
            weight = (incidence>.24).astype(float)
        valid = ((depth>.1) & np.all(uv>1,axis=2)
                 & np.all(uv<[img.shape[1]-2,img.shape[0]-2],axis=2))
        weight[~valid]=0
        colors.append(cv2.remap(img,uv[...,0].astype(np.float32),uv[...,1].astype(np.float32),cv2.INTER_LINEAR))
        weights.append(weight)

    intensity = np.stack(weights)
    observed = intensity.max(0)>.001
    texture = np.stack(colors)[intensity.argmax(0),np.arange(tex_h)[:,None],np.arange(tex_w)[None,:]]
    texture[~observed] = 64
    zs = (np.linspace(start,end,66) if kind=="pipe"
          else np.unique(np.r_[np.linspace(start,end,58),profile[:,0]]))
    theta,z = np.meshgrid(np.linspace(-np.pi,np.pi,121),zs)
    vertices = surface(theta,z).reshape(-1,3)
    texcoord = np.stack([(theta+np.pi)/(2*np.pi),(end-z)/(end-start)],-1).reshape(-1,2)
    index = np.arange(len(vertices)).reshape(z.shape)[:-1,:-1].ravel()
    faces = np.vstack([np.c_[index,index+1,index+122], np.c_[index,index+122,index+121]])
    uv = texcoord[faces]
    centers = vertices[faces].mean(1)
    fuv = uv.mean(1)
    py,px = (fuv[:,1]*tex_h).astype(int).clip(0,tex_h-1),(fuv[:,0]*tex_w).astype(int).clip(0,tex_w-1)
    valid = observed[py,px]
    delta = points[:,:2]-model[:2]-(points[:,2:]-z0)*model[3:]
    radial = np.linalg.norm(delta,axis=1)
    angles = np.arctan2(delta[:,1],delta[:,0])
    inlier = abs(radial - np.interp(points[:,2],profile[:,0],profile[:,1]))<.018
    if kind == "pipe":
        inlier &= (points[:,2]>=start-.07)&(points[:,2]<=end+.07)
        grid = np.zeros((85,72),np.uint16)
        iy = np.floor((end+.10-points[inlier,2])/.025).astype(int).clip(0,84)
        ix = np.floor((angles[inlier]+np.pi)/(2*np.pi)*72).astype(int)%72
        np.add.at(grid,(iy,ix),1)
        padded = np.pad(grid,((0,0),(3,3)),mode="wrap").astype(np.float32)
        count = cv2.boxFilter(padded,-1,(7,9),normalize=False,borderType=cv2.BORDER_CONSTANT)[:,3:-3]
        rows = np.floor((end+.10-centers[:,2])/.025).astype(int).clip(0,84)
        valid &= count[rows,np.floor(fuv[:,0]*72).astype(int)%72]>=3
    else:
        relative = centers[:,:2]-model[:2]-(centers[:,2:]-z0)*model[3:]
        face_angles = np.arctan2(relative[:,1],relative[:,0])
        valid = np.cos(face_angles-bearing)>.24
        inlier &= (points[:,2]>=start-.02)&(points[:,2]<=end+.02)&(np.cos(angles-bearing)>-.06)
        support = cKDTree(np.c_[angles[inlier]*model[2],points[inlier,2]])
        valid &= support.query_ball_point(np.c_[face_angles*model[2],centers[:,2]],.032,return_length=True)>=3
    if not valid.any():
        raise ValueError("Ninguna cara tiene apoyo fotográfico y geométrico simultáneo.")
    stem=recipe["stem"]
    destination.mkdir(parents=True,exist_ok=False)
    np.savez_compressed(destination/(stem+".npz"),v=vertices.astype(np.float32),
                        f=faces[valid].astype(np.int32),uv=uv[valid].astype(np.float32))
    if not cv2.imwrite(str(destination/(stem+".jpg")),texture,[cv2.IMWRITE_JPEG_QUALITY,95]):
        raise OSError("Falló la escritura de la textura.")
    result=dict(rank=recipe["rank"],raw_sha256=sha,raw_region_points=len(points),model=model.tolist(),
                reference_model=recipe["model"],faces=int(valid.sum()),supported_fraction=float(valid.mean()))
    (destination/"reconstruccion.json").write_text(json.dumps(result,indent=2)+"\n")
    return result


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",type=Path)
    parser.add_argument("proposals",type=Path)
    parser.add_argument("recipe",type=Path,help="JSON con el índice del barrido y el registro fotográfico revisado.")
    parser.add_argument("new_output",type=Path)
    args=parser.parse_args()
    if args.new_output.exists():
        raise FileExistsError(args.new_output)
    print(json.dumps(rebuild(args.session,json.loads(args.proposals.read_text())["candidates"],
                             json.loads(args.recipe.read_text()),args.new_output),indent=2))
