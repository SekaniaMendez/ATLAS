"""Reproject background faces whose source photograph was occluded by a measured cylinder."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import shutil
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.fusion.continuous_route_mesh import cv2, np, o3d, depth_image, project


def radial_and_ray(points, origin, model, zref):
    center = np.asarray(model[:2]) + (points[:, 2:] - zref) * np.asarray(model[3:])
    delta = points[:, :2] - center
    dist = np.linalg.norm(delta, axis=1)
    cam = origin[:2] - (np.asarray(model[:2]) + (origin[2] - zref) * np.asarray(model[3:]))
    ray = delta - cam
    t = -np.sum(ray * cam, axis=1) / np.maximum(np.sum(ray * ray, axis=1), 1e-10)
    t = np.clip(t, 0, 1)
    closest = np.linalg.norm(cam + t[:, None] * ray, axis=1)
    crossing_z = origin[2] + t * (points[:, 2] - origin[2])
    return dist, closest, crossing_z


def contamination(points, origin, obj):
    model, zref, (lo, hi) = obj
    radial, closest, z = radial_and_ray(points, origin, model, zref)
    # Account for pose error and for pixel footprints on distant sources.
    uncertainty = .038 + .022 * np.linalg.norm(origin - points, axis=1)
    threshold = model[2] + np.minimum(.25, uncertainty)
    return ((radial > model[2] + .015) & (radial < model[2] + .62) &
            (closest < threshold) & (z > lo - .045) & (z < hi + .045))


def sample_image(image, uv):
    uv = np.asarray(uv, 'f4')
    return cv2.remap(image, uv[:, 0, None], uv[:, 1, None], cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE)[:, 0]


class Reprojection:
    def __init__(self, session, poses, excluded, geometry):
        self.camera = session / 'camera'
        with np.load(poses) as f:
            self.mats = dict(zip(f['seq'][f['valid']], f['M'][f['valid']]))
        self.frames = sorted(set(self.mats) - set(excluded))
        self.profiles = {}
        self.scene = o3d.t.geometry.RaycastingScene(nthreads=3)
        for p, f in geometry:
            self.scene.add_triangles(o3d.core.Tensor(p.astype('f4')), o3d.core.Tensor(f.astype('u4')))

    @lru_cache(maxsize=256)
    def intrinsics(self, frame):
        meta = json.loads((self.camera / f'{frame:08}.json').read_text())
        return np.array(meta['intrinsics_row_major']).reshape(3, 3), meta['width'], meta['height']

    @lru_cache(maxsize=32)
    def image(self, frame):
        image = cv2.imread(str(self.camera / f'{frame:08}.jpg'), cv2.IMREAD_REDUCED_COLOR_2)
        if image is None:
            raise ValueError(f'Fotografía ilegible: {frame}')
        return image

    @lru_cache(maxsize=32)
    def depth(self, frame):
        k, w, h = self.intrinsics(frame)
        return depth_image(self.scene, self.mats[frame], k, w, h)

    def silhouette(self, seq, obj):
        model, zref, (lo, hi) = obj
        key = (seq, zref, *model)
        if key in self.profiles:
            return self.profiles[key]
        m = self.mats[seq]
        k, w, h = self.intrinsics(seq)
        z = np.linspace(lo, hi, 39)
        axis = np.column_stack((model[:2] + (z[:,None]-zref)*model[3:], z))
        screen, _ = project(axis,m,k)
        longitudinal = screen[-1] - screen[0]
        longitudinal /= max(np.linalg.norm(longitudinal),1e-6)
        trans = np.array([-longitudinal[1],longitudinal[0]])
        ray = m[:2,3] - model[:2]
        off = np.r_[-ray[1],ray[0],0.]
        off *= model[2]/max(np.linalg.norm(off),1e-6)
        plus,_ = project(axis+off,m,k)
        radius = np.maximum(2.,abs(np.einsum('ij,j->i',plus-screen,trans)))
        grid = np.linspace(-5.7,5.7,229)
        uv = screen[:,None,:] + (grid[None,:]*radius[:,None])[:,:,None]*trans
        image = self.image(seq)
        scale = np.array([image.shape[1]/w,image.shape[0]/h])
        bgr=sample_image(image,((uv+.5)*scale-.5).reshape(-1,2)).reshape(len(z),len(grid),3)
        gray=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY).astype(float)
        hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
        hue=self.hues.get(zref)
        hue_dist=abs(hsv[:,:,0].astype(float)-hue) if hue is not None else np.full(gray.shape,90.)
        mask=(np.minimum(hue_dist,180-hue_dist)<13)&(hsv[:,:,1]>37)&(hsv[:,:,2]>32)
        def at(a):return int(np.clip(np.rint((a-grid[0])/(grid[1]-grid[0])),0,len(grid)-1))
        best=(-1e5,0.,1.)
        for shift in np.arange(-4.2,4.21,.12):
            for wid in [.85,1.,1.15]:
                left_outer=gray[:,at(shift-wid-.17)];right_outer=gray[:,at(shift+wid+.17)]
                step1=(left_outer-gray[:,at(shift-wid+.17)])
                step2=(right_outer-gray[:,at(shift+wid-.17)])
                edge=np.median(np.minimum(np.abs(step1),np.abs(step2)))
                interior=mask[:,at(shift-.68*wid):at(shift+.68*wid)+1].mean()
                exterior=(mask[:,at(shift-wid-.28)].mean()+mask[:,at(shift+wid+.28)].mean())*.5
                grade=edge+70*(interior-exterior)-2.3*abs(shift)-4*abs(1-wid)
                if grade>best[0]:best=(grade,shift,wid)
        grade,shift,wid=best
        data=(longitudinal,trans,screen@longitudinal,
              screen@trans+radius*shift,radius*wid,scale,grade)
        self.profiles[key]=data
        return data

    def screen_mask(self, seq, obj, points, fallback=False):
        long,trans,knot,mid,radius,scale,grade=self.silhouette(seq,obj)
        uv,_=project(points,self.mats[seq],self.intrinsics(seq)[0])
        along=np.einsum('ij,j->i',uv,long)
        center=np.interp(along,knot,mid)
        r=np.interp(along,knot,radius)
        ratio=(np.einsum('ij,j->i',uv,trans)-center)/r
        extent=(along>=knot.min()-.1*r)&(along<=knot.max()+.1*r)
        if not fallback:return ratio,extent,grade
        # A neutral, low-frequency estimate from the two sides of the same wall.
        # Images and text are never copied into empirically hidden parts of the wall.
        source=self.image(seq)
        # Lightly blur neighbouring wall samples to avoid propagating text or distinct edges.
        colors=[]
        for offset in [-1.9,-1.68,-1.5,1.5,1.68,1.9]:
            q=uv+(offset-ratio)[:,None]*r[:,None]*trans
            colors.append(sample_image(source,(q+.5)*scale-.5))
        colors=np.stack(colors).astype(float)
        luma=np.einsum('...j,j->...',colors,[.114,.587,.299])
        left=np.median(luma[:3],axis=0);right=np.median(luma[3:],axis=0)
        mix=np.clip(.5+ratio*.30,0,1)
        neutral=left*(1-mix)+right*mix
        return ratio,extent,grade,np.repeat(neutral[:,None],3,axis=1).astype('u1')

    def cameras(self, obj, frames):
        model, zref, _ = obj
        ctr = np.array([*model[:2], zref])
        candidates = []
        for seq in frames:
            m = self.mats[seq]
            dist = np.linalg.norm(m[:3, 3] - ctr)
            if not .6 < dist < 14:
                continue
            k, w, h = self.intrinsics(seq)
            uv, z = project(ctr[None], m, k)
            if z[0] > .45 and np.all(uv[0] > -30) and np.all(uv[0] < [w+30, h+30]):
                ray = (m[:3, 3] - ctr) / dist
                candidates.append((dist, int(seq), ray))
        selected = []
        for _, seq, ray in sorted(candidates, key=lambda row: row[0]):
            if all(np.linalg.norm(ray - d) > .045 for _, d in selected):
                selected.append((seq, ray))
        return [seq for seq, _ in selected[:40]]

    def replace(self, points, obj, source, candidates, normal, neutral):
        model, zref, (lo, hi) = obj
        center = points.mean(axis=0)
        origin = self.mats[source][:3, 3]
        if (origin-center) @ normal < 0:
            normal = -normal
        costs, colors = [], []
        for seq in candidates:
            m = self.mats[seq]
            direction = m[:3, 3] - center
            dist = np.linalg.norm(direction)
            incidence = direction @ normal / max(dist, 1e-7)
            if seq == source or incidence < .15:
                continue
            _, clearance, zcross = radial_and_ray(points, m[:3, 3], model, zref)
            margin = clearance - model[2] - min(.16, .041 + .013*dist)
            ratio,extent,grade=self.screen_mask(seq,obj,points)
            clear=(margin>0)|((grade>8)&(abs(ratio)>1.20)&(clearance>model[2]+.008))
            clear |= (zcross < lo-.085) | (zcross > hi+.085)
            clear &= ~extent | (abs(ratio)>1.15) | (grade<8)
            if not np.any(clear):
                continue
            k, w, h = self.intrinsics(seq)
            uv, z = project(points, m, k)
            valid = clear & (z > .35) & np.all(uv > 2, axis=1) & np.all(uv < [w-3, h-3], axis=1)
            if not np.any(valid):
                continue
            dep = self.depth(seq)
            pixels = np.clip(((uv+.5)*[dep.shape[1]/w, dep.shape[0]/h]).astype('i4'),
                             0, [dep.shape[1]-1, dep.shape[0]-1])
            valid &= abs(dep[pixels[:, 1], pixels[:, 0]] - z) < .06 + .01*z
            if not np.any(valid):
                continue
            quality = incidence**.8 / (1. + dist*.15) * np.clip(margin/.09, .15, 1.)
            image = self.image(seq)
            samples=sample_image(image, (uv+.5)*[image.shape[1]/w, image.shape[0]/h]-.5)
            tint=self.hues.get(zref)
            if tint is not None:
                hsv=cv2.cvtColor(samples[:,None,:],cv2.COLOR_BGR2HSV)[:,0]
                diff=abs(hsv[:,0].astype(float)-tint)
                # Coloured outlines surviving geometric tests are ambiguous background.
                valid &= ~((np.minimum(diff,180-diff)<13)&(hsv[:,1]>55)&(hsv[:,2]>40))
            if valid.any():
                costs.append(np.where(valid, quality, 0))
                colors.append(samples)
        result = neutral.copy()
        if not colors:
            return result, np.zeros(len(points),bool)
        quality = np.array(costs)
        rgb = np.array(colors)
        # Pick the donor closest to the multi-view median; avoid averaging two distinct boundaries.
        # In the absence of a valid ray keep an explicit neutral shade.
        order = np.argsort(-quality, axis=0)[:7]
        indexes = np.arange(len(points))
        available = quality[order,indexes] > 0
        observed = available.any(axis=0)
        if observed.any():
            ref = rgb[order,indexes].astype('f4')
            sub = ref[:,observed].copy()
            sub[~available[:,observed]] = np.nan
            consensus = np.nanmedian(sub, axis=0)
            difference = abs(sub - consensus).mean(axis=2)
            score = np.nan_to_num(difference,nan=1e4) - 10*quality[order,indexes][:,observed]
            result[observed] = ref[score.argmin(axis=0),np.flatnonzero(observed)].astype('u1')
        return result, observed


def clean(session, directory, poses, detail_file, output):
    items = json.loads(detail_file.read_text())
    objects = {}
    hue_by_height = {}
    for item in items:
        if 'cylinder' in item:
            data = json.loads((detail_file.parent / item['metadata']).read_text())
            objects[item['name']] = (np.asarray(data['model']), data['zref'], data['z_range'])
            atlas_path = (detail_file.parent / item['cylinder']).with_suffix('.jpg')
            color = cv2.imread(str(atlas_path))
            if color is not None:
                hsv = cv2.cvtColor(color,cv2.COLOR_BGR2HSV)
                hues=hsv[:,:,0][(hsv[:,:,1]>45)&(hsv[:,:,2]>35)]
                if len(hues):hue_by_height[data['zref']]=int(np.argmax(np.bincount(hues,minlength=180)))
    if not objects:
        raise ValueError('La configuración debe contener al menos un detalle cilíndrico medido.')
    if output.exists():
        raise FileExistsError(output)
    report = json.loads((directory/'report.json').read_text())
    def geo():
        for sector in report['sectors']:
            with np.load(directory/f"sector-{sector['sector']}.npz") as s:
                yield s['p'],s['f']
    repro = Reprojection(session, poses, report.get('excluded_frames', []), geo())
    repro.hues=hue_by_height
    keyframes=sorted({i for entry in report['sectors'] for i in entry['frames']})
    donors={k:list(dict.fromkeys(repro.cameras(obj,keyframes)+repro.cameras(obj,repro.frames))) for k,obj in objects.items()}
    output.parent.mkdir(parents=True,exist_ok=True)
    totals = {k:dict(faces=0, texels=0, observed=0, donor_candidates=donors[k]) for k in objects}
    with tempfile.TemporaryDirectory(dir=output.parent,prefix='.atlas-fondo-') as tmp:
        dest = Path(tmp)/'ruta'
        dest.mkdir()
        extra = []
        number = max(s['sector'] for s in report['sectors'])
        resolution = 64
        # Each replaced face receives a separate UV island while retaining its original 3D vertices.
        y,x = np.mgrid[:resolution,:resolution]
        a,b = np.clip((x.ravel()-2)/(resolution-5),0,1),np.clip((y.ravel()-2)/(resolution-5),0,1)
        b = np.minimum(b,1-a)
        bary = np.column_stack((1-a-b,a,b))
        def flush():
            nonlocal number
            if not extra:return
            number+=1
            count=len(extra);cols=min(16,count);rows=(count+cols-1)//cols
            atlas=np.zeros((rows*resolution,cols*resolution,3),'u1');v=[];uv=[]
            for i,(p,tile) in enumerate(extra):
                xx,yy=i%cols*resolution,i//cols*resolution
                atlas[yy:yy+resolution,xx:xx+resolution]=tile
                v.extend(p);uv.extend((np.array([[2,2],[resolution-3,2],[2,resolution-3]])+[xx+.5,yy+.5])/[atlas.shape[1],atlas.shape[0]])
            np.savez_compressed(dest/f'sector-{number}.npz',p=np.array(v,'f4'),f=np.arange(count*3,dtype='i4').reshape(-1,3),uv=np.array(uv,'f4'))
            cv2.imwrite(str(dest/f'sector-{number}.jpg'),atlas,[cv2.IMWRITE_JPEG_QUALITY,96])
            report['sectors'].append(dict(sector=number,frames=[],triangles=count,background_reprojection=True))
            extra.clear()
        for entry in list(report['sectors']):
            path=directory/f"sector-{entry['sector']}.npz"
            with np.load(path) as mesh: p,f,uv=mesh['p'],mesh['f'],mesh['uv']
            atlas_path=path.with_suffix('.jpg')
            keep=np.ones(len(f),bool)
            centers=p[f].mean(axis=1)
            image=None
            for name,obj in objects.items():
                model,zref,(lo,hi)=obj
                near=(np.linalg.norm(centers[:,:2]-model[:2],axis=1)<model[2]+.75)&(centers[:,2]>lo-.20)&(centers[:,2]<hi+.20)
                if not near.any():continue
                if image is None:image=cv2.imread(str(atlas_path))
                h,w=image.shape[:2]
                cols,rows=min(2,len(entry['frames'])),(len(entry['frames'])+1)//2
                for faceid in np.flatnonzero(near&keep):
                    tri=f[faceid];T=p[tri];tex=uv[tri]
                    i,j=np.floor(tex.mean(axis=0)*[cols,rows]).astype(int)
                    seq=entry['frames'][j*cols+i]
                    ori=repro.mats[seq][:3,3]
                    probe=np.vstack([T,T.mean(0),(T+T[[1,2,0]])/2])
                    red_detail = zref in repro.hues and min(repro.hues[zref],180-repro.hues[zref]) < 15
                    if not red_detail and not contamination(probe,ori,obj).any():continue
                    world=np.einsum("ij,jk->ik",bary,T);mask=contamination(world,ori,obj)
                    fringe=None
                    if red_detail:
                        radial,ray_gap,zc=radial_and_ray(world,ori,model,zref)
                        fringe=(radial<model[2]+.55)&(ray_gap<model[2]+.28)&(zc>lo-.14)&(zc<hi+.14)
                        if fringe.any():
                            photo_uv=project(world,repro.mats[seq],repro.intrinsics(seq)[0])[0]
                            raw=sample_image(repro.image(seq),(photo_uv+.5)/2-.5).astype('f4')
                            b,g,r=raw.T
                            # The narrow red shoulder can extend beyond the measured cylindrical wall.
                            # Limit this extension to foreground-coloured pixels so dark hoses remain untouched.
                            fringe &= (r>1.23*g)&(r>1.12*b)&(r>45)
                            mask |= fringe
                    if not mask.any():continue
                    ratio,extent,grade,neutral=repro.screen_mask(seq,obj,world,True)
                    alpha=np.clip((1.08-abs(ratio))/.16,0,1)*extent
                    if grade<8:
                        # Weak contour evidence only licenses changes at pixels of the object's measured colour.
                        src_col=sample_image(repro.image(seq),(project(world,repro.mats[seq],repro.intrinsics(seq)[0])[0]+.5)/2-.5)
                        hsv=cv2.cvtColor(src_col[:,None,:],cv2.COLOR_BGR2HSV)[:,0]
                        hue=repro.hues.get(zref)
                        diff=abs(hsv[:,0].astype(float)-hue) if hue is not None else np.full(len(hsv),90.)
                        alpha*=((np.minimum(diff,180-diff)<14)&(hsv[:,1]>40)&(hsv[:,2]>35))
                    if red_detail and fringe is not None:
                        alpha=np.maximum(alpha,fringe.astype(float))
                    mask &= alpha>.003
                    if not mask.any():continue
                    values=sample_image(image,np.einsum("ij,jk->ik",bary,tex)*[w,h]-.5)
                    n=np.cross(T[1]-T[0],T[2]-T[0]);n/=max(np.linalg.norm(n),1e-9)
                    replacement,genuine=repro.replace(world[mask],obj,seq,donors[name],n,
                                                       neutral[mask])
                    weight=alpha[mask,None]
                    values[mask]=np.rint((1-weight)*values[mask]+weight*replacement).astype('u1')
                    extra.append((T,values.reshape(resolution,resolution,3)))
                    keep[faceid]=False;totals[name]['faces']+=1
                    # Count only the interior of UV triangles, excluding gutter pixels.
                    inside=((x.ravel()>=2)&(y.ravel()>=2)&(x.ravel()+y.ravel()<=resolution-1))[mask]
                    totals[name]['texels']+=int(inside.sum());totals[name]['observed']+=int(genuine[inside].sum())
                    if len(extra)>=256:flush()
            if keep.any():
                if keep.all(): shutil.copy2(path,dest/path.name)
                else: np.savez_compressed(dest/path.name,p=p,f=f[keep],uv=uv)
                shutil.copy2(atlas_path,dest/atlas_path.name);entry['triangles']=int(keep.sum())
            else:
                report['sectors'].remove(entry)
        flush()
        report['background_reprojection']=totals
        (dest/'report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(totals),flush=True)
        dest.rename(output)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('session','surfaces','poses','details','new_output'):parser.add_argument(name,type=Path)
    args=parser.parse_args();cv2.setNumThreads(1)
    clean(args.session,args.surfaces,args.poses,args.details,args.new_output)
