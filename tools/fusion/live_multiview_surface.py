"""Fuse observed front-surface samples on wall-mounted outlets in one live SLAM session."""
from collections import Counter, OrderedDict
from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy.spatial import Delaunay, QhullError

# Storage cell size is independent of sensor precision. Bridges across gaps larger than
# EDGE_M or across incompatible depths are excluded even within the same silhouette.
VOXEL_M = .005
EDGE_M = .035
PLANE_M = .007
MIN_BASELINE_M = .04
MAX_VIEWS = 48
MAX_TRACKS = 256


def _unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-7 else None


def _inside(poly, xy, margin=0.):
    contour = np.array(poly, np.float32)
    xy = np.asarray(xy)
    valid = np.isfinite(xy).all(axis=1) & (xy >= contour.min(0)-margin).all(1) & (xy <= contour.max(0)+margin).all(1)
    for i in np.flatnonzero(valid):
        valid[i] = cv2.pointPolygonTest(contour, tuple(map(float, xy[i])), True) >= -margin
    return valid


def _projection(pts, eye):
    """Estimate a camera matrix from this view's own pixel-to-world correspondences."""
    if len(pts) < 16:
        return None
    sample = pts[np.linspace(0, len(pts)-1, min(len(pts),512), dtype=int)]
    rays = sample[:,2:] - eye
    forward = _unit(np.mean(rays/np.linalg.norm(rays,axis=1).clip(1e-5)[:,None], axis=0))
    if forward is None:
        return None
    right = _unit(np.cross(forward, [0,0,1] if abs(forward[2]) < .9 else [0,1,0]))
    basis = np.stack([right, np.cross(right,forward), forward])
    aligned = rays @ basis.T
    valid = aligned[:,2] > .05
    uv = sample[valid,:2]
    if len(uv)<12 or np.min(np.ptp(uv,axis=0)) < 20:
        return None
    normalized = aligned[valid,:2]/aligned[valid,2,None]
    h, agree = cv2.findHomography(normalized, uv, cv2.RANSAC, 2.)
    if h is None or agree is None or np.mean(agree) < .80:
        return None
    return (h @ basis).tolist()


def _project(xyz, sample):
    homogeneous = (np.asarray(xyz)-sample["eye"]) @ np.asarray(sample["projection"]).T
    uv = np.full((len(homogeneous),2), np.nan)
    visible = homogeneous[:,2] > 1e-5
    uv[visible] = homogeneous[visible,:2] / homogeneous[visible,2,None]
    return uv


def _fit_plane(xyz, tolerance, min_fraction, prior=None):
    if len(xyz)<4:
        return None
    rng = np.random.default_rng(1463)
    tri = xyz[rng.integers(len(xyz), size=(160,3))]
    normal = np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    length = np.linalg.norm(normal,axis=1)
    ok = length>1e-6
    normal, origin = normal[ok] / length[ok,None], tri[ok,0]
    if prior is not None:
        ok = np.abs(normal @ prior) > .88
        normal,origin = normal[ok],origin[ok]
    if not len(normal):
        return None
    residual = np.abs(xyz @ normal.T - (origin*normal).sum(1))
    votes = residual <= tolerance
    # Break inlier-count ties by fit to the inliers.
    rank = votes.sum(0) - .2*(np.minimum(residual,tolerance)/tolerance).mean(0)
    keep = votes[:,rank.argmax()]
    if keep.sum() < 4 or keep.mean()<min_fraction:
        return None
    origin = xyz[keep].mean(0)
    _,s,axes = np.linalg.svd(xyz[keep]-origin,full_matrices=False)
    if s[1] < max(.002,.05*s[0]):
        return None
    normal = axes[-1]
    if prior is not None and abs(normal @ prior) < .88:
        return None
    dist = np.abs((xyz-origin) @ normal)
    keep = dist<=tolerance
    return (origin,normal,keep) if keep.sum()>=4 and keep.mean()>=min_fraction else None


def _wall(poly, points, eye):
    lo,hi = poly.min(0),poly.max(0)
    radius = np.clip(.9*max(hi-lo),12,48)
    nearby = points[((points[:,:2]>=lo-radius)&(points[:,:2]<=hi+radius)).all(1)]
    if len(nearby) < 12:
        return None
    nearby = nearby[~_inside(poly,nearby[:,:2],margin=2)]
    if len(nearby)<12:
        return None
    if len(nearby)>384:
        nearby = nearby[np.linspace(0,len(nearby)-1,384,dtype=int)]
    fit = _fit_plane(nearby[:,2:],.010,.63)
    if fit is None:
        return None
    origin, normal, mask = fit
    # Ring coverage must surround the mask; a planar strip on a neighboring object
    # cannot establish the background at the centre of this detection.
    hull = cv2.convexHull(nearby[mask,:2].astype(np.float32))
    if cv2.pointPolygonTest(hull,tuple(map(float,(lo+hi)/2)),False)<0:
        return None
    if normal @ (eye-origin) < 0:
        normal = -normal
    towards_sensor = _unit(eye-origin)
    if towards_sensor is None or normal @ towards_sensor < .30:
        return None
    return [*normal, -float(normal@origin)]


def prepare(objects, native_points, camera_position, *, image=None):
    """Compact JSON evidence used for live inference and deterministic session replay."""
    out = [None]*len(objects)
    if native_points is None or camera_position is None:
        return out
    eye = np.asarray(camera_position,float)
    pts = np.asarray(native_points,float)
    if eye.shape!=(3,) or not np.isfinite(eye).all() or pts.ndim!=2 or pts.shape[1]!=5:
        return out
    pts = pts[np.isfinite(pts).all(1)]
    if len(pts)==0:
        return out
    projection = None
    for i,obj in enumerate(objects):
        if obj.get("class_name")!="electrical outlet":
            continue
        poly = np.asarray(obj.get("polygon"),np.float32)
        if poly.ndim!=2 or poly.shape[1]!=2 or len(poly)<3 or not np.isfinite(poly).all() or cv2.contourArea(poly)<6:
            continue
        hit = pts[_inside(poly,pts[:,:2])]
        if len(hit)<2:
            continue
        raw = len(hit)
        # Several world samples may map to one pixel: only the nearest was visible.
        order = np.argsort(np.linalg.norm(hit[:,2:]-eye,axis=1))
        _,k = np.unique(np.rint(hit[order,:2]).astype(int),axis=0,return_index=True)
        hit = hit[order[k]]
        if len(hit)<2:
            continue
        if len(hit)>256:
            hit = hit[np.linspace(0,len(hit)-1,256,dtype=int)]
        xyz = hit[:,2:]
        center = np.median(xyz,axis=0)
        # Mixed disconnected depths and implausibly large proposals are not eligible
        # for tracking as a single local outlet. Keep single-view detector output intact.
        radius = np.linalg.norm(xyz-center,axis=1)
        if np.percentile(radius,80)>.18:
            continue
        xyz = xyz[radius<=.22]
        if len(xyz)<2:
            continue
        if projection is None:
            projection = _projection(pts,eye)
        if projection is None:
            continue
        out[i] = dict(points=xyz.tolist(),raw=raw,wall=_wall(poly,pts,eye),
                      center=np.median(xyz,axis=0).tolist(),eye=eye.tolist(),
                      projection=projection,polygon=poly.tolist())
    # Duplicate masks on one photograph sometimes contain exactly the same returns.
    # Only the stronger detection may seed an identity or vote for its mesh.
    accepted = []
    ranked = sorted((i for i,item in enumerate(out) if item is not None),
                    key=lambda i:-float(objects[i].get("confidence",0) or 0))
    for i in ranked:
        measured = {tuple(p) for p in out[i]["points"]}
        duplicate = any(len(measured & prior)/max(len(measured),len(prior)) >= .8 for prior in accepted)
        if duplicate:
            out[i] = None
        else:
            accepted.append(measured)
    return out


def _overlap(source, target):
    xy = _project(source["points"],target)
    span = np.ptp(target["polygon"],axis=0)
    # Pixel margin is for association only. Mesh support below uses the actual silhouettes.
    return _inside(target["polygon"],xy,margin=float(np.clip(min(span)*.07,1,3))).mean()


def _same(track, item):
    dist = np.linalg.norm(np.asarray(item["center"])-track.anchor)
    if dist>.115:
        return False
    return any(np.linalg.norm(np.asarray(item["center"])-s["center"])<=.10
               and _overlap(s,item)>=.55 and _overlap(item,s)>=.55
               for s in reversed(track.samples))


def _point_bins(xyz):
    if len(xyz)==0:
        return np.empty((0,3))
    # Use a real return, not an averaged or generated point, as each vertex.
    _,indices = np.unique(np.floor(np.asarray(xyz)/VOXEL_M).astype(np.int64),axis=0,return_index=True)
    return np.asarray(xyz)[indices]


def _independent_eyes(samples):
    eyes = []
    for s in samples:
        eye = np.asarray(s["eye"])
        if all(np.linalg.norm(previous-eye) >= MIN_BASELINE_M for previous in eyes):
            eyes.append(eye)
    return eyes


def _surface(samples):
    supported = set()
    all_points = np.vstack([s["points"] for s in samples])
    all_unique = _point_bins(all_points)
    walls = [np.asarray(s["wall"]) for s in samples if s["wall"] is not None]
    display = all_unique[np.linspace(0,len(all_unique)-1,min(len(all_unique),512),dtype=int)]
    result = dict(vertices_m=[],triangles=[],mesh_area_m2=0.,unique_points=len(all_unique),
                  returns_m=display.round(6).tolist(),
                  foreground_points=0,supported_views=0,reason="background_unverified")
    if not walls:
        return result, None, supported
    center = np.median(all_unique,axis=0)
    walls = np.array(walls)
    # A consensus local wall must have consistent orientation and location at the outlet.
    offsets = walls[:,:3] @ center + walls[:,3]
    agree = (walls[:,:3] @ walls[:,:3].T > .94)&(np.abs(offsets[:,None]-offsets)<.018)
    keep = agree[np.argmax(agree.sum(1))]
    if keep.mean() < .60:
        return result, None, supported
    walls = walls[keep]
    normal = _unit(np.median(walls[:,:3],axis=0))
    offset = np.median(offsets[keep])
    candidates, source = [],[]
    for i,s in enumerate(samples):
        xyz = np.asarray(s["points"])
        delta = (xyz-center) @ normal + offset
        enough = (delta > .020) & (delta < .16)
        if len(samples)>1 and enough.any():
            indices = np.flatnonzero(enough)
            evidence = np.zeros(len(indices),bool)
            # The measured point must land in a second independently observed mask.
            for other in samples:
                if np.linalg.norm(np.asarray(other["eye"])-s["eye"]) >= MIN_BASELINE_M:
                    evidence |= _inside(other["polygon"],_project(xyz[indices],other),margin=0)
            enough[indices] = evidence
        candidates.extend(xyz[enough])
        source.extend([i]*int(enough.sum()))
    xyz = np.asarray(candidates,float).reshape(-1,3)
    result.update(foreground_points=len(_point_bins(xyz)),reason="insufficient_foreground_support")
    fit = _fit_plane(xyz,PLANE_M,.50,normal)
    if fit is None:
        return result,normal,supported
    _,face_normal,inlier = fit
    result["supported_views"] = len(_independent_eyes([samples[i] for i in np.unique(np.array(source)[inlier])]))
    if len(samples)>1 and result["supported_views"]<2:
        return result,normal,supported
    face_normal = face_normal * np.sign(face_normal @ normal)
    verts = _point_bins(xyz[inlier])
    right = _unit(np.cross([0,0,1] if abs(face_normal[2])<.9 else [0,1,0],face_normal))
    uv = (verts-verts.mean(0)) @ np.stack([right,np.cross(face_normal,right)],axis=1)
    if len(verts)<4:
        return result,normal,supported
    try:
        indices = Delaunay(uv).simplices
    except QhullError:
        return result,normal,supported
    xyz_tri = verts[indices]
    edges = np.linalg.norm(xyz_tri-np.roll(xyz_tri,1,axis=1),axis=2)
    tri_normal = np.cross(xyz_tri[:,1]-xyz_tri[:,0],xyz_tri[:,2]-xyz_tri[:,0])
    area2 = np.linalg.norm(tri_normal,axis=1)
    good = ((edges.max(1)<=EDGE_M) & (area2 >= .10*edges.max(1)**2)
            & (np.abs(tri_normal @ face_normal) >= .72*area2))
    indices,area2 = indices[good],area2[good]
    if len(indices):
        kept, mapped = np.unique(indices.ravel(),return_inverse=True)
        # Record bearings with more than one measured vertex that actually participates
        # in a retained triangle. Visual recognition alone is not surface coverage.
        cells = set(map(tuple,np.floor(verts[kept]/VOXEL_M).astype(int)))
        for i in np.unique(np.array(source)[inlier]):
            rows = xyz[inlier & (np.asarray(source)==i)]
            if len(cells & set(map(tuple,np.floor(rows/VOXEL_M).astype(int))))>=2:
                supported.add(int(i))
        result.update(vertices_m=verts[kept].round(6).tolist(),
                      triangles=mapped.reshape(-1,3).tolist(),mesh_area_m2=float(area2.sum()/2),
                      reason="visible_front_patches")
    else:
        result["reason"] = "gaps_between_returns"
    return result,normal,supported


def _guidance(samples, center, normal, supported):
    rays = np.array([np.asarray(s["eye"])-center for s in samples])
    bearings = np.degrees(np.arctan2(rays[:,1],rays[:,0]))
    wrap = lambda deg: (deg+180)%360-180
    span = float(min(180,np.max(np.abs(wrap(bearings[:,None]-bearings)))))
    empty = dict(relative_yaw_deg=None,target_azimuth_deg=None,direction_world=None)
    if normal is None or np.linalg.norm(normal[:2])<.3:
        return span,dict(status="insufficient_reference",message="Acércate y conserva la toma y la pared en el encuadre para orientar la próxima vista.",**empty)
    front = np.degrees(np.arctan2(normal[1],normal[0]))
    angles = [-55,-30,0,30,55]
    sampled = [a for a in angles if np.any(np.abs(wrap(bearings-front-a))<=12.5)]
    measured = [a for a in angles if any(abs(wrap(bearings[i]-front-a))<=12.5 for i in supported)]
    gaps = [a for a in angles if a not in measured]
    fields = dict(sampled_azimuths_deg=sampled,supported_azimuths_deg=measured,
                  missing_azimuths_deg=gaps,coverage_basis="bearings_with_measured_front_vertices")
    if not gaps:
        return span,dict(status="frontal_arc_sampled",message="El frente tiene retornos desde los cinco ángulos de referencia. Acércate si quedan huecos.",**fields,**empty)
    # Choose an unmeasured direction near the last position. When the target is
    # the present side but has sparse returns, recommend approaching on that bearing.
    a = min(gaps,key=lambda a:(abs(wrap(front+a-bearings[-1])),abs(a)))
    delta = float(wrap(front+a-bearings[-1]))
    sign = "derecha" if delta>=0 else "izquierda"
    angle = np.radians(front+a)
    if abs(delta)<10:
        instruction = "Acércate mirando la toma desde este lado y mantenla en el encuadre para obtener más retornos."
    else:
        instruction = (f"Mirando la toma desde esta foto, desplázate unos {abs(delta):.0f}° en arco a tu {sign} "
                       "y mantén la toma en el encuadre.")
    guide = dict(status="suggested_view",relative_yaw_deg=round(delta,1),target_azimuth_deg=a,
                 direction_world=[round(float(np.cos(angle)),5),round(float(np.sin(angle)),5),0.],
                 message=instruction,**fields)
    return span,guide


@dataclass
class _Track:
    id: str
    segment: object
    anchor: np.ndarray
    samples: list = field(default_factory=list)
    result: dict = field(default_factory=dict)


def _cells(sample, foreground=False):
    xyz = np.asarray(sample["points"])
    if foreground:
        if sample["wall"] is None:
            return set()
        plane = np.asarray(sample["wall"])
        signed = xyz @ plane[:3] + plane[3]
        xyz = xyz[(signed > .020) & (signed < .16)]
    return set(map(tuple,np.floor(xyz/VOXEL_M).astype(int)))


def _retain(track, sample):
    close = [old for old in track.samples
             if np.linalg.norm(np.asarray(old["eye"])-sample["eye"]) < MIN_BASELINE_M]
    if close and not _cells(sample).difference(*(_cells(old) for old in close)):
        return False
    if len(track.samples) >= MAX_VIEWS:
        choices = [*track.samples,sample]
        rays = np.asarray([old["eye"] for old in choices])-track.anchor
        rays /= np.linalg.norm(rays,axis=1)[:,None].clip(1e-6)
        separation = np.degrees(np.arccos(np.clip(rays @ rays.T,-1.,1.)))
        np.fill_diagonal(separation,np.inf)
        nearest = separation.min(1)
        front_cells = [_cells(old,foreground=True) for old in choices]
        freq = Counter(cell for cells in front_cells for cell in cells)
        # A singleton direction gets priority over redundant views. Within a cluster
        # preserve evidence unique to a frame, then evidence density and separation.
        ranks = [(angle>=8, sum(freq[cell]==1 for cell in cells),len(cells),round(angle,1),
                  i<len(track.samples)) for i,(angle,cells) in enumerate(zip(nearest,front_cells))]
        remove = min(range(len(choices)), key=ranks.__getitem__)
        if remove == len(track.samples):
            return False
        track.samples.pop(remove)
    track.samples.append(sample)
    return True


class LiveSurfaceAccumulator:
    """A separate instance per scan; returned indices align with the source detections."""
    prepare = staticmethod(prepare)

    def __init__(self):
        self.tracks = OrderedDict()
        self.recent = OrderedDict()
        self.sequence = 0
        self.newest_stamp = {}

    def observe(self, segment, view, sector, objects, native_points, camera_position, *, image=None):
        items = prepare(objects,native_points,camera_position,image=image)
        return self.observe_prepared(segment,view,sector,items,camera_position)

    def observe_prepared(self, segment, view, sector, prepared, camera_position):
        ids = [None]*len(prepared)
        stamp = (segment,str(view))
        if segment is None or camera_position is None:
            return ids
        if stamp in self.recent:
            return [self.tracks[k].result if k in self.tracks else None for k in self.recent[stamp]]
        # The camera publisher uses monotonic nanosecond timestamps. Never reintegrate
        # an old exposure after its in-memory lookup has aged out.
        if str(view).isdigit():
            timestamp = int(view)
            if timestamp < self.newest_stamp.get(segment,0):
                return ids
            self.newest_stamp[segment] = timestamp
        matches = [[k for k,t in self.tracks.items() if t.segment==segment and _same(t,s)]
                   if s is not None else [] for s in prepared]
        for i,s in enumerate(prepared):
            if s is None or len(matches[i])>1:
                continue
            k = matches[i][0] if matches[i] else None
            if k and sum(k in m for m in matches)!=1:
                continue
            if k is None:
                self.sequence += 1
                k = f"mv-{self.sequence:06d}"
                self.tracks[k] = _Track(k,segment,np.asarray(s["center"]))
                if len(self.tracks)>MAX_TRACKS:
                    self.tracks.popitem(last=False)
            if k not in self.tracks:
                continue
            track = self.tracks[k]
            self.tracks.move_to_end(k)
            ids[i] = k
            # At near-identical viewpoints a new exposure can add genuinely new returns,
            # but it cannot corroborate a surface in another photo from the same position.
            changed = _retain(track,dict(s,view=str(view),sector=sector))
            single = _surface([s])[0]
            single.update(view=str(view),sector=sector)
            if not changed:
                track.result = dict(track.result,single_view_mesh=single)
                continue
            track.anchor = np.median([item["center"] for item in track.samples],axis=0)
            surface,normal,supported = _surface(track.samples)
            last = track.samples[-1]
            span,guide = _guidance(track.samples,track.anchor,normal,supported)
            independent_views = len(_independent_eyes(track.samples))
            track.result = dict(id=k,views=independent_views,observations=len(track.samples),raw_returns=sum(item["raw"] for item in track.samples),
                                last_view=last["view"],last_sector=last["sector"],last_camera_position_m=last["eye"],schema_version=1,center_m=track.anchor.round(6).tolist(),
                                view_span_deg=round(span,1),guidance=guide,single_view_mesh=dict(single),
                                pending_back=True,voxel_m=VOXEL_M,edge_limit_m=EDGE_M,**surface)
            track.result["status"] = ("single_view" if independent_views==1 else
                                      "mesh_supported" if surface["triangles"] else "accumulating")
        self.recent[stamp]=ids
        if len(self.recent)>128:
            self.recent.popitem(last=False)
        return [self.tracks[k].result if k in self.tracks else None for k in ids]
