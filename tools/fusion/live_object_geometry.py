"""Provisional, visible-surface measurements on ATLAS photographic sectors (SLAM metres)."""
from collections import defaultdict
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import cv2
import numpy as np

FACES = ("front", "left", "right", "top", "bottom", "back")


@dataclass
class SectorMesh:
    xyz: np.ndarray
    uv: np.ndarray
    faces: dict
    views: dict


def load_sector(path):
    """Read the UV and vertex indices independently. UVs are bottom-left, textures top-left."""
    xyz, uv, faces, views = [], [], defaultdict(list), {}
    material = None
    with Path(path).open() as f:
        for line in f:
            row = line.split()
            if not row:
                continue
            if row[:2] == ["#", "atlas_view"] and len(row) == 7:
                views["foto" + row[2]] = {"segment_id": int(row[3]),
                                           "camera_position_m": list(map(float, row[4:7]))}
            elif row[0] == "v":
                xyz.append([float(a) for a in row[1:4]])
            elif row[0] == "vt":
                uv.append([float(a) for a in row[1:3]])
            elif row[0] == "usemtl":
                material = row[1]
            elif row[0] == "f" and material:
                indices = []
                for corner in row[1:]:
                    v, t = corner.split("/")[:2]
                    v, t = int(v), int(t)
                    if v == 0 or t == 0:
                        raise ValueError("Los índices de caras OBJ deben ser distintos de cero")
                    indices.append((v - 1 if v > 0 else len(xyz) + v,
                                    t - 1 if t > 0 else len(uv) + t))
                for j in range(1, len(indices) - 1):
                    faces[material].append([indices[0], indices[j], indices[j + 1]])
    return SectorMesh(np.asarray(xyz, float).reshape(-1, 3), np.asarray(uv, float).reshape(-1, 2),
                      {k: np.asarray(v, int) for k, v in faces.items()}, views)


def _unit(v):
    norm = np.linalg.norm(v)
    return v / norm if norm > 1e-10 else None


def _plane(xyz):
    """Fit a dominant plane to measured samples. Mixed depths may yield no acceptable surface."""
    center = np.median(xyz, axis=0)
    scale = np.linalg.norm(np.percentile(xyz, 90, axis=0) - np.percentile(xyz, 10, axis=0))
    tol = np.clip(scale * .035, .003, .018)
    rng = np.random.default_rng(216)
    triplets = rng.integers(len(xyz), size=(80, 3))
    a, b, c = (xyz[triplets[:, j]] for j in range(3))
    normals = np.cross(b-a, c-a)
    norms = np.linalg.norm(normals, axis=1)
    valid = norms > 1e-8
    normals = normals[valid] / norms[valid, None]
    if not len(normals):
        return None
    offsets = ((a[valid] - center) * normals).sum(axis=1)
    dist = np.abs((xyz-center) @ normals.T - offsets)
    winner = np.argmax((dist <= tol).sum(axis=0))
    keep = dist[:, winner] <= tol
    if keep.sum() < 4 or keep.mean() < .78:
        return None
    center = xyz[keep].mean(axis=0)
    _, eig, axes = np.linalg.svd(xyz[keep]-center, full_matrices=False)
    if eig[1] < .025 * eig[0] or eig[1] < .001:
        return None
    normal = axes[-1]
    error = np.abs((xyz-center) @ normal)
    keep = error <= tol
    if keep.sum() < 4 or keep.mean() < .78:
        return None
    return center, normal, keep, float(tol)


def measure_polygon(mesh, material, polygon, width, height, camera_position_m=None, points=None):
    """Project the supported part of a mask or manual logo ROI onto a locally fitted surface.

    Optional points contain native u,v pixels and measured SLAM x,y,z in metres. A projected
    polygon entirely inside a large triangle does not establish the object's own depth.
    Returned dimensions describe the supported visible footprint, including for a printed logo.
    """
    width, height = int(width), int(height)
    poly = np.asarray(polygon, dtype=float)
    if width <= 0 or height <= 0 or poly.ndim != 2 or poly.shape[1] != 2 or len(poly) < 3 or not np.isfinite(poly).all():
        raise ValueError("Tamaño de textura o polígono no válido")
    supp = {"triangles": 0, "vertices_inside": 0, "returns_inside": 0, "independent_pixels": 0,
            "plane_inliers": 0, "coverage_fraction": 0., "normal_oriented": False}
    result = dict(status="rgb_only", center_m=None, width_m=None, height_m=None, normal_m=None,
                  right_axis=None, up_axis=None, quality=None, support=supp, measurement_scope=None)
    def insufficient(cause):
        result["reason"] = cause
        return result
    lo = np.maximum(0, np.floor(poly.min(axis=0))).astype(int)
    hi = np.minimum([width-1, height-1], np.ceil(poly.max(axis=0))).astype(int)
    if np.any(hi-lo < 2):
        return insufficient("mask_outside_or_too_small")
    mask = np.zeros(tuple((hi-lo+1)[::-1]), np.uint8)
    cv2.fillPoly(mask, [np.rint(poly-lo).astype(np.int32)], 1)
    mask_area = int(mask.sum())
    if mask_area < 9:
        return insufficient("mask_outside_or_too_small")
    def inside(pixels):
        xy = np.rint(pixels-lo).astype(np.int32)
        valid = ((xy >= 0) & (xy <= hi-lo)).all(axis=1)
        valid[valid] = mask[xy[valid, 1], xy[valid, 0]] != 0
        return valid

    pixels, world = [], []
    faces = mesh.faces.get(material)
    tri_px = np.empty((0, 3, 2)); tri_xyz = np.empty((0, 3, 3))
    if faces is not None and len(faces):
        tex = mesh.uv[faces[:, :, 1]]
        tri_px = tex * [width, -height] + [-.5, height-.5]
        overlaps = ((tri_px.max(axis=1) >= lo) & (tri_px.min(axis=1) <= hi)).all(axis=1)
        tri_px = tri_px[overlaps]
        tri_xyz = mesh.xyz[faces[overlaps, :, 0]]
        samples = np.unique(np.concatenate((tri_px, tri_xyz), axis=2).reshape(-1, 5), axis=0)
        verts = samples[inside(samples[:, :2])]
        supp["vertices_inside"] = len(verts)
        pixels.extend(verts[:, :2]); world.extend(verts[:, 2:])
    if points is not None:
        hits = np.asarray(points, dtype=float)
        if hits.ndim != 2 or hits.shape[1] != 5:
            raise ValueError("Los retornos requieren cinco columnas u,v,x,y,z")
        hits = hits[np.isfinite(hits).all(axis=1)]
        hits = hits[inside(hits[:, :2])]
        supp["returns_inside"] = len(hits)
        pixels.extend(hits[:, :2]); world.extend(hits[:, 2:])
    if len(pixels) < 4:
        return insufficient("insufficient_direct_lidar")
    pixels, world = np.array(pixels), np.array(world)
    # Repeated hits and mesh vertices generated from those hits count only once per source pixel.
    _, unique = np.unique(np.rint(pixels).astype(int), axis=0, return_index=True)
    pixels, world = pixels[unique], world[unique]
    supp["independent_pixels"] = len(pixels)
    if len(pixels) < 4:
        return insufficient("insufficient_distinct_pixels")
    if len(pixels) > 1024:
        subset = np.linspace(0, len(pixels)-1, 1024, dtype=int)
        pixels, world = pixels[subset], world[subset]
    plane = _plane(world)
    if plane is None:
        return insufficient("ambiguous_depth_or_line_support")
    origin, normal, keep, tol = plane
    xy = pixels[keep]
    supp["plane_inliers"] = len(xy)
    supp["plane_fit_tolerance_m"] = tol
    error = np.abs((world[keep]-origin) @ normal)
    supp["plane_residual_p90_m"] = float(np.percentile(error,90))
    # A small strip, even if perfectly planar, cannot establish the full object's dimensions.
    hull = cv2.convexHull(np.rint(xy-lo).astype(np.int32))
    direct = np.zeros_like(mask)
    cv2.fillConvexPoly(direct, hull, 1)
    direct &= mask
    coverage = float(direct.sum())/mask_area
    supp["coverage_fraction"] = round(coverage, 4)
    if coverage < .45:
        return insufficient("insufficient_mask_coverage")
    # Orient the measured normal from a real sensor centre, or from the native OBJ winding.
    if camera_position_m is None:
        camera_position_m = mesh.views.get(material, {}).get("camera_position_m")
    contour_normals = []
    for px, xyz in zip(tri_px, tri_xyz):
        if np.max(np.abs((xyz-origin) @ normal)) > 2*tol:
            continue
        region = np.zeros_like(mask)
        cv2.fillConvexPoly(region, np.rint(px-lo).astype(np.int32), 1)
        if not cv2.countNonZero(region & direct):
            continue
        supp["triangles"] += 1
        face_normal = np.cross(xyz[1]-xyz[0], xyz[2]-xyz[0])
        # ATLAS winds the face counterclockwise in UV (clockwise in native top-left pixels).
        px_a, px_b = px[1]-px[0], px[2]-px[0]
        signed = px_a[0]*px_b[1]-px_a[1]*px_b[0]
        if abs(signed)>1e-6 and np.linalg.norm(face_normal)>1e-10:
            contour_normals.append(-np.sign(signed)*face_normal)
    viewing = None
    if camera_position_m is not None:
        viewing = _unit(np.asarray(camera_position_m, float)-origin)
    elif contour_normals:
        viewing = _unit(np.sum(contour_normals, axis=0))
    if viewing is not None and abs(normal@viewing) > .10:
        if normal@viewing < 0:
            normal = -normal
        supp["normal_oriented"] = True
    up_hint = np.array([0.,0.,1.])
    if abs(normal@up_hint) > .94:
        up_hint = np.array([0.,1.,0.])
    up = _unit(up_hint-normal*(normal@up_hint))
    right = np.cross(up, normal)
    basis = np.stack((right, up), axis=1)
    metric = (world[keep]-origin) @ basis
    transform, accepted = cv2.findHomography(xy.astype(float), metric.astype(float),
                                            cv2.RANSAC, max(.002,tol))
    if transform is None or accepted is None or accepted.mean() < .75:
        return insufficient("inconsistent_pixel_to_surface_fit")
    # Restrict dimensions to the region supported by measured points, not a fitted virtual box.
    contours, _ = cv2.findContours(direct, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    boundary = np.concatenate(contours, axis=0).astype(float) + lo
    proj = cv2.perspectiveTransform(boundary, transform).reshape(-1, 2)
    if not np.isfinite(proj).all():
        return insufficient("singular_pixel_to_surface_fit")
    a, b = np.percentile(proj, [1, 99], axis=0)
    size = b-a
    if size.min() <= .001 or size.max() > 1.3*np.linalg.norm(np.ptp(world[keep],axis=0)):
        return insufficient("unreliable_visible_extents")
    result.update(status="lidar_supported", reason=None, center_m=(origin + basis @ ((a+b)/2)).tolist(),
                  width_m=float(size[0]),height_m=float(size[1]),normal_m=normal.tolist(),
                  right_axis=right.tolist(),up_axis=up.tolist(),quality="provisional",
                  measurement_scope="supported_visible_planar_footprint")
    result["material"] = material
    result["footprint_world_m"] = []
    for contour in contours:
        if len(contour) < 3:
            continue
        # These are the visible, supported outlines on the measured plane, including for a logo.
        uv_outline = cv2.approxPolyDP(contour, 1.0, True).astype(float) + lo
        flat = cv2.perspectiveTransform(uv_outline, transform).reshape(-1, 2)
        if len(flat) >= 3:
            result["footprint_world_m"].append((origin + flat @ basis.T).round(5).tolist())
    boundary_distance = cv2.distanceTransform(np.pad(mask, 1), cv2.DIST_L2, 3)[1:-1,1:-1]
    sampled = np.rint(xy-lo).astype(int)
    band = np.clip(.045 * min(mask.shape), 2, 5)
    near = boundary_distance[sampled[:,1],sampled[:,0]] <= band
    edge_xyz, edge_uv = world[keep][near], xy[near] - xy.mean(axis=0)
    if len(edge_xyz) > 64:
        order = np.argsort(np.arctan2(edge_uv[:,1], edge_uv[:,0]))
        edge_xyz = edge_xyz[order[np.linspace(0,len(order)-1,64,dtype=int)]]
    supp["edge_samples_m"] = edge_xyz.round(5).tolist()
    return result


def _dimension(g):
    return np.array([g["width_m"],g["height_m"]])


def _same_front(g, h):
    d, e = _dimension(g), _dimension(h)
    if np.any(np.minimum(d,e)/np.maximum(d,e) < .66):
        return False
    same_side = float(np.dot(g["normal_m"], h["normal_m"]))
    if not g["support"].get("normal_oriented") or not h["support"].get("normal_oriented"):
        return False
    if same_side < .92:
        return False
    delta = np.array(g["center_m"]) - h["center_m"]
    dim = np.minimum(d, e)
    if np.linalg.norm(delta) > min(.15, .30*np.linalg.norm(dim)):
        return False
    return (abs(delta @ h["normal_m"]) < min(.035, .17*dim.min()) and
            abs(delta @ h["right_axis"]) < .30*dim[0] and abs(delta @ h["up_axis"]) < .30*dim[1])


def _face(reference, current):
    if not reference["support"].get("normal_oriented") or not current["support"].get("normal_oriented"):
        return None
    n = np.array(current["normal_m"])
    axes = np.array([reference["normal_m"],np.negative(reference["right_axis"]),reference["right_axis"],
                     reference["up_axis"],np.negative(reference["up_axis"]),np.negative(reference["normal_m"])])
    dots = axes @ n
    winner = int(np.argmax(dots))
    return FACES[winner] if dots[winner] >= .87 else None


def _shared_edge(g, h):
    """Two outward planes must terminate at the same measured edge across both silhouettes."""
    if not all(s["support"].get("normal_oriented") for s in (g,h)):
        return False
    n, m = (np.asarray(s["normal_m"]) for s in (g,h))
    if abs(n @ m) > .35:
        return False
    p, q = (np.asarray(s["center_m"]) for s in (g,h))
    edge = _unit(np.cross(n, m))
    spans = [abs(edge @ s["right_axis"])*s["width_m"] + abs(edge @ s["up_axis"])*s["height_m"]
             for s in (g,h)]
    small = min(spans)
    tolerance = np.clip(.032*small, .003, .016)
    # Outward normals of a convex corner put each surface interior behind the other.
    if (p-q) @ m > tolerance or (q-p) @ n > tolerance:
        return False
    edges = [np.asarray(s["support"].get("edge_samples_m",[]),float).reshape(-1,3) for s in (g,h)]
    lengths = []
    for points, opposite_origin, opposite_normal in zip(edges, (q,p), (m,n)):
        near = points[np.abs((points-opposite_origin) @ opposite_normal) <= tolerance]
        if len(near) < 3:
            return False
        lengths.append((near-p) @ edge)
    lo, hi = max(x.min() for x in lengths), min(x.max() for x in lengths)
    if hi-lo < max(.015, .55*small, .40*max(spans)):
        return False
    # An isolated corner or two unrelated endpoints are insufficient. Both sides need
    # measured returns along the beginning, middle and end of a common interval.
    for samples in lengths:
        common = samples[(samples>=lo-tolerance) & (samples<=hi+tolerance)]
        thirds = np.clip(((common-lo)*3/(hi-lo)).astype(int),0,2)
        if len(np.unique(thirds)) < 3:
            return False
    return True


class ObjectTracker:
    """Conservative in-segment association. Explicit confirmed IDs can link other visible sides."""
    def __init__(self):
        self._tracks = {}
        self._observations = {}
        self._cells = defaultdict(set)
        self._edges = defaultdict(set)

    @staticmethod
    def _cell(g):
        return np.floor(np.asarray(g["center_m"])/.16).astype(int)

    def observe(self, class_name, segment_id, observation_id, geometry, view_id=None, confirmed_track_id=None,
                spatial_track_id=None):
        """Observation IDs must be unique within a tracker. Replaying the same ID is idempotent."""
        if observation_id in self._observations:
            return self._snapshot(self._tracks[self._observations[observation_id]])
        view = observation_id if view_id is None else view_id
        supported = geometry["status"] == "lidar_supported"
        group = (segment_id, class_name)
        track_id = None
        ambiguous = False
        if supported and segment_id is not None:
            cell = self._cell(geometry)
            candidates = set()
            for offset in product((-1, 0, 1), repeat=3):
                candidates.update(self._cells.get((group,*list(cell+offset)), ()))
            edge_cells = {tuple(np.floor(np.asarray(pt)/.16).astype(int))
                          for pt in geometry["support"].get("edge_samples_m",[])}
            for cell in edge_cells:
                for delta in product((-1, 0, 1), repeat=3):
                    neighbor = tuple(i+j for i,j in zip(cell,delta))
                    candidates.update(self._edges.get((group,*neighbor), ()))
            matches = []
            for key in candidates:
                t = self._tracks[key]
                if view not in t["views"] and any(_same_front(geometry,g) or _shared_edge(geometry,g)
                                                   for g in t["surfaces"].values()):
                    matches.append(key)
            if len(matches) == 1:
                track_id = matches[0]
            ambiguous = len(matches) > 1
            if confirmed_track_id is not None:
                # External identity evidence (e.g. a human-confirmed ROI), plus a local distance
                # check. A new view direction alone cannot turn the known front into a back.
                t = self._tracks.get(confirmed_track_id)
                if t and t["group"] == group and view not in t["views"] and t["anchor"] is not None:
                    separation = np.linalg.norm(np.array(geometry["center_m"])-t["anchor"]["center_m"])
                    if separation <= max(.04, 1.25*np.linalg.norm(_dimension(t["anchor"]))):
                        track_id = confirmed_track_id
        # Independent foreground-return association can link observations whose single
        # outlines could not establish a plane. Keep the single-view face evidence separate.
        if spatial_track_id is not None and track_id is None and not ambiguous:
            prior = self._tracks.get(spatial_track_id)
            if prior is not None and prior["group"] == group and view not in prior["views"]:
                track_id = spatial_track_id
        if track_id is None:
            track_id = f"obj-{len(self._tracks)+1:06d}"
            self._tracks[track_id] = dict(id=track_id,group=group,views=set(),supported=set(),anchor=None,
                                         geometry=geometry,surfaces={},ambiguous=ambiguous)
        t = self._tracks[track_id]
        t["views"].add(view)
        if supported:
            t["supported"].add(view)
            if t["anchor"] is None and geometry["support"].get("normal_oriented"):
                t["anchor"] = geometry
            face = _face(t["anchor"],geometry) if t["anchor"] is not None else None
            if face is not None and (face not in t["surfaces"] or
                                     self._rank(geometry) > self._rank(t["surfaces"][face])):
                t["surfaces"][face] = geometry
            if self._rank(geometry) >= self._rank(t["geometry"]):
                t["geometry"] = geometry
            self._cells[(group,*list(self._cell(geometry)))].add(track_id)
            for pt in geometry["support"].get("edge_samples_m",[]):
                self._edges[(group,*list(np.floor(np.asarray(pt)/.16).astype(int)))].add(track_id)
        self._observations[observation_id] = track_id
        return self._snapshot(t)

    @staticmethod
    def _rank(g):
        return (g["status"] == "lidar_supported",g["support"]["coverage_fraction"],g["support"]["plane_inliers"])

    @staticmethod
    def _snapshot(t):
        surfaces = {name:{k:g.get(k) for k in ("material","center_m","width_m","height_m",
                                                "normal_m","footprint_world_m","measurement_scope")}
                    for name,g in t["surfaces"].items()}
        return dict(id=t["id"],class_name=t["group"][1],segment_id=t["group"][0],observations=len(t["views"]),
                    observations_supported=len(t["supported"]),geometry=t["geometry"],
                    observed_faces=[f for f in FACES if f in t["surfaces"]],
                    surfaces=surfaces,
                    pending_faces=[f for f in FACES if f not in t["surfaces"]],
                    face_reference="relative_to_first_oriented_surface",ambiguous_association=t["ambiguous"])
