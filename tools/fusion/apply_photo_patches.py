"""Apply registered photographic patches to observed triangles in an ATLAS route GLB."""
import argparse
from functools import lru_cache
import io
import json
import mmap
from pathlib import Path
import re
import struct
import tempfile

import numpy as np
import open3d as o3d
from PIL import Image

if __package__:
    from .pack_photo_sectors import write_glb, write_obj_zip
else:
    from pack_photo_sectors import write_glb, write_obj_zip


# The ATLAS GLB uses Y-up. Recorded poses and LiDAR planes use Z-up.
GLB_TO_MAP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
CAMERA_TO_CV = np.diag([1, -1, -1, 1])


class Route:
    """Memory-map the specific untransformed indexed triangle layout of the ATLAS exporter."""

    def __init__(self, path):
        with path.open('rb') as file:
            self.data = mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)
        magic, version, size, length, kind = struct.unpack_from('<4sIIII', self.data)
        if (magic, version, size, kind) != (b'glTF', 2, len(self.data), 0x4e4f534a):
            raise ValueError('Invalid GLB container')
        self.doc = json.loads(self.data[20:20+length])
        if self.doc['asset'].get('generator') != 'ATLAS':
            raise ValueError('Expected a GLB written by the ATLAS route packer')
        self.start = 28 + length
        self.scene = o3d.t.geometry.RaycastingScene(nthreads=4)
        self.texture = lru_cache(maxsize=12)(self._load_texture)
        self.parts = []
        for node in self.doc['nodes']:
            if set(node) - {'name', 'mesh'}:
                raise ValueError('Unexpected node transform or hierarchy')
            prim, = self.doc['meshes'][node['mesh']]['primitives']
            pos = self.array(prim['attributes']['POSITION'], 'VEC3', 5126)
            uv = self.array(prim['attributes']['TEXCOORD_0'], 'VEC2', 5126)
            faces = self.array(prim['indices'], 'SCALAR', 5125).reshape(-1, 3)
            mat = self.doc['materials'][prim['material']]
            tex = mat['pbrMetallicRoughness']['baseColorTexture']['index']
            img = self.doc['images'][self.doc['textures'][tex]['source']]
            if img['mimeType'] != 'image/jpeg' or prim.get('mode', 4) != 4:
                raise ValueError('Expected JPEG textured triangles')
            self.parts.append((node['name'], pos, uv, faces, img['bufferView']))
            self.scene.add_triangles(o3d.core.Tensor(pos), o3d.core.Tensor(faces))

    def view(self, idx):
        view = self.doc['bufferViews'][idx]
        start = self.start + view.get('byteOffset', 0)
        return memoryview(self.data)[start:start+view['byteLength']]

    def array(self, idx, kind, component):
        a = self.doc['accessors'][idx]
        if (a['type'], a['componentType']) != (kind, component):
            raise ValueError('Unexpected accessor format')
        n = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}[kind]
        return np.frombuffer(self.view(a['bufferView']), dtype={5125:'<u4', 5126:'<f4'}[component],
                             offset=a.get('byteOffset', 0), count=n*a['count']).reshape(-1, n)

    def _load_texture(self, image):
        with Image.open(io.BytesIO(self.view(image))) as texture:
            return np.array(texture.convert('RGB'))

    def render(self, rays):
        hit = self.scene.cast_rays(o3d.core.Tensor(np.asarray(rays, dtype='f4')), nthreads=3)
        return self.render_hits(hit)

    def render_hits(self, hit):
        """Sample the embedded textures at the first visible triangle on each ray."""
        visible = np.isfinite(hit['t_hit'].numpy())
        geometry = hit['geometry_ids'].numpy()
        triangles = hit['primitive_ids'].numpy()
        bary = hit['primitive_uvs'].numpy()
        rgb = np.empty((*visible.shape, 3), dtype=np.uint8)
        rgb[...] = [33, 36, 40]
        for geometry_id in np.unique(geometry[visible]):
            which = visible & (geometry == geometry_id)
            _, _, uv, faces, image = self.parts[int(geometry_id)]
            tex = self.texture(image)
            h, w = tex.shape[:2]
            corners = uv[faces[triangles[which]]]
            st = corners[:, 0] + (corners[:, 1] - corners[:, 0])*bary[which, 0:1]
            st += (corners[:, 2] - corners[:, 0])*bary[which, 1:2]
            xy = np.clip(st*[w,h]-.5, [0,0], [w-1,h-1])
            lower = np.floor(xy).astype(np.int32)
            x, y = lower.T
            right, bottom = np.minimum(x+1, w-1), np.minimum(y+1, h-1)
            u, v = (xy-lower).T[..., None]
            above = (1-u)*tex[y,x] + u*tex[y,right]
            below = (1-u)*tex[bottom,x] + u*tex[bottom,right]
            rgb[which] = np.rint((1-v)*above + v*below).astype(np.uint8)
        return rgb, visible


def triangulate(poly):
    if len(poly) < 3:
        return []
    triangles = np.array([[poly[0], poly[j], poly[j+1]] for j in range(1, len(poly)-1)])
    cross = np.cross(triangles[:, 1, :3]-triangles[:, 0, :3], triangles[:, 2, :3]-triangles[:, 0, :3])
    return triangles[np.linalg.norm(cross, axis=1) > 1e-11]


def split(poly, plane):
    distance = poly[:, :3] @ plane[:3] + plane[3]
    if np.all(distance >= 0):
        return poly, []
    if np.all(distance <= 0):
        return [], poly
    inside, outside = [], []
    for j, point in enumerate(poly):
        a, b = distance[j-1], distance[j]
        if (a < 0 < b) or (a > 0 > b):
            hit = poly[j-1] + a/(a-b) * (point-poly[j-1])
            inside.append(hit)
            outside.append(hit)
        if b >= 0:
            inside.append(point)
        if b <= 0:
            outside.append(point)
    return np.asarray(inside), np.asarray(outside)


class Patch:
    def __init__(self, config, folder, camera_folder, poses):
        self.name = config['name']
        if not re.fullmatch(r'[\w-]+', self.name):
            raise ValueError('Invalid mesh name')
        seq = config['ref_seq']
        idx, = np.flatnonzero((poses['seq'] == seq) & poses['valid'])
        m = poses['M'][idx]
        self.origin = (GLB_TO_MAP[:3, :3].T @ m[:3, 3]).astype('f4')
        record = json.loads((camera_folder / f'{seq:08}.json').read_text())
        k = np.reshape(record['intrinsics_row_major'], (3, 3))
        upright = np.array([[0, -1, record['height']-1], [1, 0, 0], [0, 0, 1]])
        h = np.asarray(config['matrix'], dtype=float)
        self.projection = h @ upright @ k @ (CAMERA_TO_CV @ np.linalg.inv(m) @ GLB_TO_MAP)[:3]
        box = np.asarray(config['bbox'], dtype=float)
        self.corner, self.size = box[:2], box[2:]-box[:2]
        x0, y0, x1, y1 = box - .5
        poly = np.array(config.get('support_polygon', [[x0,y0],[x1,y0],[x1,y1],[x0,y1]]),float)
        if len(poly)<3 or np.any(poly < box[:2]-.51) or np.any(poly > box[2:]+.01):
            raise ValueError('Invalid support polygon')
        points = np.column_stack((poly, np.ones(len(poly))))
        lines = np.cross(points, np.roll(points, -1, axis=0))
        lines *= np.sign(lines @ points.mean(axis=0))[:, None]
        if (lines @ points.T < -1e-4).any():
            raise ValueError('Support polygon must be convex')
        plane = np.asarray(config['plane'], dtype=float)
        tolerance = float(config['depth_tolerance_m'])
        if not np.isfinite(plane).all() or np.linalg.norm(plane[:3]) < 1e-9 or tolerance <= 0:
            raise ValueError('Invalid LiDAR support plane')
        plane = plane/np.linalg.norm(plane[:3]) @ GLB_TO_MAP
        # The polygon cone intersected with the LiDAR slab bounds all possible affected triangles.
        directions = np.linalg.solve(self.projection[:, :3], points.T).T
        with np.errstate(divide='ignore', invalid='ignore'):
            distance = (np.array([-tolerance, tolerance])[:, None] - plane[3]
                        - self.origin @ plane[:3]) / (directions @ plane[:3])
        self.bounds = None
        if np.isfinite(distance).all() and (distance > 0).all():
            corners = self.origin + directions[None, :, :] * distance[:, :, None]
            self.bounds = (corners.min(axis=(0, 1))-.001, corners.max(axis=(0, 1))+.001)
        edges = lines @ self.projection
        self.planes = np.vstack((edges, self.projection[2], plane, -plane))
        self.planes[-3,3] -= .05
        self.planes[-2:,3] += tolerance
        self.visibility_m = float(config.get('occlusion_tolerance_m', .045))
        self.corrected = []
        with Image.open(folder / config['texture']) as im:
            if tuple(self.size) != im.size:
                raise ValueError(f'Texture size differs from crop in {self.name}')
            with io.BytesIO() as buffer:
                im.convert('RGB').save(buffer, format='JPEG', quality=97, subsampling=0)
                self.jpeg = buffer.getvalue()

    def project(self, pos):
        q = np.einsum('...i,ji->...j', pos, self.projection[:, :3]) + self.projection[:, 3]
        return (q[..., :2] / q[..., 2:3] - self.corner + .5) / self.size

    def visible(self, scene, centers):
        delta = np.asarray(centers-self.origin, dtype='f4')
        rays = np.concatenate((np.broadcast_to(self.origin, delta.shape), delta), axis=1)
        t = scene.cast_rays(o3d.core.Tensor(rays), nthreads=3)['t_hit'].numpy()
        return abs(t-1)*np.linalg.norm(delta, axis=1) < self.visibility_m

    def apply(self, pos, uv, faces, scene):
        if self.bounds is not None:
            lo, hi = self.bounds
            if (pos.max(axis=0) < lo).any() or (pos.min(axis=0) > hi).any():
                return pos, uv, faces
        values = np.einsum('ik,jk->ij', pos, self.planes[:, :3]) + self.planes[:, 3]
        possible = (values[faces].max(axis=1) >= 0).all(axis=1)
        if not possible.any():
            return pos, uv, faces
        keep = ~possible
        parts, record = [], []
        for idx in np.flatnonzero(possible):
            ids = faces[idx]
            poly = np.column_stack((pos[ids], uv[ids])).astype(float)
            outside = []
            for plane in self.planes:
                poly, cut = split(poly, plane)
                outside.extend(triangulate(cut))
                if len(poly)<3:
                    break
            inside = triangulate(poly)
            if len(inside):
                record.append((idx, outside, inside))
                parts.append(inside[:, :, :3].mean(axis=1))
            else:
                keep[idx] = True
        if not parts:
            return pos, uv, faces
        vis = iter(self.visible(scene, np.concatenate(parts)))
        remaining = []
        for idx, outside, inside in record:
            subset = np.array([next(vis) for _ in inside], bool)
            if not subset.any():
                keep[idx] = True
                continue
            self.corrected.extend(inside[subset, :, :3])
            remaining.extend(outside)
            remaining.extend(inside[~subset])
        kept = faces[keep]
        if not len(remaining):
            return pos, uv, kept
        extra = np.asarray(remaining).reshape(-1, 5)
        add = np.arange(len(extra), dtype='u4').reshape(-1, 3)+len(pos)
        return np.vstack((pos, extra[:,:3])).astype('<f4'), np.vstack((uv, extra[:,3:])).astype('<f4'), np.vstack((kept,add))

    def mesh(self):
        if not self.corrected:
            raise ValueError(f'No visible triangles for {self.name}')
        xyz, inv = np.unique(np.concatenate(self.corrected).astype('<f4'), axis=0, return_inverse=True)
        uv = self.project(xyz).astype('<f4')
        if not np.isfinite(uv).all() or (uv < -.002).any() or (uv > 1.002).any():
            raise ValueError(f'Projection outside patch in {self.name}')
        return self.name, xyz, uv.clip(0,1), inv.reshape(-1,3).astype('<u4'), self.jpeg


def apply(base, session, registration, configs, dest, obj=False, *, automatic=False):
    if dest.exists():
        raise FileExistsError(dest)
    route = Route(base)
    with np.load(registration) as poses:
        if str(poses['session']) != session.name:
            raise ValueError('Camera registration belongs to a different session')
        patches = [Patch(json.loads(p.read_text()), p.parent, session/'camera', poses) for p in configs]
    names = [n for n,*_ in route.parts]+[p.name for p in patches]
    if len(set(names)) != len(names):
        raise ValueError('Duplicate mesh name')
    meshes = []
    for name, pos, uv, f, image in route.parts:
        if not automatic or re.fullmatch(r'sector-\d+', name):
            for patch in patches:
                if not len(f):
                    break
                pos, uv, f = patch.apply(pos, uv, f, route.scene)
        if len(f):
            meshes.append((name, pos, uv, f, route.view(image)))
    meshes.extend(p.mesh() for p in patches if not automatic or p.corrected)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        out = Path(tmp)/'route'
        out.mkdir()
        write_glb(meshes, out/'recorrido.glb')
        if obj:
            write_obj_zip(meshes, out/'recorrido-OBJ.zip')
        (out/'parches.json').write_text(json.dumps({p.name: len(p.corrected) for p in patches}, indent=2))
        out.rename(dest)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('base_glb', type=Path)
    ap.add_argument('session', type=Path)
    ap.add_argument('registration', type=Path)
    ap.add_argument('destination', type=Path)
    ap.add_argument('patch', nargs='+', type=Path)
    ap.add_argument('--obj', action='store_true')
    ap.add_argument('--automatic', action='store_true', help='Preserve previously reviewed local materials.')
    a = ap.parse_args()
    apply(a.base_glb, a.session, a.registration, a.patch, a.destination, a.obj, automatic=a.automatic)
