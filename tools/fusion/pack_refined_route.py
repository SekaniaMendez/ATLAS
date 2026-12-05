"""Pack a refined route, optionally replacing surveyed boxes with georeferenced textured details."""
import argparse
import json
from pathlib import Path, PurePosixPath
import re
import tempfile
import zipfile

import numpy as np

if __package__:
    from .pack_photo_sectors import write_glb, write_obj_zip
else:
    from pack_photo_sectors import write_glb, write_obj_zip


def split_polygon(poly, axis, edge, sign):
    """Split a convex polygon, interpolating all vertex attributes at the cut."""
    inside, outside = [], []
    a = poly[-1]
    da = sign * (a[axis] - edge)
    for b in poly:
        db = sign * (b[axis] - edge)
        if (da > 0 and db < 0) or (da < 0 and db > 0):
            cross = a + da / (da - db) * (b - a)
            inside.append(cross)
            outside.append(cross)
        if db >= 0:
            inside.append(b)
        if db <= 0:
            outside.append(b)
        a, da = b, db
    return inside, outside


def clip_box(p, uv, f, bounds, keep_inside):
    """Keep a box or its complement. Split intersected triangles at the same six planes."""
    lo, hi = bounds
    if np.any(p.max(0) < lo) or np.any(p.min(0) > hi):
        return (p[:0], uv[:0], f[:0]) if keep_inside else (p, uv, f)
    xyz = p[f]
    inside = ((xyz >= lo) & (xyz <= hi)).all(axis=(1, 2))
    outside = ((xyz.max(1) < lo) | (xyz.min(1) > hi)).any(axis=1)
    surviving = f[inside if keep_inside else outside]
    mixed = f[~(inside | outside)]
    new = []
    def emit(poly):
        for j in range(1, len(poly) - 1):
            tri = np.asarray([poly[0], poly[j], poly[j + 1]])
            normal = np.cross(tri[1, :3]-tri[0, :3], tri[2, :3]-tri[0, :3])
            if normal @ normal > 1e-18:
                new.extend(tri)
    for indices in mixed:
        remaining = np.column_stack((p[indices], uv[indices])).astype(float)
        for axis in range(3):
            for edge, sign in ((lo[axis], 1), (hi[axis], -1)):
                if len(remaining) < 3:
                    break
                distances = sign * (np.asarray(remaining)[:,axis] - edge)
                if np.all(distances >= 0):
                    continue
                if np.all(distances <= 0):
                    if not keep_inside:
                        emit(remaining)
                    remaining = []
                    break
                remaining, removed = split_polygon(remaining, axis, edge, sign)
                if not keep_inside:
                    emit(removed)
        if keep_inside:
            emit(remaining)
    used, inverse = np.unique(surviving, return_inverse=True)
    clipped_p, clipped_uv = p[used], uv[used]
    clipped_f = inverse.reshape(-1, 3)
    if new:
        extra = np.asarray(new, dtype=np.float32)
        more = np.arange(len(extra)).reshape(-1, 3) + len(used)
        clipped_f = np.concatenate([clipped_f, more])
        clipped_p = np.vstack([clipped_p, extra[:, :3]])
        clipped_uv = np.vstack([clipped_uv, extra[:, 3:]])
    return clipped_p, clipped_uv, clipped_f


def detail_meshes(detail):
    with zipfile.ZipFile(detail["obj_zip"]) as archive:
        entry, = [n for n in archive.namelist() if n.lower().endswith(".obj")]
        folder = PurePosixPath(entry).parent
        xyz, uv, groups, textures = [], [], {}, {}
        material = None
        with archive.open(entry) as obj:
            for raw in obj:
                row = raw.decode("utf-8").split()
                if not row:
                    continue
                if row[0] == "v":
                    xyz.append(tuple(map(float, row[1:4])))
                elif row[0] == "vt":
                    uv.append(tuple(map(float, row[1:3])))
                elif row[0] == "mtllib":
                    mtl = folder / " ".join(row[1:])
                    for line in archive.read(str(mtl)).decode("utf-8").splitlines():
                        fields = line.split(maxsplit=1)
                        if len(fields) == 2 and fields[0] == "newmtl":
                            mat_name = fields[1]
                        elif len(fields) == 2 and fields[0] == "map_Kd":
                            textures[mat_name] = str(mtl.parent / fields[1])
                elif row[0] == "usemtl":
                    material = " ".join(row[1:])
                elif row[0] == "f":
                    if len(row) != 4 or material is None:
                        raise ValueError("El detalle requiere triángulos con material y UV.")
                    pairs = [tuple(int(v) - 1 for v in field.split("/")[:2]) for field in row[1:]]
                    if any(len(pair) != 2 or min(pair) < 0 for pair in pairs):
                        raise ValueError("El detalle requiere índices OBJ positivos de posición y textura.")
                    groups.setdefault(material, []).extend(pairs)
        xyz = np.asarray(xyz) + detail["origin_m"]
        uv = np.asarray(uv)
        uv[:, 1] = 1 - uv[:, 1]
        for i, (material, indices) in enumerate(groups.items(), start=1):
            pairs, inverse = np.unique(np.asarray(indices), axis=0, return_inverse=True)
            p, t, f = clip_box(xyz[pairs[:, 0]], uv[pairs[:, 1]], inverse.reshape(-1, 3),
                               detail["bounds_m"], True)
            if len(f):
                jpg = archive.read(textures[material])
                if not jpg.startswith(b"\xff\xd8"):
                    raise ValueError("Los materiales del detalle requieren fotografías JPEG.")
                yield f"{detail['name']}-{i}", p, t, f, jpg


def load_cylinder(item, folder):
    import cv2
    path = folder / item["cylinder"]
    info = json.loads((folder / item["metadata"]).read_text())
    with np.load(path) as mesh:
        v, f, corners = (mesh[key] for key in ("v", "f", "uv"))
    if corners.shape != (*f.shape, 2) or not len(f) or not np.isfinite(corners).all():
        raise ValueError(f"Parche cilíndrico inválido: {path}")
    # This patch uses an unwrapped photograph: U is azimuth from -pi and V descends from the top.
    mask = np.zeros((1024, 1024), np.uint8)
    for triangle in np.rint(corners * 1023).astype(np.int32):
        cv2.fillConvexPoly(mask, triangle, 1)
    vertices, remap = np.unique(np.column_stack((v[f].reshape(-1, 3), corners.reshape(-1, 2))),
                                axis=0, return_inverse=True)
    tolerance = float(item["radial_tolerance_m"])
    if tolerance <= 0 or tolerance >= info["model"][2]:
        raise ValueError("Tolerancia radial fuera del cilindro medido.")
    item.update(patch=(item["name"], vertices[:, :3], vertices[:, 3:], remap.reshape(-1, 3),
                       path.with_suffix(".jpg").read_bytes()),
                bounds_m=np.array([v.min(0) - tolerance, v.max(0) + tolerance]),
                support=mask, model=np.array(info["model"]), zref=info["zref"], z_range=info["z_range"],
                radius_profile=info.get("radius_profile_z_m"))


def clear_supported_shell(p, uv, f, item):
    """Replace only the observed arc; keep the far side, supports and adjacent wall."""
    lo, hi = item["bounds_m"]
    if np.any(p.max(0) < lo) or np.any(p.min(0) > hi):
        return p, uv, f
    xyz = p[f]
    nearby = ((xyz.max(1) >= lo) & (xyz.min(1) <= hi)).all(axis=1)
    if not nearby.any():
        return p, uv, f
    remaining = f[~nearby]
    pieces = np.concatenate((xyz[nearby], uv[f[nearby]]), axis=2)
    small = []
    while len(pieces):
        edges = np.roll(pieces[:, :, :3], 1, axis=1) - pieces[:, :, :3]
        long = np.sum(edges**2, axis=2).max(1) > .022**2
        small.append(pieces[~long])
        if not long.any():
            break
        a, b, c = pieces[long].transpose(1, 0, 2)
        ab, ac, bc = (a+b)/2, (a+c)/2, (b+c)/2
        pieces = np.concatenate([np.stack(trio, axis=1) for trio in
                                 [(a, ab, ac), (ab, b, bc), (ac, bc, c), (ab, bc, ac)]])
    small = np.concatenate(small)
    ctr = small[:, :, :3].mean(axis=1)
    cx, cy, radius, dx, dy = item["model"]
    xy = ctr[:, :2] - [cx, cy] - (ctr[:, 2:3] - item["zref"]) * [dx, dy]
    u = (np.arctan2(xy[:, 1], xy[:, 0]) + np.pi) / (2 * np.pi)
    low_z, high_z = item["z_range"]
    v = (high_z - ctr[:, 2]) / (high_z - low_z)
    cols = np.rint(u * 1023).astype(int).clip(0, 1023)
    rows = np.rint(v * 1023).astype(int).clip(0, 1023)
    if item["radius_profile"] is not None:
        heights, radii = np.asarray(item["radius_profile"]).T
        radius = np.interp(ctr[:, 2], heights, radii)
    shell = np.abs(np.linalg.norm(xy, axis=1) - radius) <= item["radial_tolerance_m"]
    replace = shell & (v >= 0) & (v <= 1) & (item["support"][rows, cols] != 0)
    if not replace.any():
        return p, uv, f
    extra = small[~replace].reshape(-1, 5)
    used, old = np.unique(remaining, return_inverse=True)
    new = np.arange(len(extra)).reshape(-1, 3) + len(used)
    return (np.vstack((p[used], extra[:, :3])), np.vstack((uv[used], extra[:, 3:])),
            np.vstack((old.reshape(-1, 3), new)))


def read_details(config):
    if config is None:
        return []
    details = json.loads(config.read_text())
    for detail in details:
        if not re.fullmatch(r"[\w-]+", detail["name"]):
            raise ValueError("Nombre de detalle inválido.")
        if "cylinder" in detail:
            load_cylinder(detail, config.parent)
            continue
        bounds = np.asarray(detail["bounds_m"], dtype=float)
        origin = np.asarray(detail["origin_m"], dtype=float)
        if (bounds.shape != (2, 3) or origin.shape != (3,) or not np.isfinite([*bounds, origin]).all()
                or not np.all(bounds[0] < bounds[1])):
            raise ValueError(f"Georreferencia inválida en {config}.")
        detail.update(obj_zip=config.parent / detail["obj_zip"], bounds_m=bounds, origin_m=origin)
    for i, item in enumerate(details):
        a, b = item["bounds_m"]
        for other in details[:i]:
            c, d = other["bounds_m"]
            if item["name"] == other["name"] or (np.minimum(b, d) > np.maximum(a, c)).all():
                raise ValueError("Los detalles deben tener nombres únicos y cajas sin superposición.")
    return details


def route_meshes(directory, details):
    files = sorted(directory.glob("sector-*.npz"), key=lambda p: int(p.stem.split("-")[-1]))
    if not files:
        raise ValueError("No hay sectores refinados en la carpeta.")
    for path in files:
        with np.load(path) as mesh:
            p, uv, f = (mesh[k] for k in ["p", "uv", "f"])
        # Poisson can emit a coincident reversed face. Importers discard it.
        _, first = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
        f = f[np.sort(first)]
        for detail in details:
            if not len(f):
                break
            if "cylinder" in detail:
                p, uv, f = clear_supported_shell(p, uv, f, detail)
            else:
                p, uv, f = clip_box(p, uv, f, detail["bounds_m"], False)
        if len(f):
            yield path.stem, p, uv, f, path.with_suffix(".jpg").read_bytes()
    for detail in details:
        if "patch" in detail:
            yield detail["patch"]
            continue
        parts = list(detail_meshes(detail))
        if not parts:
            raise ValueError(f"El detalle {detail['name']} no coincide con su caja.")
        yield from parts


def gltf_axes(meshes):
    for name, p, uv, f, image in meshes:
        xyz = np.column_stack((p[:, 0], p[:, 2], -p[:, 1])).astype("<f4")
        yield name, xyz, np.asarray(uv, dtype="<f4"), np.asarray(f, dtype="<u4"), image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Carpeta de sectores NPZ + JPG.")
    parser.add_argument("glb", type=Path)
    parser.add_argument("--details", type=Path, help="Lista JSON de detalles OBJ ZIP, origen y caja en SLAM.")
    parser.add_argument("--obj-zip", type=Path)
    args = parser.parse_args()
    details = read_details(args.details)
    outputs = [args.glb] + ([args.obj_zip] if args.obj_zip is not None else [])
    if len(set(p.resolve() for p in outputs)) != len(outputs) or any(p.exists() for p in outputs):
        parser.error("Usa destinos nuevos y distintos para GLB y OBJ.")
    for target, writer in zip(outputs, (write_glb, write_obj_zip)):
        # Publish only finished archives. A failed export is safe to retry.
        with tempfile.TemporaryDirectory(dir=target.parent) as scratch:
            temp = Path(scratch) / target.name
            writer(gltf_axes(route_meshes(args.directory, details)), temp)
            target.hardlink_to(temp)


if __name__ == "__main__":
    main()
