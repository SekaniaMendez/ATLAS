"""Gate fine LiDAR sampling with independent, visible, semantic observations."""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import product
import json
from pathlib import Path

import numpy as np

from tools.fusion.check_photo_patch_views import Cameras, GLB_TO_MAP, Route, cv2, frame_rays, o3d, project

SUPPORT_CELL_M = .025
MIN_BASELINE_M = .10
MIN_ANGLE_DEG = 4.
MIN_OVERLAP = .15
FOCAL_CLASSES = {
    "electrical outlet", "electrical cable", "electrical wire bundle", "electrical panel", "electrical cabinet",
    "electrical junction box", "electrical conduit", "survey tripod", "total station", "survey prism",
}
MASK_REQUIRED = {"electrical cable", "electrical wire bundle", "electrical conduit", "survey tripod"}
CENTER_IN_SILHOUETTE = {"electrical cable", "electrical wire bundle"}
OUTLET_BOX_OVERLAP = .65
# Resolve shared cells in favor of the small fixture before its routing and enclosure.
ELECTRICAL_PRIORITY = {label: i for i, label in enumerate((
    "electrical outlet", "electrical junction box", "electrical cable",
    "electrical wire bundle", "electrical conduit", "electrical panel", "electrical cabinet"))}
NEIGHBORS = tuple(delta for delta in product(range(-1, 2), repeat=3) if delta != (0, 0, 0))


@dataclass
class Observation:
    seq: int
    label: str
    eye: np.ndarray
    cells: set


def sample_pixels(row, width, height):
    """Keep a bounded selection of native pixels within the silhouette or compact box core."""
    x0, y0, x1, y1 = np.asarray(row["xyxy"], dtype=float)
    if not np.isfinite([x0, y0, x1, y1]).all() or x1 <= x0 or y1 <= y0:
        raise ValueError("Caja de detección inválida.")
    contour = row.get("polygon")
    if contour is None or not len(contour):
        if row["class_name"] in MASK_REQUIRED:
            return np.empty((0, 2))
        # The corners of a box are often background. Limit box-only candidates to the inner quarter.
        dx, dy = (x1-x0)/4, (y1-y0)/4
        x0, x1, y0, y1 = x0+dx, x1-dx, y0+dy, y1-dy
    left, top = max(0, int(np.ceil(x0))), max(0, int(np.ceil(y0)))
    right, bottom = min(width-1, int(np.floor(x1))), min(height-1, int(np.floor(y1)))
    if right < left or bottom < top:
        return np.empty((0, 2))
    mask = np.zeros((bottom-top+1, right-left+1), dtype=np.uint8)
    if contour is not None and len(contour):
        pix = np.asarray(contour, dtype=float)
        if pix.ndim != 2 or pix.shape[1] != 2 or not np.isfinite(pix).all():
            raise ValueError("Polígono de detección inválido.")
        if len(pix) < 3:
            return np.empty((0, 2))
        cv2.fillPoly(mask, [np.rint(pix-[left, top]).astype(np.int32)], 1)
    else:
        mask[:] = 1
    ys, xs = np.nonzero(mask)
    if len(xs) > 24576:
        keep = np.linspace(0, len(xs)-1, 24576, dtype=int)
        xs, ys = xs[keep], ys[keep]
    return np.column_stack((xs+left, ys+top))


def visible_cells(scene, pixels, pose, intrinsics):
    if not len(pixels):
        return set()
    rays = frame_rays(pixels, pose, intrinsics)
    # Ray t is invariant under the GLB <-> SLAM rotation. Reconstruct hits in original world axes.
    rotation = GLB_TO_MAP[:3, :3]
    glb_rays = np.einsum("nki,ij->nkj", rays.reshape(-1, 2, 3), rotation).reshape(-1, 6).astype("f4")
    t = scene.cast_rays(o3d.core.Tensor(glb_rays), nthreads=2)["t_hit"].numpy()
    keep = (t > .15) & (t <= 14.)
    hits = rays[keep, :3] + rays[keep, 3:]*t[keep, None]
    indices = np.unique(np.floor(hits / SUPPORT_CELL_M).astype(np.int64), axis=0)
    return {tuple(cell) for cell in indices.tolist()}


def centers_in_silhouette(cells, contour, pose, intrinsics, width, height):
    """Disambiguate rays hitting different wires or background within the same coarse cell."""
    if not cells:
        return set()
    keys = list(cells)
    centers = (np.asarray(keys) + .5) * SUPPORT_CELL_M
    uv, depth = project(centers, pose, intrinsics)
    on_image = ((depth > 0) & (uv[:, 0] >= 0) & (uv[:, 0] < width)
                & (uv[:, 1] >= 0) & (uv[:, 1] < height))
    polygon = np.asarray(contour, dtype=np.float32)
    return {keys[i] for i in np.flatnonzero(on_image)
            if cv2.pointPolygonTest(polygon, tuple(uv[i]), False) >= 0}


def confirm(observations):
    """Only keep overlapping first-hit cells from two views of the same target class."""
    confirmed = defaultdict(dict)
    index = defaultdict(set)
    for i, obs in enumerate(observations):
        buckets = {(obs.label, x//10, y//10, z//10) for x, y, z in obs.cells}
        candidates = set().union(*(index.get(b, ()) for b in buckets))
        for j in candidates:
            other = observations[j]
            if other.seq == obs.seq or np.linalg.norm(obs.eye-other.eye) < MIN_BASELINE_M:
                continue
            shared = sorted(obs.cells & other.cells)
            if len(shared) < max(3, MIN_OVERLAP*min(len(obs.cells), len(other.cells))):
                continue
            centers = (np.asarray(shared)+.5)*SUPPORT_CELL_M
            a, b = centers-obs.eye, centers-other.eye
            dots = np.sum(a*b, axis=1) / np.maximum(1e-12, np.linalg.norm(a, axis=1)*np.linalg.norm(b, axis=1))
            for cell, valid in zip(shared, dots <= np.cos(np.deg2rad(MIN_ANGLE_DEG))):
                if valid:
                    confirmed[obs.label].setdefault(cell, set()).update((obs.seq, other.seq))
        for bucket in buckets:
            index[bucket].add(i)
    return confirmed


def regions_for(confirmed):
    regions = []
    for label, cells in sorted(confirmed.items()):
        remaining = set(cells)
        while remaining:
            start = remaining.pop()
            component, queue = [start], [start]
            while queue:
                x, y, z = queue.pop()
                for dx, dy, dz in NEIGHBORS:
                    neighbor = x+dx, y+dy, z+dz
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        component.append(neighbor)
                        queue.append(neighbor)
            if len(component) < 3:
                continue
            keys = np.asarray(sorted(component))
            seq = sorted(set().union(*(cells[k] for k in component)))
            regions.append(dict(class_name=label, min_m=(keys.min(0)*SUPPORT_CELL_M).tolist(),
                                max_m=((keys.max(0)+1)*SUPPORT_CELL_M).tolist(),
                                cells_m=SUPPORT_CELL_M, cells_xyz=keys.tolist(), observations=seq))
    regions.sort(key=lambda r: (r["class_name"], r["min_m"]))
    for index, region in enumerate(regions):
        region["id"] = f"region-{index+1:05d}"
    return regions


def disjoint_regions(candidates):
    """Associate an outlet and its mounting box only for a one-to-one spatial match.

    Other classes retain their identities. Each physical support cell has exactly one
    owner for downstream samples, even at junctions between distinct components.
    """
    by_id = {row["id"]: row for row in candidates}
    cells = {key: {tuple(cell) for cell in row["cells_xyz"]} for key, row in by_id.items()}
    box_at = {cell: key for key, row in by_id.items() if row["class_name"] == "electrical junction box"
              for cell in cells[key]}
    box_to_outlets = defaultdict(list)
    for key, row in by_id.items():
        if row["class_name"] != "electrical outlet":
            continue
        intersections = Counter(box_at[cell] for cell in cells[key] if cell in box_at)
        for box, count in intersections.items():
            if count >= max(3, OUTLET_BOX_OVERLAP * len(cells[key])):
                box_to_outlets[box].append(key)
    box_for = {outlets[0]: box for box, outlets in box_to_outlets.items() if len(outlets) == 1}
    absorbed = set(box_for.values())
    owned = set()
    result = []
    for row in sorted(candidates, key=lambda r: (ELECTRICAL_PRIORITY.get(r["class_name"], 10),
                                                -len(r["observations"]), r["id"])):
        key = row["id"]
        if key in absorbed:
            continue
        components = [key, box_for[key]] if key in box_for else [key]
        available = set().union(*(cells[k] for k in components)) - owned
        if not available:
            continue
        owned.update(available)
        coords = np.asarray(sorted(available))
        step = row["cells_m"]
        result.append(dict(row, components=components, cells_xyz=coords.tolist(),
                           observations=sorted(set().union(*(by_id[k]["observations"] for k in components))),
                           min_m=(coords.min(0)*step).tolist(), max_m=((coords.max(0)+1)*step).tolist()))
    return result


def build(session, adaptive, detections, output, confidence=.15):
    data = json.loads(detections.read_text())
    if data["session"] != session.name or not 0 <= confidence <= 1:
        raise ValueError("Detecciones de otra sesión o umbral no válido.")
    camera = Cameras(session, adaptive)
    model = None
    counts, accepted = Counter(), []
    for frame in data["frames"]:
        seq = int(frame["seq"])
        rows = frame["detections"]
        counts["input_detections"] += len(rows)
        if seq not in camera.poses:
            counts["missing_valid_pose"] += len(rows)
            continue
        k, width, height = camera.calibration(seq)
        if (frame["width"], frame["height"]) != (width, height):
            raise ValueError(f"La detección y las poses usan resoluciones distintas en {seq}.")
        for row in rows:
            label = row["class_name"]
            if label not in FOCAL_CLASSES:
                counts["class_outside_scope"] += 1
                continue
            if not confidence <= float(row["confidence"]) <= 1:
                counts["low_confidence"] += 1
                continue
            px = sample_pixels(row, width, height)
            if not len(px):
                counts["no_supported_silhouette"] += 1
                continue
            if model is None:
                model = Route(adaptive / "recorrido.glb")
            pose = camera.poses[seq]
            cells = visible_cells(model.scene, px, pose, k)
            if label in CENTER_IN_SILHOUETTE:
                initial_count = len(cells)
                cells = centers_in_silhouette(cells, row["polygon"], pose, k, width, height)
                counts["wire_cell_observations_outside_silhouette"] += initial_count - len(cells)
            if len(cells) >= 3:
                accepted.append(Observation(seq, label, pose[:3,3], cells))
            else:
                counts["insufficient_visible_cells"] += 1
    candidates = regions_for(confirm(accepted))
    regions = disjoint_regions(candidates)
    pairs = {(r["class_name"], seq) for r in candidates for seq in r["observations"]}
    counts["with_visible_support"] = len(accepted)
    counts["frames_processed"] = len(data["frames"])
    counts["semantic_components_before_ownership"] = len(candidates)
    result = dict(session=session.name, session_id=json.loads((session/"session.json").read_text())["session_id"],
                  frame="SLAM_Z_UP", regions=regions, counts=dict(counts),
                  observed_views_by_class=dict(Counter(obs.label for obs in accepted)),
                  confirmed_views_by_class=dict(Counter(label for label, seq in pairs)),
                  settings=dict(min_baseline_m=MIN_BASELINE_M,min_angle_deg=MIN_ANGLE_DEG,
                                surface_cell_m=SUPPORT_CELL_M,min_intersection_fraction=MIN_OVERLAP,
                                min_confidence=confidence, mask_required=sorted(MASK_REQUIRED),
                                require_projected_cell_center=sorted(CENTER_IN_SILHOUETTE),
                                outlet_overlap_for_box=OUTLET_BOX_OVERLAP,
                                shared_cell_priority=list(ELECTRICAL_PRIORITY)),
                  interpretation="Regions are visible surface neighborhoods consistent with multiple detections; LiDAR observations decide where finer geometry is supported.")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"{len(regions)} regiones confirmadas en {counts['frames_processed']} fotos")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("session", "adaptive", "detections", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--confidence", default=.15, type=float)
    args = parser.parse_args()
    build(args.session, args.adaptive, args.detections, args.output, args.confidence)
