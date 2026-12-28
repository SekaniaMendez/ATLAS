"""Compare local-metre LAZ clouds when dense retains base XYZ in order.

Counts, 25 and 12.5 mm occupancy and synthetic surface errors use every point. Nearest
neighbor and real-plane summaries sample up to 50,000 queries per group without
replacement. Real-plane residuals measure internal consistency only.
"""

import argparse
import json
from pathlib import Path

import laspy
import numpy as np
from scipy.spatial import cKDTree


SEED = 360
QUERY_LIMIT = 50_000
# Default finite surfaces used by apps/slam_demo/SyntheticRoom.hpp::evaluate_map.
# Keep these bounds synchronized with apps/slam_demo/slam_demo_config.hpp.
ROOM = ([-4., -3., -1.4], [6., 4., 2.2])
OBSTACLE = ([2.1, -1.5, -1.4], [2.8, -.6, .8])


def _sample(points):
    if len(points) <= QUERY_LIMIT:
        return points
    indices = np.random.default_rng(SEED).choice(len(points), QUERY_LIMIT, replace=False)
    return points[indices]


def _summary(distances):
    if not len(distances):
        return {"count": 0, "median_m": None, "p95_m": None, "rmse_m": None, "max_m": None}
    median, p95 = np.percentile(distances, [50, 95])
    return {"count": len(distances), "median_m": float(median), "p95_m": float(p95),
            "rmse_m": float(np.sqrt(np.mean(distances**2))), "max_m": float(distances.max())}


def _occupied(points, subdivisions):
    """Unique XYZ cells at 25 mm (1) or 12.5 mm (2), independent of point order."""
    cells = np.empty((len(points), 3), dtype=np.int64)
    for start in range(0, len(points), 131_072):
        block = points[start:start + 131_072]
        mm = block * 1000.
        nearest = np.rint(mm)
        if np.any(np.abs(mm) >= 2**62):
            raise ValueError("Coordenadas fuera del rango de la cuadrícula local.")
        # Widen before doubling, and floor rather than truncating negatives.
        keys = (nearest.astype(np.int64) * subdivisions) // 25
        sub_mm = np.abs(mm - nearest) > 2 * np.spacing(np.abs(mm))
        if np.any(sub_mm):
            # Keep sub-millimetre observations on their own side of a boundary,
            # including in mixed batches with exactly quantized coordinates.
            keys[sub_mm] = np.floor(np.nextafter(block[sub_mm] * (40 * subdivisions), np.inf))
        cells[start:start + len(block)] = keys
    # Fixed-width records retain all three signed coordinates without a Python
    # tuple/set per cell or a hash collision. Only byte equality matters here.
    return np.unique(cells.view("V24").ravel())


def _exclusive_count(keys, reference):
    """Count keys absent from a sorted, nonempty reference in bounded batches."""
    count = 0
    for start in range(0, len(keys), 131_072):
        block = keys[start:start + 131_072]
        slots = np.minimum(np.searchsorted(reference, block), len(reference) - 1)
        count += int(np.count_nonzero(reference[slots] != block))
    return count


def _occupancy(report, base, dense, uniform, subdivisions, suffix):
    field = f"occupied_voxels_{suffix}"
    base_count = len(_occupied(base, subdivisions))
    dense_cells = _occupied(dense, subdivisions)
    report["base"][field] = base_count
    report["dense"][field] = len(dense_cells)
    report[f"new_{field}"] = len(dense_cells) - base_count
    if uniform is not None:
        uniform_cells = _occupied(uniform, subdivisions)
        report["uniform"][field] = len(uniform_cells)
        report["uniform"][f"new_{field}"] = len(uniform_cells) - base_count
        dense_only = _exclusive_count(dense_cells, uniform_cells)
        shared = len(dense_cells) - dense_only
        report[f"dense_only_voxels_{suffix}"] = dense_only
        report[f"uniform_only_voxels_{suffix}"] = len(uniform_cells) - shared
        report[f"shared_new_voxels_{suffix}"] = shared - base_count


def _density(points):
    # The query point itself occupies one slot, even with coincident returns.
    distances = cKDTree(points).query(_sample(points), k=[2])[0][:, 0] if len(points) > 1 else []
    return {"points": len(points), "nearest_neighbor": _summary(distances)}


def _box_distance(points, low, high):
    """Distance to the nearest finite face, including edges and corners."""
    gap = np.maximum(low - points, points - high)
    outside = np.linalg.norm(np.maximum(gap, 0), axis=1)
    inside = np.maximum(0, -gap.max(axis=1))
    return outside + inside


def _visible_coverage(base, dense):
    """Probe the first visible surface from the origin with independent noiseless rays.

    These samples are uniform in direction, not in area. Distances from the
    reference to each cloud measure holes separately from point-to-surface error.
    """
    rays = np.random.default_rng(SEED + 1).normal(size=(QUERY_LIMIT, 3))
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    # The origin is inside the room and outside the single solid obstacle.
    def slab(bounds):
        a, b = (np.asarray(corner) / rays for corner in bounds)
        return np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)

    _, wall = slab(ROOM)
    entry, exit_ = slab(OBSTACLE)
    box_hit = (entry > 0) & (entry <= exit_)
    reference = rays * np.where(box_hit, np.minimum(entry, wall), wall)[:, None]

    def coverage(points):
        distances = cKDTree(points).query(reference)[0]
        return dict(within_30mm=int(np.count_nonzero(distances <= .03)),
                    within_50mm=int(np.count_nonzero(distances <= .05)), **_summary(distances))

    return dict(direction_seed=SEED + 1, base=coverage(base), dense=coverage(dense))


def _plane_consistency(base, added):
    # Fit only to training points. A query selects its nearest training anchor,
    # whose neighborhood and plane are fixed independently of the query residual.
    order = np.random.default_rng(SEED).permutation(len(base))
    split = int(.7 * len(base))
    training = base[order[:split]]
    tree = cKDTree(training)
    k, radius, min_spread, max_ratio = 16, .25, .025, .08

    def evaluate(points):
        queries = _sample(points)
        residuals = np.empty(0)
        if len(training) >= k and len(queries):
            distance, anchor = tree.query(queries)
            close = distance <= radius
            queries_near = queries[close]
            distances, indices = tree.query(training[anchor[close]], k=k)
            supported = distances[:, -1] <= radius
            patch = training[indices[supported]]
            center = patch.mean(axis=1)
            patch -= center[:, None, :]
            values, vectors = np.linalg.eigh(patch.transpose(0, 2, 1) @ patch / k)
            planar = (values[:, 1] >= min_spread**2) & (values[:, 0] <= max_ratio * values[:, 1])
            delta = queries_near[supported][planar] - center[planar]
            residuals = np.abs(np.einsum("ij,ij->i", delta, vectors[planar, :, 0]))
        return {"points": len(points), "queries": len(queries), **_summary(residuals)}

    return {"training_points": split, "neighbors": k, "radius_m": radius,
            "min_spread_m": min_spread, "max_planarity_ratio": max_ratio,
            "base_holdout": evaluate(base[order[split:]]), "added": evaluate(added)}


def compare(base_path, dense_path, *, synthetic_room=False, uniform=None):
    base = laspy.read(base_path).xyz
    dense = laspy.read(dense_path).xyz
    if not len(base) or not np.isfinite(dense).all():
        raise ValueError("Se requieren coordenadas finitas y una base no vacía.")
    if not np.array_equal(base, dense[:len(base)]):
        raise ValueError("La nube densa debe comenzar con las mismas XYZ de la base en el mismo orden.")
    base = dense[:len(base)]  # Release the separate base array before loading a third cloud.
    added = dense[len(base):]
    report = {"base": {}, "dense": {}, "added_points": len(added),
              "sample_seed": SEED, "query_limit_per_group": QUERY_LIMIT}
    if uniform is not None:
        uniform = laspy.read(uniform).xyz
        if not np.isfinite(uniform).all() or not np.array_equal(base, uniform[:len(base)]):
            raise ValueError("La nube uniforme debe ser finita y comenzar con las mismas XYZ de la base en el mismo orden.")
        report["uniform"] = {"points": len(uniform), "added_points": len(uniform) - len(base)}
    for subdivisions, suffix in [(1, "25mm"), (2, "12_5mm")]:
        _occupancy(report, base, dense, uniform, subdivisions, suffix)
    del uniform
    report["base"].update(_density(base))
    report["dense"].update(_density(dense))
    if synthetic_room:
        report["visible_coverage"] = _visible_coverage(base, dense)
        errors = np.minimum(_box_distance(dense, *ROOM), _box_distance(dense, *OBSTACLE))
        report["surface_error"] = {"base": _summary(errors[:len(base)]),
                                   "dense": _summary(errors),
                                   "added": _summary(errors[len(base):])}
    else:
        report["plane_consistency"] = _plane_consistency(base, added)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    parser.add_argument("dense", type=Path)
    parser.add_argument("--uniform", type=Path,
                        help="Compare occupied cells with a uniform reconstruction of the same base.")
    parser.add_argument("--synthetic-room", action="store_true",
                        help="Evaluate against the default ATLAS demo room and obstacle.")
    args = parser.parse_args()
    try:
        report = compare(args.base, args.dense, synthetic_room=args.synthetic_room, uniform=args.uniform)
    except (ValueError, OSError, laspy.errors.LaspyException) as error:
        parser.error(str(error))
    print(json.dumps(report, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
