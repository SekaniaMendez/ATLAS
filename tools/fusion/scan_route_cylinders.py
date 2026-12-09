"""Propose near-vertical cylinders from one measured ATLAS map for inspection in photos."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
from scipy.spatial import cKDTree

RADII_M = (.05, .072, .095, .13, .18, .24, .32, .42)
CELL_M = .045
SLAB_M = .65


def load_cloud(path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply" or stream.readline().strip() != b"format ascii 1.0":
            raise ValueError("Se requiere el PLY ASCII de mediciones de ATLAS.")
        for line in stream:
            if line.strip() == b"end_header":
                break
        else:
            raise ValueError("Falta la cabecera PLY.")
        points = np.loadtxt(stream, dtype=np.float32, usecols=(0, 1, 2), ndmin=2)
    if not np.isfinite(points).all():
        raise ValueError("La nube contiene coordenadas no finitas.")
    return points


def vertical_normals(points):
    if len(points) < 16:
        return points[:0], np.empty((0, 2))
    tree = cKDTree(points)
    patches, directions = [], []
    for offset in range(0, len(points), 50_000):
        group = points[offset:offset + 50_000]
        distances, indices = tree.query(group, k=16, workers=3)
        offsets = points[indices] - points[indices].mean(axis=1, keepdims=True)
        covariance = np.einsum("nki,nkj->nij", offsets, offsets)
        eig, vectors = np.linalg.eigh(covariance)
        normal = vectors[:, :, 0]
        stable = ((distances[:, -1] < .23) & (abs(normal[:, 2]) < .32)
                  & (eig[:, 0] < .30 * eig[:, 1]) & (eig[:, 1] > .10 * eig[:, 2]))
        lateral = normal[stable, :2]
        patches.append(group[stable])
        directions.append(lateral / np.linalg.norm(lateral, axis=1, keepdims=True))
    return np.concatenate(patches), np.concatenate(directions)


def slab_peaks(xy):
    """Include a halo so maxima on tile edges see votes in the adjacent tile."""
    tile_size = 1024
    tiles = np.unique(xy // tile_size, axis=0)
    for tile in tiles:
        origin = tile * tile_size - 5
        relative = xy - origin
        inside = ((relative >= 0) & (relative < tile_size + 10)).all(axis=1)
        local = relative[inside]
        votes = np.zeros((tile_size + 10, tile_size + 10), np.float32)
        np.add.at(votes, (local[:, 0], local[:, 1]), 1)
        density = cv2.GaussianBlur(votes, (5, 5), .75)
        peaks = (density == cv2.dilate(density, np.ones((5, 5), np.uint8))) & (density > 8)
        i, j = np.nonzero(peaks[5:-5, 5:-5])
        if len(i):
            yield i + 5 + origin[0], j + 5 + origin[1], density[i + 5, j + 5]


def circle_seeds(points, vertical, normals):
    if not len(vertical):
        return
    origin = points.min(axis=0) - .6
    slabs = np.floor((vertical[:, 2] - origin[2]) / SLAB_M).astype(int)
    for radius in RADII_M:
        centers = np.vstack([vertical[:, :2] + radius * normals, vertical[:, :2] - radius * normals])
        cells = np.floor((centers - origin[:2]) / CELL_M).astype(np.int32)
        for slab in np.unique(slabs):
            xy = cells[np.tile(slabs == slab, 2)]
            if len(xy) < 6:
                continue
            for i, j, density in slab_peaks(xy):
                for x, y, strength in zip(i, j, density):
                    yield np.array([origin[0] + (x + .5) * CELL_M, origin[1] + (y + .5) * CELL_M,
                                    origin[2] + (slab + .5) * SLAB_M, radius, strength])


def shell_support(points, normals, center):
    delta = points[:, :2] - center
    radii = np.linalg.norm(delta, axis=1)
    radial_normal = delta / np.maximum(radii[:, None], 1e-6)
    alignment = abs((normals * radial_normal).sum(axis=1))
    return delta, radii, alignment


def evaluate(points, normals, seed):
    center = seed[:2].copy()
    radius = seed[3]
    _, distances, alignment = shell_support(points, normals, center)
    support = (abs(distances - radius) < max(.025, radius * .20)) & (alignment > .78)
    for _ in range(2):
        if support.sum() < 25:
            return None
        local = points[support, :2] - center
        design = np.column_stack((2 * local, np.ones(len(local))))
        dx, dy, squared = np.linalg.lstsq(design, (local**2).sum(axis=1), rcond=None)[0]
        shift = np.array([dx, dy])
        radius = np.sqrt(max(.0001, squared + shift @ shift))
        center += shift
        if abs(radius - seed[3]) > .05 or np.linalg.norm(center - seed[:2]) > .075:
            return None
        delta, distances, alignment = shell_support(points, normals, center)
        support = (abs(distances - radius) < max(.018, .11 * radius)) & (alignment > .85)
    residuals = abs(distances - radius)
    support = (residuals < min(.022, .010 + .055 * radius)) & (alignment > .86)
    count = int(support.sum())
    if count < 25:
        return None
    heights = points[support, 2]
    height_span = np.quantile(heights, .95) - np.quantile(heights, .05)
    if height_span < .26:
        return None
    angles = np.mod(np.arctan2(delta[support, 1], delta[support, 0]) + np.pi, 2 * np.pi)
    columns = np.minimum((angles * 20 / (2 * np.pi)).astype(int), 19)
    rows = np.clip(((heights - seed[2] + .4) / .08).astype(int), 0, 9)
    occupied = np.zeros((10, 20), bool)
    occupied[rows, columns] = True
    azimuth_bins = np.flatnonzero(occupied.sum(axis=0) >= 2)
    if len(azimuth_bins) < 7 or occupied.sum(axis=1).max() < 5:
        return None
    arc = 360 - 18 * np.diff(np.r_[azimuth_bins, azimuth_bins[0] + 20]).max()
    interior = int((distances < .74 * radius).sum())
    annulus = (distances > .72 * radius) & (distances < 1.24 * radius)
    fraction = count / max(int(annulus.sum()), 1)
    if arc < 120 or interior > .28 * count or fraction < .49:
        return None
    score = (len(azimuth_bins) * np.sqrt(np.mean(occupied.sum(axis=1)**2))
             * fraction**2 / (1 + 3 * interior / count))
    return dict(center_m=[*center.tolist(), float(np.median(heights))], radius_m=float(radius),
                score=float(score), measured_inliers=count, azimuth_bins=len(azimuth_bins),
                angular_span_deg=int(arc), tested_height_m=float(height_span),
                median_radial_residual_m=float(np.median(residuals[support])),
                annular_fraction=float(fraction), interior_points=interior)


def scan(path):
    started = perf_counter()
    points = load_cloud(path)
    vertical, normals = vertical_normals(points)
    tree = cKDTree(vertical)
    candidates, seeds = [], 0
    for seed in circle_seeds(points, vertical, normals):
        seeds += 1
        neighbors = np.asarray(tree.query_ball_point(seed[:3], np.hypot(seed[3] + .09, .37)), dtype=int)
        neighbors = neighbors[abs(vertical[neighbors, 2] - seed[2]) < .35]
        fit = evaluate(vertical[neighbors], normals[neighbors], seed)
        if fit is not None:
            candidates.append(fit)
    # Keep the strongest vertical band per footprint for review.
    ordered = []
    for fit in sorted(candidates, key=lambda item: -item["score"]):
        xy = np.asarray(fit["center_m"][:2])
        if all(np.linalg.norm(xy - prior["center_m"][:2]) >
               .65 * max(fit["radius_m"], prior["radius_m"]) + .06 for prior in ordered):
            fit["rank"] = len(ordered) + 1
            ordered.append(fit)
    return dict(input_ply=path.name, map_points=len(points), tested_radii_m=RADII_M,
                vertical_patches=len(vertical), initial_seeds=seeds, candidate_bands=len(candidates),
                candidate_footprints=len(ordered), elapsed_s=perf_counter()-started,
                status="Geometric proposals requiring RAW and photo review before use.",
                candidates=ordered)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measured_ply", type=Path)
    parser.add_argument("new_report", type=Path)
    args = parser.parse_args()
    result = scan(args.measured_ply)
    with args.new_report.open("x") as output:
        json.dump(result, output, indent=2)
        output.write("\n")
    print(f"{result['candidate_footprints']} propuestas en {result['elapsed_s']:.1f} s.")
