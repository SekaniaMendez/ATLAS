"""Check cylinder proposals against time-separated RAW LiDAR returns throughout a survey."""
import argparse
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.refinement.poses import PoseTrack
from tools.refinement.raw_capture import CaptureReader


def collect(session, candidates, stride, capacity):
    track = PoseTrack.read(session / "lidar/trayectoria.csv")
    settings = dict(line.split("=", 1) for line in (session / "lidar/slam_session.txt").read_text().splitlines()
                    if "=" in line)
    centers = np.array([c["center_m"] for c in candidates])
    radii = np.array([c["radius_m"] for c in candidates])
    radial_limit = 1.55 * radii + .035
    half_height = .34
    # Reject cells far from every candidate before building each chunk's spatial index.
    step = .35
    margin = np.column_stack((radial_limit, radial_limit, np.full(len(radii), half_height)))
    origin = (centers - margin).min(axis=0) - step
    dims = np.ceil(((centers + margin).max(axis=0) - origin) / step).astype(int) + 1
    roi = np.zeros(dims, bool)
    for c, extent in zip(centers, margin):
        low = np.floor((c - extent - origin) / step).astype(int)
        high = np.floor((c + extent - origin) / step).astype(int)
        roi[tuple(slice(a, b+1) for a, b in zip(low, high))] = True
    search_radius = np.hypot(radial_limit, half_height)
    # Independent reproducible uniform reservoirs preserve the entire trajectory, including later revisits.
    rng = np.random.default_rng(1709)
    samples = [(np.empty((0, 3), np.float32), np.empty(0, np.int64), np.empty(0, np.float32))
               for _ in candidates]
    counts = np.zeros(len(candidates), np.int64)
    reader = CaptureReader(session / "lidar/raw")
    raw_parts, time_parts, size = [], [], 0
    sampled_count = 0

    def flush():
        nonlocal size
        records = np.concatenate(raw_parts)
        times = np.concatenate(time_parts)
        raw_parts.clear()
        time_parts.clear()
        size = 0
        local = np.column_stack([records[name] for name in ("x", "y", "z")])
        tags = records["tag"]
        good = (np.isfinite(local).all(axis=1) & ((tags & 3) != 2) & (((tags >> 2) & 3) != 2)
                & (((tags >> 4) & 3) != 2) & ((local*local).sum(axis=1) >= float(settings["minimum_range_m"])**2))
        local, times = local[good], times[good]
        if not len(times):
            return
        pos, rot, valid = track.sample(times)
        world = (rot.apply(local) + pos)[valid]
        times = times[valid]
        cells = np.floor((world-origin)/step).astype(np.int64)
        inside = np.all((cells >= 0) & (cells < dims), axis=1)
        ix = np.flatnonzero(inside)
        ix = ix[roi[tuple(cells[ix].T)]]
        if not len(ix):
            return
        points, stamps = world[ix], times[ix]
        neighbors = cKDTree(points).query_ball_point(centers, search_radius)
        for j, indices in enumerate(neighbors):
            if not indices:
                continue
            idx = np.asarray(indices)
            delta = points[idx] - centers[j]
            keep = (np.einsum("ij,ij->i", delta[:, :2], delta[:, :2]) <= radial_limit[j]**2
                    ) & (abs(delta[:, 2]) <= half_height)
            idx = idx[keep]
            if not len(idx):
                continue
            counts[j] += len(idx)
            xyz, ts, order = samples[j]
            xyz = np.concatenate([xyz, points[idx].astype(np.float32)])
            ts = np.r_[ts, stamps[idx]]
            order = np.r_[order, rng.random(len(idx), dtype=np.float32)]
            if len(ts) > capacity:
                take = np.argpartition(order, capacity-1)[:capacity]
                xyz, ts, order = xyz[take], ts[take], order[take]
            samples[j] = xyz, ts, order

    sequence = 0
    for stamp, clock, packet in reader.records():
        if clock != int(settings["clock_source"]):
            raise ValueError("El reloj del RAW no coincide con el de la trayectoria.")
        offset = (-sequence) % stride
        sequence += len(packet)
        part = packet[offset::stride]
        if not len(part):
            continue
        raw_parts.append(part)
        time_parts.append(stamp + part["offset"].astype(np.int64))
        size += len(part)
        sampled_count += len(part)
        if size >= 75_000:
            flush()
    if size:
        flush()
    return samples, counts, dict(raw_sha256=reader.sha256, raw_footer_valid=reader.stats["complete"],
                                raw_returns=reader.stats["raw_points"], sampled_returns=sampled_count)


def distance_rect(xy, params):
    cx, cy, a, b, angle = params
    co, si = np.cos(angle), np.sin(angle)
    d = np.abs((xy - [cx, cy]) @ np.array([[co, -si], [si, co]])) - [a, b]
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)


def compare(candidate, points, stamps, total):
    center = np.array(candidate["center_m"])
    radius = candidate["radius_m"]
    q = points - center
    row = dict(rank=candidate["rank"], sampled_inside_roi=int(total), reservoir=int(len(q)))
    if len(q) < 90:
        return dict(**row, decision="insuficiente", reason="menos de 90 retornos en la región")
    # Split whole 2 s bins before identifying inliers. Every check point belongs to a withheld time block.
    blocks = stamps // 2_000_000_000
    periods = np.unique(blocks)
    if len(periods) < 3:
        return dict(**row, decision="insuficiente", reason="menos de tres bloques temporales")
    held = np.isin(blocks, periods[1::3])
    annulus = (np.linalg.norm(q[:, :2], axis=1) > .6*radius) & (np.linalg.norm(q[:, :2], axis=1) < 1.4*radius)
    train, test = q[~held & annulus], q[held & annulus]
    row.update(time_blocks=len(periods), training_points=len(train), test_points=len(test))
    if len(train) < 50 or len(test) < 30:
        return dict(**row, decision="insuficiente", reason="soporte temporal insuficiente tras el recorte amplio")
    # Cap fit cost and equalize heavily repeated azimuths. All test returns in the broad annulus score each model.
    rng = np.random.default_rng(171)
    az = np.floor(np.mod(np.arctan2(train[:, 1], train[:, 0]), 2*np.pi)/np.deg2rad(15)).astype(int)
    indices = np.concatenate([rng.choice(ii, min(20, len(ii)), replace=False)
                              for k in np.unique(az) if len(ii := np.flatnonzero(az == k)) > 0])
    train = train[indices]

    def cylinder(p, xyz):
        axis = np.r_[p[3:], 1.]
        axis /= np.linalg.norm(axis)
        delta = xyz - np.r_[p[:2], 0.]
        return np.linalg.norm(delta - (delta @ axis)[:, None]*axis, axis=1) - p[2]

    delta = max(.025, radius*.4)
    bounds = ([-delta, -delta, radius*.66, -.20, -.20], [delta, delta, radius*1.35, .20, .20])
    fit = least_squares(cylinder, [0, 0, radius, 0, 0], args=(train,), bounds=bounds,
                        loss="soft_l1", f_scale=.008, max_nfev=40).x
    dist = abs(cylinder(fit, test))
    test_xy = test[:, :2] - test[:, 2:]*fit[3:]
    train_xy = train[:, :2] - train[:, 2:]*fit[3:]
    # Fit competing rectangles and a flat vertical plane on *training* returns, select their fit on training.
    rectangles = []
    for angle in (0., np.pi/4):
        model = least_squares(lambda v: distance_rect(train_xy,v), [0,0,radius*.85,radius*.85,angle],
                              bounds=([-radius,-radius,.30*radius,.30*radius,-np.pi],
                                      [radius,radius,2*radius,2*radius,np.pi]),
                              loss="soft_l1", f_scale=.008, max_nfev=40).x
        rectangles.append((np.median(abs(distance_rect(train_xy,model))),model))
    rectangle = min(rectangles, key=lambda pair:pair[0])[1]
    rect_err = np.median(abs(distance_rect(test_xy, rectangle)))
    xy0 = np.median(train_xy,axis=0)
    _,_,axes = np.linalg.svd(train_xy-xy0, full_matrices=False)
    plane_err = np.median(abs((test_xy-xy0)@axes[-1]))
    med, p75 = np.quantile(dist, [.50, .75])
    inliers = dist < .018
    angles = np.mod(np.arctan2((test_xy-fit[:2])[:,1], (test_xy-fit[:2])[:,0]),2*np.pi)
    bins = np.bincount(np.floor(angles[inliers]/np.deg2rad(15)).astype(int), minlength=24)
    supported = np.flatnonzero(bins >= 2)
    arc = int(360-15*np.diff(np.r_[supported,supported[0]+24]).max()) if len(supported) else 0
    height = float(np.ptp(np.quantile(test[inliers,2],[.05,.95]))) if inliers.any() else 0
    row.update(raw_center_at_zref_m=(center+np.r_[fit[:2],0]).tolist(), raw_radius_m=float(fit[2]),
               slope_xy=fit[3:].tolist(), test_radial_median_mm=float(med*1000), test_radial_p75_mm=float(p75*1000),
               test_rectangle_median_mm=float(rect_err*1000), test_plane_median_mm=float(plane_err*1000),
               test_inliers_18mm=int(inliers.sum()), test_supported_15deg_bins=len(supported),
               test_supported_arc_deg=arc, test_height_m=height)
    if len(supported)<7 or arc<120 or height<.23:
        return dict(**row,decision="insuficiente", reason="escasa cobertura angular o vertical en bloques reservados")
    if med>.020 or p75>.033 or inliers.mean()<.45 or min(rect_err,plane_err)<.78*med:
        return dict(**row,decision="descartada",reason="residuos altos o alternativa plana/rectangular preferible")
    if min(rect_err,plane_err)<1.10*med:
        return dict(**row,decision="ambigua",reason="el error no separa claramente las geometrías")
    return dict(**row,decision="plausible",reason="ajuste y cobertura sostenidos en retornos reservados")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("proposals", type=Path)
    parser.add_argument("new_json", type=Path)
    parser.add_argument("--stride", type=int,default=13)
    parser.add_argument("--capacity", type=int,default=8000)
    args=parser.parse_args()
    if args.stride <= 0 or args.capacity < 100:
        parser.error("--stride debe ser positivo y --capacity al menos 100")
    if args.new_json.exists():
        raise FileExistsError(args.new_json)
    started=perf_counter()
    candidates=json.loads(args.proposals.read_text())["candidates"]
    if candidates:
        samples, counts, provenance = collect(args.session, candidates, args.stride, args.capacity)
    else:
        samples, counts, provenance = [], [], {}
    extracted=perf_counter()
    rows=[compare(c,xyz,ts,n) for c,(xyz,ts,_),n in zip(candidates,samples,counts)]
    classes={tag:sum(row["decision"]==tag for row in rows)
             for tag in ("plausible","ambigua","descartada","insuficiente")}
    result=dict(session=args.session.name, **provenance, stride=args.stride, reservoir_per_candidate=args.capacity,
                extraction_s=extracted-started, comparison_s=perf_counter()-extracted, checked=len(rows),
                decisions=classes, review_required=True, candidates=rows)
    with args.new_json.open("x") as output:
        json.dump(result,output,indent=2,ensure_ascii=False,allow_nan=False)
        output.write("\n")
    print(result["checked"], classes, flush=True)

if __name__ == "__main__":
    main()
