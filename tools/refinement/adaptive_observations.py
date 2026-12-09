"""Prepare time-indexed measured returns in the SLAM frame for local surface refinement."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import tempfile

import numpy as np

from .poses import PoseTrack
from .raw_capture import CaptureReader, POINT


EPOCH_NS = 500_000_000


class RegionFilter:
    """Conservative packet prefilter followed by exact SLAM-frame box membership."""
    def __init__(self, path, session, session_id, track):
        self.plan = path.read_bytes()
        data = json.loads(self.plan)
        if data["session"] != session.name or data["session_id"] != session_id:
            raise ValueError("Las regiones y la trayectoria pertenecen a sesiones distintas.")
        boxes = [(region["min_m"], region["max_m"]) for region in data["regions"]]
        self.boxes = np.asarray(boxes, dtype=float).reshape(-1, 2, 3)
        if not np.isfinite(self.boxes).all() or np.any(self.boxes[:, 0] >= self.boxes[:, 1]):
            raise ValueError("Extensión espacial inválida.")
        self.times = track.t
        self.low = np.full_like(track.p[:-1], np.inf)
        self.high = np.full_like(track.p[:-1], -np.inf)
        # A return within 20 metres can move at most translation + range * angle
        # between the left pose and its interpolated pose (SLERP).
        angle = (track.r[:-1].inv() * track.r[1:]).magnitude()
        sweep = np.linalg.norm(np.diff(track.p, axis=0), axis=1) + 20.*angle + 1e-5
        inverse = track.r[:-1].inv()
        for lower, upper in self.boxes:
            radius = .5*np.linalg.norm(upper-lower)
            center = inverse.apply((lower+upper)*.5 - track.p[:-1])
            margin = (radius+sweep)[:, None]
            self.low = np.minimum(self.low, center-margin)
            self.high = np.maximum(self.high, center+margin)

    def in_packet(self, rows, stamp):
        if not len(rows) or not len(self.boxes):
            return rows[:0]
        ends = (stamp, stamp+int(rows["offset"].max()))
        left, right = np.clip(self.times.searchsorted(ends, side="right")-1, 0, len(self.low)-1)
        low = self.low[left:right+1].min(axis=0)
        high = self.high[left:right+1].max(axis=0)
        keep = np.ones(len(rows), dtype=bool)
        for name, lo, hi in zip(("x", "y", "z"), low, high):
            keep &= (rows[name] >= lo) & (rows[name] <= hi)
        return rows[keep]

    def contains(self, world):
        keep = np.zeros(len(world), dtype=bool)
        if len(self.boxes) == 1:
            lower, upper = self.boxes[0]
            return np.all((world >= lower) & (world <= upper), axis=1)
        # Search the X extent first so a large survey need not compare every
        # return in the batch with every object's full 3D bounding box.
        order = np.argsort(world[:, 0])
        sorted_x = world[order, 0]
        for lower, upper in self.boxes:
            start = np.searchsorted(sorted_x, lower[0], side="left")
            end = np.searchsorted(sorted_x, upper[0], side="right")
            indices = order[start:end]
            yz = world[indices, 1:]
            keep[indices] |= np.all((yz >= lower[1:]) & (yz <= upper[1:]), axis=1)
        return keep


def prepare(session, destination, budget=16_000_000, regions=None):
    if destination.exists():
        raise FileExistsError(destination)
    if budget < 1:
        raise ValueError("El presupuesto de retornos debe ser positivo.")
    trajectory = session / "lidar/trayectoria.csv"
    track = PoseTrack.read(trajectory)
    reader = CaptureReader(session / "lidar/raw")
    session_id = json.loads((session / "session.json").read_text())["session_id"]
    crop = RegionFilter(regions, session, session_id, track) if regions is not None else None
    # Change the sampling phase across packets to avoid always selecting the same scan lines.
    stride = 1 if crop is not None else max(1, math.ceil(reader.path.stat().st_size / (POINT.itemsize * budget)))
    rng = np.random.default_rng(60211)
    epoch_count = int((track.t[-1] - track.t[0]) // EPOCH_NS + 1)
    centers = np.minimum(track.t[0] + (np.arange(epoch_count) + 0.5) * EPOCH_NS, track.t[-1]).astype(np.int64)
    origins, _, center_valid = track.sample(centers)
    center_segments = track.segments[np.clip(np.searchsorted(track.t, centers, side="right") - 1, 0, len(track.t)-1)]
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent, prefix=".retornos-") as temp:
        work = Path(temp)
        result = work / "observaciones"
        result.mkdir()
        sampled = 0
        accepted = 0
        pending = []
        stamps = []
        count = 0
        with (work / "xyz.bin").open("wb") as positions, (work / "epoch.bin").open("wb") as epochs:
            def flush():
                nonlocal accepted, count
                if not count:
                    return
                times = np.concatenate(stamps)
                offsets, rotations, valid = track.sample(times)
                group = np.clip((times - track.t[0]) // EPOCH_NS, 0, epoch_count-1)
                at = np.clip(np.searchsorted(track.t, times, side="right") - 1, 0, len(track.t)-1)
                valid &= center_valid[group] & (track.segments[at] == center_segments[group])
                world = rotations.apply(np.concatenate(pending)) + offsets
                if crop is not None:
                    valid &= crop.contains(world)
                world[valid].astype("<f4").tofile(positions)
                group[valid].astype("<i4").tofile(epochs)
                accepted += int(np.count_nonzero(valid))
                pending.clear()
                stamps.clear()
                count = 0

            for start, clock, packet in reader.records():
                if clock != 0:
                    raise ValueError("El reloj de la captura no coincide con la trayectoria.")
                phase = rng.integers(stride) if stride > 1 else 0
                rows = packet[phase::stride]
                sampled += len(rows)
                if crop is not None:
                    rows = crop.in_packet(rows, start)
                    if not len(rows):
                        continue
                xyz = np.column_stack([rows[c] for c in ("x", "y", "z")])
                r2 = np.einsum("ij,ij->i", xyz, xyz)
                tag = rows["tag"]
                good = (r2 >= .85**2) & (r2 <= 20.**2)
                good &= ((tag & 3) != 2) & (((tag >> 2) & 3) != 2) & (((tag >> 4) & 3) != 2)
                if np.any(good):
                    pending.append(xyz[good])
                    stamps.append(start + rows["offset"][good].astype(np.int64))
                    count += len(pending[-1])
                if count >= 120_000:
                    flush()
            flush()
        if not accepted and crop is None:
            raise ValueError("La captura no contiene retornos válidos con poses.")
        for name, dtype, shape in (("xyz", "<f4", (accepted, 3)), ("epoch", "<i4", (accepted,))):
            if not accepted:
                np.save(result / (name + ".npy"), np.empty(shape, dtype=dtype))
                continue
            src = np.memmap(work / (name + ".bin"), mode="r", dtype=dtype, shape=shape)
            dst = np.lib.format.open_memmap(result / (name + ".npy"), mode="w+", dtype=dtype, shape=shape)
            for i in range(0, accepted, 1_000_000):
                dst[i:i+1_000_000] = src[i:i+1_000_000]
            dst.flush()
            del dst, src
        np.save(result / "origins.npy", origins.astype("<f4"))
        summary = {"session": session_id, "sesion_captura": session.name,
                   "raw_sha256": reader.sha256, "trajectory_sha256": hashlib.sha256(trajectory.read_bytes()).hexdigest(),
                   "raw_points": reader.stats["raw_points"], "input_budget": budget, "stride": stride,
                   "sampled_points": sampled, "points_with_range_quality_and_pose": accepted,
                   "range_m": [.85, 20.], "epoch_s": EPOCH_NS / 1e9, "epoch_origin": "pose at midpoint",
                   "epochs": epoch_count, "time_origin_ns": int(track.t[0])}
        if crop is not None:
            (result / "regiones-extraccion.json").write_bytes(crop.plan)
            summary.update(regions_sha256=hashlib.sha256(crop.plan).hexdigest(),
                           region_count=len(crop.boxes), input_budget=None)
        (result / "resumen.json").write_text(json.dumps(summary, indent=2) + "\n")
        if destination.exists():
            raise FileExistsError(destination)
        result.rename(destination)
        print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--budget", type=int, default=16_000_000)
    parser.add_argument("--regions", type=Path, help="Extraer todos los retornos originales de estas regiones semánticas de la sesión.")
    args = parser.parse_args()
    prepare(args.session, args.destination, args.budget, args.regions)
