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


def prepare(session, destination, budget=16_000_000):
    if destination.exists():
        raise FileExistsError(destination)
    if budget < 1:
        raise ValueError("El presupuesto de retornos debe ser positivo.")
    trajectory = session / "lidar/trayectoria.csv"
    track = PoseTrack.read(trajectory)
    reader = CaptureReader(session / "lidar/raw")
    session_id = json.loads((session / "session.json").read_text())["session_id"]
    # Change the sampling phase across packets to avoid always selecting the same scan lines.
    stride = max(1, math.ceil(reader.path.stat().st_size / (POINT.itemsize * budget)))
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
        if not accepted:
            raise ValueError("La captura no contiene retornos válidos con poses.")
        for name, dtype, shape in (("xyz", "<f4", (accepted, 3)), ("epoch", "<i4", (accepted,))):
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
    args = parser.parse_args()
    prepare(args.session, args.destination, args.budget)
