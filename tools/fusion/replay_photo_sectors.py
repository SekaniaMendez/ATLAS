"""Replay a completed ATLAS RAW with original camera images through the live sector exporter."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys
from time import perf_counter

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.refinement.poses import PoseTrack
from tools.refinement.raw_capture import CaptureReader

WINDOW_NS = 25_000_000
HIT = np.dtype([("xyz", "<f4", 3), ("depth", "<f4"), ("pixel", "<u4")])


def clock_samples(archive):
    """Local robust time correspondences from this session's accepted provisional RGB pairs."""
    bins = defaultdict(list)
    with sqlite3.connect(archive.resolve().as_uri() + "?mode=ro", uri=True) as db:
        for phone, lidar in db.execute("SELECT camera_timestamp_ns,lidar_point_timestamp_ns FROM rgb_colors"):
            p, t = int.from_bytes(phone, "little"), int.from_bytes(lidar, "little")
            bins[p // 10_000_000_000].append((p, t - p))
    knots = []
    for values in bins.values():
        if len(values) < 8:
            continue
        phone, offsets = np.asarray(values, dtype=np.int64).T
        if np.ptp(np.percentile(offsets, [10, 90])) <= 80_000_000:
            knots.append((int(np.median(phone)), int(np.median(offsets))))
    if len(knots) < 2:
        raise ValueError("Faltan asociaciones de reloj cámara–LiDAR de esta sesión.")
    return np.asarray(sorted(knots), dtype=np.int64).T


def select_frames(session, track, clocks):
    folder = session / "camera"
    records = [json.loads(path.read_text()) for path in sorted(folder.glob("[0-9]*.json"))]
    phone = np.asarray([round(r["timestamp_s"] * 1e9) for r in records], dtype=np.int64)
    if not len(phone) or np.any(np.diff(phone) <= 0):
        raise ValueError("Secuencia de cámara ausente o no monótona.")
    knots, offsets = clocks
    near = np.searchsorted(knots, phone).clip(1, len(knots)-1)
    clock_good = np.minimum(abs(phone-knots[near]), abs(phone-knots[near-1])) <= 10_000_000_000
    times = phone + np.interp(phone, knots, offsets).astype(np.int64)
    pos, rotations, valid = track.sample(times)
    segments = track.segments[(np.searchsorted(track.t, times, side="right")-1).clip(0, len(track.t)-1)]
    selected = []
    last = None
    for i, record in enumerate(records):
        if not (valid[i] and clock_good[i] and record["tracking_state"] == "normal"):
            continue
        if last is not None and segments[last] == segments[i]:
            if times[i] - times[last] < 500_000_000:
                continue
            if (np.linalg.norm(pos[i]-pos[last]) < .20 and
                    (rotations[last].inv()*rotations[i]).magnitude() < .20):
                continue
        selected.append((int(times[i]), int(phone[i]), int(segments[i]), pos[i], rotations[i], record))
        last = i
    return selected, dict(original_photos=len(records), photos_with_clock_and_pose=int((valid & clock_good).sum()),
                          selected_views=len(selected), photo_span_s=float((phone[-1]-phone[0])*1e-9),
                          trajectory_span_s=float((track.t[-1]-track.t[0])*1e-9))


def emit(pipe, frame, chunks, camera_folder, track, extrinsic, minimum_range):
    stamp, phone, segment, center, rotation, record = frame
    if not chunks:
        return False
    points, point_times = zip(*chunks)
    raw = np.concatenate(points)
    times = np.concatenate(point_times)
    xyz = np.column_stack([raw[key] for key in ("x", "y", "z")])
    tag = raw["tag"]
    good = (np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) >= minimum_range) &
            ((tag & 3) != 2) & (((tag >> 2) & 3) != 2) & (((tag >> 4) & 3) != 2))
    if not good.any():
        return False
    times, xyz = times[good], xyz[good]
    positions, orientations, valid = track.sample(times)
    seg_indices = (np.searchsorted(track.t, times, side="right")-1).clip(0,len(track.t)-1)
    valid &= track.segments[seg_indices] == segment
    world = (orientations.apply(xyz) + positions)[valid]
    sensor = rotation.inv().apply(world-center)
    R, t = extrinsic
    camera = sensor @ R.T + t
    depth = -camera[:, 2]
    ok = (depth > .05) & (depth <= 8)
    world, camera, depth = world[ok], camera[ok], depth[ok]
    w, h = record["width"], record["height"]
    scale = min(1., 640/w, 480/h)
    sw, sh = round(w*scale), round(h*scale)
    K = np.asarray(record["intrinsics_row_major"]).reshape(3,3)
    u = (K[0,0]*camera[:,0]/depth + K[0,2])*(sw/w)
    v = (K[1,2] - K[1,1]*camera[:,1]/depth)*(sh/h)
    ok = (u >= 0) & (v >= 0) & (u < sw) & (v < sh)
    u, v, world, depth = u[ok].astype(int), v[ok].astype(int), world[ok], depth[ok]
    cell = v//4*((sw+3)//4)+u//4
    nearest = np.full(((sh+3)//4)*((sw+3)//4), np.inf)
    np.minimum.at(nearest, cell, depth)
    visible = depth <= nearest[cell]+.05
    if visible.sum() < 12:
        return False
    hits = np.empty(visible.sum(), dtype=HIT)
    hits["xyz"], hits["depth"], hits["pixel"] = world[visible], depth[visible], (v*sw+u)[visible]
    image_path = camera_folder/f"{int(record['sequence']):08}.jpg"
    image = cv2.imread(str(image_path))
    if image is None or image.shape[:2] != (h,w):
        raise ValueError(f"JPEG ilegible o de tamaño inesperado: {image_path}")
    rgb = cv2.cvtColor(cv2.resize(image, (sw,sh), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    pipe.write(struct.pack("<QQQ7dIII", phone, stamp, segment, *center, *rotation.as_quat(), sw, sh, len(hits)))
    pipe.write(rgb.tobytes())
    pipe.write(hits.tobytes())
    return True


def timing_summary(milliseconds):
    return dict(count=len(milliseconds), median_ms=float(np.median(milliseconds)),
                p95_ms=float(np.percentile(milliseconds, 95)), max_ms=float(np.max(milliseconds)))


def replay(session, destination, benchmark=None, photo_returns=False):
    start = perf_counter()
    manifest = json.loads((session/"session.json").read_text())
    camera_folder = session/"camera"
    metadata = json.loads((camera_folder/"session.json").read_text())
    if metadata["mac_session_id"] != manifest["session_id"]:
        raise ValueError("La cámara y el LiDAR pertenecen a sesiones distintas.")
    cal = json.loads((camera_folder/"calibration.json").read_text())
    calibration = cal["lidarToCamera"]
    extrinsic = np.array(calibration["rotationMatrixRowMajor"]).reshape(3,3), np.array(calibration["translationM"])
    track = PoseTrack.read(session/"lidar/trayectoria.csv")
    frames, report = select_frames(session, track, clock_samples(session/"lidar/rgb_archive.sqlite"))
    if not frames:
        raise ValueError("Sin exposiciones con trayectoria y reloj compatibles.")
    if destination.exists():
        raise FileExistsError(f"El destino debe ser nuevo: {destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    raw = CaptureReader(session/"lidar/raw")
    settings = dict(line.split("=",1) for line in (session/"lidar/slam_session.txt").read_text().splitlines() if "=" in line)
    clock, min_range = int(settings["clock_source"]), float(settings["minimum_range_m"])
    app = ROOT/"build/mac-release/apps/atlas_photo_replay"
    command = [str(app), str(destination)]
    if benchmark:
        command.append(benchmark)
    if photo_returns:
        command.append("--photo-returns")
    emit_ms = []
    prepared = perf_counter()
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        chunks, index, emitted = [], 0, 0
        def flush():
            if not benchmark:
                return emit(process.stdin, frames[index], chunks, camera_folder, track, extrinsic, min_range)
            t = perf_counter()
            offered = emit(process.stdin, frames[index], chunks, camera_folder, track, extrinsic, min_range)
            if offered:
                emit_ms.append((perf_counter() - t) * 1000)
            return offered
        for timestamp, source, points in raw.records():
            if source != clock:
                raise ValueError("El reloj RAW difiere del de la trayectoria.")
            while index < len(frames) and timestamp > frames[index][0]+WINDOW_NS:
                emitted += int(flush())
                chunks = []
                index += 1
            if index == len(frames) or not len(points):
                continue
            target = frames[index][0]
            if timestamp+int(points["offset"].max()) < target-WINDOW_NS:
                continue
            acquired = timestamp + points["offset"].astype(np.int64)
            ok = abs(acquired-target) <= WINDOW_NS
            if ok.any():
                chunks.append((points[ok], acquired[ok]))
        if index < len(frames):
            emitted += int(flush())
        process.stdin.write(struct.pack("<Q", 0))
        process.stdin.close()
        if process.wait():
            raise RuntimeError("Falló la exportación de sectores.")
    finished = perf_counter()
    models = list(destination.glob("sector-*/sector.obj"))
    if not models:
        raise ValueError("La reproducción terminó sin superficies exportables.")
    report.update(session=session.name, raw_sha256=raw.sha256, raw_points=raw.stats["raw_points"],
                  raw_footer_valid=raw.stats["complete"], views_offered=emitted, sectors=len(models),
                  views_saved=sum(1 for _ in destination.glob("sector-*/*.tga")),
                  clock_alignment_verified=False, spatial_calibration_verified=cal.get("verified",False))
    if benchmark:
        offers = np.loadtxt(destination / "replay-offers.csv", delimiter=",", dtype=np.int64,
                            skiprows=1, ndmin=2)
        saved = {int(p.stem) for p in destination.glob("sector-*/*.tga")}
        elapsed = finished - start
        publication_span = (max(saved) - min(saved)) * 1e-9
        timings = dict(mode=benchmark, total_wall_s=elapsed, preparation_wall_s=prepared-start,
                       read_project_write_wall_s=finished-prepared,
                       capture_trajectory_s_per_wall_s=report["trajectory_span_s"]/elapsed,
                       published_span_s=publication_span,
                       python_projection_jpeg_and_pipe=timing_summary(emit_ms),
                       native_offer=timing_summary(offers[:, 1] * 1e-6),
                       offer_limit_hz=2, replay_paced=False)
        if benchmark == "synchronous":
            saved_rows = [duration * 1e-6 for timestamp, duration in offers if int(timestamp) in saved]
            timings["native_offer_including_mesh_and_files_for_saved_views"] = timing_summary(saved_rows)
        report["benchmark"] = timings
    (destination/"replay.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",type=Path)
    parser.add_argument("new_output",type=Path)
    parser.add_argument("--benchmark", choices=("synchronous", "live-queue"),
                        help="Cronometra el escritor síncrono o la cola real en una reproducción sin pausas.")
    parser.add_argument("--photo-returns", action="store_true", help="Guardar muestras LiDAR por píxel para clasificar y medir.")
    args=parser.parse_args()
    replay(args.session,args.new_output,args.benchmark,args.photo_returns)
