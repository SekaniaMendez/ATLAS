"""Prepare the observed outlet by the extinguisher using the normal RAW projector and native sector publisher."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re
import struct
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.fusion.replay_photo_sectors import WINDOW_NS, clock_samples, emit, select_frames
from tools.refinement.poses import PoseTrack
from tools.refinement.raw_capture import CaptureReader


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + "\n")


def prepare(session, output, begin, end):
    directory = output / "sectores-foto"
    if directory.exists():
        raise FileExistsError(f"Use un destino nuevo: {directory}")
    output.mkdir(exist_ok=True, parents=True)
    camera = session / "camera"
    calibration = json.loads((camera / "calibration.json").read_text())
    profile = calibration["lidarToCamera"]
    extrinsic = (np.asarray(profile["rotationMatrixRowMajor"]).reshape(3,3), np.array(profile["translationM"]))
    poses = PoseTrack.read(session / "lidar/trayectoria.csv")
    clock = clock_samples(session / "lidar/rgb_archive.sqlite")
    selected, _ = select_frames(session, poses, clock)
    frames = [frame for frame in selected if begin <= frame[5]["sequence"] <= end]
    settings = dict(line.split("=",1) for line in (session / "lidar/slam_session.txt").read_text().splitlines() if "=" in line)
    minimum = float(settings["minimum_range_m"])
    raw = CaptureReader(session / "lidar/raw")
    stamps = np.array([f[0] for f in frames])
    if not len(stamps):
        raise ValueError("Tramo sin vistas con pose y reloj")
    chunks = defaultdict(list)
    print(f"{len(frames)} vistas seleccionadas por movimiento y seguimiento", flush=True)
    for t, source, points in raw.records():
        if source != int(settings["clock_source"]):
            raise ValueError("El reloj del RAW difiere del de la trayectoria")
        if not len(points) or t > stamps[-1] + WINDOW_NS:
            continue
        if t + int(points["offset"].max()) < stamps[0] - WINDOW_NS:
            continue
        times = t + points["offset"].astype(np.int64)
        for i in range(stamps.searchsorted(times.min()-WINDOW_NS), stamps.searchsorted(times.max()+WINDOW_NS,side="right")):
            mask = abs(times-stamps[i]) <= WINDOW_NS
            if mask.any():
                chunks[i].append((points[mask],times[mask]))
    if not raw.stats["complete"]:
        raise ValueError("RAW incompleto")

    app = ROOT / "build/mac-release/apps/atlas_photo_replay"
    with subprocess.Popen([app,directory,"--photo-returns"],stdin=subprocess.PIPE) as writer:
        for i, frame in enumerate(frames):
            emit(writer.stdin,frame,chunks[i],camera,poses,extrinsic,minimum)
        writer.stdin.write(struct.pack("<Q",0))
        writer.stdin.close()
        if writer.wait():
            raise RuntimeError("Error del exportador nativo")
    material = re.compile(r"^usemtl foto(\d+)$",re.MULTILINE)
    index = {}
    for obj in directory.glob("sector-*/sector.obj"):
        sector = int(obj.parent.name.split("-")[1])
        for revision,stamp in enumerate(material.findall(obj.read_text()),1):
            index[stamp] = {"sector":sector, "revision":revision}
    frames_meta = []
    R, t = extrinsic
    for frame in frames:
        _, phone, segment, center, orientation, record = frame
        stamp = str(phone)
        if stamp not in index:
            continue
        camera_center = center + orientation.apply(-R.T @ t)
        frames_meta.append({"seq":record["sequence"],"view":stamp,"segment":int(segment),
                            **index[stamp],"camera_position_m":camera_center.tolist()})
    # Replay frames carry world-space lidar poses on the wire; convert to optical centres
    # just as the physical publisher does for a calibrated camera.
    by_view = {f["view"]:f for f in frames_meta}
    for obj in directory.glob("sector-*/sector.obj"):
        lines = obj.read_text().splitlines()
        for i, line in enumerate(lines):
            if line.startswith("# atlas_view "):
                f = by_view[line.split()[2]]
                lines[i] = "# atlas_view " + f["view"] + " " + str(f["segment"]) + " " + " ".join(map(str,f["camera_position_m"]))
        obj.write_text("\n".join(lines)+"\n")
    # Save independent projection matrices for diagnostic reprojection, including the
    # original photos that the live motion selector skipped; they do not enter fusion.
    projections = {}
    for seq in range(begin,end+1):
        record = json.loads((camera/f"{seq:08}.json").read_text())
        phone = round(record["timestamp_s"]*1e9)
        stamp = phone + int(np.interp(phone,clock[0],clock[1]))
        centers, rotations, valid = poses.sample(np.array([stamp],dtype=np.int64))
        if not valid[0] or record["tracking_state"] != "normal":
            continue
        lidar_world = rotations[0].as_matrix().T
        cam_world = R @ lidar_world
        cam_t = t - cam_world @ centers[0]
        K = np.asarray(record["intrinsics_row_major"]).reshape(3,3)
        # Native iPhone image convention matches replay_photo_sectors.emit.
        projection = K @ np.diag([1.,-1.,-1.]) @ np.column_stack([cam_world,cam_t])
        projections[str(seq)] = projection.tolist()
    save(output/"proyecciones-originales.json",projections)
    save(output/"vistas.json",dict(session=session.name,raw_sha256=raw.sha256,raw_complete=raw.stats["complete"],
                                   calibration_verified=calibration.get("verified",False),
                                   clock_verified=False,source_range=[begin,end],selected=len(frames),frames=frames_meta))
    print(f"{len(frames_meta)} vistas del productor con RGB, pose y retornos",flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--start",type=int,default=6826)
    p.add_argument("--end",type=int,default=7041)
    a=p.parse_args()
    prepare(a.session,a.output,a.start,a.end)
