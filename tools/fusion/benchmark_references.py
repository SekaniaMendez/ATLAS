"""Mide la latencia del detector YOLOE con y sin SLAM simultáneo a velocidad 1×.

Cada ronda usa las mismas fotos. Se excluyen la carga, la decodificación JPEG,
la cola de inferencia y la asociación de máscaras con puntos 3D. El replay
independiente permite medir la competencia por CPU. La prueba no evalúa la
precisión de las etiquetas ni la sincronización de cámara y LiDAR.
"""
import argparse
from contextlib import redirect_stdout
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np

if __package__:
    from .semantic_capture import ROOT, WEIGHTS, guide_unavailable_reason
    from .semantic_worker import load_detector
else:
    from semantic_capture import ROOT, WEIGHTS, guide_unavailable_reason
    from semantic_worker import load_detector


MODES = ("solo", "voxel", "ikd")


def load_frames(camera, count):
    files = sorted(camera.glob("*.jpg"))
    if not 0 < count <= len(files):
        raise ValueError(f"Se solicitaron {count} imágenes, hay {len(files)} JPEG en {camera}.")
    frames = {}
    for index in np.linspace(0, len(files) - 1, count, dtype=int):
        path = files[index]
        image = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
        if image is None:
            raise ValueError(f"No se pudo leer {path}.")
        height, width = image.shape[:2]
        scale = min(1., 640 / width, 480 / height)
        if scale < 1:
            size = (max(1, round(width * scale)), max(1, round(height * scale)))
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        frames[path.name] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    return frames


def measure(detector, frames):
    digest = hashlib.sha256()
    elapsed = []
    detections = 0
    for image in frames.values():
        start = time.perf_counter_ns()
        result = detector(image)
        elapsed.append((time.perf_counter_ns() - start) / 1e6)
        detections += len(result)
        digest.update(len(result).to_bytes(4, "little"))
        for label, confidence, mask in result:
            digest.update(f"{label} {confidence!r}\n".encode())
            digest.update(mask.tobytes())
    return dict(times_ms=elapsed, detections=detections, predictions_sha256=digest.hexdigest())


def validated_scans(output, mode):
    statuses = re.findall(r"\[ATLAS SLAM\] state=(\w+) scans=\d+ accepted=(\d+)", output)
    if (not statuses or statuses[-1][0] != "tracking" or not int(statuses[-1][1])
            or f"[ATLAS REPLAY] search_backend={mode} " not in output):
        raise RuntimeError(f"Replay {mode} sin seguimiento válido.\n{output[-2200:]}")
    return int(statuses[-1][1])


def trial(detector, frames, mode, replay, raw, seconds):
    if mode == "solo":
        return measure(detector, frames)
    command = [str(replay), "replay", str(raw), "--slam", "--speed", "1",
               "--duration", str(seconds), "--search-backend", mode,
               "--live-loop-closure", "--lidar-view", "cable-front", "--lidar-view-scope", "map"]
    # Status messages can fill a pipe during inference. A file also lets us
    # check that tracking actually started before timing the detector.
    with tempfile.TemporaryDirectory() as temp:
        path = Path(temp) / "replay.log"
        with path.open("w") as log, subprocess.Popen(command, stdout=log, stderr=log) as process:
            try:
                deadline = time.monotonic() + seconds
                while "[ATLAS SLAM] state=tracking " not in path.read_text():
                    if process.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError(f"Replay {mode} sin seguimiento. Amplía --seconds o "
                                           f"prueba otro --raw.\n{path.read_text()[-2200:]}")
                    time.sleep(.05)
                result = measure(detector, frames)
                if process.poll() is not None:
                    raise RuntimeError(f"Replay {mode} terminó antes de la medición. "
                                       "Amplía --seconds o reduce --frames.")
                if process.wait(timeout=seconds + 10):
                    raise RuntimeError(f"Error en replay {mode}.\n{path.read_text()[-2200:]}")
                result["accepted_scans"] = validated_scans(path.read_text(), mode)
                return result
            finally:
                if process.poll() is None:
                    process.kill()


def summarize(trials):
    summary = {}
    for mode in MODES:
        runs = [run for run in trials if run["mode"] == mode]
        ms = np.concatenate([run["times_ms"] for run in runs])
        mean = float(ms.mean())
        summary[mode] = dict(frames=len(ms), mean_ms=mean, p50_ms=float(np.median(ms)),
                             p95_ms=float(np.percentile(ms, 95)), fps=1000 / mean,
                             round_means_ms=[float(np.mean(run["times_ms"])) for run in runs])
    for result in summary.values():
        result["mean_vs_solo_pct"] = (result["mean_ms"] / summary["solo"]["mean_ms"] - 1) * 100
    summary["ikd_vs_voxel_pct"] = (summary["ikd"]["mean_ms"] / summary["voxel"]["mean_ms"] - 1) * 100
    summary["same_predictions"] = len({run["predictions_sha256"] for run in trials}) == 1
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="Sesión de fusión con camera/ y lidar/raw/.")
    parser.add_argument("--raw", type=Path, help="Directorio RAW alternativo para la carga de SLAM.")
    parser.add_argument("--replay", type=Path, default=ROOT / "build/mac-release/apps/atlas_capture")
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    parser.add_argument("--frames", type=int, default=64)
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--seconds", type=int, default=8,
                        help="Duración del replay. Debe cubrir el inicio del SLAM y la inferencia.")
    args = parser.parse_args()
    raw = args.raw or args.session / "lidar/raw"
    if args.rounds < 1 or args.seconds < 1:
        parser.error("Se requieren rondas y duración positivas.")
    if not (raw / "events.atlas").is_file() or not args.replay.is_file():
        parser.error("Falta la grabación RAW o el ejecutable atlas_capture.")
    reason = guide_unavailable_reason(True, args.weights)
    if reason:
        parser.error(reason)
    config = ROOT / "build/bench-neural"
    config.mkdir(parents=True, exist_ok=True)
    os.environ.update(YOLO_AUTOINSTALL="false", YOLO_OFFLINE="true",
                      YOLO_CONFIG_DIR=str(config), MPLCONFIGDIR=str(config))
    frames = load_frames(args.session / "camera", args.frames)
    trials = []
    with redirect_stdout(sys.stderr):
        detector = load_detector(args.weights)
        for _ in range(3):
            detector(next(iter(frames.values())))
        # Rotate the order so every mode occupies every slot once in three rounds.
        for index in range(args.rounds):
            offset = index % len(MODES)
            for mode in MODES[offset:] + MODES[:offset]:
                result = trial(detector, frames, mode, args.replay, raw, args.seconds)
                trials.append(dict(round=index + 1, mode=mode, **result))
                print(f"{index + 1}/{args.rounds} {mode}: {np.mean(result['times_ms']):.2f} ms")
    report = dict(scope="YOLOE inference only, independent real-time LiDAR replay",
                  weights=args.weights.name, session=args.session.name, raw=str(raw), frames=list(frames),
                  replay_seconds=args.seconds, summary=summarize(trials), trials=trials)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
