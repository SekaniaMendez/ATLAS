"""Compare two ATLAS search backends on the same RAW, without wall-clock pacing."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import statistics
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def trial(executable, raw, mode, directory, seconds):
    directory.mkdir()
    report = directory / "slam_session.txt"
    trajectory = directory / "trayectoria.csv"
    cloud = directory / "mediciones.ply"
    command = [str(executable), "replay", str(raw), "--speed", "0", "--slam",
               "--search-backend", mode, "--session-report", str(report),
               "--trajectory", str(trajectory), "--ply", str(cloud)]
    if seconds is not None:
        command += ["--duration", str(seconds)]
    run = subprocess.run(command, capture_output=True, text=True)
    timing = re.search(rf"\[ATLAS REPLAY\] search_backend={mode} elapsed_s=(\S+)", run.stdout)
    if run.returncode or not timing or not cloud.is_file():
        raise RuntimeError(f"Replay incompleto para {mode}.\n{run.stdout[-1400:]}\n{run.stderr}")
    metrics = dict(line.split("=", 1) for line in report.read_text().splitlines() if "=" in line)
    if metrics.get("registration_search_backend") != mode or metrics["fatal_error"] != "0":
        raise RuntimeError(f"Informe de replay inválido para {mode}.")
    result = {k: int(metrics[k]) for k in ("scans_accepted", "scans_rejected",
                                           "matching_kd_index_bytes", "output_map_voxels")}
    for path in (trajectory, cloud):
        with path.open("rb") as stream:
            result[f"{path.suffix[1:]}_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
    return dict(mode=mode, seconds=float(timing.group(1)), **result)


def benchmark(executable, raw, output, rounds=3, seconds=None):
    if rounds < 1:
        raise ValueError("Se necesita al menos una ronda.")
    output.mkdir(parents=True, exist_ok=False)
    records = []
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        for i in range(rounds):
            for mode in (("voxel", "ikd") if i % 2 == 0 else ("ikd", "voxel")):
                path = output / mode if not i else Path(tmp) / f"{mode}-{i}"
                records.append(trial(executable, raw, mode, path, seconds))
    medians = {mode: statistics.median(t["seconds"] for t in records if t["mode"] == mode)
               for mode in ("voxel", "ikd")}
    return dict(raw=str(raw), limit_s=seconds, rounds=rounds, median_seconds=medians,
                ikd_vs_voxel_pct=100 * (medians["ikd"] / medians["voxel"] - 1),
                same_cloud=len({t["ply_sha256"] for t in records}) == 1,
                same_trajectory=len({t["csv_sha256"] for t in records}) == 1,
                trials=records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path, help="Carpeta nueva para los dos resultados y el informe")
    parser.add_argument("--executable", type=Path, default=ROOT / "build/mac-release/apps/atlas_capture")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--seconds", type=float)
    args = parser.parse_args()
    result = benchmark(**vars(args))
    data = json.dumps(result, indent=2, allow_nan=False)
    (args.output / "benchmark.json").write_text(data + "\n")
    print(data)
