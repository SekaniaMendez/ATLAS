"""Run the optional object-specific LiDAR detail layer on an existing adaptive survey."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def run_detector(session, frames, output, cable_tiles=False):
    python = ROOT / "build/yolo-venv/bin/python"
    if not python.exists():
        raise FileNotFoundError("Falta el entorno de YOLO de ATLAS en build/yolo-venv.")
    flags = ["--cable-tiles"] if cable_tiles else []
    subprocess.run([str(python), "-m", "tools.fusion.detect_survey_objects", str(session), str(output),
                    *flags, "--frames", *(str(int(s)) for s in frames)], cwd=ROOT, check=True)
    return json.loads(output.read_text())


def proposals(session, ids, work, name, cable_tiles):
    report = run_detector(session, ids, work / f"{name}.json")
    if cable_tiles:
        wires = run_detector(session, ids, work / f"{name}-cables.json", cable_tiles=True)
        report["cable_tile_pass"] = {k: wires[k] for k in ("input_size", "threshold", "vocabulary", "context_prompts")}
        for frame, wire_frame in zip(report["frames"], wires["frames"], strict=True):
            if any(frame[key] != wire_frame[key] for key in ("seq", "width", "height")):
                raise ValueError("Las máscaras de cable y la foto general usan referencias diferentes.")
            for detection in wire_frame["detections"]:
                detection["source"] = "cable_tiles"
            frame["detections"].extend(wire_frame["detections"])
    return report


def screen(session, adaptive, work, output, frames, stride, cable_tiles=False):
    with np.load(adaptive / "registro-camaras.npz") as register:
        if str(register["session"]) != session.name:
            raise ValueError("Las poses no corresponden a la sesión.")
        valid = register["valid"].astype(bool)
        seq = register["seq"][valid]
        pos = register["M"][valid, :3, 3]
    order = np.argsort(seq)
    seq, pos = seq[order], pos[order]
    if not len(seq):
        raise ValueError("No hay fotografías registradas.")
    ids = sorted(set(frames)) if frames else sorted(set(map(int, np.r_[seq[::stride], seq[-1]])))
    if not set(ids).issubset(seq.tolist()):
        raise ValueError("Alguna foto solicitada carece de pose válida.")
    report = proposals(session, ids, work, "pasada-1", cable_tiles)
    # On a whole-route run, seek a second camera position on either side of each proposal.
    neighbors = set()
    if not frames and stride > 1:
        for frame in report["frames"]:
            if not frame["detections"]:
                continue
            i = int(np.searchsorted(seq, frame["seq"]))
            for direction in (-1, 1):
                for step in range(1, stride+1):
                    j = i + step*direction
                    if not 0 <= j < len(seq) or abs(seq[j]-seq[i]) > stride*2:
                        break
                    if np.linalg.norm(pos[j]-pos[i]) >= .18:
                        neighbors.add(int(seq[j]))
                        break
    extra = sorted(neighbors-set(ids))
    if extra:
        additional = proposals(session, extra, work, "pasada-2", cable_tiles)
        report["frames"].extend(additional["frames"])
        report["frames"].sort(key=lambda r:r["seq"])
    report["muestreo"] = {"fotos_con_pose": len(seq), "pasada_inicial": len(ids), "vistas_adicionales": len(extra),
                          "paso_fotos_validas": None if frames else stride}
    output.write_text(json.dumps(report, ensure_ascii=False, separators=(",", ":"), allow_nan=False))


def run(session, adaptive, output, frames, stride, confidence, cable_tiles=False):
    session, adaptive, output = session.resolve(), adaptive.resolve(), output.absolute()
    if os.path.lexists(output):
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".detalle-objetos-") as tmp:
        work = Path(tmp)
        stage = work / "entrega"
        stage.mkdir()
        detections = stage / "detecciones.json"
        regions = stage / "regiones.json"
        screen(session, adaptive, work, detections, frames, stride, cable_tiles)
        from . import adaptive_observations, semantic_regions
        selection = semantic_regions.build(session, adaptive, detections, regions, confidence)
        raw = work / "raw"
        if selection["regions"]:
            adaptive_observations.prepare(session, raw, regions=regions)
        from . import semantic_voxel_detail
        semantic_voxel_detail.build(regions, raw, stage / "capa-lidar")
        from tools.fusion.mesh_survey_detail import run as integrate_mesh
        integrate_mesh(adaptive / "recorrido.glb", stage / "capa-lidar", stage / "recorrido.glb")
        if os.path.lexists(output):
            raise FileExistsError(output)
        stage.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("adaptive", type=Path, help="Carpeta de la malla adaptativa con su registro de cámaras")
    parser.add_argument("output", type=Path, help="Directorio nuevo para las máscaras, las regiones y la capa de detalle")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--frames", nargs="+", type=int, help="Ensayo sobre estas fotos registradas")
    group.add_argument("--stride", type=int, default=20, help="Paso de la primera pasada en fotos con pose")
    parser.add_argument("--confidence", type=float, default=.20, help="Puntuación mínima en las vistas que confirman la región")
    parser.add_argument("--cable-tiles", action="store_true",
                        help="Añadir una búsqueda de cables y mazos mediante recortes solapados a resolución nativa")
    args = parser.parse_args()
    if args.stride < 1 or not 0 <= args.confidence <= 1:
        parser.error("Paso o confianza fuera de rango.")
    run(args.session, args.adaptive, args.output, args.frames, args.stride, args.confidence, args.cable_tiles)
