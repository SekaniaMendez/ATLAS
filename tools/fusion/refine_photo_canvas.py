"""Refine a verified ATLAS photo route using its recorded LiDAR observations."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np


ROOT = Path(__file__).resolve().parents[2]


def file_hash(path):
    with path.open("rb") as src:
        return hashlib.file_digest(src, "sha256").hexdigest()


def publish_measurements(session, base_route, register, work, output):
    """Keep the accepted regions and their scale visible alongside the exported mesh."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.collections import LineCollection

    source = base_route / "recorrido.glb"
    summary = json.loads((work / "raw/resumen.json").read_text())
    summary.update({"ruta_base": base_route.name, "sesion_captura": session.name,
                    "glb_base_sha256": file_hash(source), "glb_resultado_sha256": file_hash(output / "recorrido.glb")})
    (output / "procedencia.json").write_text(json.dumps(summary, indent=2) + "\n")
    for name in ("metricas.json", "centros.npz"):
        shutil.copyfile(work / name, output / name)
    shutil.copyfile(register, output / "registro-camaras.npz")
    with np.load(work / "base.npz") as base:
        points = base["p"]
    with np.load(work / "centros.npz") as refined:
        centers, widths = refined["xyz"], refined["cell_m"]
    track = np.genfromtxt(session / "lidar/trayectoria.csv", delimiter=",", names=True)
    xy = np.column_stack((track["x_m"], track["y_m"]))
    valid = (np.diff(track["timestamp_ns"]) <= 250_000_000) & (np.diff(track["segment_id"]) == 0)
    legs = np.stack((xy[:-1][valid], xy[1:][valid]), axis=1)
    fig, ax = plt.subplots(figsize=(8.8, 6.5), layout="constrained")
    ax.set_aspect("equal")
    # One mark per occupied cell is sufficient for the overview; its scale is in metres.
    _, base_rows = np.unique(np.floor(points[:, :2] / .08).astype(np.int32), axis=0, return_index=True)
    ax.scatter(*points[base_rows, :2].T, s=1.5, color="#bac4c1", linewidths=0, label="Malla de referencia")
    ax.add_collection(LineCollection(legs, linewidths=1.3, colors="#233f54", label="Trayectoria del sensor"))
    for width, color, side in zip(sorted(set(widths), reverse=True), ("#c26a17", "#6f1983"), (16, 10)):
        subset = centers[np.isclose(widths, width)]
        if len(subset):
            ax.scatter(*subset[:, :2].T, s=side, color=color, linewidths=0,
                       label=f"Celdas de {width*100:g} cm".replace(".", ","))
    ax.set(xlabel="X del levantamiento (m)", ylabel="Y del levantamiento (m)", title="Zonas refinadas sobre el recorrido")
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.12), ncol=2, frameon=False)
    ax.grid(alpha=.16)
    fig.savefig(output / "mapa-detalle.png", dpi=135)
    plt.close(fig)


def run(session, base_route, output, register, label, object_detail=False):
    session, base_route, output = session.resolve(), base_route.resolve(), output.resolve()
    report = base_route / "comprobacion/resumen.json"
    source = base_route / "recorrido.glb"
    register = (register or base_route / "registro-camaras.npz").resolve(strict=True)
    # Camera registration is required before processing a potentially long survey.
    with np.load(register) as poses:
        valid_session = str(poses["session"]) == session.name
    if not valid_session or json.loads(report.read_text()).get("sesion") != session.name:
        raise ValueError("Las poses, la comprobación fotográfica y el levantamiento deben corresponder.")
    if not source.is_file():
        raise FileNotFoundError(source)
    if os.path.lexists(output):
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".lienzo-") as tmp:
        work = Path(tmp)
        delivery = work / "entrega"
        delivery.mkdir()
        camera_file = work / "registro-camaras.npz"
        shutil.copyfile(register, camera_file)
        env = os.environ.copy()
        env.setdefault("MPLCONFIGDIR", str(work / "matplotlib"))
        def invoke(module, *arguments):
            subprocess.run([sys.executable, "-m", module, *map(str, arguments)], env=env, cwd=ROOT, check=True)

        invoke("tools.fusion.export_adaptive_route", "prepare", source, work / "base.npz")
        invoke("tools.refinement.adaptive_observations", session, work / "raw")
        invoke("tools.refinement.adaptive_route_surface", work / "base.npz", work / "raw", work)
        invoke("tools.fusion.export_adaptive_route", "export", source, work / "geometria.npz", delivery / "recorrido.glb")
        invoke("tools.fusion.compare_adaptive_views", session, camera_file, report, source, delivery / "recorrido.glb",
               work / "centros.npz", delivery, "--label", label or session.name)
        publish_measurements(session, base_route, register, work, delivery)
        if object_detail:
            invoke("tools.refinement.refine_survey_objects", session, delivery, delivery / "detalle-objetos",
                   "--cable-tiles")
        if os.path.lexists(output):
            raise FileExistsError(output)
        delivery.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Compara una ruta fotográfica verificada con el refinamiento local del lienzo.")
    parser.add_argument("session", type=Path, help="Sesión con retornos LiDAR originales y cámara")
    parser.add_argument("base", type=Path, help="Carpeta con recorrido.glb y comprobacion/resumen.json")
    parser.add_argument("destino", type=Path, help="Directorio nuevo para la malla, las vistas y sus medidas")
    parser.add_argument("--registro", type=Path, help="Archivo de poses cuando está separado de la malla base")
    parser.add_argument("--nombre", help="Nombre del recorrido para los títulos de las vistas")
    parser.add_argument("--detalle-objetos", action="store_true",
                        help="Detectar objetos eléctricos y topográficos y evaluar la subdivisión local hasta 1,25 mm")
    args = parser.parse_args()
    run(args.session, args.base, args.destino, args.registro, args.nombre, args.detalle_objetos)
