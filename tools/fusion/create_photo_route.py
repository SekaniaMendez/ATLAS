"""Reconstruct a complete ATLAS route from a saved SLAM map and original photographs."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

if __package__:
    from .verify_photo_route import verify
else:
    from verify_photo_route import verify

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools/fusion"


def run(session, output, details, excluded, object_detail=False):
    # The target may be a broken symlink or an empty directory reserved for other work.
    if os.path.lexists(output):
        raise FileExistsError(f"El destino ya existe: {output}")
    session = session.resolve(strict=True)
    if details:
        details = details.resolve(strict=True)
    calibration = ROOT / "build/calibration-venv/bin/python"
    structure = ROOT / "build/structure-venv/bin/python"
    for interpreter in (calibration, structure):
        if not os.access(interpreter, os.X_OK):
            raise FileNotFoundError(f"Se requiere el entorno de ATLAS en {interpreter}")
    # Retain the caller's thread settings, defaulting to a single BLAS thread per worker.
    env = os.environ.copy()
    for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        env.setdefault(name, "1")
    excluded_args = ["--exclude-frames", *map(str, sorted(set(excluded)))] if excluded else []
    output = output.absolute()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".atlas-recorrido-") as temp:
        stage = Path(temp) / "ruta"
        stage.mkdir()
        subprocess.run([calibration, TOOLS / "register_route_cameras.py", session, "registro-camaras.npz",
                        *excluded_args], cwd=stage, env=env, check=True)
        subprocess.run([structure, TOOLS / "continuous_route_mesh.py", session, "superficies",
                        "--camera-poses", "registro-camaras.npz", "--geometry-cache", "superficie-lidar.npz", *excluded_args],
                       cwd=stage, env=env, check=True)
        pack = [calibration, TOOLS / "pack_refined_route.py", "superficies", "recorrido.glb",
                "--obj-zip", "recorrido-OBJ.zip"]
        if details:
            items = json.loads(details.read_text())
            if any("cylinder" in entry for entry in items):
                # Keep both geometry generation and the final publication atomic.
                primary = Path(temp) / "superficies-primarias"
                (stage / "superficies").rename(primary)
                subprocess.run([structure, TOOLS / "clean_occluded_route_textures.py", session,
                                primary, stage / "registro-camaras.npz", details, stage / "superficies"],
                               cwd=stage, env=env, check=True)
            pack.extend(["--details", details])
        subprocess.run(pack, cwd=stage, env=env, check=True)
        verified = Path(temp)/"verificada"
        verify(session, stage, verified)
        for filename in ("recorrido.glb", "recorrido-OBJ.zip", "comprobacion"):
            (verified/filename).replace(stage/filename)
        if object_detail:
            subprocess.run([structure, "-m", "tools.refinement.refine_survey_objects",
                            session, stage, stage / "detalle-objetos", "--cable-tiles"],
                           cwd=ROOT, env=env, check=True)
        if os.path.lexists(output):
            raise FileExistsError(f"El destino apareció durante el procesamiento: {output}")
        stage.rename(output)
    print(f"Recorrido publicado en {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(prog="./createPhotoRoute.sh",
                                     description="Crea una malla fotográfica métrica de una sesión guardada.")
    parser.add_argument("session", metavar="SESION", type=Path, help="Carpeta de una sesión de captura ATLAS.")
    parser.add_argument("output", metavar="DESTINO_NUEVO", type=Path,
                        help="Se publicará al terminar con registro, sectores, GLB y ZIP OBJ/MTL/texturas.")
    parser.add_argument("--details", metavar="JSON", type=Path,
                        help="Detalles medidos opcionales. Sus rutas se resuelven desde el directorio del JSON.")
    parser.add_argument("--exclude-frames", metavar="ID", nargs="+", type=int, default=[],
                        help="Fotos de control que se excluyen como anclas del registro y fuentes de textura.")
    parser.add_argument("--detalle-objetos", action="store_true",
                        help="Evaluar detalle selectivo hasta 1,25 mm en objetos eléctricos y topográficos.")
    args = parser.parse_args()
    try:
        run(args.session, args.output, args.details, args.exclude_frames, args.detalle_objetos)
    except (OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    main()
