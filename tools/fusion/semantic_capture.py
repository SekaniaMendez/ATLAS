"""Start the local classifier for a joint ATLAS camera/LiDAR capture."""
from contextlib import contextmanager
from importlib.util import find_spec
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "build/yolo-assets"
WEIGHTS = ASSETS / "yoloe-11s-seg.pt"


def publish_status(folder, state, message, **details):
    record = dict(schema=1, state=state, message=message, **details)
    temporary = folder / "status.tmp"
    temporary.write_text(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
    temporary.replace(folder / "status.json")


def guide_unavailable_reason(enabled, weights=WEIGHTS):
    """Check local assets without loading the network or contacting sensors."""
    if not enabled:
        return "Se necesita la cámara RGB con alineación temporal y espacial."
    if not weights.is_file() or not (ASSETS / "mobileclip_blt.ts").is_file():
        return "Faltan pesos locales. Ejecuta tools/fusion/setup_survey_yolo.sh."
    if any(find_spec(name) is None for name in ("ultralytics", "clip", "cv2", "torch", "numpy")):
        return "Faltan dependencias YOLO en el Python de captura."
    return None


@contextmanager
def semantic_capture(session, enabled, weights=WEIGHTS, outlet_weights=None):
    folder = Path(session) / "semantic"
    folder.mkdir()
    reason = guide_unavailable_reason(enabled, weights)
    if reason:
        print("[ATLAS YOLO] Filtro y guía inactivos. " + reason, flush=True)
        publish_status(folder, "unavailable", reason)
        yield None
        return
    publish_status(folder, "starting", "Cargando el modelo local.")
    env = dict(os.environ, YOLO_AUTOINSTALL="false", YOLO_OFFLINE="true",
               YOLO_CONFIG_DIR=str(ROOT / "build/yolo-config"), MPLCONFIGDIR=str(ROOT / "build/yolo-config"))
    command = [sys.executable, str(Path(__file__).with_name("semantic_worker.py")),
               str(folder.resolve()), str(weights.resolve())]
    if outlet_weights is not None:
        command.append(str(outlet_weights.resolve()))
        print("[ATLAS YOLO] Segunda inferencia para tomas eléctricas activada.", flush=True)
    proc = subprocess.Popen(command, env=env, start_new_session=True)
    try:
        yield folder
    finally:
        # The probe has already drained the last submitted observation.
        (folder / "stop").touch()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        status = json.loads((folder / "status.json").read_text())
        errors = [p.read_text().strip() for p in (folder/"error.txt", folder/"filter-error.txt") if p.is_file()]
        if proc.returncode or errors:
            reason = "; ".join(errors) or f"El clasificador terminó con código {proc.returncode}."
            print("[ATLAS YOLO] Filtrado parcial. " + reason, flush=True)
            status.update(state="partial", message=reason)
            (folder / "status.json").write_text(json.dumps(status, ensure_ascii=False) + "\n")
        for name in ("request.bin", "response.bin", "request.tmp", "response.tmp", "stop"):
            (folder / name).unlink(missing_ok=True)
