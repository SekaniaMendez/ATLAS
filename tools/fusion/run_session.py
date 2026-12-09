#!/usr/bin/env python3
"""Arranque conjunto de GNSS Z1, MID-360/SLAM y cámara de ATLAS Viewer.

Conserva mediciones originales. La adquisición simultánea no certifica relojes,
montaje ni georreferenciación. Ctrl+C cierra sólo los procesos de esta sesión.
"""
import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import json
import math
import os
import re
from pathlib import Path
import signal
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import uuid
from urllib.error import HTTPError, URLError

from device_control import DeviceControl, DeviceError
from closed_lid import check_amphetamine, closed_lid
from preflight import check_dependencies, check_local_network, check_probe_options, validate_camera_alignment
from capture_diagnostics import read_gnss_failure, read_lidar_failure, read_slam_failure
from local_network import wifi_addresses
from live_photo_server import OUTLET_MODEL, YOLO_PYTHON, PORT as PHOTO_VIEWER_PORT, capture_viewer
from rgb_preview import validate_preview, preview_arguments

ROOT = Path(__file__).resolve().parents[2]
IPHONE_RGB_CONFIG = ROOT / "config/fusion/iphone14pro-mid360-cajas-20261123.json"
sys.path.insert(0, str(ROOT / "tools" / "gnss"))
from record_z1 import Z1Client
from z1_protocol import parse_position


def announce(text):
    print(text, flush=True)


def write_json(path, value):
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    temporary.replace(path)


def save_shutdown_status(path, status):
    # A full drive must not interrupt sensor shutdown or camera recovery.
    try:
        write_json(path, status)
    except OSError as error:
        message = "No se pudo guardar session.json: " + str(error)
        if message not in status["errors"]:
            status["errors"].append(message)
            announce(message)
        if status["state"] in ("recorded", "cancelled"):
            status["state"] = "partial"


def safe_json(path):
    try:
        value = json.loads(Path(path).read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def mac_sleep_interval():
    """Last completed macOS sleep/wake pair, in Unix seconds. Optional telemetry."""
    if sys.platform != "darwin":
        return None
    try:
        result = subprocess.run(["/usr/sbin/sysctl", "-n", "kern.sleeptime", "kern.waketime"],
                                capture_output=True, timeout=0.5, check=True)
    except (OSError, subprocess.SubprocessError):
        return None
    times = []
    for line in result.stdout.splitlines():
        match = re.match(rb"^\{ sec = (\d{1,11}), usec = (\d{1,6}) \}", line)
        if not match:
            return None
        times.append(int(match[1]) + int(match[2]) / 1_000_000)
    if len(times) == 2 and 0 < times[0] < times[1]:
        return tuple(times)
    return None


def report_mac_sleep(status, acquisition_start, observed_at):
    if acquisition_start is None:
        return
    interval = mac_sleep_interval()
    if not interval:
        return
    slept, woke = interval
    overlap = woke - max(slept, acquisition_start)
    if overlap <= 0 or woke > observed_at:
        return
    events = status.setdefault("mac_system_sleeps", [])
    if events and slept <= events[-1]["sleep_unix_s"]:
        return
    events.append(dict(sleep_unix_s=slept, wake_unix_s=woke, acquisition_paused_s=round(overlap, 3)))
    warning = f"La Mac entró en reposo durante la captura. Pausa del sistema: {overlap:.1f} s."
    status["warnings"].append(warning)
    announce(warning)


def probe_command(paths, session, alignment=None, preview=None, automatic_recovery=True,
                  lidar_view="cable-front", lidar_min_range=.85,
                  structural_references=True, motion_compensation=True, lidar_view_scope="map",
                  live_loop_closure=True):
    result = [str(paths["probe"]), str(paths["config"]), "--slam", "--require-ui",
              "--record", str(session / "lidar/raw"), "--map", str(session / "lidar/mapa"),
              "--ply", str(session / "lidar/mediciones.ply"),
              "--trajectory", str(session / "lidar/trayectoria.csv"),
              "--session-report", str(session / "lidar/slam_session.txt")]
    result += ["--lidar-view", lidar_view, "--lidar-min-range", str(lidar_min_range)]
    result += ["--lidar-view-scope", lidar_view_scope]
    result.append("--live-loop-closure" if live_loop_closure and structural_references else "--no-live-loop-closure")
    if not automatic_recovery:
        result.append("--no-auto-recovery")
    if not structural_references:
        result.append("--no-structural-references")
    if not motion_compensation:
        result.append("--no-motion-compensation")
    if alignment:
        result += ["--camera-offset-ns", str(alignment["phone_to_lidar_offset_ns"]),
                   "--camera-uncertainty-ns", str(alignment["clock_uncertainty_ns"]),
                   "--camera-lidar-clock", alignment["lidar_clock"]]
    if preview:
        if alignment:
            raise RuntimeError("RGB provisional y fusión verificada son modos excluyentes")
        result += preview_arguments(preview, time.time())
        result += ["--rgb-preview-ply", str(session / "lidar/modelo_rgb_provisional.ply"),
                   "--rgb-archive", str(session / "lidar/rgb_archive.sqlite"),
                   "--rgb-preview-display-voxels", str(preview.get("maximum_display_voxels", 2_000_000))]
        if not preview.get("observed_rgb_only"):
            result += ["--rgb-full-ply", str(session / "lidar/modelo_completo_rgb.ply")]
    return result


def session_probe_command(paths, session, args, alignment, preview):
    command = probe_command(paths, session, alignment, preview,
                         automatic_recovery=not args.no_auto_recovery,
                         lidar_view=args.lidar_view, lidar_min_range=args.lidar_min_range,
                         structural_references=not args.no_structural_references,
                         motion_compensation=not args.no_motion_compensation,
                         lidar_view_scope=args.lidar_view_scope, live_loop_closure=args.live_loop_closure)
    if args.photo_sectors:
        command += ["--photo-sectors", str(session / "sectores-foto")]
        if getattr(args, "classify_live", False):
            command.append("--photo-returns")
    return command


PHONE_MAP_LIMIT = 8_000_000  # SavedRgbMap's per-file vertex limit.


def inspect_rgb_ply(path, only_colored, phone_output=None):
    """Stream validation; no point-count cap or full cloud allocation."""
    with path.open("r", encoding="ascii") as stream:
        header = []
        for _ in range(256):
            line = stream.readline(1024).strip()
            header.append(line)
            if line == "end_header":
                break
        else:
            raise ValueError("cabecera PLY incompleta")
        if header[:2] != ["ply", "format ascii 1.0"]:
            raise ValueError("formato PLY inesperado")
        vertices = [line for line in header if line.startswith("element vertex ")]
        count = int(vertices[0].split()[-1]) if len(vertices) == 1 else -1
        expected = ["property double x", "property double y", "property double z",
                    "property uchar reflectivity", "property uchar red", "property uchar green",
                    "property uchar blue", "property uchar has_color"]
        if count < 0 or [line for line in header if line.startswith("property ")] != expected:
            raise ValueError("campos o tamaño RGB inesperados")
        if phone_output is not None:
            phone_count = min(count, PHONE_MAP_LIMIT)
            phone_written = next_phone_vertex = 0
            phone_header = f"ply\nformat binary_little_endian 1.0\nelement vertex {phone_count}\n"
            phone_header += "".join(f"property float {axis}\n" for axis in ("x", "y", "z"))
            phone_header += "".join(f"property uchar {channel}\n" for channel in ("red", "green", "blue", "has_color"))
            phone_output.write((phone_header + "end_header\n").encode("ascii"))
        actual = colored = 0
        for line in stream:
            fields = line.split()
            if (len(fields) != 8 or not all(math.isfinite(float(x)) for x in fields[:3])
                    or not all(0 <= int(x) <= 255 for x in fields[3:7])
                    or fields[7] not in (("1",) if only_colored else ("0", "1"))):
                raise ValueError("vértice RGB incompleto o validez incorrecta")
            if actual >= count:
                raise ValueError("más vértices que los declarados")
            # Uniformly select vertices only when the complete export exceeds the viewer limit.
            if phone_output is not None and actual == next_phone_vertex:
                phone_output.write(struct.pack("<fffBBBB", *map(float, fields[:3]), *map(int, fields[4:])))
                phone_written += 1
                next_phone_vertex = phone_written * count // phone_count
            actual += 1
            colored += fields[7] == "1"
        if actual != count:
            raise ValueError("faltan vértices RGB")
        return dict(points=count, colored_points=colored, bytes=path.stat().st_size,
                    header_comments=[line[8:] for line in header if line.startswith("comment ")])


def summarize_rgb_export(session, preview, phone_map=None):
    """Validate each requested export and retain spatial provenance."""
    path = session / "lidar/modelo_rgb_provisional.ply"
    full = session / "lidar/modelo_completo_rgb.ply"
    metadata = dict(schema_version=2, state="missing", file=str(path),
                    color_status="provisional", only_colored_points=True,
                    clock_alignment_verified=False, spatial_calibration_verified=False,
                    affects_slam_geometry=False, georeferenced=False,
                    maximum_colored_voxels=None, calibration=preview,
                    archive_file=str(session / "lidar/rgb_archive.sqlite"))
    export_full = not preview.get("observed_rgb_only")
    if export_full:
        metadata["full_geometry_file"] = str(full)
    try:
        if phone_map is None:
            subset = inspect_rgb_ply(path, True)
        else:
            staging_path = phone_map.with_suffix(".partial")
            try:
                with staging_path.open("wb") as staging:
                    subset = inspect_rgb_ply(path, True, staging)
                if subset["points"]:
                    staging_path.replace(phone_map)
                    metadata["phone_file"] = str(phone_map)
                    metadata["phone_points"] = min(subset["points"], PHONE_MAP_LIMIT)
            finally:
                staging_path.unlink(missing_ok=True)
        if export_full:
            complete = inspect_rgb_ply(full, False)
            if complete["colored_points"] != subset["colored_points"]:
                raise ValueError("las dos exportaciones RGB no concuerdan")
            metadata["full_geometry"] = complete
        metadata.update(subset, state="saved" if subset["points"] else "no_colored_points")
    except (OSError, ValueError, OverflowError) as error:
        missing = not path.exists() or (export_full and not full.exists())
        metadata.update(state="missing" if missing else "invalid", error=str(error))
    write_json(path.with_suffix(".json"), metadata)
    return metadata


def photo_sector_progress(session):
    try:
        data = json.loads((session / "sectores-foto/status.json").read_text())
        if all(type(data.get(key)) is int and data[key] > 0 for key in ("sector", "views")):
            return data
    except (OSError, ValueError):
        pass
    return None


def read_lidar_progress(log):
    """Read only a bounded tail; SDK JSON and incomplete writes are not status."""
    try:
        with Path(log).open("rb") as stream:
            stream.seek(0, 2)
            start = max(0, stream.tell() - 65536)
            stream.seek(start)
            lines = stream.read().decode("utf-8", errors="replace").splitlines(keepends=True)
        if start and lines:
            lines = lines[1:]
        for line in reversed(lines):
            if not line.endswith("\n") or not line.startswith("[ATLAS SLAM] state="):
                continue
            # Consume quoted fields as one token; diagnostic text may itself
            # contain spaces, quotes or strings that look like other fields.
            fields = dict(re.findall(r'(?:^|\s)([a-z_]+)=("(?:\\.|[^"\\])*"|[^\s"]+)', line))
            state = fields.get("state")
            if state not in ("uninitialized", "initializing", "tracking", "lost"):
                continue
            keys = {"scans_processed": "scans", "scans_accepted": "accepted",
                    "scans_rejected": "rejected", "map_voxels": "voxels",
                    "colored_voxels": "rgb_preview_export_voxels"}
            values = {key: int(fields[source]) for key, source in keys.items()}
            if any(value < 0 for value in values.values()):
                continue
            reason = fields.get("recovery_reason", '""')
            if reason.startswith('"'):
                reason = json.loads(reason)
            recovery = {key: int(fields.get(key, "0")) for key in
                        ("recovery_successes", "recovery_attempts", "recovery_confirmations")}
            if any(value < 0 for value in recovery.values()):
                continue
            reference_message = fields.get("reference_message", '""')
            if reference_message.startswith('"'):
                reference_message = json.loads(reference_message)
            revisit_reason = fields.get("live_loop_last_reason", '""')
            if revisit_reason.startswith('"'):
                revisit_reason = json.loads(revisit_reason)
            return dict(state=state, rgb_sync=fields.get("rgb_sync", "disabled"),
                        map_capacity_pct=int(fields.get("map_capacity_pct", "0")),
                        reference_stage=int(fields.get("reference_stage", "5")),
                        reference_count=int(fields.get("reference_count", "0")),
                        reference_message=reference_message,
                        live_loop_closures=int(fields.get("live_loop_closures", "0")),
                        live_loop_partial_closures=int(fields.get("live_loop_partial_closures", "0")),
                        live_loop_attempts=int(fields.get("live_loop_attempts", "0")),
                        live_loop_last_reason=revisit_reason,
                        live_loop_last_reference_id=int(fields.get("live_loop_last_reference_id", "0")),
                        live_loop_last_reference_rank=int(fields.get("live_loop_last_reference_rank", "0")),
                        raw_only=fields.get("raw_only") == "1",
                        recovery_active=fields.get("recovery_active") == "1",
                        recovery_last_reason=reason,
                        queued_bytes=int(fields.get("queue_bytes", "0")), **recovery, **values)
    except (OSError, ValueError, KeyError):
        pass
    return None


def ensure_capture_running(session, children):
    exits = children.poll()
    if "lidar" in exits:
        reason = read_lidar_failure(session / "logs/lidar.log")
        if reason:
            raise RuntimeError("Captura detenida. Causa LiDAR: " + reason)
    for name, code in exits.items():
        if code is not None:
            if name == "gnss":
                reason = gnss_failure_reason(session)
                if reason:
                    raise RuntimeError("GNSS: " + reason)
            raise RuntimeError(f"{name} terminó antes de tiempo con código {code}.")


def recovery_detail(progress):
    """Explain the retained search result, not the wait between search attempts."""
    confirmations = progress.get("recovery_confirmations", 0)
    if confirmations:
        return f"coincidencia provisional · confirmaciones {min(confirmations, 3)}/3"
    reason = progress.get("recovery_last_reason", "").lower()
    if reason.startswith("stable_reference_budget_exceeded"):
        return "la referencia estable supera el límite disponible para recuperación"
    if reason.startswith(("insufficient_stable_reference", "no_stable_reference")):
        return "faltan superficies estables para localizarse en el mapa"
    if reason.startswith(("ambiguous_local_hypotheses", "refinement_changed_hypothesis")):
        return "geometría ambigua: varias posiciones parecen coincidir"
    if any(word in reason for word in ("degenerate", "unobservable", "ill-conditioned")):
        return "la geometría visible no permite determinar una posición fiable"
    if reason.startswith(("no_strict_local_alignment", "strict_refinement_rejected")):
        return "sin coincidencia fiable con el mapa; falta solapamiento o alineación"
    # A geometric rejection may say center=imu: that describes its orientation
    # hint, not missing IMU samples. Classify the rejection before its metadata.
    if "imu" in reason:
        return "esperando datos IMU continuos y válidos"
    if "registration" in reason or "estimated speed" in reason:
        return "el último barrido no pudo alinearse de forma fiable"
    if "insufficient" in reason and "points" in reason:
        return "faltan puntos útiles en el barrido actual"
    if "overflow" in reason or progress.get("queued_bytes", 0) >= 8 * 1024**2:
        return "esperando datos recientes tras el atraso de procesamiento"
    return "buscando una coincidencia verificable con el mapa"


def lidar_progress_message(progress, preview=False):
    if not progress:
        return "LiDAR: esperando estado; aún no se ha confirmado un mapa"
    count, colored = progress["map_voxels"], progress["colored_voxels"]
    state = progress["state"]
    if progress.get("raw_only"):
        return f"SLAM EN VIVO DETENIDO · {count} puntos conservados · se requiere revisar la captura"
    if state == "uninitialized":
        return "LiDAR: esperando datos · SLAM todavía sin iniciar"
    if state == "initializing":
        return "SLAM INICIALIZANDO: apoya el conjunto y mantenlo QUIETO; todavía no hagas los giros RGB"
    if state == "lost" and progress.get("recovery_last_reason", "").startswith("transient_registration_retry"):
        return f"REINTENTANDO ALINEACIÓN · {count} puntos conservados · esperando el siguiente barrido"
    if progress.get("recovery_active"):
        return (f"RECUPERANDO SEGUIMIENTO · {count} puntos conservados · {recovery_detail(progress)} · "
                "vuelve despacio a la última posición y orientación escaneadas y mantén el conjunto quieto; "
                "continúa la grabación")
    if state == "lost":
        return f"SLAM SIN SEGUIMIENTO · {count} puntos conservados; revisa el iPhone antes de continuar"
    result = f"SLAM activo · {count} puntos · {colored} con RGB guardados"
    if progress.get("map_capacity_pct", 0) >= 90:
        result += f" · capacidad del mapa al {progress['map_capacity_pct']} %, prepara el cierre de este tramo"
    if progress.get("queued_bytes", 0) >= 8 * 1024**2:
        return result + " · procesando atraso; prioridad LiDAR/IMU sobre color y visualización"
    if progress.get("live_loop_closures", 0):
        result += (f" · correcciones por revisita: {progress['live_loop_closures']}"
                   f" · última referencia: {progress['live_loop_last_reference_id']}")
        if progress.get("live_loop_last_reference_rank") in (1, 2):
            result += f" (corrección parcial {progress['live_loop_last_reference_rank']}/3)"
    if progress.get("reference_stage") in (1, 2) and progress.get("reference_message"):
        return result + " · " + progress["reference_message"]
    if progress.get("reference_count", 0):
        result += f" · {progress['reference_count']} referencias locales"
    if preview:
        sync = progress["rgb_sync"]
        if sync in ("waiting_motion", "reacquiring"):
            result += " · ahora haz giros suaves y variados con pausas durante 20–30 s para sincronizar RGB"
        elif sync == "synchronized":
            result += " · RGB sincronizado"
        elif sync == "stale":
            result += " · color nuevo en pausa; mueve suavemente el conjunto para renovar la sincronización"
    return result


def viewer_wifi_addresses(network):
    bridge = network.get("wifi_bridge")
    if bridge:
        return [{"interface": bridge["interface"], "address": bridge["host_ip"], "link_local": False}]
    return [item for item in wifi_addresses(network.get("viewer_addresses", []))
            if item["address"] != network.get("host_ip")]


def announce_wireless_viewer(network):
    announce("Visor inalámbrico: abre ATLAS → Mapa en el iPhone/iPad; no se requiere USB ni Xcode.")
    announce("Conecta el visor a la misma red Wi-Fi que la Mac.")
    addresses = viewer_wifi_addresses(network)
    network["wireless_viewer_addresses"] = addresses
    if addresses:
        for item in addresses:
            announce(f"IP de la Mac para ATLAS → Mapa → Ajustes: {item['address']} · Wi-Fi {item['interface']} · puerto 47777")
    else:
        announce("No se detectó una IPv4 Wi-Fi activa. Conecta la Mac a la red del iPhone y usa Bonjour o la IP Wi-Fi indicada en Ajustes de Red.")
    announce("Permite Red local en ATLAS. El mapa y las mediciones se guardan en la Mac; la cámara no se inicia desde este modo.")


def photo_viewer(session, status, network, viewer_host, weights=None):
    wireless = [item["address"] for item in viewer_wifi_addresses(network)]
    # Bind the Wi-Fi interface where possible. The sensor normally has its own Ethernet network.
    bind = wireless[0] if len(wireless) == 1 and viewer_host in (None, wireless[0]) else "0.0.0.0"
    advertised = list(dict.fromkeys(([viewer_host] if viewer_host else []) + wireless))

    def started(info):
        status["photo_sectors"]["mobile_viewer"] = info
        if not info["available"]:
            message = f"Visor fotográfico sin conexión en el puerto {PHOTO_VIEWER_PORT}: {info['error']}"
            status["warnings"].append(message)
            announce(message)
        elif info["urls"]:
            announce("Malla fotográfica en iPhone/iPad · abre en Safari " + " o ".join(info["urls"]))
        else:
            announce(f"Malla en Safari · usa la IP de la Mac en la red del iPhone o iPad y el puerto {PHOTO_VIEWER_PORT}.")

    return capture_viewer(session / "sectores-foto", status["session_id"], bind, advertised, started, weights=weights)


def gnss_command(paths, session, args):
    return [sys.executable, str(paths["gnss_script"]), "--host", args.gnss_host,
            "--port", str(args.gnss_port), "--timeout", str(args.gnss_timeout),
            "--interval", str(args.gnss_interval), "--seconds", "0",
            "--output", str(session / "gnss")]


class Children:
    """Every owned child has its own process group; no port/PID-wide kill."""
    def __init__(self):
        self.processes = {}
        self.logs = []
        self.stop_requested = False
        self.handlers = {}
        self.signaled = set()

    def __enter__(self):
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            self.handlers[sig] = signal.signal(sig, self.request_stop)
        return self

    def request_stop(self, *_):
        self.stop_requested = True

    def start(self, name, command, root, log):
        if self.stop_requested:
            raise InterruptedError("Inicio cancelado.")
        stream = Path(log).open("x")
        self.logs.append(stream)
        child = subprocess.Popen(command, cwd=root, stdout=stream, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        self.processes[name] = child
        return child

    def poll(self):
        return {name: child.poll() for name, child in self.processes.items()}

    def signal_stop(self):
        for child in self.processes.values():
            if child.poll() is None and child.pid not in self.signaled:
                try:
                    os.killpg(child.pid, signal.SIGINT)
                    self.signaled.add(child.pid)
                except ProcessLookupError:
                    pass

    def stop(self, timeout=60):
        self.signal_stop()
        deadline = time.monotonic() + timeout
        while any(child.poll() is None for child in self.processes.values()) and time.monotonic() < deadline:
            time.sleep(0.1)
        # Do not destroy captures by escalating to SIGKILL. Report incomplete
        # shutdown with the exact owned PIDs; never touch another ATLAS session.
        return self.poll()

    def __exit__(self, *_):
        for sig, handler in self.handlers.items():
            signal.signal(sig, handler)
        for stream in self.logs:
            stream.close()


def gnss_failure_reason(session):
    return (safe_json(session / "gnss/session.json").get("fatal_error")
            or read_gnss_failure(session / "logs/gnss.log"))


def wait_gnss(session, children, timeout=30):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if children.stop_requested:
            raise InterruptedError("Inicio interrumpido.")
        metadata = safe_json(session / "gnss/session.json")
        if metadata.get("unique_epochs", 0) > 0:
            return metadata
        if children.processes["gnss"].poll() is not None:
            reason = gnss_failure_reason(session)
            if reason:
                raise RuntimeError("GNSS: " + reason)
            raise RuntimeError("El Z1 no inició el registro. Revisa logs/gnss.log y la conexión Wi-Fi.")
        time.sleep(0.2)
    raise RuntimeError("El Z1 no entregó posiciones en 30 s. Revisa red, alimentación y logs/gnss.log.")


def wait_camera(device, session_id, request, children, states, timeout=45, stopping=False, session_dir=None):
    deadline = time.monotonic() + timeout
    detail = "sin respuesta"
    while time.monotonic() < deadline:
        if children.stop_requested and not stopping:
            raise InterruptedError("Inicio de cámara interrumpido.")
        if session_dir is not None and not stopping:
            ensure_capture_running(session_dir, children)
        try:
            status = device.status(session_id, request["command_id"])
            if status:
                detail = status.get("state", "desconocido")
                if detail in states:
                    return status
                if detail in ("failed", "rejected"):
                    raise RuntimeError("Cámara: " + str(status.get("error") or detail))
        except DeviceError as error:
            detail = str(error)
        time.sleep(0.5)
    raise RuntimeError("ATLAS Viewer no confirmó la cámara: " + detail +
                       ". Abre la app actualizada, desbloquea el teléfono y permite Cámara si lo pide.")


def summarize_gnss(session, previous, now):
    metadata = safe_json(session / "gnss/session.json")
    epochs = metadata.get("unique_epochs", 0)
    if epochs > previous[0]:
        previous = (epochs, now)
    stale = now - previous[1] > 10
    return metadata, previous, stale


def validate_georeference_config(path):
    if not path.is_file():
        raise RuntimeError("No existe el archivo de calibración GNSS.")
    interpreter = ROOT / "build/calibration-venv/bin/python"
    if not interpreter.is_file():
        raise RuntimeError("Falta build/calibration-venv; consulta tools/calibration/README.md.")
    result = subprocess.run([str(interpreter), str(ROOT / "tools/gnss/georeference.py"),
                             "--check-calibration", str(path.resolve())],
                            capture_output=True, text=True, timeout=30)
    if result.returncode:
        detail = (result.stderr or result.stdout).strip()[-1800:]
        raise RuntimeError("Calibración GNSS incompleta o inválida: " + detail)


def postprocess(args, session, status):
    if args.georeference_config:
        interpreter = ROOT / "build/calibration-venv/bin/python"
        if not interpreter.exists():
            raise RuntimeError("Falta build/calibration-venv; consulta tools/calibration/README.md.")
        command = [str(interpreter), str(ROOT / "tools/gnss/georeference.py"),
                   "--fixes", str(session / "gnss/fixes.csv"),
                   "--trajectory", str(session / "lidar/trayectoria.csv"),
                   "--cloud", str(session / "lidar/mediciones.ply"),
                   "--calibration", str(args.georeference_config.resolve()),
                   "--output", str(session / "georeference")]
        with (session / "logs/georeference.log").open("x") as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
        status["georeference_exit"] = result.returncode
        report = safe_json(session / "georeference/georeference.json")
        outputs = ("cloud_enu.ply", "trajectory_enu.csv", "control_points.csv", "control_points_enu.csv")
        status["georeferenced_lidar"] = (result.returncode == 0
            and report.get("status") == "georeferenced"
            and report.get("georeferenced_lidar") is True
            and all((session / "georeference" / name).is_file()
                    and (session / "georeference" / name).stat().st_size > 0 for name in outputs))
        if not status["georeferenced_lidar"]:
            raise RuntimeError("El ajuste GNSS no pasó la validación; se conservan los originales. "
                               "Consulta logs/georeference.log.")


def finish_photo_route(session, status):
    target = session / 'malla-fotografica'
    if status['camera']['state'] != 'copied' or not (session/'lidar/mediciones.ply').is_file():
        status['photo_route'] = {'state': 'missing_inputs', 'directory': str(target)}
        announce("No se pudo iniciar la comprobación fotográfica. Se necesitan el mapa y los originales copiados.")
        return
    status['photo_route'] = {'state': 'processing', 'directory': str(target)}
    write_json(session/'session.json', status)
    announce("Comprobando la malla fotográfica con otras vistas del recorrido…")
    try:
        subprocess.run([sys.executable, ROOT/'tools/fusion/create_photo_route.py', session, target], check=True)
        summary = json.loads((target/'comprobacion/resumen.json').read_text())
        status['photo_route'].update(state='verified', applied=summary['aplicados'])
        announce(f"Malla y comparación fotográfica guardadas en {target}")
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError, KeyboardInterrupt) as exc:
        status['photo_route'].update(state='unfinished', error=str(exc))
        status['state'] = 'partial'
        status['errors'].append(f"La comprobación fotográfica quedó pendiente. Puede repetirse con createPhotoRoute.sh y la sesión {session}.")
        announce(status['errors'][-1])


def run_session(args, paths, network, alignment, device, preview=None):
    session_id = str(uuid.uuid4())
    if args.output:
        session = args.output.resolve()
        session.mkdir(parents=True, exist_ok=False)
    else:
        parent = ROOT / "output/fusion"
        parent.mkdir(parents=True, exist_ok=True)
        session = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=parent))
    (session / "lidar").mkdir()
    (session / "logs").mkdir()
    status = dict(schema_version=1, session_id=session_id, state="starting",
                  started_utc=datetime.now(timezone.utc).isoformat(), network=network,
                  commands={}, children={}, errors=[], warnings=[], georeferenced_lidar=False,
                  gnss_applied_to_slam=False, camera_clock_alignment=alignment,
                  automatic_tracking_recovery=not args.no_auto_recovery,
                  rgb_fusion_state="awaiting_verified_camera_profile" if alignment else "pending_measured_clock_alignment",
                  lidar_height_m=args.lidar_height_m,
                  height_note="User-supplied distance to ground; does not replace the 3D antenna lever arm.",
                  requested_gnss=not args.without_gnss, requested_camera=not args.without_camera,
                  camera={"state": "disabled" if args.without_camera else "not_started"},
                  raw_sources_preserved=True)
    if preview:
        status["rgb_preview"] = preview
        status["rgb_preview_state"] = "requested_display_only_unverified"
        status["rgb_export"] = {"state": "requested", "file": str(session / "lidar/modelo_rgb_provisional.ply")}
    status_path = session / "session.json"
    write_json(status_path, status)
    announce(f"\nATLAS · Sesión conjunta: {session}")
    announce("Mantén el conjunto quieto hasta ver Seguimiento activo en el iPhone.")
    if args.photo_sectors:
        announce("Sectores fotográficos en vivo en sectores-foto/. Camina alrededor del objeto y mantenlo visible desde ambos lados.")
        status["photo_sectors"] = {"directory": str(session / "sectores-foto"), "sector": 0, "views": 0}
    stream_only = args.stream_only
    announce("Ctrl+C cierra la captura. Espera a que terminen las transferencias.")
    if args.without_gnss:
        announce("Captura local sin GNSS.")
    else:
        announce("GNSS: observaciones de control. El ajuste exige montaje y relojes calibrados.")
    if preview:
        announce("RGB provisional: color para el visor y una copia PLY; la geometría mantiene su tratamiento habitual.")
        announce("Se guardará una copia RGB aparte: lidar/modelo_rgb_provisional.ply.")
        if preview.get("continuous_time_sync"):
            announce("Sincronización continua: después de inicializar SLAM, realiza giros suaves y variados con pausas durante 20–30 s.")
            announce("No hay corte a los 15 min. Si falta alineación fiable, se pausa el color nuevo; se conserva el mapa.")
            announce("El iPhone mostrará sólo puntos con color de cámara. El RAW y el mapa geométrico se guardan en la Mac.")
        else:
            announce("Modo de reloj fijo: el color caduca a los 15 min de la medición; el SLAM continúa.")
    elif device and not alignment:
        announce("RGB: se graba y transmite; aplicación al mapa pendiente de calibración y sincronización.")
    camera_requested = False
    lidar_started = None
    weights = args.modelo_tomas if args.classify_live else None
    mobile_viewer = photo_viewer(session, status, network, args.viewer_host, weights) if args.photo_sectors else nullcontext()
    with Children() as children, mobile_viewer:
        def start_camera():
            nonlocal camera_requested
            device.launch()
            # Set before transfer: even an ambiguous copy timeout must cause
            # a matching stop attempt, without touching manual recordings.
            camera_requested = True
            request = (device.send(session_id, "start", args.viewer_host,
                                   rgb_preview_profile_id=preview["profile_id"], stream_only=stream_only)
                       if preview else device.send(session_id, "start", args.viewer_host))
            status["camera"] = {"state": "pending", "device": device.device, "request": request}
            write_json(status_path, status)
            ack = wait_camera(device, session_id, request, children, {"recording"}, session_dir=session)
            if preview and ack.get("rgb_preview_profile_id") != preview["profile_id"]:
                raise RuntimeError("La app no confirmó el perfil RGB solicitado; actualiza ATLAS Viewer antes de repetir.")
            if preview:
                status["camera"]["confirmed_rgb_profile_id"] = ack["rgb_preview_profile_id"]
                if preview.get("observed_rgb_only") and ack.get("observed_rgb_only") is not True:
                    raise RuntimeError("ATLAS Viewer no confirmó la vista de sólo puntos con RGB. Actualiza la app y repite.")
            if stream_only and ack.get("stream_only") is not True:
                raise RuntimeError("ATLAS Viewer no confirmó la transmisión sin grabar. Actualiza la app.")
            status["camera"]["ack"] = ack
            status["camera"]["state"] = "recording"
            announce("Cámara 1× transmitiendo RGB en vivo." if stream_only else "Cámara 1× grabando · guarda JPEG y poses en el iPhone.")
        try:
            if not args.without_gnss:
                command = gnss_command(paths, session, args)
                status["commands"]["gnss"] = command
                children.start("gnss", command, ROOT, session / "logs/gnss.log")
                metadata = wait_gnss(session, children)
                announce(f"GNSS recibiendo · {metadata['unique_epochs']} épocas (la recepción no certifica RTK FIX).")
            if preview and device:
                # Select and acknowledge the pinned profile BEFORE opening the
                # LiDAR stream: an already-running camera must never submit its
                # old profile as the first frame of the new preview session.
                start_camera()
            command = session_probe_command(paths, session, args, alignment, preview)
            if alignment and time.time() >= alignment["valid_until_unix_s"]:
                raise RuntimeError("La alineación RGB caducó durante el arranque.")
            status["commands"]["lidar"] = command
            children.start("lidar", command, ROOT, session / "logs/lidar.log")
            lidar_started = time.time()
            # A short early-exit check catches SDK bind/configuration failures.
            time.sleep(0.5)
            ensure_capture_running(session, children)
            if device and not preview:
                start_camera()
            status["state"] = "capturing"
            status["capturing_started_utc"] = datetime.now(timezone.utc).isoformat()
            status["children"] = {name: child.pid for name, child in children.processes.items()}
            write_json(status_path, status)
            start = time.monotonic()
            deadline = start + args.seconds if args.seconds else math.inf
            next_report = start
            previous_gnss = (0, start)
            last_camera_good = start
            frame_counter = "transmitted_frames" if stream_only else "keyframes"
            last_camera_frames = status["camera"].get("ack", {}).get(frame_counter, 0)
            last_revisit_reason = ""
            while not children.stop_requested and time.monotonic() < deadline:
                now = time.monotonic()
                ensure_capture_running(session, children)
                if alignment and time.time() >= alignment["valid_until_unix_s"]:
                    raise RuntimeError("Caducó la alineación temporal RGB; se cierra la sesión para no aplicar tiempos obsoletos.")
                if (preview and not preview.get("continuous_time_sync") and time.time() >= preview["valid_until_unix_s"]
                        and status.get("rgb_preview_state") != "expired"):
                    status["rgb_preview_state"] = "expired"
                    announce("RGB provisional caducado; continúa el SLAM. Los colores ya obtenidos se conservarán en la copia RGB.")
                    write_json(status_path, status)
                if now >= next_report:
                    report_mac_sleep(status, lidar_started, time.time())
                    progress = read_lidar_progress(session / "logs/lidar.log")
                    if progress:
                        status["lidar_progress"] = progress
                        reason = progress["live_loop_last_reason"]
                        if reason and reason != last_revisit_reason:
                            announce("Revisita estructural · " + reason)
                        last_revisit_reason = reason
                    parts = [f"Captura {int(now-start)} s", lidar_progress_message(progress, bool(preview))]
                    if args.photo_sectors:
                        latest = photo_sector_progress(session)
                        if latest:
                            status["photo_sectors"].update(latest)
                            parts.append(f"sector fotográfico {latest['sector']} · {latest['views']} vistas")
                        else:
                            parts.append("esperando superficies con foto y LiDAR sincronizados")
                    # Reserve space for final exports and the JPEG copy. This is
                    # a minimum, not a prediction of storage for a given area.
                    free = shutil.disk_usage(session).free
                    archive = session / "lidar/rgb_archive.sqlite"
                    archive_bytes = sum(p.stat().st_size for p in session.glob("lidar/rgb_archive.sqlite*") if p.is_file())
                    reserve = 2 * 1024**3 + archive_bytes * 4 + (0 if stream_only else last_camera_frames * 1_500_000)
                    status["storage"] = dict(mac_free_bytes=free, reserved_bytes=reserve,
                                             rgb_archive_bytes=archive_bytes)
                    if free < reserve:
                        raise RuntimeError("Espacio insuficiente para seguir y finalizar los archivos; se cierra y conserva esta sesión.")
                    if not args.without_gnss:
                        meta, previous_gnss, stale = summarize_gnss(session, previous_gnss, now)
                        parts.append(f"GNSS {meta.get('unique_epochs', 0)} épocas" + (" · SIN DATOS RECIENTES" if stale else ""))
                        status["gnss_progress"] = {"unique_epochs": meta.get("unique_epochs", 0), "stale": stale,
                                                   "errors": meta.get("errors", 0)}
                        if stale and now - previous_gnss[1] > 30:
                            raise RuntimeError("El GNSS dejó de entregar épocas nuevas durante más de 30 s.")
                    if device:
                        try:
                            ack = device.status(session_id)
                            if ack and ack.get("state") == "recording":
                                if ack.get(frame_counter, 0) > last_camera_frames:
                                    last_camera_good = now
                                    last_camera_frames = ack[frame_counter]
                                status["camera"]["ack"] = ack
                                phone_free = ack.get("free_disk_bytes")
                                if not stream_only and type(phone_free) is int and phone_free < 1024**3:
                                    raise RuntimeError("Queda menos de 1 GiB en el iPhone; se cierra para conservar las imágenes.")
                                parts.append(f"cámara {last_camera_frames} imágenes " + ("enviadas" if stream_only else "guardadas"))
                            elif ack and ack.get("state") in ("failed", "rejected", "complete"):
                                raise RuntimeError("La grabación de cámara terminó: " + str(ack.get("error") or ack["state"]))
                        except DeviceError:
                            parts.append("cámara: esperando confirmación")
                        if now - last_camera_good > 30:
                            raise RuntimeError("La cámara no responde; mantén el iPhone desbloqueado con ATLAS en primer plano.")
                    announce(" · ".join(parts))
                    write_json(status_path, status)
                    next_report = now + 5
                time.sleep(0.2)
        except InterruptedError:
            status["warnings"].append("Inicio cancelado por el usuario.")
        except (OSError, ValueError, RuntimeError) as error:
            status["errors"].append(str(error))
            announce("ATLAS: " + str(error))
        finally:
            status["state"] = "stopping"
            # One signal per child: a second SIGINT could interrupt final writes.
            children.signal_stop()
            report_mac_sleep(status, lidar_started, time.time())
            save_shutdown_status(status_path, status)
            announce("Cerrando las capturas de esta sesión…")
            stop_request = None
            if camera_requested:
                try:
                    stop_request = device.send(session_id, "stop")
                except (OSError, ValueError, RuntimeError) as error:
                    status["errors"].append("No se pudo solicitar el cierre de cámara: " + str(error))
                    status["camera"]["state"] = "stop_unconfirmed" if stream_only else "needs_recovery"
            exits = children.stop()
            status["exit_codes"] = exits
            if args.photo_sectors:
                latest = photo_sector_progress(session)
                if latest:
                    status["photo_sectors"].update(latest)
                else:
                    status["warnings"].append("La captura terminó sin sectores fotográficos publicados.")
            final_progress = read_lidar_progress(session / "logs/lidar.log")
            if final_progress:
                status["lidar_progress"] = final_progress
                if final_progress.get("recovery_successes", 0):
                    status["warnings"].append(
                        "El seguimiento se recuperó durante esta captura; la trayectoria conserva segmentos separados y no reconstruye los intervalos perdidos.")
                if final_progress["scans_accepted"] == 0:
                    warning = ("No se generó un mapa SLAM. Se conservaron los datos crudos del LiDAR; "
                               "en el próximo inicio apoya el conjunto y espera Seguimiento activo antes de moverlo.")
                    status["warnings"].append(warning)
                    announce(warning)
            for name, code in exits.items():
                if code is None:
                    status["errors"].append(f"{name} no confirmó cierre; PID {children.processes[name].pid}. No se forzó su terminación.")
                if name == "lidar":
                    reason = read_lidar_failure(session / "logs/lidar.log") or read_slam_failure(session / "lidar/slam_session.txt")
                    if reason:
                        message = "Captura detenida. Causa LiDAR: " + reason
                        if message not in status["errors"]:
                            status["errors"].append(message)
                        continue
                if name == "gnss":
                    reason = gnss_failure_reason(session)
                    if reason:
                        message = "GNSS: " + reason
                        if message not in status["errors"]:
                            status["errors"].append(message)
                        continue
                if code:
                    message = f"{name} terminó con código {code}."
                    if not any(error.startswith(f"{name} terminó") for error in status["errors"]):
                        status["errors"].append(message)
            if preview and "lidar" in exits and exits["lidar"] is not None:
                try:
                    phone_map = None
                    if device and preview.get("observed_rgb_only"):
                        stamp = datetime.fromisoformat(status["started_utc"]).strftime("%Y%m%d-%H%M%SZ")
                        phone_map = session / "lidar" / f"Mapa-{stamp}-{session_id}.ply"
                    export = summarize_rgb_export(session, preview, phone_map)
                except OSError as error:
                    export = dict(state="report_error", error=str(error))
                    status["errors"].append("No se pudo guardar el informe de la copia RGB: " + str(error))
                status["rgb_export"] = export
                if export["state"] == "saved":
                    announce(f"Copia RGB provisional guardada: {export['colored_points']} puntos con color.")
                elif export["state"] == "no_colored_points":
                    status["warnings"].append("La copia RGB no contiene puntos coloreados; revisar cámara, perfil y sincronización.")
                    announce(status["warnings"][-1])
                elif exits["lidar"] == 0 and export["state"] != "report_error":
                    status["errors"].append("No se pudo validar la copia RGB provisional: " + export["error"])
            if stop_request:
                try:
                    ack = wait_camera(device, session_id, stop_request, children, {"complete"}, stopping=True)
                    status["camera"]["ack"] = ack
                    if (ack.get("recording_directory") is None and ack.get("keyframes") == 0
                            and ack.get("pose_samples") == 0 and "capturing_started_utc" not in status):
                        status["camera"]["state"] = "cancelled_before_recording"
                    elif stream_only:
                        if ack.get("stream_only") is not True or ack.get("recording_directory") is not None:
                            raise DeviceError("El iPhone no confirmó el cierre en modo de transmisión.")
                        status["camera"]["state"] = "streamed"
                    else:
                        status["camera"]["state"] = "copying"
                        save_shutdown_status(status_path, status)
                        announce("Copiando imágenes y poses del iPhone a esta sesión…")
                        summary = device.copy_capture(ack, session / "camera", session_id)
                        status["camera"].update(state="copied", summary=summary)
                except (OSError, ValueError, RuntimeError) as error:
                    status["camera"]["state"] = "stop_unconfirmed" if stream_only else "needs_recovery"
                    status["errors"].append(str(error))
                    announce("Cámara: " + str(error))
            export = status.get("rgb_export", {})
            if export.get("phone_file") and export.get("state") == "saved":
                try:
                    path = Path(export["phone_file"])
                    device.deliver_map(path)
                    status["iphone_map"] = dict(state="delivered", file=path.name, points=export["phone_points"])
                    announce(f"Mapa RGB en el iPhone: {export['phone_points']} puntos de {export['colored_points']}.")
                except (OSError, RuntimeError) as error:
                    status["iphone_map"] = dict(state="transfer_failed", source=export["phone_file"])
                    status["errors"].append(f"La copia al iPhone falló. Mapa disponible en {export['phone_file']}: {error}")
            if not args.without_gnss:
                status["gnss_summary"] = safe_json(session / "gnss/session.json")
            status["finished_utc"] = datetime.now(timezone.utc).isoformat()
            status["state"] = ("partial" if status["errors"] else "recorded"
                               if "capturing_started_utc" in status else "cancelled")
            save_shutdown_status(status_path, status)
    if status["state"] == "recorded" and args.georeference_config:
        try:
            announce("Ajustando la nube con los puntos de control GNSS…")
            postprocess(args, session, status)
        except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
            status["errors"].append(str(error) or "Ajuste interrumpido.")
            status["state"] = "partial"
            announce("ATLAS: " + status["errors"][-1])
        write_json(status_path, status)
    if args.photo_sectors and status['state'] != 'cancelled':
        finish_photo_route(session, status)
        write_json(status_path, status)
    announce(f"Datos conservados: {session}\nEstado: {status['state']}")
    for error in status["errors"]:
        announce("Error: " + error)
    return 2 if status["errors"] else 130 if status["state"] == "cancelled" else 0


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check", action="store_true", help="Comprobar red, Z1 y dispositivo sin iniciar grabaciones.")
    modes.add_argument("--dry-run", action="store_true", help="Mostrar el plan sin consultar sensores, lanzar apps o crear capturas.")
    parser.add_argument("--tapa-cerrada", dest="tapa_cerrada", action="store_true",
                        help="Mantener la Mac despierta con Amphetamine hasta que termine la copia.")
    parser.add_argument("--tapa-abierta", dest="tapa_cerrada", action="store_false",
                        help="Capturar sin gestionar Amphetamine.")
    parser.set_defaults(tapa_cerrada=False)
    parser.add_argument("--seconds", type=float, default=0, help="Duración tras arrancar los sensores; 0 hasta Ctrl+C.")
    parser.add_argument("--output", type=Path, help="Carpeta NUEVA para todos los datos.")
    parser.add_argument("--gnss-host", default="192.168.10.12")
    parser.add_argument("--gnss-port", type=int, default=80)
    parser.add_argument("--gnss-timeout", type=float, default=4)
    parser.add_argument("--gnss-interval", type=float, default=1)
    parser.add_argument("--device", help="UDID del iPhone/iPad; por defecto el único iPhone disponible.")
    parser.add_argument("--viewer-host", help="Dirección de la Mac para el visor. Sin ella se usa Bonjour.")
    parser.add_argument("--lidar-height-m", type=float, help="Altura medida del origen LiDAR sobre el suelo, en metros.")
    parser.add_argument("--camera-alignment", type=Path, help="Alineación temporal RGB verificada y vigente; nunca una propuesta sin validar.")
    parser.add_argument("--sectores-foto", dest="photo_sectors", action="store_true",
                        help="Crear sectores en vivo, verlos en Safari, copiar los JPEG y verificar la malla al terminar.")
    parser.add_argument("--clasificar-en-vivo", dest="classify_live", action="store_true",
                        help="Mostrar tomas, tableros y cobertura LiDAR en el visor. Activa --sectores-foto.")
    parser.add_argument("--modelo-tomas", type=Path, default=OUTLET_MODEL, help="Checkpoint de tomas segmentadas.")
    parser.add_argument("--save-camera-originals", action="store_true",
                        help="Guardar también fotos JPEG y poses en el iPhone y copiarlas a la Mac al terminar.")
    parser.add_argument("--rgb-preview", action="store_true", help="Mostrar RGB provisional y guardar una copia coloreada aparte, sin afectar el filtro.")
    parser.add_argument("--iphone-rgb", action="store_true", help="Usar el perfil del montaje iPhone 14 Pro + MID-360, mostrar y exportar sólo RGB observado (predeterminado en startFusion.sh).")
    parser.add_argument("--without-rgb-preview", action="store_true", help="Grabar cámara y LiDAR para calibración sin aplicar el perfil de color.")
    parser.add_argument("--rgb-preview-config", type=Path, help="Perfil provisional existente; su transformación se conserva y el reloj se mide de nuevo durante esta sesión.")
    parser.add_argument("--rgb-fixed-sync", action="store_true", help="Modo antiguo: reutilizar medición con caducidad de 15 min. Por defecto se sincroniza continuamente.")
    parser.add_argument("--rgb-display-voxels", type=int, default=2_000_000, help="Presupuesto de color en RAM para el visor; el archivo en disco no tiene este límite.")
    parser.add_argument("--georeference-config", type=Path, help="Montaje, reloj y referencias GNSS medidos; ajusta la nube al terminar.")
    gnss = parser.add_mutually_exclusive_group()
    gnss.add_argument("--without-gnss", action="store_true", help="Capturar sin GNSS.")
    gnss.add_argument("--with-gnss", action="store_true", help="Exigir el receptor Z1 antes de iniciar la captura.")
    parser.add_argument("--no-auto-recovery", action="store_true", help="Desactivar la recuperación local de seguimiento contra el mismo mapa.")
    parser.add_argument("--lidar-wifi-bridge", action="store_true",
                        help="Recibir el MID-360 por el puente Ethernet a Wi-Fi de la Raspberry Pi.")
    parser.add_argument("--live-loop-closure", dest="live_loop_closure", action="store_true", default=True,
                        help="Corregir la pose en vivo al reobservar una referencia estructural verificada (predeterminado).")
    parser.add_argument("--no-live-loop-closure", dest="live_loop_closure", action="store_false",
                        help="Desactivar las correcciones por revisita. La guía sigue guardando referencias.")
    parser.add_argument("--lidar-view", choices=("cable-front", "logo-front", "all"), default="cable-front",
                        help="Máscara en ejes nativos: cable-front conserva el semiespacio hacia el cable (-X). RAW conserva 360 grados.")
    parser.add_argument("--lidar-view-scope", choices=("map", "all"), default="map",
                        help="map: recorta cobertura visible/exportada y conserva 360° para seguimiento; all: excluye también del seguimiento (puede perder observabilidad).")
    parser.add_argument("--lidar-min-range", type=float, default=.85,
                        help="Distancia mínima de puntos usados en SLAM, en metros (0.1 a 5); por defecto 0.85.")
    parser.add_argument("--no-structural-references", action="store_true", help="Desactivar la guía, la toma de referencias y las correcciones por revisita.")
    parser.add_argument("--no-motion-compensation", action="store_true", help="Comparación: usar traslación a velocidad constante en el barrido.")
    parser.add_argument("--without-camera", "--wireless-viewer", dest="without_camera", action="store_true",
                        help="Visor por Wi-Fi/hotspot, sin USB ni control de cámara. Abre ATLAS → Mapa en el teléfono.")
    args = parser.parse_args(argv)
    if args.without_rgb_preview and (args.rgb_preview or args.rgb_preview_config or args.rgb_fixed_sync):
        parser.error("--without-rgb-preview es incompatible con las opciones de RGB provisional.")
    if args.iphone_rgb and not (args.without_camera or args.camera_alignment or args.without_rgb_preview):
        args.rgb_preview = True
        args.rgb_preview_config = args.rgb_preview_config or IPHONE_RGB_CONFIG
    if args.classify_live:
        args.photo_sectors = True
        needed = [YOLO_PYTHON, args.modelo_tomas, ROOT/"build/yolo-assets/yoloe-11s-seg.pt",
                  ROOT/"build/yolo-assets/mobileclip_blt.ts"]
        for path in needed:
            if not path.is_file():
                parser.error(f"--clasificar-en-vivo requiere {path}")
    if args.photo_sectors:
        if args.without_camera or not args.rgb_preview or args.camera_alignment:
            parser.error("--sectores-foto requiere la cámara con RGB provisional del montaje.")
        args.save_camera_originals = True
    if args.save_camera_originals and args.without_camera:
        parser.error("--save-camera-originals requiere cámara.")
    args.stream_only = args.iphone_rgb and args.rgb_preview and not args.save_camera_originals
    args.auto_gnss = (args.iphone_rgb and args.rgb_preview and not args.without_gnss and not args.with_gnss
                      and not args.georeference_config and args.gnss_host == "192.168.10.12" and args.gnss_port == 80)
    if not math.isfinite(args.lidar_min_range) or not .1 <= args.lidar_min_range <= 5:
        parser.error("--lidar-min-range debe estar entre 0.1 y 5 metros.")
    if not math.isfinite(args.seconds) or not 0 <= args.seconds <= 86400:
        parser.error("--seconds debe estar entre 0 y 86400.")
    if not math.isfinite(args.gnss_interval) or not 1 <= args.gnss_interval <= 60:
        parser.error("--gnss-interval debe estar entre 1 y 60 segundos.")
    if args.lidar_height_m is not None and (not math.isfinite(args.lidar_height_m) or not 0 < args.lidar_height_m <= 10):
        parser.error("--lidar-height-m debe ser una medida positiva de hasta 10 m.")
    if args.without_gnss and args.georeference_config:
        parser.error("La georreferenciación necesita GNSS.")
    if args.without_camera and args.camera_alignment:
        parser.error("La alineación RGB requiere cámara.")
    if args.rgb_preview != bool(args.rgb_preview_config):
        parser.error("--rgb-preview requiere --rgb-preview-config y viceversa.")
    if args.rgb_preview and (args.without_camera or args.camera_alignment):
        parser.error("RGB provisional requiere cámara y excluye --camera-alignment.")
    if args.rgb_fixed_sync and not args.rgb_preview:
        parser.error("--rgb-fixed-sync requiere --rgb-preview.")
    if not 1000 <= args.rgb_display_voxels <= 5_000_000:
        parser.error("--rgb-display-voxels debe estar entre 1000 y 5000000.")
    return args


def main(argv=None):
    args = arguments(argv)
    try:
        paths = check_dependencies(ROOT)
        if args.photo_sectors:
            check_probe_options(paths["probe"], ROOT, require_photo_sectors=True, require_photo_returns=args.classify_live)
        # Constructor validates network parameters without contacting the Z1.
        client = Z1Client(args.gnss_host, args.gnss_port, args.gnss_timeout)
        alignment = validate_camera_alignment(args.camera_alignment, time.time())
        preview = validate_preview(args.rgb_preview_config, time.time(), continuous=not args.rgb_fixed_sync)
        if preview:
            preview["maximum_display_voxels"] = args.rgb_display_voxels
            if args.iphone_rgb:
                preview["observed_rgb_only"] = True
        if args.output and args.output.exists():
            raise RuntimeError("La carpeta de salida ya existe; elige una nueva.")
        if args.georeference_config:
            validate_georeference_config(args.georeference_config)
        if args.dry_run:
            destination = args.output or Path("output/fusion/NUEVA_SESION")
            announce(json.dumps({"lidar": session_probe_command(paths, destination, args, alignment, preview),
                                 "lidar_transport": "wifi_bridge" if args.lidar_wifi_bridge else "ethernet",
                                 "gnss": None if args.without_gnss else gnss_command(paths, destination, args),
                                 "gnss_policy": "if_available" if args.auto_gnss else "off" if args.without_gnss else "required",
                                 "camera": "disabled" if args.without_camera else "live RGB + PLY to iPhone" if args.stream_only else "private app control + JPEG/poses copy",
                                 "viewer_host": args.viewer_host or ("Wi-Fi de la Mac o Bonjour" if preview else "Bonjour"),
                                 "rgb_profile": preview["profile_id"] if preview else None,
                                 "modo_tapa": "cerrada · Amphetamine" if args.tapa_cerrada else "abierta",
                                 "lidar_height_m": args.lidar_height_m,
                                 "georeference": str(args.georeference_config) if args.georeference_config else "pending calibration",
                                 "gnss_applied_to_slam": False}, indent=2))
            return 0
        network = check_local_network(paths["config"], wifi_bridge=args.lidar_wifi_bridge)
        lidar_link = network["wifi_bridge" if args.lidar_wifi_bridge else "ethernet"]
        transport = "Puente Wi-Fi" if args.lidar_wifi_bridge else "Ethernet"
        announce(f"{transport} verificado: {lidar_link['service']} ({lidar_link['interface']}) · "
                 f"{lidar_link['host_ip']} → MID-360 {lidar_link['lidar_ip']} responde · puertos libres")
        if args.without_camera:
            announce_wireless_viewer(network)
        if preview and not args.viewer_host:
            addresses = [item["address"] for item in viewer_wifi_addresses(network)]
            if len(addresses) == 1:
                args.viewer_host = addresses[0]
        if preview:
            announce(f"Visor RGB del iPhone · {args.viewer_host or 'Bonjour'} · {preview['profile_id']}")
        device = None
        if not args.without_camera:
            device = DeviceControl(args.device)
            device.discover()
            if preview and device.device != preview["device"]:
                raise RuntimeError("RGB provisional: el dispositivo no es el de la medición temporal.")
        if args.auto_gnss or (args.check and not args.without_gnss):
            try:
                info, _ = client.read("device")
                if info.get("Device") != "Z1":
                    raise RuntimeError("El equipo en la dirección GNSS respondió, pero no se identifica como Z1.")
            except HTTPError:
                raise
            except (URLError, ConnectionError, TimeoutError) as error:
                if not args.auto_gnss:
                    raise
                args.without_gnss = True
                network["gnss_unavailable"] = str(error)
                announce(f"Z1 sin conexión en {args.gnss_host} ({error}). El montaje RGB funciona sin GNSS.")
        if args.check:
            if args.tapa_cerrada:
                check_amphetamine()
            announce("IP y puertos LiDAR disponibles. Dispositivo de cámara: " + (device.device if device else "desactivado explícitamente"))
            if not args.without_gnss:
                receiver_status, _ = client.read("status")
                position, _ = client.read("position")
                fix = parse_position(position)
                announce(f"GNSS {receiver_status.get('WorkMode', '?')} · {fix.get('position_type', '?')} · calidad usable={fix.get('quality_usable', False)}")
            announce("Comprobación terminada; no se inició ninguna captura ni se modificó el receptor.")
            return 0
        with closed_lid(announce) if args.tapa_cerrada else nullcontext():
            return run_session(args, paths, network, alignment, device, preview)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"ATLAS: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
