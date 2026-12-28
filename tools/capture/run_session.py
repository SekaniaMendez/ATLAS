#!/usr/bin/env python3
"""Capture and index a MID-360 session for offline processing."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import uuid

from capture_diagnostics import lidar_failure_line, read_slam_failure
from laz_export import check_laz_dependencies
from session_manifest import finalize_cloud, prepare_cloud_path, save_configs, write_manifest


def announce(message):
    print(message, flush=True)


def write_status(path, status):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(status, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def exit_status(code):
    return code if code >= 0 else 128 - code


class InterruptRelay:
    """The terminal signals this runner; each child owns a separate process group."""

    def __init__(self):
        self.child = None
        self.forwarded = False
        self.cancel_before_start = False
        self.previous = {}
        self.lidar_failure = None

    def __enter__(self):
        signals = [signal.SIGINT, signal.SIGTERM]
        if hasattr(signal, "SIGHUP"):
            signals.append(signal.SIGHUP)
        for sig in signals:
            self.previous[sig] = signal.signal(sig, self.interrupt)
        return self

    def __exit__(self, *_):
        for sig, handler in self.previous.items():
            signal.signal(sig, handler)

    def interrupt(self, _signal, _frame):
        if self.child is None:
            self.cancel_before_start = True
            return
        if self.forwarded:
            os.write(2, b"ATLAS: esperando el cierre del proceso; se conserva la captura.\n")
            return
        self.forwarded = True
        # The probe installs SIGINT, but not SIGTERM. Both request its clean stop.
        if self.child.poll() is None:
            try:
                os.killpg(self.child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def run(self, command, cwd):
        if self.cancel_before_start:
            raise InterruptedError("Sesión interrumpida antes de iniciar el siguiente proceso")
        self.forwarded = False
        self.child = subprocess.Popen(command, cwd=cwd, start_new_session=True,
                                      stderr=subprocess.PIPE)
        # A signal can arrive between the preflight check and Popen returning.
        if self.cancel_before_start:
            self.cancel_before_start = False
            self.interrupt(signal.SIGINT, None)
        try:
            with self.child.stderr:
                for line in self.child.stderr:
                    if self.lidar_failure is None:
                        self.lidar_failure = lidar_failure_line(line.decode("utf-8", errors="replace"))
                    sys.stderr.buffer.write(line)
                    sys.stderr.buffer.flush()
            return exit_status(self.child.wait())
        finally:
            self.child = None


def checked_paths(root):
    paths = {
        "probe": root / "build/mac-release/apps/atlas_livox_probe",
        "config": root / "config/livox/mid360.json",
    }
    for name, path in paths.items():
        if not path.is_file() or (name == "probe" and not os.access(path, os.X_OK)):
            raise RuntimeError(f"Falta {name}: {path}")
    return paths


def run_session(root, keep_source=False, live_loop_closure=True):
    root = Path(root).resolve()
    check_laz_dependencies()
    paths = checked_paths(root)
    output_root = root / "output"
    output_root.mkdir(exist_ok=True)
    session = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=output_root))
    source = session / "mediciones.ply"
    trajectory = session / "trayectoria.csv"
    metadata = session / "slam_session.txt"
    status_path = session / "session.json"
    command = [str(paths["probe"]), str(paths["config"]), "--slam",
               "--record", str(session / "raw"),
               "--ply", str(source), "--trajectory", str(trajectory),
               "--session-report", str(metadata)]
    command.append("--live-loop-closure" if live_loop_closure else "--no-live-loop-closure")
    if keep_source:
        command += ["--map", str(session / "mapa")]
    status = {"schema_version": 1, "session_id": str(uuid.uuid4()),
              "started_utc": datetime.now(timezone.utc).isoformat(), "state": "capturing", "keep_source": keep_source,
              "capture_command": command, "source_ply": str(source),
              "raw_directory": str(session / "raw"), "raw_sources_preserved": True,
              "source_deleted": False, "probe_exit": None}
    destination = prepare_cloud_path(session, status["session_id"])
    save_configs(session, livox=paths["config"])
    write_status(status_path, status)
    write_manifest(session, status)
    announce(f"\nSesión: {session}")
    announce(f"Destino LAZ: {destination}")
    announce("Mantén el MID-360 quieto hasta ver state=tracking.")
    announce("Ctrl+C cierra la captura y guarda la sesión.")
    with InterruptRelay() as relay:
        try:
            status["probe_exit"] = relay.run(command, root)
            cause = relay.lidar_failure or read_slam_failure(metadata)
            if status["probe_exit"] or cause:
                raise RuntimeError(cause or f"El proceso LiDAR terminó con código {status['probe_exit']}.")
            if not metadata.is_file():
                raise RuntimeError("Falta el informe slam_session.txt.")
            announce("Validando mediciones y comprimiendo la nube LAZ…")
            status["laz_export"] = finalize_cloud(session, destination)
            status["source_bytes"] = source.stat().st_size
            status["state"] = "complete"
            status["finished_utc"] = datetime.now(timezone.utc).isoformat()
            write_status(status_path, status)
            write_manifest(session, status)
            announce(f"Sesión guardada en {session / 'atlas-session.json'}")
            return 0
        except (OSError, ValueError, RuntimeError) as error:
            status["state"] = "interrupted" if isinstance(error, InterruptedError) else "failed"
            status["error"] = str(error)
            status["finished_utc"] = datetime.now(timezone.utc).isoformat()
            write_status(status_path, status)
            write_manifest(session, status)
            announce(f"ATLAS: {error}")
            if source.exists():
                announce(f"Se conservan las mediciones: {source}")
            return status["probe_exit"] or (130 if isinstance(error, InterruptedError) else 1)


def main():
    parser = argparse.ArgumentParser(description="Captura LiDAR/IMU con SLAM en vivo y guarda una sesión portátil.")
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--keep-source", action="store_true", help="Guarda también el mapa de voxels.")
    parser.add_argument("--live-loop-closure", dest="live_loop_closure", action="store_true", default=True,
                        help="Corrige la pose al verificar una revisita a una referencia estructural (predeterminado).")
    parser.add_argument("--no-live-loop-closure", dest="live_loop_closure", action="store_false",
                        help="Desactiva las correcciones por revisita y mantiene la guía de referencias.")
    args = parser.parse_args()
    try:
        return run_session(args.root, args.keep_source, args.live_loop_closure)
    except (OSError, RuntimeError) as error:
        print(f"ATLAS: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
