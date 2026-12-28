"""Read-only startup checks for joint ATLAS acquisition.

No receiver configuration, process termination, network reconfiguration or file writes.
Short ICMP probes check LiDAR reachability; temporary binds check local ports.
"""
from __future__ import annotations

import errno
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import socket
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "capture"))
from local_network import local_addresses
from lidar_network import check_lidar_link, LidarNetworkError


class PreflightError(RuntimeError):
    """An actionable startup problem; the caller must not claim readiness."""


def check_dependencies(root: Path, *, rgb=False) -> dict:
    root = Path(root).resolve()
    paths = {"probe": root / "build/mac-release/apps/atlas_livox_probe",
             "config": root / "config/livox/mid360.json",
             "gnss_script": root / "tools/gnss/record_z1.py"}
    for name, path in paths.items():
        if not path.is_file() or not os.access(path, os.R_OK):
            raise PreflightError(f"Falta {name} o no puede leerse: {path}")
    if not os.access(paths["probe"], os.X_OK):
        raise PreflightError(f"El probe no es ejecutable: {paths['probe']}")
    check_probe_options(paths["probe"], root, require_ui=True, require_ordered_rgb=rgb)
    return paths


def check_probe_options(probe: Path, root: Path, require_ui: bool = False,
                        require_semantic_guide: bool = False, require_ordered_rgb: bool = False) -> None:
    try:
        help_result = subprocess.run([str(probe), "--help"], cwd=root,
                                     stdin=subprocess.DEVNULL, capture_output=True,
                                     text=True, timeout=10, check=False)
    except (OSError, subprocess.SubprocessError, UnicodeError) as error:
        raise PreflightError(f"No se pudo comprobar el probe: {error}") from error
    help_text = help_result.stdout + help_result.stderr
    advertised = set(re.findall(r"(?<![\w-])--[\w-]+", help_text))
    required = {"--record", "--session-report", "--live-loop-closure", "--no-live-loop-closure"}
    if require_ui:
        required.add("--require-ui")
    if require_semantic_guide:
        required.add("--semantic-guide")
    if require_ordered_rgb:
        required.add("--rgb-full-ply")
    missing = sorted(required - advertised)
    if require_ordered_rgb and "atlas_rgb_order=slam_v1" not in help_text.split():
        missing.append("exportación RGB en orden SLAM")
    if help_result.returncode != 0 or missing:
        reason = "faltan " + ", ".join(missing) if missing else "falló --help"
        raise PreflightError(f"El probe necesita actualizarse ({reason}). "
                             "Ejecuta cmake --build --preset mac-release --target atlas_livox_probe.")


def _ipv4(value, name):
    try:
        if not isinstance(value, str):
            raise ValueError("se requiere una dirección IPv4 textual")
        address = ipaddress.IPv4Address(value)
        if address.is_unspecified or address.is_multicast or int(address) == 2**32 - 1:
            raise ValueError("se requiere una IPv4 local concreta")
        return str(address)
    except (TypeError, ValueError) as error:
        raise PreflightError(f"{name}: dirección IPv4 inválida ({error})") from error


def _bind_local(ip, port, kind):
    protocol = "TCP" if kind == socket.SOCK_STREAM else "UDP"
    try:
        with socket.socket(socket.AF_INET, kind) as candidate:
            if kind == socket.SOCK_STREAM:
                # Match the UI listener's handling of recently closed TCP sessions.
                candidate.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            candidate.bind((ip, port))
    except OSError as error:
        if error.errno == errno.EADDRNOTAVAIL:
            detail = (f"La IP local {ip} no está activa. Revisa la interfaz de red "
                      "y la IPv4 de la Mac configurada para el MID-360.")
        elif error.errno == errno.EADDRINUSE:
            detail = (f"El puerto {protocol} {ip}:{port} está ocupado. Detén la otra sesión "
                      "de ATLAS/Livox desde su terminal antes de iniciar otra.")
        else:
            detail = f"No se pudo comprobar {protocol} {ip}:{port}: {error}"
        raise PreflightError(detail) from error


def check_local_network(config: Path, *, wifi_bridge: bool = False) -> dict:
    try:
        document = json.loads(Path(config).read_text(encoding="utf-8"))
        host = document["MID360"]["host_net_info"]
        if not isinstance(host, dict):
            raise ValueError("host_net_info debe ser un objeto")
        host_ip = _ipv4(host.get("host_ip", host.get("cmd_data_ip")), "host_ip")
        lidars = document["lidar_configs"]
        if not isinstance(lidars, list) or len(lidars) != 1:
            raise ValueError("se requiere exactamente un MID-360 en lidar_configs")
        lidar_ip = _ipv4(lidars[0]["ip"], "lidar_ip")
        required = ("cmd_data_port", "push_msg_port", "point_data_port", "imu_data_port")
        if any(name not in host for name in required):
            raise ValueError("faltan puertos host de comandos, estado, puntos o IMU")
        endpoints = {(host_ip, 56000)}
        for name, value in host.items():
            if not name.endswith("_port"):
                continue
            if type(value) is not int or not 1 <= value <= 65535:
                raise ValueError(f"puerto inválido: {name}")
            stream_ip = host.get(name[:-5] + "_ip") or host_ip
            endpoints.add((_ipv4(stream_ip, name[:-5] + "_ip"), value))
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise PreflightError(f"No se pudo leer la configuración MID-360: {error}") from error
    # A check is only a snapshot; the producer remains responsible for handling
    # another process binding a port after these temporary sockets close.
    try:
        lidar_link = check_lidar_link(host_ip, lidar_ip, wifi_bridge=wifi_bridge)
    except LidarNetworkError as error:
        raise PreflightError(str(error)) from error
    _bind_local(host_ip, 0, socket.SOCK_DGRAM)
    for ip, port in sorted(endpoints):
        _bind_local(ip, port, socket.SOCK_DGRAM)
    _bind_local("0.0.0.0", 47777, socket.SOCK_STREAM)
    link_key = "wifi_bridge" if wifi_bridge else "ethernet"
    return {"host_ip": host_ip, link_key: lidar_link, "viewer_addresses": local_addresses()}


def _finite_time(value, name):
    try:
        valid = type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        valid = False
    if not valid:
        raise PreflightError(f"{name} debe ser un número finito, no un booleano")
    return value


def validate_camera_alignment(path: Path | None, now: float) -> dict | None:
    """Accept only an explicitly verified, bounded, unexpired clock alignment.

    This validates the certificate's fields, not the physical measurement. It
    never promotes empirical candidates into a verified alignment. No file
    means RGB can be recorded while its contribution to the filter stays off.
    """
    if path is None:
        return None
    now = _finite_time(now, "now")
    try:
        document = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise PreflightError(f"No se pudo leer la alineación de cámara: {error}") from error
    if not isinstance(document, dict) or type(document.get("schema_version")) is not int or document["schema_version"] != 1:
        raise PreflightError("Alineación de cámara: schema_version debe ser el entero 1")
    if document.get("clock_alignment_verified") is not True:
        raise PreflightError("La alineación del reloj de cámara no está verificada")
    if (document.get("automatic_activation_allowed") is False
            or document.get("verified") is False
            or str(document.get("status", "")).lower().startswith(("candidate", "rejected"))
            or "empirical" in str(document.get("uncertainty_kind", "")).lower()):
        raise PreflightError("Una propuesta empírica o rechazada no habilita la fusión RGB")
    offset = document.get("phone_to_lidar_offset_ns")
    if type(offset) is not int or not -(2**63) <= offset <= 2**63 - 1:
        raise PreflightError("phone_to_lidar_offset_ns debe ser un entero signed int64")
    uncertainty = document.get("clock_uncertainty_ns")
    if type(uncertainty) is not int or not 0 <= uncertainty <= 15_000_000:
        raise PreflightError("clock_uncertainty_ns debe ser un entero entre 0 y 15000000 ns")
    if document.get("lidar_clock") not in ("unsynchronized", "ptp", "gps"):
        raise PreflightError("lidar_clock debe ser unsynchronized, ptp o gps")
    measured = _finite_time(document.get("measured_at_unix_s"), "measured_at_unix_s")
    until = _finite_time(document.get("valid_until_unix_s"), "valid_until_unix_s")
    if measured > now:
        raise PreflightError("La medición del reloj está fechada en el futuro")
    if not now < until <= now + 3600:
        raise PreflightError("La alineación del reloj expiró o su vigencia supera una hora")
    if not 0 < until - measured <= 3600:
        raise PreflightError("El intervalo entre medición y expiración debe ser de hasta una hora")
    return document
