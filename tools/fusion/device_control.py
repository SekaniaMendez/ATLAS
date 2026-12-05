"""Bounded CoreDevice operations against the user's paired ATLAS app container.

No public camera-control endpoint, force termination, installation or pairing.
The app acknowledges commands through private files before capture is claimed.
"""
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
import time
import uuid

BUNDLE = "com.atlas.viewer"
CAPTURE_DIRECTORY = re.compile(r"ATLASCaptures/[0-9A-Fa-f-]{36}\Z")


class DeviceError(RuntimeError):
    pass


def select_device(document, requested=None):
    candidates = []
    for item in document.get("result", {}).get("devices", []):
        props = item.get("properties", {})
        hardware = props.get("hardware") or item.get("hardwareProperties", {})
        connection = props.get("connection") or item.get("connectionProperties", {})
        kind = hardware.get("deviceType")
        if kind not in ("iPhone", "iPad"):
            continue
        state = connection.get("state", connection.get("tunnelState"))
        # CoreDevice's CLI can display "available (paired)" while the JSON
        # tunnel is still disconnected. Its connectdevice capability confirms
        # that the paired device can open a tunnel on the next command. A
        # merely remembered/unavailable device must not become a candidate.
        can_connect = any(isinstance(capability, dict) and capability.get("featureIdentifier") ==
                          "com.apple.coredevice.feature.connectdevice"
                          for capability in item.get("capabilities", []))
        available = state in ("connected", "available") or (
            state == "disconnected" and connection.get("pairingState") == "paired" and can_connect)
        identifiers = [hardware.get("udid"), item.get("identifier")]
        if requested and requested not in identifiers:
            continue
        if not requested and kind != "iPhone":
            continue
        if not available:
            continue
        identifier = hardware.get("udid") or item.get("identifier")
        if identifier:
            candidates.append(identifier)
    if len(candidates) != 1:
        if not candidates:
            raise DeviceError("No hay un iPhone disponible para Xcode. Conéctalo por USB, "
                              "desbloquéalo y conserva ATLAS en primer plano. Usa --device UDID para elegir un iPad.")
        raise DeviceError("Hay varios iPhone disponibles; elige uno con --device UDID.")
    return candidates[0]


def read_json(path, maximum=131072):
    path = Path(path)
    if path.stat().st_size > maximum:
        raise DeviceError("Respuesta de control demasiado grande.")
    result = json.loads(path.read_text())
    if not isinstance(result, dict):
        raise DeviceError("Respuesta de control inválida.")
    return result


class DeviceControl:
    def __init__(self, requested=None, run=subprocess.run):
        self.requested = requested
        self.device = None
        self.run = run

    def command(self, arguments, timeout=15):
        command = ["xcrun", "devicectl", *arguments, "--timeout", str(timeout)]
        try:
            result = self.run(command, capture_output=True, text=True,
                              timeout=timeout + 5, start_new_session=True)
        except (OSError, subprocess.TimeoutExpired) as error:
            raise DeviceError(f"CoreDevice no respondió: {error}") from error
        if result.returncode:
            detail = (result.stderr or result.stdout or "sin diagnóstico").strip()[-1800:]
            raise DeviceError(f"ATLAS/iPhone: {detail}")
        return result

    def discover(self):
        with tempfile.TemporaryDirectory(prefix="atlas-device-") as temp:
            path = Path(temp) / "devices.json"
            self.command(["list", "devices", "--json-output", str(path)])
            self.device = select_device(read_json(path, 2_000_000), self.requested)
        return self.device

    def container_arguments(self):
        if not self.device:
            raise DeviceError("No se ha elegido el dispositivo.")
        return ["--device", self.device, "--domain-type", "appDataContainer",
                "--domain-identifier", BUNDLE]

    def launch(self):
        # No --terminate-existing: an unrelated manual recording must survive.
        return self.command(["device", "process", "launch", "--device", self.device, BUNDLE])

    def send(self, session_id, action, host=None, rgb_preview_profile_id=None, stream_only=False):
        uuid.UUID(session_id)
        if action not in ("start", "stop"):
            raise ValueError("Acción de cámara inválida.")
        if rgb_preview_profile_id is not None and (action != "start"
                or not isinstance(rgb_preview_profile_id, str)
                or not re.fullmatch(r"[A-Za-z0-9._-]{1,128}", rgb_preview_profile_id)):
            raise ValueError("Perfil RGB inválido o incompatible con STOP.")
        if stream_only and (action != "start" or not rgb_preview_profile_id):
            raise ValueError("La transmisión sin grabación requiere un START con perfil RGB.")
        now = time.time()
        request = dict(schema_version=1, command_id=str(uuid.uuid4()), session_id=session_id,
                       action=action, issued_unix_s=now, expires_unix_s=now + 90)
        if stream_only:
            request["stream_only"] = True
        if action == "start" and host:
            request["host"] = host
        if rgb_preview_profile_id is not None:
            request["rgb_preview_profile_id"] = rgb_preview_profile_id
        with tempfile.TemporaryDirectory(prefix="atlas-camera-command-") as temp:
            folder = Path(temp) / "ATLASControl"
            folder.mkdir()
            (folder / "request.json").write_text(json.dumps(request, allow_nan=False))
            # Merge only this request. Never remove receipts or recordings.
            self.command(["device", "copy", "to", *self.container_arguments(),
                          "--source", str(folder), "--destination", "Documents/ATLASControl",
                          "--remove-existing-content", "false"])
        return request

    def status(self, session_id, command_id=None):
        with tempfile.TemporaryDirectory(prefix="atlas-camera-status-") as temp:
            path = Path(temp) / "status.json"
            self.command(["device", "copy", "from", *self.container_arguments(),
                          "--source", "Documents/ATLASControl/status.json",
                          "--destination", str(path)], timeout=8)
            status = read_json(path)
        if status.get("schema_version") != 1 or str(status.get("session_id", "")).lower() != session_id.lower():
            return None
        if command_id and str(status.get("command_id", "")).lower() != command_id.lower():
            return None
        for name in ("keyframes", "pose_samples"):
            if type(status.get(name)) is not int or status[name] < 0:
                raise DeviceError("Contadores inválidos en el estado de cámara.")
        if status.get("stream_only") is True:
            frames = status.get("transmitted_frames")
            if (type(frames) is not int or frames < 0 or status.get("recording_directory") is not None
                    or status["keyframes"] or status["pose_samples"]):
                raise DeviceError("Estado de transmisión RGB inválido.")
        if status.get("state") not in ("pending", "recording", "stopping", "complete", "failed", "rejected"):
            raise DeviceError("Estado de cámara desconocido.")
        return status

    def deliver_map(self, path):
        self.command(["device", "copy", "to", *self.container_arguments(),
                      "--source", str(path), "--destination", "Documents/" + path.name], timeout=300)

    def copy_capture(self, status, destination, session_id):
        if str(status.get("session_id", "")).lower() != session_id.lower():
            raise DeviceError("La respuesta de cámara pertenece a otra sesión.")
        directory = status.get("recording_directory", "")
        if status.get("state") != "complete" or not isinstance(directory, str) or not CAPTURE_DIRECTORY.fullmatch(directory):
            raise DeviceError("La cámara no confirmó una carpeta completa de esta sesión.")
        uuid.UUID(directory.split("/")[1])
        destination = Path(destination)
        if destination.exists():
            raise DeviceError("El destino de cámara ya existe; no se sobrescribirá.")
        self.command(["device", "copy", "from", *self.container_arguments(),
                      "--source", "Documents/" + directory, "--destination", str(destination)],
                     timeout=min(7200, max(300, int(status.get("keyframes", 0)) // 5 + 300)))
        manifest = read_json(destination / "session.json")
        complete = read_json(destination / "complete.json")
        if (str(manifest.get("mac_session_id", "")).lower() != session_id.lower()
                or complete.get("complete") is not True or complete.get("pose_log_complete") is not True
                or complete.get("pose_samples_dropped") != 0 or complete.get("keyframes", 0) < 1):
            raise DeviceError("Los archivos de cámara no acreditan una grabación completa de esta sesión.")
        images = list(destination.glob("[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9].jpg"))
        if len(images) != complete["keyframes"]:
            raise DeviceError("La copia de cámara no contiene todas las imágenes declaradas.")
        for sequence in range(complete["keyframes"]):
            name = f"{sequence:08d}"
            image = destination / (name + ".jpg")
            frame = read_json(destination / (name + ".json"))
            if (not image.is_file() or image.stat().st_size == 0 or frame.get("sequence") != sequence
                    or frame.get("image") != name + ".jpg"):
                raise DeviceError("Faltan imágenes o metadatos de cámara en la copia.")
        pose_count, previous_timestamp = 0, -1
        with (destination / "poses.jsonl").open() as poses:
            for line in poses:
                if len(line) > 8192:
                    raise DeviceError("Registro de pose demasiado grande.")
                pose = json.loads(line)
                stamp = pose.get("timestamp_ns")
                matrix = pose.get("world_from_camera_row_major")
                if (pose.get("schema_version") != 1 or pose.get("sequence") != pose_count
                        or type(stamp) is not int or not previous_timestamp < stamp < 2**64
                        or not isinstance(matrix, list) or len(matrix) != 16
                        or any(type(x) not in (int, float) or not math.isfinite(x) for x in matrix)):
                    raise DeviceError("La copia contiene una secuencia de poses inválida.")
                pose_count += 1
                previous_timestamp = stamp
        if pose_count < 1 or pose_count != complete.get("pose_samples"):
            raise DeviceError("La copia no contiene todas las poses declaradas.")
        return complete
