#!/usr/bin/python3 -I
"""Puente de campo para la Pi 5. Los únicos perfiles que controla son los de ATLAS."""
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import sys
import time

SERVICE = "atlas-campo.service"
BRIDGE = "br-atlas"
PROFILES = ("atlas-puente", "atlas-lidar", "atlas-ap")
RADIO = "wlan0"
WIRED = "eth0"
STATE = Path("/run/atlas-campo")
SHARE = Path("/usr/local/share/atlas-pi")
NETWORK = ipaddress.ip_network("192.168.1.0/24")
SENSOR = "192.168.1.133"
IDLE_LIMIT = 300


def run(*args, check=True, timeout=25):
    result = subprocess.run(args, text=True, capture_output=True, timeout=timeout,
                            env={**os.environ, "LC_ALL": "C"})
    if check and result.returncode:
        raise RuntimeError(f"{args[0]} falló. {result.stderr.strip() or result.stdout.strip()}")
    return result.stdout.strip()


def active():
    text = run("nmcli", "-t", "-f", "NAME", "connection", "show", "--active")
    return set(text.splitlines())


def carrier():
    try:
        return Path(f"/sys/class/net/{WIRED}/carrier").read_text().strip() == "1"
    except OSError:
        return False


def require_sensor_link():
    if not carrier():
        raise RuntimeError("Sin enlace en eth0. Enciende el MID-360 y conéctalo directamente a la Pi.")
    if Path("/sys/class/net/br-atlas").exists() or (set(PROFILES) & active()):
        raise RuntimeError("El puente ya existe. Revisa atlas-pi estado.")
    for dev in json.loads(run("ip", "-j", "-4", "address", "show")):
        for addr in dev.get("addr_info", []):
            if dev["ifname"] == WIRED and addr["scope"] == "global":
                raise RuntimeError("eth0 ya tiene una IP. Desconecta la red ajena antes de usar el LiDAR.")
            current = ipaddress.ip_interface(f"{addr['local']}/{addr['prefixlen']}")
            if current.network.overlaps(NETWORK):
                raise RuntimeError(f"Conflicto con {NETWORK} en {dev['ifname']}. Usa otra red de acceso.")
    if run("ip", "-4", "route", "show", "default", "dev", WIRED):
        raise RuntimeError("eth0 tiene una ruta de salida. No se cambiará.")


def check_ports(*interfaces):
    for device in interfaces:
        if Path(f"/sys/class/net/{device}/master").resolve().name != BRIDGE:
            raise RuntimeError(f"{device} fuera del puente. Se restaurará la red anterior.")


def check_sensor():
    check_ports(WIRED)
    # El puerto puede activarse antes de que el controlador tenga IPv4.
    for _ in range(10):
        route = run("ip", "-4", "route", "get", SENSOR, check=False).split()
        if "via" not in route and "dev" in route and route[route.index("dev") + 1] == BRIDGE:
            break
        time.sleep(0.5)
    else:
        raise RuntimeError("La ruta al MID-360 no es directa.")
    try:
        run("ping", "-n", "-I", BRIDGE, "-c", "2", "-W", "2", SENSOR, timeout=7)
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"El MID-360 en {SENSOR} no respondió. Se conserva el Wi-Fi.") from exc


def start():
    require_sensor_link()
    # Activar el puerto inicia también su controlador. No se desconecta la radio
    # hasta confirmar el enlace físico y la ruta directa al sensor.
    (STATE / "starting").touch()
    run("nmcli", "-w", "15", "con", "up", "atlas-lidar")
    check_sensor()
    prior = run("nmcli", "-g", "GENERAL.CON-UUID", "device", "show", RADIO)
    (STATE / "previous").write_text(prior)
    print("MID-360 accesible. Activando ATLAS-Campo.", flush=True)
    run("nmcli", "-w", "20", "con", "up", "atlas-ap")
    check_ports(WIRED, RADIO)
    if "type AP" not in run("/usr/sbin/iw", "dev", RADIO, "info"):
        raise RuntimeError("La radio no está en modo AP.")
    print("Puente activo. Pi 192.168.1.2, Mac 192.168.1.1.", flush=True)
    last_client = time.monotonic()
    while True:
        check_ports(WIRED, RADIO)
        if "Station " in run("/usr/sbin/iw", "dev", RADIO, "station", "dump"):
            last_client = time.monotonic()
        if time.monotonic() - last_client >= IDLE_LIMIT:
            print("Cinco minutos sin clientes. Restaurando la red anterior.", flush=True)
            return
        time.sleep(5)


def restore():
    # ExecStopPost también se ejecuta cuando falla la activación.
    if not (STATE / "starting").exists():
        return
    for name in reversed(PROFILES):
        if name in active():
            run("nmcli", "-w", "8", "con", "down", name, check=False)
    previous = STATE / "previous"
    if previous.is_file():
        uuid = previous.read_text().strip()
        if uuid and uuid != "--":
            run("nmcli", "-w", "18", "con", "up", "uuid", uuid, "ifname", RADIO, check=False)
        if not run("nmcli", "-g", "GENERAL.CONNECTION", "device", "show", RADIO).strip("-"):
            run("nmcli", "-w", "15", "device", "connect", RADIO, check=False)


def status():
    current = active()
    print("Red de campo:", "activa" if set(PROFILES) <= current else "inactiva")
    print("Ethernet:", "con enlace" if carrier() else "sin enlace")
    print(run("ip", "-br", "-4", "address"))
    print("Estado del servicio:", run("systemctl", "is-active", SERVICE, check=False))
    if set(PROFILES) <= current:
        check_ports(WIRED, RADIO)
        print("Mac 192.168.1.1 · Pi 192.168.1.2 · MID-360 192.168.1.133")
        if os.geteuid() == 0:
            print("Clientes Wi-Fi:", run("/usr/sbin/iw", "dev", RADIO, "station", "dump").count("Station "))


def main(action):
    if action == "estado":
        status()
        return
    if action not in ("campo", "casa", "clave", "prueba", "_start", "_restore"):
        raise RuntimeError("Uso: atlas-pi estado | sudo atlas-pi {campo|casa|clave|prueba}")
    if os.geteuid() != 0:
        raise RuntimeError(f"Ejecuta sudo atlas-pi {action}")
    if action == "prueba":
        print(run("unshare", "--net", "--", "/usr/bin/python3", "-I",
                  str(SHARE / "check_bridge.py"), str(SHARE / "mid360.json")))
    elif action == "clave":
        if not sys.stdout.isatty():
            raise RuntimeError("Consulta la clave en una terminal interactiva, sin redirigir la salida.")
        print("ATLAS-Campo")
        print(run("nmcli", "-s", "-g", "802-11-wireless-security.psk", "con", "show", "atlas-ap"))
    elif action == "campo":
        require_sensor_link()
        print("Al activar ATLAS-Campo se cerrará el SSH por Wi-Fi. Sin clientes se vuelve en 5 minutos.", flush=True)
        run("systemctl", "start", "--no-block", SERVICE)
    elif action == "casa":
        run("systemctl", "stop", "--no-block", SERVICE)
        print("Se solicitó regresar a la red guardada.")
    elif not os.environ.get("INVOCATION_ID") or not STATE.is_dir():
        raise RuntimeError("Operación interna de systemd.")
    elif action == "_start":
        start()
    else:
        restore()


if __name__ == "__main__":
    try:
        main(sys.argv[1] if len(sys.argv) == 2 else "estado" if len(sys.argv) == 1 else "")
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        sys.exit(f"ATLAS · {exc}")
