"""Read-only macOS preflight for a directly attached MID-360 Ethernet link."""

import ipaddress
import re
import subprocess


class LidarNetworkError(RuntimeError):
    """The configured LiDAR link could not be verified safely."""


def _run(args):
    try:
        return subprocess.run(args, capture_output=True, text=True, timeout=5, check=False)
    except FileNotFoundError as error:
        raise LidarNetworkError(f"No se encontró {args[0]}; esta comprobación requiere macOS.") from error
    except subprocess.TimeoutExpired as error:
        raise LidarNetworkError(f"{args[0]} no respondió en 5 segundos; no se pudo verificar la red.") from error
    except OSError as error:
        raise LidarNetworkError(f"No se pudo ejecutar {args[0]}: {error}.") from error


def _output(args):
    result = _run(args)
    if result.returncode:
        detail = (result.stderr or result.stdout or "sin detalle").strip()[:300]
        raise LidarNetworkError(f"Falló {args[0]} (código {result.returncode}): {detail}")
    return result.stdout


def _interfaces(text):
    interfaces, current = {}, None
    for line in text.splitlines():
        match = re.match(r"^(\S+):\s+flags=.*<([^>]+)>", line)
        if match:
            name, flags = match.groups()
            current = {"flags": flags.split(","), "addresses": [], "status": "", "media": ""}
            interfaces[name] = current
        elif current is not None:
            match = re.match(r"\s+inet\s+(\S+)\s+netmask\s+(\S+)", line)
            if match:
                address, mask = match.groups()
                try:
                    mask = str(ipaddress.IPv4Address(int(mask, 16))) if mask.startswith("0x") else mask
                    network = ipaddress.IPv4Network(f"{address}/{mask}", strict=False)
                except ValueError as error:
                    raise LidarNetworkError(f"ifconfig informó una dirección o máscara inválida: {address}/{mask}.") from error
                current["addresses"].append((address, network))
            for field in ("status", "media"):
                match = re.match(rf"\s+{field}:\s*(.*)", line)
                if match:
                    current[field] = match.group(1).strip()
    if not interfaces:
        raise LidarNetworkError("ifconfig no informó interfaces; no se pudo verificar el adaptador Ethernet.")
    return interfaces


def _services(text):
    services, name, enabled = {}, None, True
    for line in text.splitlines():
        match = re.match(r"^\((\d+|\*)\)\s+(.+)", line.strip())
        if match:
            name = match.group(2).strip()
            enabled = match.group(1) != "*" and not name.startswith("*")
            name = name.lstrip("*").strip()
        match = re.search(r"\(Hardware Port:\s*(.*),\s*Device:\s*([^,)]+)\)", line)
        if match and name:
            hardware, interface = match.groups()
            services[interface.strip()] = {"service": name, "hardware": hardware, "enabled": enabled}
    if not services:
        raise LidarNetworkError("networksetup no informó servicios de red; no se pudo identificar el adaptador Ethernet.")
    return services


def _ethernet(service, interface):
    hardware = service["hardware"].lower()
    if any(word in hardware for word in ("wi-fi", "airport", "iphone", "ipad", "bluetooth", "bridge")):
        return False
    # This USB adapter is listed by chipset name even without a negotiated link.
    return bool(re.search(r"ethernet|\blan\b|10/100|gigabit|\bax88179a\b", hardware) or
                re.search(r"\d+(?:g)?base", interface["media"], re.IGNORECASE))


def _manual(service, host):
    return (f"En Ajustes del Sistema → Red → «{service}» → Detalles → TCP/IP, "
            f"configura IPv4 manual con {host} y máscara 255.255.255.0 para el perfil actual del MID-360. "
            "Esta comprobación no cambia la configuración.")


def check_lidar_link(host_ip: str, lidar_ip: str) -> dict:
    """Verify exact local IP, physical link, direct route, and source-bound ping.

    Commands are read-only and individually limited to five seconds. Raises
    LidarNetworkError before probing when the route could leave the local link.
    """
    try:
        host, lidar = ipaddress.IPv4Address(host_ip), ipaddress.IPv4Address(lidar_ip)
    except ipaddress.AddressValueError as error:
        raise LidarNetworkError("Las direcciones de la Mac y del MID-360 deben ser IPv4 numéricas válidas.") from error
    if host == lidar or any(ip.is_loopback or ip.is_unspecified or ip.is_multicast for ip in (host, lidar)):
        raise LidarNetworkError("La Mac y el MID-360 necesitan dos direcciones IPv4 unicast distintas.")
    host_ip, lidar_ip = str(host), str(lidar)
    interfaces = _interfaces(_output(["/sbin/ifconfig"]))
    services = _services(_output(["/usr/sbin/networksetup", "-listnetworkserviceorder"]))
    ethernet = {name: services[name] for name, data in interfaces.items()
                if name in services and _ethernet(services[name], data)}
    matches = [(name, network) for name, data in interfaces.items()
               for address, network in data["addresses"] if address == host_ip]
    if len(matches) > 1:
        raise LidarNetworkError(f"La IP {host_ip} aparece en varias interfaces; corrige la dirección duplicada antes de capturar.")
    if matches and matches[0][0] not in ethernet:
        raise LidarNetworkError(f"La IP {host_ip} está en {matches[0][0]}, que no es el Ethernet del LiDAR. "
                                "No uses la interfaz Wi-Fi o el punto de acceso para este enlace.")
    if not ethernet:
        raise LidarNetworkError("Adaptador Ethernet ausente o sin servicio reconocible. Conecta el adaptador USB/Ethernet del MID-360.")
    active = [name for name in ethernet if interfaces[name]["status"] == "active" and
              "UP" in interfaces[name]["flags"] and ethernet[name]["enabled"]]
    if matches and matches[0][0] not in active:
        name = matches[0][0]
        raise LidarNetworkError(f"Ethernet «{ethernet[name]['service']}» ({name}) sin enlace activo o deshabilitado. "
                                "Revisa alimentación del MID-360, cable Ethernet y servicio de red.")
    if not matches:
        if not active:
            names = ", ".join(f"{item['service']} ({name})" for name, item in ethernet.items())
            raise LidarNetworkError(f"Ethernet sin enlace activo: {names}. Revisa cable, alimentación del MID-360 y servicio habilitado.")
        descriptions = []
        for name in active:
            addresses = [address for address, _ in interfaces[name]["addresses"]]
            descriptions.append(f"«{ethernet[name]['service']}» ({name}): {', '.join(addresses) or 'sin IPv4'}")
        link_local = any(ipaddress.IPv4Address(address).is_link_local for name in active
                         for address, _ in interfaces[name]["addresses"])
        cause = "Dirección automática 169.254: no se obtuvo la IP del LiDAR" if link_local else "IPv4 distinta de la requerida; revisa DHCP o la configuración manual"
        hints = " ".join(_manual(ethernet[name]["service"], host_ip) for name in active)
        raise LidarNetworkError(f"{cause}. Falta {host_ip}. {'; '.join(descriptions)}. {hints}")
    name, network = matches[0]
    service = ethernet[name]["service"]
    if host.is_link_local or lidar not in network or host in (network.network_address, network.broadcast_address) or lidar in (network.network_address, network.broadcast_address):
        raise LidarNetworkError(f"La máscara {network.netmask} de «{service}» no permite el enlace directo {host_ip} → {lidar_ip}. "
                                + _manual(service, host_ip))
    route_result = _run(["/sbin/route", "-n", "get", lidar_ip])
    if route_result.returncode:
        raise LidarNetworkError(f"No existe una ruta verificable hacia {lidar_ip}: {(route_result.stderr or route_result.stdout).strip()[:200]}. "
                                + _manual(service, host_ip))
    route = dict(re.findall(r"^\s*([a-z_]+):\s*(.*?)\s*$", route_result.stdout, re.MULTILINE))
    gateway = route.get("gateway", "")
    flags = set(route.get("flags", "").strip("<>").upper().split(","))
    direct = bool(re.fullmatch(r"link#\d+|(?:[0-9a-f]{1,2}:){5}[0-9a-f]{1,2}", gateway, re.IGNORECASE) or gateway == lidar_ip)
    # macOS may omit the gateway for an on-link ARP/LLINFO host route.
    if not gateway and {"UP", "HOST", "LLINFO"} <= flags and route.get("destination") == lidar_ip:
        direct = True
    if route.get("interface") != name or "GATEWAY" in flags or route.get("destination") == "default" or not direct:
        raise LidarNetworkError(f"Ruta incorrecta hacia {lidar_ip}: interfaz {route.get('interface', 'desconocida')}, puerta {gateway or 'desconocida'}. "
                                f"Debe salir directamente por «{service}» ({name}), sin hotspot ni otra puerta de enlace. " + _manual(service, host_ip))
    try:
        ping = _run(["/sbin/ping", "-c", "2", "-W", "1000", "-S", host_ip, lidar_ip])
    except LidarNetworkError as error:
        raise LidarNetworkError(f"No se pudo comprobar la respuesta del MID-360 en {lidar_ip} por «{service}»: {error}") from error
    if ping.returncode:
        detail = (ping.stderr or ping.stdout).strip()[-250:]
        raise LidarNetworkError(f"MID-360 sin respuesta en {lidar_ip} desde {host_ip} por «{service}» ({name}). "
                                f"Revisa alimentación, cable y la IP configurada en el sensor. Ping: {detail}")
    speed = re.search(r"\b\d+(?:G)?base\w+", interfaces[name]["media"], re.IGNORECASE)
    return {"interface": name, "service": service, "host_ip": host_ip, "lidar_ip": lidar_ip,
            "netmask": str(network.netmask), "link_speed": speed.group(0) if speed else "desconocida",
            "ping_verified": True}
