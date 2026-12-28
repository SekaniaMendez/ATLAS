#!/usr/bin/env python3
"""Prueba de capa 2 sin hardware. sudo unshare --net -- python3 tools/pi/check_bridge.py [mid360.json]"""

import json
import os
import socket
import subprocess
import sys
from contextlib import ExitStack
from pathlib import Path


def ip(*args):
    subprocess.run(["ip", *args], check=True, timeout=5)


def enter(namespace):
    if hasattr(os, "setns"):
        os.setns(namespace.fileno())
    else:  # Python 3.11 de Raspberry Pi OS Bookworm
        import ctypes
        if ctypes.CDLL(None, use_errno=True).setns(namespace.fileno(), 0) != 0:
            raise OSError(ctypes.get_errno(), "setns")


def node(stack, name, address, ports):
    # Cada proceso conserva su espacio de red hasta que se cierre la tubería.
    child = stack.enter_context(subprocess.Popen(
        ["unshare", "--net", "--", "sh", "-c", "echo ready; read done"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE))
    if child.stdout.readline() != b"ready\n":
        raise RuntimeError(f"No se pudo aislar {name}")
    ip("link", "add", "name", name, "type", "veth", "peer", "name", "eth0", "netns", str(child.pid))
    ip("link", "set", name, "master", "br-atlas", "up")
    sockets = {}
    # Los sockets conservan la red en la que se crearon al regresar al puente.
    with open("/proc/self/ns/net", "rb") as bridge, open(f"/proc/{child.pid}/ns/net", "rb") as peer:
        enter(peer)
        try:
            ip("addr", "add", address + "/24", "dev", "eth0")
            ip("link", "set", "eth0", "up")
            for key, port in ports.items():
                kind = socket.SOCK_STREAM if key == "viewer" else socket.SOCK_DGRAM
                sock = stack.enter_context(socket.socket(socket.AF_INET, kind))
                sock.settimeout(3)
                sock.bind(("" if key == "discovery" else address, port))
                sockets[key] = sock
        finally:
            enter(bridge)
    return sockets


def udp(label, sender, receiver, destination=None):
    target = destination or receiver.getsockname()
    payload = label.encode()
    sender.sendto(payload, target)
    data, source = receiver.recvfrom(2048)
    if data != payload or source != sender.getsockname():
        raise RuntimeError(f"UDP {label} incorrecto desde {source}")
    print(f"OK UDP {label} {source[0]}:{source[1]} → {target[0]}:{target[1]}")


def main():
    if (sys.platform != "linux" or os.path.samefile("/proc/self/ns/net", "/proc/1/ns/net")
            or [name for _, name in socket.if_nameindex()] != ["lo"]):
        sys.exit("Se requiere Linux en un espacio de red nuevo con solo lo. Usa sudo unshare --net -- python3 tools/pi/check_bridge.py")
    profile = (Path(sys.argv[1]) if len(sys.argv) > 1
               else Path(__file__).resolve().parents[2] / "config/livox/mid360.json")
    config = json.loads(profile.read_text())
    host = config["MID360"]["host_net_info"]
    sensor = config["MID360"]["lidar_net_info"]
    keys = ("cmd_data", "push_msg", "point_data", "imu_data")
    if (any(host[k + "_ip"] != "192.168.1.1" for k in keys)
            or config["lidar_configs"][0]["ip"] != "192.168.1.133"):
        sys.exit("El perfil no corresponde a la red de campo de ATLAS")
    ip("link", "add", "br-atlas", "type", "bridge", "stp_state", "0", "mcast_snooping", "0")
    ip("link", "set", "br-atlas", "up")
    with ExitStack() as stack:
        mac = node(stack, "mac", "192.168.1.1",
                   {k: host[k + "_port"] for k in keys} | {"search": 56000, "viewer": 47777})
        mid = node(stack, "mid", "192.168.1.133",
                   {k: sensor[k + "_port"] for k in keys} | {"discovery": 56000})
        ipad = node(stack, "ipad", "192.168.1.3", {"viewer": 0})
        mac["search"].setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        udp("discovery", mac["search"], mid["discovery"], ("255.255.255.255", 56000))
        udp("command", mac["cmd_data"], mid["cmd_data"])
        for key in keys:
            udp(key, mid[key], mac[key])
        mac["viewer"].listen(1)
        ipad["viewer"].connect(mac["viewer"].getsockname())
        connection, client = mac["viewer"].accept()
        with connection:
            connection.settimeout(3)
            connection.sendall(b"A")
            if client != ipad["viewer"].getsockname() or ipad["viewer"].recv(1) != b"A":
                raise RuntimeError("Falló el enlace del visor")
        print("OK TCP visor 192.168.1.3 → 192.168.1.1:47777")


if __name__ == "__main__":
    main()
