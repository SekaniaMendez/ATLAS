"""Local viewer addresses for Wi-Fi, tethering and Ethernet."""
import ipaddress
import re
import shutil
import subprocess


def parse_interfaces(text):
    addresses = []
    interface, active = None, False
    for line in text.splitlines():
        match = re.match(r"^(\w+):.*flags=.*<([^>]+)>", line)
        if match:
            interface, flags = match.groups()
            active = "UP" in flags.split(",") and "RUNNING" in flags.split(",")
        match = re.match(r"\s+inet (\d+\.\d+\.\d+\.\d+)\b", line)
        if not match or not active or not interface:
            continue
        address = ipaddress.IPv4Address(match.group(1))
        if address.is_private and not (address.is_loopback or address.is_unspecified or address.is_multicast):
            addresses.append({"interface": interface, "address": str(address),
                              "link_local": address.is_link_local})
    return sorted(addresses, key=lambda item: (item["link_local"], item["interface"], item["address"]))


def local_addresses():
    executable = shutil.which("ifconfig") or "/sbin/ifconfig"
    try:
        return parse_interfaces(subprocess.check_output([executable], text=True, stderr=subprocess.DEVNULL,
                                                        timeout=5))
    except (OSError, subprocess.SubprocessError):
        return []


def wifi_addresses_from_hardware_ports(text, addresses):
    """Identify Wi-Fi by its hardware port, never by en0 or a hotspot IP range."""
    interfaces, wireless = set(), False
    for line in text.splitlines():
        if line.startswith("Hardware Port:"):
            wireless = line.partition(":")[2].strip().casefold() in ("wi-fi", "airport")
        elif wireless and line.startswith("Device:"):
            interfaces.add(line.partition(":")[2].strip())
    return [item for item in addresses if item["interface"] in interfaces and not item["link_local"]]


def wifi_addresses(addresses=None):
    """Addresses usable without the iPhone USB tether; discovery remains optional."""
    try:
        ports = subprocess.check_output(["/usr/sbin/networksetup", "-listallhardwareports"],
                                        text=True, stderr=subprocess.DEVNULL, timeout=5)
    except (OSError, subprocess.SubprocessError):
        return []
    return wifi_addresses_from_hardware_ports(ports, local_addresses() if addresses is None else addresses)
