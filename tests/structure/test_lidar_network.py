"""LiDAR link preflight tests: every operating-system command is simulated."""
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "structure"))
import lidar_network

HOST, LIDAR = "192.168.1.1", "192.168.1.133"


def interface(name, address=None, *, active=True, media="1000baseT <full-duplex>"):
    flags = "UP,BROADCAST,SMART,RUNNING,SIMPLEX,MULTICAST" if active else "UP,BROADCAST,SMART,SIMPLEX,MULTICAST"
    ipv4 = f"\tinet {address} netmask 0xffffff00 broadcast 192.168.1.255\n" if address else ""
    return (f"{name}: flags=8863<{flags}> mtu 1500\n"
            "\toptions=400<CHANNEL_IO>\n\tether 00:11:22:33:44:55\n"
            f"{ipv4}\tmedia: autoselect ({media})\n"
            f"\tstatus: {'active' if active else 'inactive'}\n")


SERVICES = """An asterisk (*) denotes that a network service is disabled.
(1) Wi-Fi
(Hardware Port: Wi-Fi, Device: en0)

(2) USB 10/100/1000 LAN
(Hardware Port: USB 10/100/1000 LAN, Device: en7)

(3) USB 10/100 LAN
(Hardware Port: USB 10/100 LAN, Device: en8)

(4) iPhone USB
(Hardware Port: iPhone USB, Device: en5)
"""


def route(device="en8", *, gateway="link#23", indirect=False):
    destination = "default" if indirect else LIDAR
    flags = "UP,GATEWAY,DONE,STATIC,PRCLONING,GLOBAL" if indirect else "UP,HOST,DONE,LLINFO,WASCLONED,IFSCOPE,IFREF"
    return (f"   route to: {LIDAR}\ndestination: {destination}\n"
            f"    gateway: {gateway}\n  interface: {device}\n      flags: <{flags}>\n"
            " recvpipe  sendpipe  ssthresh  rtt,msec    rttvar  hopcount      mtu     expire\n"
            "       0         0         0         0         0         0      1500      1185\n")


class Commands:
    """Allowlisted read-only commands, including a bounded source-address ping."""
    def __init__(self, device="en8", *, address=HOST, active=True):
        self.calls = []
        self.ifconfig = (interface("en0", "192.168.100.160")
                         + interface("en5", "172.20.10.2")
                         + interface("en7" if device == "en8" else "en8", active=False)
                         + interface(device, address, active=active,
                                     media="100baseTX <full-duplex>" if device == "en8" else "1000baseT <full-duplex>"))
        self.services = SERVICES
        self.route = route(device)
        self.ping_status = 0
        self.ping_timeout = False

    def run(self, command, **kwargs):
        if not isinstance(command, list) or not all(isinstance(value, str) for value in command):
            raise AssertionError(f"Unexpected shell/string command: {command!r}")
        if kwargs.get("shell", False):
            raise AssertionError("Network inspection must not use a shell")
        if not 0 < kwargs.get("timeout", 0) <= 10:
            raise AssertionError("Every probe needs a bounded timeout")
        self.calls.append(command)
        allowed = {
            ("/sbin/ifconfig",): self.ifconfig,
            ("/usr/sbin/networksetup", "-listnetworkserviceorder"): self.services,
            ("/sbin/route", "-n", "get", LIDAR): self.route,
            ("/sbin/ping", "-c", "2", "-W", "1000", "-S", HOST, LIDAR):
                "2 packets transmitted, 2 packets received, 0.0% packet loss\n",
        }
        if tuple(command) not in allowed:
            raise AssertionError(f"Unapproved/mutating command: {command!r}")
        if command[0] == "/sbin/ping":
            if self.ping_timeout:
                raise subprocess.TimeoutExpired(command, kwargs["timeout"])
            return subprocess.CompletedProcess(command, self.ping_status, allowed[tuple(command)], "")
        return subprocess.CompletedProcess(command, 0, allowed[tuple(command)], "")

    def called(self, executable):
        return any(Path(command[0]).name == executable for command in self.calls)


class LidarNetworkTests(unittest.TestCase):
    def check(self, fake, *, wifi_bridge=False):
        # Popen/check_output guards make accidental unmocked subprocess paths fail,
        # never query the Mac or send actual packets during this test suite.
        with patch.object(lidar_network.subprocess, "run", side_effect=fake.run), \
                patch.object(lidar_network.subprocess, "Popen", side_effect=AssertionError("unexpected Popen")), \
                patch.object(lidar_network.subprocess, "check_output", side_effect=AssertionError("unexpected check_output")):
            return lidar_network.check_lidar_link(HOST, LIDAR, wifi_bridge=wifi_bridge)

    def assert_blocked_before_ping(self, fake):
        with self.assertRaises(lidar_network.LidarNetworkError):
            self.check(fake)
        self.assertFalse(fake.called("ping"))

    def test_dynamic_usb_interfaces_succeed_without_assuming_en7(self):
        for device, service in (("en7", "USB 10/100/1000 LAN"), ("en8", "USB 10/100 LAN")):
            with self.subTest(device=device):
                fake = Commands(device)
                result = self.check(fake)
                self.assertEqual(result["interface"], device)
                self.assertEqual(result["service"], service)
                self.assertEqual(result["host_ip"], HOST)
                self.assertEqual(result["lidar_ip"], LIDAR)
                self.assertTrue(result["ping_verified"])
                self.assertTrue(result["netmask"])
                self.assertTrue(result["link_speed"])
                self.assertTrue(fake.called("ping"))

    def test_active_link_and_correct_ipv4_are_both_required(self):
        self.assert_blocked_before_ping(Commands(active=False))
        self.assert_blocked_before_ping(Commands(address="169.254.219.8"))

    def test_ax88179a_without_link_is_recognized_as_disconnected(self):
        for address in (None, HOST):
            with self.subTest(address=address):
                fake = Commands("en10")
                fake.services += "\n(5) AX88179A\n(Hardware Port: AX88179A, Device: en10)\n"
                fake.ifconfig = (interface("en0", "192.168.100.182", media="none")
                                 + interface("en10", address, active=False, media="none"))
                with self.assertRaisesRegex(lidar_network.LidarNetworkError, "sin enlace activo"):
                    self.check(fake)
                self.assertFalse(fake.called("route"))
                self.assertFalse(fake.called("ping"))

    def test_ax88179a_active_link_passes_without_assuming_interface_number(self):
        fake = Commands("en10")
        fake.services += "\n(5) AX88179A\n(Hardware Port: AX88179A, Device: en10)\n"
        result = self.check(fake)
        self.assertEqual(result["interface"], "en10")
        self.assertEqual(result["service"], "AX88179A")
        self.assertTrue(result["ping_verified"])

    def test_chipset_name_does_not_override_wifi_or_iphone_exclusion(self):
        for hardware in ("Wi-Fi AX88179A", "iPhone USB AX88179A"):
            with self.subTest(hardware=hardware):
                fake = Commands("en10")
                fake.services += f"\n(5) Test\n(Hardware Port: {hardware}, Device: en10)\n"
                self.assert_blocked_before_ping(fake)

    def test_correct_host_ip_cannot_hide_route_through_iphone_hotspot(self):
        fake = Commands()
        fake.route = route("en5", gateway="172.20.10.1", indirect=True)
        self.assert_blocked_before_ping(fake)

    def test_same_interface_gateway_route_is_not_a_direct_lidar_link(self):
        fake = Commands()
        fake.route = route("en8", gateway="192.168.1.254", indirect=True)
        self.assert_blocked_before_ping(fake)

    def test_direct_arp_host_route_can_omit_gateway_line(self):
        # Observed macOS host route: neighbor resolution can omit the gateway
        # line while still naming the exact destination and Ethernet interface.
        fake = Commands()
        fake.route = (f"   route to: {LIDAR}\ndestination: {LIDAR}\n"
                      "  interface: en8\n"
                      "      flags: <UP,HOST,DONE,LLINFO,WASCLONED,IFSCOPE,IFREF>\n")
        result = self.check(fake)
        self.assertEqual(result["interface"], "en8")
        self.assertTrue(result["ping_verified"])
        self.assertTrue(fake.called("ping"))

    def test_missing_gateway_without_direct_host_flags_is_rejected(self):
        for flags, destination in (("", LIDAR), ("UP,HOST,DONE", LIDAR),
                                   ("UP,HOST,DONE,LLINFO", "192.168.1.0")):
            with self.subTest(flags=flags, destination=destination):
                fake = Commands()
                fake.route = (f"   route to: {LIDAR}\ndestination: {destination}\n"
                              f"  interface: en8\n      flags: <{flags}>\n")
                self.assert_blocked_before_ping(fake)

    def test_wrong_subnet_mask_is_rejected_before_probing(self):
        fake = Commands()
        fake.ifconfig = fake.ifconfig.replace(f"inet {HOST} netmask 0xffffff00",
                                              f"inet {HOST} netmask 0xfffffffc")
        self.assert_blocked_before_ping(fake)

    def test_unavailable_or_failed_networksetup_is_reported(self):
        for missing in (False, True):
            with self.subTest(executable_missing=missing):
                fake = Commands()
                original_run = fake.run
                def fail_inventory(command, **kwargs):
                    if command[0] == "/usr/sbin/networksetup":
                        if missing:
                            raise FileNotFoundError(command[0])
                        return subprocess.CompletedProcess(command, 1, "", "synthetic inventory failure")
                    return original_run(command, **kwargs)
                fake.run = fail_inventory
                self.assert_blocked_before_ping(fake)

    def test_ping_failure_or_timeout_is_actionable_failure(self):
        for timeout in (False, True):
            with self.subTest(timeout=timeout):
                fake = Commands(); fake.ping_status = 2; fake.ping_timeout = timeout
                with self.assertRaises(lidar_network.LidarNetworkError):
                    self.check(fake)
                self.assertTrue(fake.called("ping"))

    def test_disconnected_adapter_is_not_inferred_from_network_service_name(self):
        fake = Commands()
        fake.ifconfig = interface("en0", "192.168.100.160") + interface("en5", "172.20.10.2")
        self.assert_blocked_before_ping(fake)

    def test_duplicate_host_address_is_rejected_as_ambiguous(self):
        fake = Commands()
        fake.ifconfig += interface("en9", HOST)
        fake.services += "\n(5) USB Spare\n(Hardware Port: USB Ethernet, Device: en9)\n"
        self.assert_blocked_before_ping(fake)

    def test_ip_owner_wifi_is_not_misidentified_as_usb_ethernet(self):
        fake = Commands()
        fake.ifconfig = interface("en0", HOST) + interface("en8", "169.254.219.8")
        fake.route = route("en0")
        self.assert_blocked_before_ping(fake)

    def test_wifi_bridge_accepts_an_on_link_sensor_from_the_configured_wifi_address(self):
        fake = Commands()
        fake.ifconfig = interface("en0", HOST, media="none")
        fake.route = route("en0")
        result = self.check(fake, wifi_bridge=True)
        self.assertEqual(result["interface"], "en0")
        self.assertTrue(result["ping_verified"])

    def test_wifi_bridge_rejects_a_routed_hotspot_before_ping(self):
        fake = Commands()
        fake.ifconfig = interface("en0", HOST, media="none")
        fake.route = route("en0", gateway="192.168.1.2", indirect=True)
        with self.assertRaisesRegex(lidar_network.LidarNetworkError, "Ruta incorrecta"):
            self.check(fake, wifi_bridge=True)
        self.assertFalse(fake.called("ping"))

    def test_commands_do_not_modify_network_configuration(self):
        fake = Commands()
        self.check(fake)  # The fixture rejects anything outside the read-only allowlist.
        self.assertEqual(sum(Path(cmd[0]).name == "networksetup" for cmd in fake.calls), 1)
        self.assertFalse(any("sudo" in cmd or "-setmanual" in cmd or "-setdhcp" in cmd for cmd in fake.calls))


if __name__ == "__main__":
    unittest.main()
