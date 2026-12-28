from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "capture"))
from local_network import parse_interfaces, wifi_addresses_from_hardware_ports


class LocalNetworkTest(unittest.TestCase):
    def test_wireless_address_never_uses_usb_or_assumes_wifi_interface_number(self):
        ports = """Hardware Port: iPhone USB
Device: en5
Hardware Port: USB 10/100 LAN
Device: en8
Hardware Port: Wi-Fi
Device: en2
"""
        addresses = [dict(interface="en5", address="172.20.10.3", link_local=False),
                     dict(interface="en8", address="192.168.1.1", link_local=False),
                     dict(interface="en2", address="172.20.10.2", link_local=False)]
        self.assertEqual(wifi_addresses_from_hardware_ports(ports, addresses), [addresses[2]])
        addresses[2]["address"] = "192.168.100.182"
        self.assertEqual(wifi_addresses_from_hardware_ports(ports, addresses), [addresses[2]])
        addresses[2]["link_local"] = True
        self.assertEqual(wifi_addresses_from_hardware_ports(ports, addresses), [])

    def test_hotspot_wifi_usb_and_ethernet_addresses_are_not_assumed_fixed(self):
        sample = """lo0: flags=8049<UP,LOOPBACK,RUNNING,MULTICAST> mtu 16384
    inet 127.0.0.1 netmask 0xff000000
en0: flags=8863<UP,BROADCAST,SMART,RUNNING,MULTICAST> mtu 1500
    inet 172.20.10.4 netmask 0xfffffff0
en8: flags=8863<UP,BROADCAST,RUNNING,MULTICAST> mtu 1500
    inet 192.168.1.1 netmask 0xffffff00
en9: flags=8863<UP,BROADCAST,RUNNING,MULTICAST> mtu 1500
    inet 169.254.22.1 netmask 0xffff0000
en10: flags=8863<BROADCAST,MULTICAST> mtu 1500
    inet 192.168.5.1 netmask 0xffffff00
"""
        result = parse_interfaces(sample)
        self.assertEqual([r["address"] for r in result], ["172.20.10.4", "192.168.1.1", "169.254.22.1"])

if __name__ == "__main__":
    unittest.main()
