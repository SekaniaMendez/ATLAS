"""Simula la interfaz de control. No utiliza Wi-Fi, privilegios ni systemd."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/pi"))
import atlas_pi as pi


class CampoTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.object(pi, "STATE", Path(tmp)))
        self.carrier = self.enterContext(patch.object(pi, "carrier", return_value=True))
        self.enterContext(patch.object(pi, "check_ports"))
        self.enterContext(patch.object(pi.time, "sleep"))
        self.enterContext(patch("builtins.print"))
        self.commands = []
        self.addresses = []
        self.profiles = set()
        self.reply = True
        self.via = False
        self.ap_fails = False
        self.enterContext(patch.object(pi, "run", side_effect=self.call))

    def call(self, *args, **options):
        self.commands.append(args)
        if args[0] == "nmcli":
            if "--active" in args:
                return "\n".join(self.profiles)
            if "up" in args and "atlas-lidar" in args:
                self.profiles.update(pi.PROFILES[:2])
            elif "up" in args and "atlas-ap" in args:
                if self.ap_fails:
                    raise RuntimeError("radio ocupada")
                self.profiles.add("atlas-ap")
            elif "down" in args:
                self.profiles.remove(args[-1])
            elif "GENERAL.CON-UUID" in args:
                return "original-uuid"
            elif "GENERAL.CONNECTION" in args:
                return "wifi-inicial"
        elif args[0] == "ip":
            if "address" in args:
                return json.dumps(self.addresses)
            if "get" in args:
                return "via 192.168.1.9 dev br-atlas" if self.via else "192.168.1.133 dev br-atlas"
        elif args[0] == "ping" and not self.reply:
            raise RuntimeError("sin respuesta")
        elif args[-1] == "info":
            return "type AP"
        return ""

    def test_falta_cable(self):
        self.carrier.return_value = False
        with self.assertRaisesRegex(RuntimeError, "Sin enlace"):
            pi.start()
        pi.restore()
        self.assertFalse(self.commands)

    def test_no_se_incorpora_una_lan_al_puente(self):
        for dev, addr in [("eth0", "10.0.0.8"), ("wlan0", "192.168.1.9")]:
            with self.subTest(dev=dev):
                self.addresses = [{"ifname":dev, "addr_info":[
                    {"local":addr, "prefixlen":24, "scope":"global"}]}]
                with self.assertRaises(RuntimeError):
                    pi.start()
                self.assertFalse(self.profiles)

    def test_sin_lidar_se_conserva_el_wifi(self):
        self.reply = False
        with self.assertRaisesRegex(RuntimeError, "no respondió"):
            pi.start()
        pi.restore()
        self.assertFalse(self.profiles)
        self.assertFalse(any("atlas-ap" in c or "wlan0" in c for c in self.commands))

    def test_no_envia_trafico_al_router(self):
        self.via = True
        with self.assertRaisesRegex(RuntimeError, "directa"):
            pi.start()
        pi.restore()
        self.assertFalse(any(c[0] == "ping" for c in self.commands))

    def test_fallo_de_ap_recupera_la_red_previa(self):
        self.ap_fails = True
        with self.assertRaisesRegex(RuntimeError, "ocupada"):
            pi.start()
        pi.restore()
        self.assertFalse(self.profiles)
        self.assertTrue(any("up" in c and "original-uuid" in c for c in self.commands))

    def test_retorna_cuando_no_hay_clientes(self):
        with patch.object(pi.time, "monotonic", side_effect=[0, 100, 301]):
            pi.start()
        self.assertEqual(set(pi.PROFILES), self.profiles)
        pi.restore()
        self.assertFalse(self.profiles)
        self.assertTrue(any("up" in c and "original-uuid" in c for c in self.commands))
        self.assertLess(next(i for i,c in enumerate(self.commands) if c[0] == "ping"),
                        next(i for i,c in enumerate(self.commands) if "atlas-ap" in c))


if __name__ == "__main__":
    unittest.main()
