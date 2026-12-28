"""Prueba con archivos inventados. No busca ni accede a dispositivos reales."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/pi"))
import atlas_entrega as entrega


class EntregaTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.usb = self.home / "Memoria cliente"
        self.usb.mkdir()
        self.carpeta = self.home / "ATLAS/entregas"
        self.carpeta.mkdir(parents=True)
        self.nombre = "Lote 1.laz"
        self.archivo = self.carpeta / self.nombre
        self.archivo.write_bytes(b"LASF" + b"nube" * 300000)
        self.final = self.usb / self.nombre
        self.enterContext(patch.object(Path, "home", return_value=self.home))
        self.verificar = self.enterContext(patch.object(entrega, "sistema_usb", return_value="exfat"))

    def copiar(self):
        return entrega.entregar(self.nombre, self.usb)

    def test_solo_copia_la_nube_solicitada(self):
        (self.carpeta / "privado.laz").write_bytes(b"LASF otro")
        datos = self.archivo.read_bytes()
        self.assertEqual(self.copiar(), hashlib.sha256(datos).hexdigest())
        self.assertEqual(self.final.read_bytes(), datos)
        self.assertEqual(self.archivo.read_bytes(), datos)
        self.assertEqual(list(self.usb.iterdir()), [self.final])
        self.verificar.assert_called_once()

    def test_descarta_rutas_enlaces_y_firmas_invalidas(self):
        (self.carpeta / "enlace.laz").symlink_to(self.archivo)
        (self.carpeta / "falso.laz").write_bytes(b"datos")
        (self.carpeta / "directorio.laz").mkdir()
        os.mkfifo(self.carpeta / "tubo.laz")
        for nombre in ("../otro.laz", str(self.archivo), "foto.jpg", "enlace.laz",
                       "directorio.laz", "tubo.laz", "falso.laz"):
            with self.subTest(nombre=nombre), self.assertRaises(entrega.ErrorEntrega):
                entrega.entregar(nombre, self.usb)
        os.link(self.archivo, self.carpeta / "otro.laz")
        with self.assertRaises(entrega.ErrorEntrega):
            self.copiar()
        self.assertEqual(list(self.usb.iterdir()), [])

    def test_descarta_destino_enlazado(self):
        enlace = self.home / "alias"
        enlace.symlink_to(self.usb)
        with self.assertRaises(entrega.ErrorEntrega):
            entrega.entregar(self.nombre, enlace)
        self.verificar.assert_not_called()

    def test_espacio_y_solo_lectura(self):
        for modo, mensaje in ((0, "espacio"), (os.ST_RDONLY, "solo lectura")):
            info = SimpleNamespace(f_bavail=0, f_frsize=4096, f_flag=modo)
            with patch.object(os, "fstatvfs", return_value=info), self.assertRaisesRegex(
                    entrega.ErrorEntrega, mensaje):
                self.copiar()
        self.assertEqual(list(self.usb.iterdir()), [])

    def test_fat32_rechaza_4_gib_antes_de_copiar(self):
        self.verificar.return_value = "vfat"
        with self.archivo.open("r+b") as origen:
            origen.truncate(2**32)  # Archivo disperso sin escribir 4 GiB.
        with self.assertRaisesRegex(entrega.ErrorEntrega, "FAT32"):
            self.copiar()
        self.assertEqual(list(self.usb.iterdir()), [])

    def test_no_sigue_un_enlace_existente_en_usb(self):
        otro = self.home / "privado"
        self.final.symlink_to(otro)
        with self.assertRaises(FileExistsError):
            self.copiar()
        self.assertTrue(self.final.is_symlink())
        self.assertFalse(otro.exists())

    def test_no_sobrescribe_si_aparece_justo_antes_de_publicar(self):
        publicar = entrega.publicar

        def carrera(*args):
            self.final.write_bytes(b"del cliente")
            publicar(*args)

        with patch.object(entrega, "publicar", side_effect=carrera), self.assertRaises(FileExistsError):
            self.copiar()
        self.assertEqual(self.final.read_bytes(), b"del cliente")
        self.assertEqual(list(self.usb.iterdir()), [self.final])

    def test_verificacion_fallida_y_error_de_escritura_limpian_solo_el_temporal(self):
        ajeno = self.usb / ".atlas-ajeno.part"
        ajeno.write_bytes(b"cliente")
        with patch.object(hashlib, "file_digest", return_value=hashlib.sha256(b"error")), \
                self.assertRaisesRegex(entrega.ErrorEntrega, "SHA-256"):
            self.copiar()
        with patch.object(os, "fsync", side_effect=OSError("error")), self.assertRaises(OSError):
            self.copiar()
        self.assertEqual(list(self.usb.iterdir()), [ajeno])
        self.assertEqual(ajeno.read_bytes(), b"cliente")


class MontajeTest(unittest.TestCase):
    def test_verifica_dispositivo_montaje_exacto_y_bus_usb(self):
        ruta = Path("/media/cliente")
        usb = Path("/sys/devices/platform/xhci/usb2/2-1/host2/target/block/sda/sda1")
        sd = Path("/sys/devices/platform/mmc_host/mmc0/block/mmcblk0/mmcblk0p1")
        # Obtener el número de dispositivo de un directorio temporal, incluso en macOS.
        with tempfile.TemporaryDirectory() as tmp, entrega.directorio(tmp) as fd:
            dev = os.fstat(fd).st_dev
            numero = f"{os.major(dev)}:{os.minor(dev)}"
            def consulta(salida, dispositivo, estado=0):
                proceso = subprocess.CompletedProcess([], estado, salida)
                with patch.object(subprocess, "run", return_value=proceso) as comando, \
                        patch.object(Path, "resolve", return_value=dispositivo):
                    try:
                        return entrega.sistema_usb(ruta, fd)
                    finally:
                        args = comando.call_args.args[0]
                        self.assertEqual(args[args.index("--mountpoint") + 1], str(ruta))

            self.assertEqual(consulta(f"{numero} / exfat", usb), "exfat")
            for salida, dispositivo, estado in (
                (f"{numero} / ext4", sd, 0), (f"{numero} /sub vfat", usb, 0),
                ("999:999 / exfat", usb, 0), ("", usb, 1),
            ):
                with self.subTest(salida=salida), self.assertRaises(entrega.ErrorEntrega):
                    consulta(salida, dispositivo, estado)


if __name__ == "__main__":
    unittest.main()
