#!/usr/bin/env python3
"""Entrega una nube LAZ a la raíz de una unidad USB ya montada en la Pi."""
import argparse
import ctypes
import hashlib
import os
from pathlib import Path
import secrets
import stat
import subprocess
import sys
from contextlib import contextmanager


class ErrorEntrega(RuntimeError):
    pass


@contextmanager
def directorio(ruta, padre=None):
    fd = os.open(ruta, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=padre)
    try:
        yield fd
    finally:
        os.close(fd)


def sistema_usb(ruta, destino):
    """Exige un punto de montaje exacto y su mismo dispositivo físico USB."""
    dev = os.fstat(destino).st_dev
    numero = f"{os.major(dev)}:{os.minor(dev)}"
    resultado = subprocess.run(
        ["findmnt", "--noheadings", "--raw", "--mountpoint", str(ruta),
         "--output", "MAJ:MIN,FSROOT,FSTYPE"],
        capture_output=True, text=True, timeout=5,
    )
    campos = resultado.stdout.split()
    if resultado.returncode or len(campos) != 3 or campos[:2] != [numero, "/"]:
        raise ErrorEntrega("Indica la raíz de una unidad ya montada.")
    dispositivo = Path("/sys/dev/block", numero).resolve(strict=True)
    if not any(p.startswith("usb") and p[3:].isdigit() for p in dispositivo.parts):
        raise ErrorEntrega("El destino no es una unidad USB.")
    return campos[2].lower()


def publicar(destino, temporal, nombre):
    # Linux admite RENAME_NOREPLACE incluso sin enlaces físicos (FAT/exFAT).
    libc = ctypes.CDLL(None, use_errno=True)
    if not hasattr(libc, "renameat2"):
        # Si el sistema tampoco admite enlaces, abortar sin reemplazar nada.
        os.link(temporal, nombre, src_dir_fd=destino, dst_dir_fd=destino,
                follow_symlinks=False)
        os.unlink(temporal, dir_fd=destino)
        return
    rename = libc.renameat2
    rename.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint]
    rename.restype = ctypes.c_int
    if rename(destino, os.fsencode(temporal), destino, os.fsencode(nombre), 1):
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error), nombre)


def copiar(origen, datos, destino, nombre):
    temporal = f".atlas-{secrets.token_hex(12)}.part"
    fd = os.open(temporal, os.O_RDWR | os.O_CREAT | os.O_EXCL, 0o600, dir_fd=destino)
    with os.fdopen(fd, "w+b") as copia:
        identidad = os.fstat(fd)
        try:
            resumen = hashlib.sha256()
            while bloque := origen.read(1024 * 1024):
                copia.write(bloque)
                resumen.update(bloque)
                if copia.tell() > datos.st_size:
                    raise ErrorEntrega("El archivo de origen cambió durante la copia.")
            copia.flush()
            os.fsync(fd)
            copia.seek(0)
            if hashlib.file_digest(copia, "sha256").digest() != resumen.digest():
                raise ErrorEntrega("La verificación SHA-256 de la copia falló.")
            fin = os.fstat(origen.fileno())
            if (fin.st_ctime_ns != datos.st_ctime_ns or fin.st_size != datos.st_size
                    or os.fstat(fd).st_size != datos.st_size):
                raise ErrorEntrega("El archivo de origen cambió durante la copia.")
            if not os.path.samestat(identidad, os.stat(temporal, dir_fd=destino, follow_symlinks=False)):
                raise ErrorEntrega("Se sustituyó el archivo temporal.")
            publicar(destino, temporal, nombre)
        finally:
            try:
                actual = os.stat(temporal, dir_fd=destino, follow_symlinks=False)
                if os.path.samestat(identidad, actual):
                    os.unlink(temporal, dir_fd=destino)
            except FileNotFoundError:
                pass
    try:
        os.fsync(destino)
    except OSError as error:
        raise ErrorEntrega("Copia publicada, pero no se confirmó la sincronización del USB.") from error
    return resumen.hexdigest()


def entregar(nombre, ruta):
    if (Path(nombre).name != nombre or Path(nombre).suffix.lower() != ".laz"
            or not nombre.isprintable() or "\\" in nombre):
        raise ErrorEntrega("Indica solo el nombre de un archivo .laz de ~/ATLAS/entregas.")
    if not ruta.is_absolute() or ruta.resolve(strict=True) != ruta or ruta in (
            Path("/"), Path("/boot"), Path("/boot/firmware")):
        raise ErrorEntrega("Usa la ruta absoluta del montaje USB, sin enlaces.")
    with directorio(Path.home() / "ATLAS") as atlas, directorio("entregas", atlas) as carpeta:
        datos = os.stat(nombre, dir_fd=carpeta, follow_symlinks=False)
        if not stat.S_ISREG(datos.st_mode) or datos.st_nlink != 1 or datos.st_uid != os.getuid():
            raise ErrorEntrega("El origen debe ser un archivo regular propio, sin enlaces.")
        fd = os.open(nombre, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=carpeta)
        with os.fdopen(fd, "rb") as origen, directorio(ruta) as destino:
            if not os.path.samestat(datos, os.fstat(fd)) or origen.read(4) != b"LASF":
                raise ErrorEntrega("El origen cambió o no tiene la firma LASF.")
            origen.seek(0)
            tipo = sistema_usb(ruta, destino)
            if tipo in {"vfat", "msdos", "fat", "fat32"} and datos.st_size >= 2**32:
                raise ErrorEntrega("El archivo supera el límite de FAT32. Usa una memoria exFAT.")
            espacio = os.fstatvfs(destino)
            if espacio.f_flag & os.ST_RDONLY:
                raise ErrorEntrega("El USB está montado en modo de solo lectura.")
            if datos.st_size > espacio.f_bavail * espacio.f_frsize:
                raise ErrorEntrega("No hay espacio libre suficiente en el USB.")
            try:
                os.stat(nombre, dir_fd=destino, follow_symlinks=False)
            except FileNotFoundError:
                return copiar(origen, datos, destino, nombre)
            raise FileExistsError(nombre)


def main():
    parser = argparse.ArgumentParser(prog="atlas-entrega", description=__doc__)
    parser.add_argument("archivo", help="Nombre .laz dentro de ~/ATLAS/entregas")
    parser.add_argument("montaje", type=Path, help="Ruta absoluta a la raíz del USB montado")
    args = parser.parse_args()
    try:
        if os.geteuid() == 0:
            raise ErrorEntrega("Ejecuta atlas-entrega con tu usuario normal, sin sudo.")
        digest = entregar(args.archivo, args.montaje)
    except FileExistsError:
        print("Ya existe un archivo con ese nombre. Se conserva el original.", file=sys.stderr)
        return 1
    except (ErrorEntrega, OSError, subprocess.TimeoutExpired) as error:
        print(f"No se completó la entrega. {error}", file=sys.stderr)
        return 1
    print(f"Copia verificada en {args.montaje / args.archivo}\nSHA-256 {digest}")
    print("Desmonta la memoria antes de retirarla.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
