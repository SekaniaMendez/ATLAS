"""Distribuye los tres STL del chasis en dos planchas 3MF sin perfil de máquina."""
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile


CAMA = 140
SEPARACION = 8
NOMBRES = {"01A": "Centro", "01B": "Ala de batería", "01C": "Ala de fusibles"}


def _leer(carpeta, codigo):
    archivos = list(carpeta.glob(f"{codigo}_*.stl"))
    if len(archivos) != 1:
        raise ValueError(f"Se esperaba un solo STL {codigo} en {carpeta}")
    datos = archivos[0].read_bytes()
    if len(datos) <= 84 or len(datos) != 84 + 50 * struct.unpack_from("<I", datos, 80)[0]:
        raise ValueError(f"STL binario inválido: {archivos[0]}")
    indices, caras = {}, []
    for fila in struct.iter_unpack("<12fH", datos[84:]):
        caras.append([indices.setdefault(fila[i:i+3], len(indices)) for i in (3, 6, 9)])
    minimo = tuple(map(min, zip(*indices)))
    tamano = tuple(max(eje) - base for eje, base in zip(zip(*indices), minimo))
    return codigo, indices, caras, minimo, tamano


def _plancha(ruta, codigos):
    piezas = [_leer(ruta.parent, codigo) for codigo in codigos]
    fondo = sum(tamano[1] for *_, tamano in piezas) + SEPARACION * (len(piezas) - 1)
    if fondo > CAMA or any(tamano[0] > CAMA for *_, tamano in piezas):
        raise ValueError(f"La distribución de {ruta.name} excede la cama de {CAMA} mm")

    tipos = ET.Element("Types", xmlns="http://schemas.openxmlformats.org/package/2006/content-types")
    ET.SubElement(tipos, "Default", Extension="rels",
                  ContentType="application/vnd.openxmlformats-package.relationships+xml")
    ET.SubElement(tipos, "Default", Extension="model",
                  ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml")
    enlaces = ET.Element("Relationships", xmlns="http://schemas.openxmlformats.org/package/2006/relationships")
    ET.SubElement(enlaces, "Relationship", Id="rel1", Target="/3D/3dmodel.model",
                  Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel")
    modelo = ET.Element("model", {"unit": "millimeter", "xml:lang": "es-CR",
                                  "xmlns": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"})
    ET.SubElement(modelo, "metadata", name="Title").text = "ATLAS · " + ruta.stem.replace("_", " ")
    ET.SubElement(modelo, "metadata", name="Description").text = f"Cama de referencia de {CAMA} × {CAMA} mm."
    recursos = ET.SubElement(modelo, "resources")
    montaje = ET.SubElement(modelo, "build")
    y = (CAMA - fondo) / 2
    for i, (codigo, vertices, caras, (x0, y0, z0), (ancho, largo, _)) in enumerate(piezas, 1):
        obj = ET.SubElement(recursos, "object", id=str(i), type="model", partnumber=codigo,
                            name=f"{codigo} · {NOMBRES[codigo]}")
        malla = ET.SubElement(obj, "mesh")
        puntos = ET.SubElement(malla, "vertices")
        triangulos = ET.SubElement(malla, "triangles")
        for a, b, c in vertices:
            ET.SubElement(puntos, "vertex", x=f"{a:.9g}", y=f"{b:.9g}", z=f"{c:.9g}")
        for a, b, c in caras:
            ET.SubElement(triangulos, "triangle", v1=str(a), v2=str(b), v3=str(c))
        x = (CAMA - ancho) / 2
        ET.SubElement(montaje, "item", objectid=str(i),
                      transform=f"1 0 0 0 1 0 0 0 1 {x-x0} {y-y0} {-z0}")
        y += largo + SEPARACION
    with ZipFile(ruta, "w", ZIP_DEFLATED) as archivo:
        for nombre, raiz in (("[Content_Types].xml", tipos), ("_rels/.rels", enlaces),
                             ("3D/3dmodel.model", modelo)):
            archivo.writestr(nombre, ET.tostring(raiz, encoding="utf-8", xml_declaration=True))


def generar(carpeta):
    carpeta = Path(carpeta)
    _plancha(carpeta / "01A_Centro.3mf", ("01A",))
    _plancha(carpeta / "01BC_Alas.3mf", ("01B", "01C"))


if __name__ == "__main__":
    generar(Path(__file__).resolve().parent)
