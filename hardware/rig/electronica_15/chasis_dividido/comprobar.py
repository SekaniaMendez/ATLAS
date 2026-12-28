"""Pruebas geométricas de los STL en el montaje del rig compacto de ATLAS.

blender -b --factory-startup --python-exit-code 1 --python comprobar.py
"""
from itertools import combinations, product
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
import dividir
import chasis
from build_print_kit import cyl
from validate_stl import inspect_file


def importar(ruta, transformacion):
    informe = inspect_file(ruta)
    if (not informe["valid"] or max(informe["dimensions_mm"]) > 140
            or max(map(abs, informe["bounds_min_mm"])) > .001):
        raise ValueError(informe)
    bpy.ops.wm.stl_import(filepath=str(ruta), use_scene_unit=False)
    pieza = bpy.context.object
    pieza.data.transform(transformacion)
    pieza.data.update()
    return pieza


def limites(obj):
    return [(min(eje), max(eje)) for eje in zip(*(obj.matrix_world @ Vector(p) for p in obj.bound_box))]


def sin_solape(pares):
    """Los contactos de cara a cara son admisibles, los volúmenes comunes no."""
    bpy.context.view_layer.update()
    for a, b in pares:
        if any(min(h, k) - max(l, j) < .0001 for (l, h), (j, k) in zip(limites(a), limites(b))):
            continue
        copia = a.copy()
        copia.data = a.data.copy()
        bpy.context.scene.collection.objects.link(copia)
        mod = copia.modifiers.new("Intersección", "BOOLEAN")
        mod.operation = "INTERSECT"
        mod.solver = "EXACT"
        mod.object = b
        deps = bpy.context.evaluated_depsgraph_get()
        superficie = bmesh.new()
        superficie.from_object(copia, deps)
        volumen = abs(superficie.calc_volume(signed=True))
        superficie.free()
        datos = copia.data
        bpy.data.objects.remove(copia, do_unlink=True)
        bpy.data.meshes.remove(datos)
        if volumen > .01:
            raise ValueError(f"{a.name} × {b.name}: solape de {volumen:g} mm³")


def comprobar(carpeta):
    bpy.ops.wm.open_mainfile(filepath=str(AQUI.parent / "ATLAS-Rig-15.blend"),
                            load_ui=False, use_scripts=False)
    bpy.context.scene.frame_set(1)
    originales = [o for o in bpy.context.scene.objects if o.get("Fabricación", "").endswith(".stl")]
    resto = [o for o in originales if o["Fabricación"] != "01_Chasis_x1.stl"]
    if len(resto) != 13:
        raise ValueError(f"Se esperaban 13 piezas aparte del chasis, hay {len(resto)}")
    # Deshacer la orientación de impresión y el desplazamiento al origen.
    centro = importar(carpeta / "01A_Centro_x1.stl",
                      Matrix(((0,0,1,58), (0,1,0,-66), (-1,0,0,98), (0,0,0,1))))
    piezas = [centro]
    for nombre, y in (("01B_Ala_bateria_x1", -51), ("01C_Ala_fusibles_x1", 111.5)):
        piezas.append(importar(carpeta / (nombre + ".stl"),
                               Matrix(((1,0,0,64), (0,-1,0,y), (0,0,-1,5), (0,0,0,1)))))
    metal = dividir.herrajes()
    sin_solape(combinations(piezas, 2))
    sin_solape(product(piezas + metal, resto))
    sin_solape(product(metal, piezas))
    print("3 piezas y 16 elementos metálicos sin interferencia con los 13 impresos restantes.", flush=True)

    pruebas = [cyl("M4 trasera", (61,y,z), 2, 12, "X") for y,z in chasis.TALADROS_TRASERA]
    for _, _, _, _, ys in chasis.HUELLAS.values():
        for x, y in product(chasis.TORNILLOS_X, ys):
            pruebas.append(cyl("M3 lámina", (x,y,0), 1.5, 36))
    for x, y in product((103,159), (-44,44)):
        pruebas.append(cyl("M4 teléfono", (x,y,0), 2, 24))
    sin_solape(product(pruebas, piezas))
    print(f"{len(pruebas)} ejes originales libres.", flush=True)

    accesos = []
    for y,z in dividir.EJES:
        accesos.extend([cyl("Paso M4", (63,y,z), 2, 25, "X"),
                        cyl("Llave frontal", (129,y,z), 3, 119, "X"),
                        cyl("Vaso trasero", (40,y,z), 6, 35, "X")])
    sin_solape(product(accesos, piezas))
    # Control positivo: un ala desplazada 1 mm hacia la espina debe chocar.
    piezas[1].location.x -= 1
    try:
        sin_solape([(centro, piezas[1])])
    except ValueError as error:
        print("Control de interferencia detectado:", error)
    else:
        raise RuntimeError("La prueba no detecta un solape intencionado")
    finally:
        piezas[1].location.x += 1
    print("4 uniones M4 con paso de llave antes de instalar las láminas. Pruebas correctas.")


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    comprobar(Path(args[0]).resolve() if args else AQUI)
