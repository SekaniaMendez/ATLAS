"""Chasis 01 en tres piezas. Blender 5.2, coordenadas del rig en milímetros.

blender -b --factory-startup --python-exit-code 1 --python dividir.py
"""
from itertools import product
from math import pi
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector

AQUI = Path(__file__).resolve().parent
sys.path[:0] = [str(AQUI), str(AQUI.parent), str(AQUI.parent.parent)]
import chasis
import equipos
import generar
import planchas
import tornilleria
import validate_stl
from build_print_kit import box, cut, cyl, join

CENTRO = "01A_Centro_x1"
ALAS = {-1: "01B_Ala_bateria_x1", 1: "01C_Ala_fusibles_x1"}
Y_UNION = 58.5
ALTURAS = (-16, -1)
HOLGURA = 0.30  # por lado en el encaje
EJES = [(s * Y_UNION, z) for s, z in product(ALAS, ALTURAS)]


def placa(nombre, lado, perfil, x0, x1):
    contorno = chasis.redondear([(lado * y, z) for y, z in perfil], 2.6)
    return chasis.prisma(nombre, contorno, x0, x1, "X")


def guia(y, alojamiento=False):
    # La guía se imprime hacia arriba en 01A. La cavidad se abre hacia
    # la trasera del ala, con 0,5 mm de margen al fondo para apoyar a ras.
    h = HOLGURA if alojamiento else 0
    perfil = chasis.rect(y - 4.5 - h, -11 - h, y + 4.5 + h, -6 + h, 1.3 + h)
    return chasis.prisma("Guía", perfil, 63.5, 67 if alojamiento else 66.5, "X")


def ala(original, lado):
    pieza = original.copy()
    pieza.data = original.data.copy()
    bpy.context.collection.objects.link(pieza)
    pieza.name = ALAS[lado]
    # Extraer el par de carriles completo, incluidos sus asientos M3.
    cut(pieza, box("Separar", (110, -80 * lado, 40), (240, 300, 200)))
    cut(pieza, box("Retirar raíz", (55, 90 * lado, 0), (20, 80, 80)))
    extremo = 98.5 if lado < 0 else 111.5
    perfil = [(51, 5), (51, -22), (65, -22), (76, -15.5),
              (extremo - 4, -15.5), (extremo, -11), (extremo, 5)]
    join(pieza, placa("Brida de 5 mm", lado, perfil, 64, 69))
    cut(pieza, guia(lado * Y_UNION, True))
    return pieza


def crear():
    centro = chasis.estructura()
    centro.name = CENTRO
    alas = {s: ala(centro, s) for s in ALAS}
    for s, pieza in alas.items():
        # Se mantienen la espina, las ventanas y los dos carriles centrales.
        cut(centro, box("Retirar ala", (110, 137 * s, 40), (240, 160, 200)))
        perfil = [(38, -4), (38, -8), (51, -22), (66, -22),
                  (66, 7), (57, 24), (52, 24), (52, -4)]
        join(centro, placa("Brida de 6 mm", s, perfil, 58, 64))
        join(centro, guia(s * Y_UNION))
        for z, pieza_a_perforar in product(ALTURAS, (centro, pieza)):
            cut(pieza_a_perforar, cyl("Paso M4", (63, s * Y_UNION, z), 2.25, 18, "X", 48))
    bpy.context.view_layer.update()
    return [centro, alas[-1], alas[1]]


def herrajes():
    acero = equipos.acabado("Acero pavonado", (.055, .07, .085), .25, .7)
    cinc = equipos.acabado("Acero cincado", (.48, .53, .56), .28, .75)
    nailon = equipos.acabado("Anillo", (.03, .06, .21), .42)
    arandela = tornilleria._arandela(4, cinc)
    elementos = [
        (69.8, tornilleria._tornillo(4, 20, acero)), (69, arandela),
        (57.2, arandela), (57.2, tornilleria._autoblocante(cinc, nailon)),
    ]
    piezas = []
    for y, z in EJES:
        for x, malla in elementos:
            obj = bpy.data.objects.new(malla.name, malla)
            bpy.context.collection.objects.link(obj)
            obj.location = (x, y, z)
            obj.rotation_euler.y = pi / 2
            obj["imprimible"] = False
            piezas.append(obj)
    bpy.context.view_layer.update()
    return piezas


def exportar(piezas, destino):
    # Transformaciones exactas: centro sobre la trasera, alas sobre Z=5.
    trasera = Matrix(((0, 0, -1), (0, 1, 0), (1, 0, 0)))
    invertida = Matrix.Diagonal((1, -1, -1))
    for pieza in piezas:
        ruta = destino / (pieza.name + ".stl")
        rotacion = trasera if pieza.name == CENTRO else invertida
        generar.exportar(pieza, pieza.name, ruta, rotacion)
        informe = validate_stl.inspect_file(ruta)
        if not informe["valid"] or max(informe["dimensions_mm"]) > 140:
            raise ValueError(informe)
        print(ruta.name, informe["dimensions_mm"], informe["triangles"], flush=True)
    planchas.generar(destino)


def escena(piezas, metal, destino):
    escena = bpy.context.scene
    escena.unit_settings.system = "METRIC"
    escena.unit_settings.scale_length = .001
    escena.unit_settings.length_unit = "MILLIMETERS"
    escena.frame_end = 72
    escena.timeline_markers.new("Montado", frame=1)
    escena.timeline_markers.new("Despiece", frame=72)
    colores = [("Centro", (.022, .16, .19)), ("Batería", (.83, .215, .036)),
               ("Fusibles", (.055, .32, .68))]
    for pieza, (nombre, color) in zip(piezas, colores):
        pieza.data.materials.clear()
        pieza.data.materials.append(equipos.acabado(nombre, color, .4, .08))
        pieza["Fabricación"] = pieza.name + ".stl"
    # Primero se separan las alas en X hasta liberar las guías y los M4.
    # Las tuercas y sus arandelas quedan en la cara trasera del centro.
    moviles = [(piezas[1], -1), (piezas[2], 1)]
    moviles.extend((o, 1 if o.location.y > 0 else -1) for o in metal if o.location.x >= 69)
    for objeto, lado in moviles:
        inicial = objeto.location.copy()
        for fotograma, desplazamiento in [(1, (0,0,0)), (25, (22,0,0)), (72, (22,72*lado,0))]:
            objeto.location = inicial + Vector(desplazamiento)
            objeto.keyframe_insert(data_path="location", frame=fotograma)

    cam = generar.estudio(escena)
    escena.render.resolution_x = 1800
    escena.render.resolution_y = 1040
    escena.cycles.samples = 12
    escena.view_settings.exposure = .45
    centro, giro, escala = generar.encuadrar(escena, cam, 1, (5, -3.5, 3.4))
    generar.encuadrar(escena, cam, 72, (7, -2.1, 4.2))
    escena.frame_set(1)
    for pantalla in bpy.data.screens:
        for area in pantalla.areas:
            if area.type == "VIEW_3D":
                vista = area.spaces.active
                vista.clip_end = 4000
                vista.shading.color_type = "MATERIAL"
                vista.shading.show_cavity = True
                vista.overlay.show_overlays = False
                vista.region_3d.view_distance = escala * 1.15
                vista.region_3d.view_location = centro
                vista.region_3d.view_rotation = giro
                vista.region_3d.view_perspective = "ORTHO"
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = None
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.outliner.orphans_purge(do_recursive=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(destino / "ATLAS-Chasis-01.blend"), compress=True)
    for fotograma, nombre in [(1, "Montado"), (72, "Despiece")]:
        escena.frame_set(fotograma)
        escena.render.filepath = str(destino / (nombre + ".png"))
        bpy.ops.render.render(write_still=True)


def main(destino):
    destino.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    generar.activar(generar.coleccion("01 · Imprimir una de cada"))
    piezas = crear()
    exportar(piezas, destino)
    generar.activar(generar.coleccion("02 · Tornillería de referencia"))
    metal = herrajes()
    escena(piezas, metal, destino)


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    main(Path(args[0]).resolve() if args else AQUI)
