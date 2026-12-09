"""Cabezal del MID-360. Geometría en milímetros, con el bastón sobre el eje Z."""

import math
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix


ANGULO = math.radians(15)
CENTRO = (132.0, 0.0, 82.0)  # Centro de la cara superior de la chapa.
BASE_APOYO = CENTRO[2] - 33.0
ALTURAS_ANCLAJE = (BASE_APOYO + 11, BASE_APOYO + 31)
ESPESOR_CHAPA = 3.0
ESPESOR_ALA = 8.0  # Medido perpendicularmente a la chapa.
ANCHO_APOYO = 14.0
LADO_CHAPA = 124.0
CHAFLAN = 5.0
TALADROS = [(x, y, 3.4) for x in (-24, 24) for y in (-18, 18)]
TALADROS += [(x, y, 4.5) for x in (-49, 49) for y in (-49, 49)]


def _esquinas():
    a = LADO_CHAPA / 2
    b = a - CHAFLAN
    return [(-b, -a), (b, -a), (a, -b), (a, b),
            (b, a), (-b, a), (-a, b), (-a, -b)]


def _altura(x, espesor):
    """Plano paralelo a la chapa, desplazado según su normal local."""
    return CENTRO[2] - (x - CENTRO[0]) * math.tan(ANGULO) - espesor / math.cos(ANGULO)


def _punto(u, v, w):
    """Coordenadas de chapa (u hacia el M12, w normal) a ensamblaje."""
    return (CENTRO[0] + math.cos(ANGULO) * u + math.sin(ANGULO) * w,
            v,
            CENTRO[2] - math.sin(ANGULO) * u + math.cos(ANGULO) * w)


def _prisma(nombre, perfil, inferior, superior):
    """Extruye las dos caras definidas por las funciones de coordenadas."""
    n = len(perfil)
    vertices = [cara(a, b) for cara in (inferior, superior) for a, b in perfil]
    caras = [tuple(range(n)), tuple(range(n, 2 * n))]
    caras.extend((i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n))
    malla = bpy.data.meshes.new(nombre)
    malla.from_pydata(vertices, [], caras)
    bm = bmesh.new()
    bm.from_mesh(malla)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(malla)
    bm.free()
    malla.update()
    objeto = bpy.data.objects.new(nombre, malla)
    bpy.context.collection.objects.link(objeto)
    return objeto


def _activar(objeto):
    bpy.ops.object.select_all(action="DESELECT")
    objeto.select_set(True)
    bpy.context.view_layer.objects.active = objeto


def _cortar(objeto, herramienta):
    _activar(objeto)
    mod = objeto.modifiers.new("Mecanizado", "BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.solver = "EXACT"
    mod.object = herramienta
    bpy.ops.object.modifier_apply(modifier=mod.name)
    malla = herramienta.data
    bpy.data.objects.remove(herramienta, do_unlink=True)
    bpy.data.meshes.remove(malla)


def _taladro(objeto, centro, diametro, largo, giro):
    bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=diametro / 2,
                                        depth=largo, location=centro,
                                        rotation=(0, giro, 0))
    _cortar(objeto, bpy.context.object)


def _chapa():
    chapa = _prisma("Chapa de aluminio · 124 × 124 × 3 mm", _esquinas(),
                    lambda u, v: _punto(u, v, -ESPESOR_CHAPA),
                    lambda u, v: _punto(u, v, 0))
    for u, v, diametro in TALADROS:
        _taladro(chapa, _punto(u, v, -ESPESOR_CHAPA / 2), diametro,
                 ESPESOR_CHAPA + 4, ANGULO)
    chapa["material_fabricacion"] = "Aluminio plano de 3 mm"
    return chapa


def _perfil_lateral(nombre, perfil, y0, y1):
    return _prisma(nombre, perfil,
                   lambda x, z: (x, y0, z), lambda x, z: (x, y1, z))


def _apoyo():
    # La cara inferior del ala deja planos de asiento para las arandelas M4.
    bajo = ESPESOR_ALA + ESPESOR_CHAPA
    perfil = [(64, BASE_APOYO), (76, BASE_APOYO), (145, BASE_APOYO+15), (151, _altura(151, bajo)),
              (186.5, _altura(186.5, bajo)), (188.5, _altura(188.5, bajo) + 1.5),
              (188.5, _altura(188.5, ESPESOR_CHAPA)),
              (64, _altura(64, ESPESOR_CHAPA))]
    pieza = _perfil_lateral("Apoyo lateral del cabezal", perfil,
                            -ANCHO_APOYO / 2, ANCHO_APOYO / 2)
    # Ventana de servicio bajo el tornillo próximo al chasis.
    ventana = [(75.3, BASE_APOYO+11), (79, BASE_APOYO+8), (129, BASE_APOYO+20), (129, _altura(129, bajo) - 1.0),
               (127, _altura(127, bajo)), (76.5, _altura(76.5, bajo)),
               (75.3, _altura(75.3, bajo) - 1.5)]
    _cortar(pieza, _perfil_lateral("Ventana", ventana, -9, 9))
    _activar(pieza)
    bisel = pieza.modifiers.new("Cantos", "BEVEL")
    bisel.width = 0.65
    bisel.segments = 3
    bisel.limit_method = "ANGLE"
    bpy.ops.object.modifier_apply(modifier=bisel.name)

    for u in (-49, 49):
        _taladro(pieza, _punto(u, 0, -ESPESOR_CHAPA - ESPESOR_ALA / 2), 4.5, 13, ANGULO)

    # Las caras horizontales de la ranura retienen la tuerca hexagonal.
    # El fondo en V centra la tuerca con el eje del tornillo.
    entre_caras = 7.4
    r = entre_caras / math.sqrt(3)
    for z in ALTURAS_ANCLAJE:
        _taladro(pieza, (69.8, 0, z), 4.5, 15.5, math.pi / 2)
        alojamiento = [(-r, z), (-r / 2, z - entre_caras / 2),
                       (8, z - entre_caras / 2), (8, z + entre_caras / 2),
                       (-r / 2, z + entre_caras / 2)]
        _cortar(pieza, _prisma("Ranura de tuerca M4", alojamiento,
                              lambda y, h: (70.2, y, h),
                              lambda y, h: (73.8, y, h)))
    pieza["orientacion_impresion"] = "Lateral plano Y negativo contra la cama"
    return pieza


def _verificar(objeto):
    bm = bmesh.new()
    bm.from_mesh(objeto.data)
    bmesh.ops.dissolve_degenerate(bm, dist=1e-5, edges=list(bm.edges))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    if not all(e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0:
        bm.free()
        raise ValueError(f"Malla del cabezal abierta o invertida: {objeto.name}")
    bm.to_mesh(objeto.data)
    bm.free()
    objeto.data.update()


def crear():
    """Devuelve los tres objetos montados. Las dos cartelas son idénticas."""
    chapa = _chapa()
    apoyo = _apoyo()
    for objeto in (chapa, apoyo):
        _verificar(objeto)
    # Centrar el origen simplifica el giro de cada apoyo en el laminador.
    apoyo.data.transform(Matrix.Translation((-64, 0, -BASE_APOYO)))
    otro_apoyo = apoyo.copy()
    bpy.context.collection.objects.link(otro_apoyo)
    for pieza, y in ((apoyo, -49), (otro_apoyo, 49)):
        pieza.location = (64, y, BASE_APOYO)
    bpy.context.view_layer.update()
    return [("metal_placa_inclinada", chapa),
            ("apoyo_cabezal", apoyo), ("apoyo_cabezal", otro_apoyo)]


def plantilla(path):
    """Escribe el contorno y el taladrado nominal en DXF ASCII 1:1, en mm."""
    datos = []

    def grupos(*pares):
        for codigo, valor in pares:
            datos.extend((str(codigo), str(valor)))

    grupos((0, "SECTION"), (2, "HEADER"), (9, "$ACADVER"), (1, "AC1015"),
           (9, "$INSUNITS"), (70, 4), (9, "$MEASUREMENT"), (70, 1),
           (0, "ENDSEC"), (0, "SECTION"), (2, "ENTITIES"))
    esquinas = _esquinas()
    for i, (x, y) in enumerate(esquinas):
        u, v = esquinas[(i + 1) % len(esquinas)]
        grupos((0, "LINE"), (100, "AcDbEntity"), (8, "0"), (100, "AcDbLine"),
               (10, x), (20, y), (30, 0), (11, u), (21, v), (31, 0))
    for x, y, diametro in TALADROS:
        grupos((0, "CIRCLE"), (100, "AcDbEntity"), (8, "0"),
               (100, "AcDbCircle"), (10, x), (20, y), (30, 0), (40, diametro / 2))
    grupos((0, "ENDSEC"), (0, "EOF"))
    Path(path).write_text("\n".join(datos) + "\n", encoding="ascii")
