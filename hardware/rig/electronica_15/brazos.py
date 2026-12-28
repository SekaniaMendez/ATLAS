"""Brazos y semitapas del rig ATLAS. Coordenadas de montaje en mm."""

import math

import bmesh
import bpy


RADIO_INTERIOR = 17.75
RADIO_EXTERIOR = 24.2
MEDIA_LUZ = 1.0
ALTURA = 18.0
RADIO_M4 = 2.25
ENTRE_CARAS_TUERCA = 7.35
PROFUNDIDAD_TUERCA = 3.5


def _arco(radio, inicio, fin, pasos, centro=(0, 0)):
    return [
        (centro[0] + radio * math.cos(inicio + (fin - inicio) * i / pasos),
         centro[1] + radio * math.sin(inicio + (fin - inicio) * i / pasos))
        for i in range(pasos + 1)
    ]


def _perfil(brazo):
    """Contorno XY continuo: integra orejas, garganta y brida en el brazo."""
    extremo_interior = math.acos(MEDIA_LUZ / RADIO_INTERIOR)
    extremo_exterior = math.acos(11.0 / RADIO_EXTERIOR)
    base = [(MEDIA_LUZ, -32.7), (8.5, -32.7), (11, -30.2)]
    if brazo:
        angulo = math.radians(28)
        inferior = base + _arco(RADIO_EXTERIOR, -extremo_exterior, -angulo, 14)
        inferior += [(32, -8.3), (44, -8.3), (50, -10.5), (50, -23.5),
                     (52, -25.5), (56.5, -25.5), (58, -24)]
        exterior = inferior + [(x, -y) for x, y in reversed(inferior)]
    else:
        exterior = (base + _arco(RADIO_EXTERIOR, -extremo_exterior,
                                 extremo_exterior, 52)
                    + [(x, -y) for x, y in reversed(base)])
    perfil = exterior + _arco(RADIO_INTERIOR, extremo_interior,
                              -extremo_interior, 80)
    return perfil if brazo else [(-x, y) for x, y in reversed(perfil)]


def _prisma(nombre, contorno, bajo, alto):
    n = len(contorno)
    vertices = [(x, y, z) for z in (bajo, alto) for x, y in contorno]
    caras = [tuple(reversed(range(n))), tuple(range(n, 2 * n))]
    caras.extend((i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n))
    malla = bpy.data.meshes.new(nombre)
    malla.from_pydata(vertices, [], caras)
    malla.update()
    objeto = bpy.data.objects.new(nombre, malla)
    bpy.context.collection.objects.link(objeto)
    return objeto


def _activar(objeto):
    bpy.ops.object.select_all(action='DESELECT')
    objeto.select_set(True)
    bpy.context.view_layer.objects.active = objeto


def _restar(objeto, herramienta):
    _activar(objeto)
    mod = objeto.modifiers.new('Corte', 'BOOLEAN')
    mod.operation = 'DIFFERENCE'
    mod.solver = 'MANIFOLD'
    mod.object = herramienta
    bpy.ops.object.modifier_apply(modifier=mod.name)
    malla = herramienta.data
    bpy.data.objects.remove(herramienta, do_unlink=True)
    bpy.data.meshes.remove(malla)


def _taladro_x(objeto, x1, x2, y, radio, lados):
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=lados, radius=radio, depth=x2 - x1,
        location=((x1 + x2) / 2, y, 0), rotation=(0, math.pi / 2, 0))
    _restar(objeto, bpy.context.object)


def _pieza(brazo):
    nombre = 'Brazo con media abrazadera' if brazo else 'Semitapa de abrazadera'
    pieza = _prisma(nombre, _perfil(brazo), -ALTURA / 2, ALTURA / 2)
    _activar(pieza)
    mod = pieza.modifiers.new('Cantos de contacto', 'BEVEL')
    mod.width = 0.65
    mod.segments = 3
    mod.limit_method = 'ANGLE'
    bpy.ops.object.modifier_apply(modifier=mod.name)
    radio_tuerca = ENTRE_CARAS_TUERCA / math.sqrt(3)
    for lado in (-1, 1):
        _taladro_x(pieza, -12, 12, lado * 27, RADIO_M4, 48)
        if brazo:
            _taladro_x(pieza, 11 - PROFUNDIDAD_TUERCA, 12, lado * 27,
                       radio_tuerca, 6)
            _taladro_x(pieza, 48, 59, lado * 18, RADIO_M4, 48)
            _taladro_x(pieza, 49, 50 + PROFUNDIDAD_TUERCA, lado * 18,
                       radio_tuerca, 6)
    if brazo:
        # Ojal pasante en Z para una brida o cinta de cableado.
        contorno = (_arco(2.25, -math.pi / 2, math.pi / 2, 20, (39, 0))
                    + _arco(2.25, math.pi / 2, 3 * math.pi / 2, 20, (29.5, 0)))
        _restar(pieza, _prisma('Ojal', contorno, -10, 10))
    bm = bmesh.new()
    bm.from_mesh(pieza.data)
    bmesh.ops.dissolve_degenerate(bm, dist=1e-5, edges=list(bm.edges))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    if not all(e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0:
        bm.free()
        raise ValueError(f'Malla abierta o invertida en {nombre}')
    bm.to_mesh(pieza.data)
    bm.free()
    pieza.data.update()
    pieza['luz_entre_mitades_mm'] = 2 * MEDIA_LUZ
    pieza['diametro_para_forro_mm'] = 2 * RADIO_INTERIOR
    return pieza


def crear():
    """Devuelve (identificador de impresión, objeto en coordenadas de montaje)."""
    piezas = []
    for brazo, slug in ((True, 'brazo'), (False, 'semitapa')):
        inferior = _pieza(brazo)
        superior = inferior.copy()
        bpy.context.collection.objects.link(superior)
        for pieza, altura in ((inferior, 16), (superior, 87)):
            pieza.location.z = altura
            piezas.append((slug, pieza))
    bpy.context.view_layer.update()
    return piezas
