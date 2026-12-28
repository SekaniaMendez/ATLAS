"""Adaptador Insta360 X6. Unidades de diseño y STL en milímetros.

Desde Blender, ejecutar el archivo con --python. Tras -- se puede indicar la
carpeta de salida. La función crear() añade sólo la pieza a la escena activa.
"""
import math
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Vector


OREJAS = ((192.0, -60.0), (192.0, 60.0))
LATERAL = (208.0, -100.0)
CENTRAL = (206.0, 0.0)
BASE = 11.0
ESPESOR = 6.5
DIAMETRO = 6.7
NOMBRE = 'X6_Puente_dos_orejas'


def redondear(puntos, radio):
    vertices = [Vector(p) for p in puntos]
    borde = []
    for i, p in enumerate(vertices):
        a, b = vertices[i-1] - p, vertices[(i+1) % len(vertices)] - p
        r = min(radio, a.length * .42, b.length * .42)
        ini, fin = p + a.normalized()*r, p + b.normalized()*r
        for j in range(9):
            t = j / 8
            borde.append((1-t)**2*ini + 2*t*(1-t)*p + t*t*fin)
    return borde


def prisma(nombre, puntos, z0, z1, radio):
    borde = redondear(puntos, radio)
    n = len(borde)
    verts = [(p.x, p.y, z) for z in (z0,z1) for p in borde]
    caras = [tuple(reversed(range(n))), tuple(range(n,2*n))]
    caras += [(i,(i+1)%n,n+(i+1)%n,n+i) for i in range(n)]
    m = bpy.data.meshes.new(nombre)
    m.from_pydata(verts, [], caras)
    bm = bmesh.new()
    bm.from_mesh(m)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(m)
    bm.free()
    m.update()
    o = bpy.data.objects.new(nombre,m)
    bpy.context.collection.objects.link(o)
    return o


def activar(o):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o


def booleana(o, herramienta, operacion):
    activar(o)
    mod = o.modifiers.new('Mecanizado', 'BOOLEAN')
    mod.operation = operacion
    mod.solver = 'EXACT'
    mod.object = herramienta
    bpy.ops.object.modifier_apply(modifier=mod.name)
    m = herramienta.data
    bpy.data.objects.remove(herramienta, do_unlink=True)
    bpy.data.meshes.remove(m)


def crear():
    # La cara inferior es continua. Los ensanches reciben la base de la X6.
    contorno = [(180.5,63), (181,56), (185,42), (188,29), (189.5,16),
                (189.5,-11), (186,-29), (180,-46), (180,-62),
                (185,-75), (191,-88), (192,-122), (196,-126),
                (219,-126), (224,-122), (224,-87), (218,-78),
                (208,-71), (203,-57), (202,-45), (206,-29),
                (215.5,-17), (217.5,-10), (217.5,10), (215.5,17),
                (207,29), (203,44), (203,62), (200,69),
                (185,69.5)]
    o = prisma(NOMBRE, contorno, BASE, BASE+ESPESOR, 4.5)
    # Dos nervios sólo en el brazo exterior. Los asientos de ¼ y de M6
    # permanecen al nivel Z17,5; no se requiere soporte en la impresión.
    nervios = [
        [(183,-49),(186,-46),(187,-61),(192,-74),(198,-87),
         (196,-93),(193,-90),(187,-76),(182.5,-65)],
        [(199,-48),(201,-47),(201,-62),(207,-72),(217,-83),
         (221,-88),(219,-93),(215,-89),(204,-78),(197,-66)]
    ]
    for perfil in nervios:
        nervio = prisma('Nervadura de la salida lateral', perfil,
                        BASE+ESPESOR-.4, BASE+ESPESOR+2.8, 2)
        booleana(o,nervio,'UNION')
    # La arandela M6 Ø12 apoya plana, con holgura para el vaso de la llave.
    for x,y in OREJAS:
        bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=8.5,
                                            depth=10, location=(x,y,BASE+ESPESOR+5))
        booleana(o,bpy.context.object,'DIFFERENCE')
    # Al embutir 1 mm la cabeza de cámara de Ø12×3, pasa la ficha USB
    # inferior. La goma comprimida de 1,5 mm fija el saliente a 4 mm.
    for x,y in (LATERAL, CENTRAL):
        bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=7.8, depth=8,
                                            location=(x,y,BASE+ESPESOR-1+4))
        booleana(o,bpy.context.object,'DIFFERENCE')
    for x,y in (*OREJAS, LATERAL, CENTRAL):
        bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=DIAMETRO/2,
                                            depth=16, location=(x,y,BASE+4))
        booleana(o,bpy.context.object,'DIFFERENCE')
    activar(o)
    mod=o.modifiers.new('Suavizado de aristas', 'BEVEL')
    mod.limit_method='ANGLE'
    mod.angle_limit=math.radians(32)
    mod.width=.30
    mod.segments=3
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bm=bmesh.new()
    bm.from_mesh(o.data)
    bmesh.ops.remove_doubles(bm,verts=bm.verts[:],dist=.00003)
    bmesh.ops.dissolve_degenerate(bm,edges=bm.edges[:],dist=.00003)
    bmesh.ops.recalc_face_normals(bm,faces=bm.faces[:])
    if any(not e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True)<=0:
        raise ValueError('Pieza abierta o invertida.')
    bm.to_mesh(o.data)
    bm.free()
    o.data.update()
    o['montaje_mm'] = 'Dos orejas X192, Y±60, cara inferior Z11'
    o['rosca_camara'] = '¼-20 de metal; paso libre Ø6,7. Asiento espesor 5,5 mm; goma comprimida 1,5 mm.'
    o['centro_lateral_xy_mm'] = list(LATERAL)
    o['centro_alternativo_xy_mm'] = list(CENTRAL)
    o['impresion'] = 'Cara plana inferior en la cama. PETG.'
    mat=bpy.data.materials.new('PETG · azul petróleo')
    mat.diffuse_color=(.046,.205,.233,1)
    o.data.materials.append(mat)
    return o


def guardar(destino):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    o=crear()
    s=bpy.context.scene
    s.unit_settings.system='METRIC'
    s.unit_settings.scale_length=.001
    s.unit_settings.length_unit='MILLIMETERS'
    bpy.context.preferences.filepaths.save_version=0
    activar(o)
    for pantalla in bpy.data.screens:
        for area in pantalla.areas:
            if area.type=='VIEW_3D':
                vista=area.spaces.active
                vista.shading.color_type='MATERIAL'
                vista.shading.show_cavity=True
                vista.region_3d.view_distance=235
                vista.region_3d.view_location=(203,-24,15)
                vista.region_3d.view_rotation=Vector((-.65,-.5,-1)).to_track_quat('-Z','Y')
    destino.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(destino/(NOMBRE+'.blend')),compress=True)
    lo=[min(v.co[i] for v in o.data.vertices) for i in range(3)]
    o.location=tuple(-p for p in lo)
    bpy.context.view_layer.update()
    bpy.ops.wm.stl_export(filepath=str(destino/(NOMBRE+'.stl')),
                          export_selected_objects=True, ascii_format=False,
                          use_scene_unit=False, global_scale=1.0)


if __name__=='__main__':
    args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
    guardar(Path(args[0]).resolve() if args else Path(__file__).resolve().parent)
