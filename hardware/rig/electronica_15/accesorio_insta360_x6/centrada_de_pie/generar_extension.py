"""Extensión central para el puente X6 montado debajo de las orejas.

Todas las cotas se expresan en mm en el sistema de coordenadas del rig.
La función crear() añade únicamente la pieza a la escena activa. Al ejecutar
el script con Blender, se guardan STL y BLEND en el destino pasado con --.
"""
import math
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Vector

NOMBRE = "X6_Extension_centrada"
ANCLAJE = (206.0, 0.0)
CAMARA = (246.0, 0.0)
Z_SUPERIOR = -31.5
Z_INFERIOR = -38.0


def activar(objeto):
    bpy.ops.object.select_all(action="DESELECT")
    objeto.select_set(True)
    bpy.context.view_layer.objects.active = objeto


def prisma(nombre, puntos, z0, z1, radio):
    vertices = [Vector(p) for p in puntos]
    borde = []
    for i, p in enumerate(vertices):
        a = vertices[i-1] - p
        b = vertices[(i+1) % len(vertices)] - p
        r = min(radio, .41*a.length, .41*b.length)
        ini, fin = p+a.normalized()*r, p+b.normalized()*r
        for j in range(7):
            t = j / 6
            borde.append((1-t)**2*ini + 2*t*(1-t)*p + t*t*fin)
    n = len(borde)
    verts = [(p.x,p.y,z) for z in (z0,z1) for p in borde]
    caras = [tuple(reversed(range(n))), tuple(range(n,2*n))]
    caras.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    malla = bpy.data.meshes.new(nombre)
    malla.from_pydata(verts,[],caras)
    bm=bmesh.new()
    bm.from_mesh(malla)
    bmesh.ops.recalc_face_normals(bm,faces=bm.faces[:])
    bm.to_mesh(malla)
    bm.free()
    malla.update()
    pieza=bpy.data.objects.new(nombre,malla)
    bpy.context.collection.objects.link(pieza)
    return pieza


def cilindro(xy, radio, z0, z1):
    x, y = xy
    bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=radio,depth=z1-z0,
                                        location=(x,y,(z0+z1)/2))
    return bpy.context.object


def mecanizar(pieza, herramienta, operacion):
    activar(pieza)
    mod = pieza.modifiers.new("Tallado", "BOOLEAN")
    mod.operation = operacion
    mod.solver = "EXACT"
    mod.object = herramienta
    bpy.ops.object.modifier_apply(modifier=mod.name)
    m = herramienta.data
    bpy.data.objects.remove(herramienta,do_unlink=True)
    bpy.data.meshes.remove(m)


def crear():
    contorno = [(180,-22.5), (182.5,-25.5), (192,-25.5), (203,-22),
                (216,-15), (229,-14.5), (266,-14.5), (271.5,-11),
                (271.5,11), (266,14.5), (229,14.5), (216,15),
                (203,22), (192,25.5), (182.5,25.5), (180,22.5),
                (180,11), (185,6), (185,-6), (180,-11)]
    pieza = prisma(NOMBRE,contorno,Z_INFERIOR,Z_SUPERIOR,3.5)
    # Los perfiles de tope proceden de la intersección real a media altura
    # del borde posterior del puente volteado. Cada cara deja 0,30 mm.
    pestanas = [
        [(181.8,-23.7),(188.30,-23.7),(188.62,-21),(188.93,-18),
         (189.04,-16.6),(181.8,-16.6)],
        [(181.8,16.6),(188.12,16.6),(186.75,23.7),(181.8,23.7)]]
    for perfil in pestanas:
        tope = prisma('Tope contra giro',perfil,Z_SUPERIOR-.4,Z_SUPERIOR+5,1)
        mecanizar(pieza,tope,'UNION')

    # El resalte encaja en el cajeado fotográfico existente de Ø15,6 × 1.
    resalte = cilindro(ANCLAJE,7.5,Z_SUPERIOR-.4,Z_SUPERIOR+.75)
    mecanizar(pieza,resalte,'UNION')
    for centro in (ANCLAJE,CAMARA):
        mecanizar(pieza,cilindro(centro,3.35,Z_INFERIOR-2,Z_SUPERIOR+3),'DIFFERENCE')
    # El asiento queda a 5,5 mm de la cara de apoyo del equipo.
    mecanizar(pieza,cilindro(CAMARA,7.8,Z_INFERIOR-1,Z_INFERIOR+1),'DIFFERENCE')
    activar(pieza)
    mod = pieza.modifiers.new("Aristas de impresión","BEVEL")
    mod.width=.20
    mod.segments=3
    mod.limit_method="ANGLE"
    mod.angle_limit=math.radians(34)
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bm=bmesh.new()
    bm.from_mesh(pieza.data)
    bmesh.ops.remove_doubles(bm,verts=bm.verts[:],dist=.00002)
    bmesh.ops.dissolve_degenerate(bm,edges=bm.edges[:],dist=.00002)
    bmesh.ops.recalc_face_normals(bm,faces=bm.faces[:])
    if any(not e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True)<=0:
        raise ValueError('La extensión tiene una malla abierta o invertida.')
    bm.to_mesh(pieza.data)
    bm.free()
    pieza.data.update()
    pieza['anclaje_puente_xy_mm'] = list(ANCLAJE)
    pieza['tornillo_camara_xy_mm'] = list(CAMARA)
    pieza['plano_apoyo_del_equipo_mm'] = Z_SUPERIOR
    pieza['impresion'] = 'Cara ancha inferior en la cama; resalte y dos pestañas arriba.'
    material=bpy.data.materials.new('PETG · azul petróleo')
    material.diffuse_color=(.046,.205,.233,1)
    pieza.data.materials.append(material)
    return pieza


def guardar(destino):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    pieza=crear()
    s=bpy.context.scene
    s.unit_settings.system='METRIC'
    s.unit_settings.scale_length=.001
    s.unit_settings.length_unit='MILLIMETERS'
    bpy.context.preferences.filepaths.save_version=0
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                vista=area.spaces.active
                vista.shading.color_type='MATERIAL'
                vista.shading.show_cavity=True
                vista.region_3d.view_distance=131
                vista.region_3d.view_location=(224,0,-32)
                vista.region_3d.view_rotation=Vector((-.55,-.7,-1)).to_track_quat('-Z','Y')
    destino.mkdir(parents=True,exist_ok=True)
    activar(pieza)
    bpy.ops.wm.save_as_mainfile(filepath=str(destino/(NOMBRE+'.blend')),compress=True)
    pieza.location=tuple(-min(v.co[i] for v in pieza.data.vertices) for i in range(3))
    bpy.context.view_layer.update()
    bpy.ops.wm.stl_export(filepath=str(destino/(NOMBRE+'.stl')),export_selected_objects=True,
                          ascii_format=False,use_scene_unit=False,global_scale=1)


if __name__=="__main__":
    args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
    guardar(Path(args[0]).resolve() if args else Path(__file__).resolve().parent)
