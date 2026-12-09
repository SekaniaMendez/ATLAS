"""Genera el ensamblaje Blender, los STL orientados y la plantilla de la chapa.

Blender 5.2 · --python generar.py -- <directorio de entrega> <directorio de piezas>
"""
import math
import struct
import sys
from collections import Counter
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import brazos
import cabezal
import chasis
import equipos
import cuna
import soporte_foto
import tornilleria

PASOS = {
    "chasis": (32,0,0), "brazo": (12,0,0), "semitapa": (-17,0,0),
    "apoyo_cabezal": (32,0,36), "metal_placa_inclinada": (32,0,72),
    "lamina_pi": (105,0,-8), "lamina_bateria": (35,-45,12),
    "lamina_fusibles": (35,45,12),
    "mensula_foto": (35,0,-29), "balancin_foto": (75,0,-34),
    cuna.CUERPO: (122,0,-30), cuna.MORDAZA: (122,0,0),
}
ARCHIVOS = {
    "chasis": "01_Chasis", "brazo": "02_Brazo", "semitapa": "03_Semitapa",
    "lamina_pi": "04_Lamina_Pi", "lamina_bateria": "05_Lamina_bateria",
    "lamina_fusibles": "06_Lamina_fusibles", "apoyo_cabezal": "07_Apoyo_cabezal",
    "mensula_foto":"08_Mensula_foto", "balancin_foto":"09_Balancin_foto",
    cuna.CUERPO: "10_Cuna_iPhone", cuna.MORDAZA: "11_Mordaza_iPhone",
}


def coleccion(nombre):
    c = bpy.data.collections.new(nombre)
    bpy.context.scene.collection.children.link(c)
    return c


def activar(c):
    bpy.context.view_layer.active_layer_collection = bpy.context.view_layer.layer_collection.children[c.name]


def mover(o,c):
    if c not in list(o.users_collection):
        c.objects.link(o)
    for anterior in list(o.users_collection):
        if anterior!=c:
            anterior.objects.unlink(o)


def animar(objeto, desplazamiento):
    inicio = objeto.location.copy()
    objeto.keyframe_insert(data_path="location",frame=1,group="Despiece")
    objeto.location = inicio + Vector(desplazamiento)
    objeto.keyframe_insert(data_path="location",frame=72,group="Despiece")
    objeto.location = inicio


def orientacion_impresion(slug):
    if slug=="chasis" or slug.startswith("cuna_"):
        return Matrix.Rotation(-math.pi/2,3,'Y')
    if slug=="apoyo_cabezal":
        return Matrix.Rotation(math.pi/2,3,'X')
    if slug in ("lamina_bateria", "lamina_fusibles"):
        return Matrix.Rotation(math.copysign(math.pi/2,chasis.HUELLAS[slug][0]),3,'X')
    if slug=="balancin_foto":
        return Matrix.Rotation(math.pi/2,3,'Y')
    return Matrix.Identity(3)


def exportar(objeto,slug,ruta,orientacion=None):
    rot = orientacion_impresion(slug) if orientacion is None else orientacion
    bm = bmesh.new()
    bm.from_mesh(objeto.data)
    bmesh.ops.remove_doubles(bm,verts=bm.verts[:],dist=.00006)
    bmesh.ops.dissolve_degenerate(bm,edges=bm.edges[:],dist=.00006)
    bmesh.ops.recalc_face_normals(bm,faces=bm.faces[:])
    bmesh.ops.triangulate(bm,faces=bm.faces[:])
    if not all(e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0:
        raise RuntimeError("Malla abierta o invertida: "+slug)
    mat = rot.to_4x4() @ objeto.matrix_world
    bmesh.ops.transform(bm, matrix=mat, verts=bm.verts[:])
    esquina=Vector(tuple(min(v.co[a] for v in bm.verts) for a in range(3)))
    with ruta.open("wb") as f:
        f.write("ATLAS | unidades mm | cara de impresion en Z0".encode().ljust(80,b" "))
        f.write(struct.pack("<I",len(bm.faces)))
        for cara in bm.faces:
            a,b,c = [v.co-esquina for v in cara.verts]
            normal=(b-a).cross(c-a).normalized()
            f.write(struct.pack("<12fH",*normal,*a,*b,*c,0))
    bm.free()


def iluminar(pos,potencia,tam,color,destino):
    luz = bpy.data.lights.new("Softbox",type="AREA")
    luz.shape="DISK"
    luz.energy=potencia
    luz.size=tam
    luz.color=color
    o=bpy.data.objects.new("Luz de estudio",luz)
    bpy.context.collection.objects.link(o)
    o.location=pos
    o.rotation_euler=(Vector(destino)-o.location).to_track_quat('-Z','Y').to_euler()


def estudio(scene):
    activar(coleccion("05  ·  Estudio"))
    scene.render.engine='CYCLES'
    scene.cycles.device='CPU'
    scene.cycles.samples=20
    scene.cycles.use_denoising=True
    scene.render.resolution_x=1150
    scene.render.resolution_y=1050
    scene.render.resolution_percentage=100
    scene.render.film_transparent=True
    scene.render.image_settings.color_mode='RGBA'
    scene.render.image_settings.file_format='PNG'
    scene.world=bpy.data.worlds.new("Luz envolvente")
    scene.world.use_nodes=True
    scene.world.node_tree.nodes['Background'].inputs['Color'].default_value=(.78,.86,1,1)
    scene.world.node_tree.nodes['Background'].inputs['Strength'].default_value=.46
    scene.view_settings.view_transform="AgX"
    target=(96,0,92)
    for pos,energy,size,color in [
        ((280,-315,460),4200000,310,(1,.93,.81)),
        ((-150,180,310),3600000,260,(.74,.87,1)),
        ((400,280,155),2000000,260,(.90,.96,1)),
        ((145,-330,45),620000,190,(.85,.97,1))]:
        iluminar(pos,energy,size,color,target)
    cam=bpy.data.objects.new("Cámara · conjunto y despiece", bpy.data.cameras.new("Axonométrica"))
    bpy.context.collection.objects.link(cam)
    cam.data.type='ORTHO'
    cam.data.clip_end=3000
    scene.camera=cam
    return cam


def encuadrar(scene,cam,frame,direccion):
    scene.frame_set(frame)
    dg=bpy.context.evaluated_depsgraph_get()
    d=Vector(direccion).normalized()
    q=(-d).to_track_quat('-Z','Y')
    derecha=q@Vector((1,0,0))
    arriba=q@Vector((0,1,0))
    puntos=[]
    for o in scene.objects:
        if o.type not in ('MESH','FONT','CURVE') or o.hide_render:
            continue
        e=o.evaluated_get(dg)
        puntos.extend(e.matrix_world@Vector(p) for p in e.bound_box)
    ejes=[(min(p.dot(v) for p in puntos),max(p.dot(v) for p in puntos)) for v in (derecha,arriba,d)]
    centro=sum((v*((a+b)/2) for v,(a,b) in zip((derecha,arriba,d),ejes)),Vector())
    w,h=[b-a for a,b in ejes[:2]]
    escala=max(w,h*scene.render.resolution_x/scene.render.resolution_y)*1.055
    cam.location=centro+d*670
    cam.rotation_euler=q.to_euler()
    cam.data.ortho_scale=escala
    for prop in ('location','rotation_euler'):
        cam.keyframe_insert(data_path=prop,frame=frame)
    cam.data.keyframe_insert(data_path="ortho_scale",frame=frame)
    return centro,q,escala


def mostrar_solo(scene,raices):
    visibles=set(raices)
    for o in raices:
        visibles.update(o.children_recursive)
    for o in scene.objects:
        if o.type in ('MESH','FONT','CURVE'):
            o.hide_render=o not in visibles


def main(salida,piezas):
    salida.mkdir(parents=True,exist_ok=True)
    piezas.mkdir(parents=True,exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.name="ATLAS · rig compacto de electrónica"
    scene.unit_settings.system="METRIC"
    scene.unit_settings.scale_length=.001
    scene.unit_settings.length_unit="MILLIMETERS"
    scene.render.fps=24
    scene.frame_start=1
    scene.frame_end=72
    scene.timeline_markers.new("MONTADO",frame=1)
    scene.timeline_markers.new("DESPIECE",frame=72)
    scene["Vistas"]="Fotograma 1 · montado   /   72 · despiece"
    scene["Cabeceo exterior (grados)"]=15
    scene["Circunferencia nominal del bastón (mm)"]=106
    scene["Separación entre abrazaderas (mm)"]=71
    impresas=coleccion("01  ·  Piezas impresas")
    activar(impresas)
    soporte_movil=[]
    partes=chasis.crear()+brazos.crear()+cabezal.crear()+soporte_foto.crear()
    piezas_cuna=cuna.crear()
    desplazamiento=Vector(soporte_foto.DESPLAZAMIENTO_CUNA)
    for slug,o in piezas_cuna:
        o.location+=desplazamiento
    partes+=piezas_cuna
    materiales={k:equipos.acabado(k,rgb,rug,metal) for k,rgb,rug,metal in [
        ("Polímero · verde petróleo",(.028,.128,.146),.37,.10),
        ("Polímero · grafito",(.037,.052,.066),.43,.08),
        ("Polímero · arcilla",(.56,.155,.042),.39,.07),
        ("Aluminio · natural",(.51,.57,.60),.30,.74)]}
    pet,carbon,arcilla,al=list(materiales.values())
    metal=coleccion("02  ·  Chapa mecanizada")
    counts=Counter(slug for slug,o in partes)
    escritos=set()
    bpy.context.view_layer.update()
    for slug,o in partes:
        es_chapa=slug.startswith("metal_")
        mat = al if es_chapa else (carbon if slug in ("brazo","semitapa","balancin_foto") else
                                  arcilla if slug.startswith("lamina") or slug==cuna.MORDAZA else pet)
        o.data.materials.clear()
        o.data.materials.append(mat)
        if es_chapa:
            mover(o,metal)
        else:
            filename=ARCHIVOS[slug]+"_x"+str(counts[slug])+".stl"
            o["Fabricación"]=filename
            if slug not in escritos:
                exportar(o,slug,piezas/filename)
                escritos.add(slug)
        animar(o,PASOS[slug])
        if slug=="balancin_foto" or slug in {p[0] for p in piezas_cuna}:
            soporte_movil.append(o)
    cabezal.plantilla(piezas/"Chapa_MID360_3mm.dxf")
    activar(coleccion("03  ·  Equipos de referencia"))
    palo,sensor,bat,fus,pi=equipos.crear()
    telefono=equipos.iphone()
    telefono.location+=desplazamiento
    animar(telefono,(173,0,-30))
    soporte_movil.append(telefono)
    for o,d in [(sensor,(32,0,122)),(bat,(35,-86,34)),(fus,(35,86,34)),(pi,(110,0,24))]:
        animar(o,d)
    activar(coleccion("04  ·  Herrajes, forros y cinta"))
    herrajes=tornilleria.crear()
    for grupo,objetos in herrajes.items():
        for o in objetos:
            animar(o,PASOS[grupo])
    herrajes_cuna=cuna.herrajes()
    for slug,o in herrajes_cuna:
        o.location+=desplazamiento
    herrajes_foto=soporte_foto.herrajes()+herrajes_cuna
    for slug,o in herrajes_foto:
        animar(o,PASOS[slug])
        if slug!="mensula_foto":
            soporte_movil.append(o)
    cinta=equipos.acabado("Cinta Pi · gris",(.07,.079,.071),.75)
    for x in (91,159):
        for y in (-29,29):
            o=chasis.box("Adhesivo Pi · 1 mm",(x,y,12.5),(19,7,1))
            o.data.materials.append(cinta)
            animar(o,PASOS["lamina_pi"])
    control=bpy.data.objects.new("Ajuste · inclinación iPhone",None)
    impresas.objects.link(control)
    control.location=soporte_foto.PIVOTE
    control.empty_display_type='ARROWS'
    control.empty_display_size=12
    control["Paso de inclinación"]=0
    control.id_properties_ui("Paso de inclinación").update(min=-1,max=1,
        description="−1, 0 y +1 corresponden a −15°, 0° y +15° alrededor del eje Y")
    driver=control.driver_add("rotation_euler",1).driver
    var=driver.variables.new()
    var.name="paso"
    var.type="SINGLE_PROP"
    var.targets[0].id=control
    var.targets[0].data_path='["Paso de inclinación"]'
    driver.expression="paso * 0.2617993877991494"
    for o in soporte_movil:
        o.parent=control
        o.matrix_parent_inverse=Matrix.Translation(-Vector(soporte_foto.PIVOTE))
    cam=estudio(scene)
    centro,q,escala=encuadrar(scene,cam,1,(5.8,2.25,2.08))
    encuadrar(scene,cam,72,(3.9,-3.5,2.15))
    scene.frame_set(1)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=='VIEW_3D':
                sp=area.spaces.active
                sp.clip_end=4000
                sp.region_3d.view_distance=escala*1.27
                sp.region_3d.view_location=centro
                sp.region_3d.view_rotation=q
                sp.region_3d.view_perspective='ORTHO'
                sp.shading.color_type='MATERIAL'
                sp.shading.light='STUDIO'
                sp.shading.show_cavity=True
                sp.shading.cavity_type='WORLD'
                sp.overlay.show_overlays=False
    activar(impresas)
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active=None
    if (HERE/"Montaje.md").exists():
        t=bpy.data.texts.new("LEEME · montaje e impresión")
        t.write((HERE/"Montaje.md").read_text())
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.outliner.orphans_purge(do_recursive=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(salida/"ATLAS-Rig-15.blend"),compress=True)
    for i,nombre in [(1,"montado"),(72,"despiece")]:
        scene.frame_set(i)
        scene.render.filepath=str(piezas.parent/(nombre+".png"))
        bpy.ops.render.render(write_still=True)
    # Dos detalles de fabricación independientes del archivo de escena guardado.
    scene.frame_set(1)
    sub=[o for slug,o in partes+herrajes_foto if slug in {
        "cuna_cuerpo","cuna_mordaza","mensula_foto","balancin_foto"}]
    cara=sub+[pi,telefono]+[o for slug,o in partes if slug=="lamina_pi"]
    for nombre,grupo,direc in [
        ("camara_frente",cara,(4.0,-1.8,1.45)),
        ("camara_mecanismo",sub+[pi]+[o for slug,o in partes if slug=="lamina_pi"],(-2.7,-4.1,2.2))]:
        mostrar_solo(scene,grupo)
        encuadrar(scene,cam,1,direc)
        scene.frame_set(1)
        scene.render.filepath=str(piezas.parent/(nombre+".png"))
        bpy.ops.render.render(write_still=True)
    # Vista de taller: dos instancias de las mallas reales con el pie hacia el
    # observador para ver el campo perforable y los cuatro tornillos de la base.
    pareja=[]
    for slug,o in partes:
        if slug not in ("lamina_bateria","lamina_fusibles"):
            continue
        cy,_,_,nivel,_=chasis.HUELLAS[slug]
        copia=o.copy()
        copia.animation_data_clear()
        impresas.objects.link(copia)
        giro=Matrix.Rotation(math.pi if cy>0 else 0,4,"Z")
        destino=Vector((68 if cy>0 else -68,0,0))
        copia.matrix_world=(Matrix.Translation(destino) @ giro @
                            Matrix.Translation(Vector((-125,-cy,-nivel))) @ o.matrix_world)
        pareja.append(copia)
    mostrar_solo(scene,pareja)
    encuadrar(scene,cam,1,(1.20,-4.75,2.45))
    scene.frame_set(1)
    scene.render.filepath=str(piezas.parent/"laminas.png")
    bpy.ops.render.render(write_still=True)


if __name__=="__main__":
    args=sys.argv[sys.argv.index("--")+1:]
    main(*[Path(p).resolve() for p in args])
