"""Soporte trasero desmontable para iPad Air (5.ª generación), en mm.

Ejecutar en Blender con la escena principal cargada:
  blender -b ATLAS-Rig-15.blend -P accesorio_ipad.py -- <salida> <carpeta STL>
"""
import math
import sys
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import brazos
import chasis
import equipos
import generar
import inclinacion_ipad
import tornilleria
from build_print_kit import cyl, cut, join

LARGO, ALTO, GROSOR = 247.6, 178.5, 6.1
SUELO = -69.0
TECHO = SUELO + ALTO
CARA_APOYO = -43.0
CENTROS = (16,87)
PUNTOS_GUIA = (93.0,107.0)


def placa(nombre, s, y0, z0, y1, z1, x0, x1, radio=2.0):
    lo,hi=sorted((s*y0,s*y1))
    return chasis.prisma(nombre,chasis.rect(lo,z0,hi,z1,radio),x0,x1,"X")


def nervio(s,a,b,ancho):
    a,b=Vector(a),Vector(b)
    d=b-a
    n=Vector((-d.y,d.x)).normalized()*ancho/2
    contorno=[(s*p.x,p.y) for p in (a+n,a-n,b-n,b+n)]
    return chasis.prisma("Nervio diagonal",chasis.redondear(contorno,2.6),-43,-37,"X")


def avellanar_x(o, y, z):
    cut(o,cyl("Paso M4",(-40,y,z),2.25,10,"X",48))
    bpy.ops.mesh.primitive_cone_add(vertices=64,radius1=4.7,radius2=2.1,
        depth=2.6,location=(-41.7,y,z),rotation=(0,math.pi/2,0))
    cut(o,bpy.context.object)


def semitapa():
    o=brazos._pieza(False)
    o.name="iPad · semitapa con dos tuercas cautivas"
    # Apoyar el zócalo y el collar en la misma cara de impresión.
    join(o,chasis.prisma("Zócalo trasero",chasis.rect(-17,-brazos.ALTURA/2,17,8.8,2.3),-37,-19.4,"X"))
    for y in (-10.5,10.5):
        cut(o,cyl("Paso del anclaje",(-31,y,0),2.25,14,"X",48))
        r=7.38/math.sqrt(3)
        perfil=[(y,-r),(y+3.69,-r/2),(y+3.69,11),(y-3.69,11),(y-3.69,-r/2)]
        cut(o,chasis.prisma("Carga de tuerca por arriba",perfil,-32.0,-28.4,"X"))
    return o


def bastidor(s):
    o=placa("iPad · bastidor "+("izquierdo" if s<0 else "derecho"),
            s,2.6,6,20,97,-43,-37,3.5)
    for a,b,w in [((11,15),(100,-67),13),((11,16),(100,95),12),
                  ((11,86),(101,97),14),((102,-69),(101,101),14)]:
        join(o,nervio(s,a,b,w))
    join(o,placa("Alojamiento de mordaza",s,87,82,115,104,-43,-37,3.5))
    # Dos esquinas inferiores impiden el desplazamiento longitudinal, con
    # 255 mm entre topes y 10,6 mm entre el plano posterior y el labio delantero.
    join(o,placa("Respaldo de esquina",s,76,-75,131,-61,-43,-37))
    join(o,placa("Asiento inferior",s,76,-75,130,-70,-56.6,-38.0))
    join(o,placa("Labio inferior",s,76.5,-74,116,-64.5,-56.6,-53.6))
    join(o,placa("Tope lateral",s,127.5,-73.5,131,-58.4,-55,-38,.9))
    cut(o,placa("Holgura de botones de volumen",s,86,-71.6,111,-69.5,-52,-43.6,1))
    # La cámara sube con el iPad antes de que el borde inferior libre los labios.
    ventana=[]
    for centro_z,inicio in ((-48.32,0),(-56.32,math.pi)):
        for paso in range(37):
            a=inicio+math.pi*paso/36
            ventana.append((s*111.12+10*math.cos(a),centro_z+10*math.sin(a)))
    cut(o,chasis.prisma("Paso del objetivo durante la extracción",ventana,-45,-35,"X"))
    for z in CENTROS:
        avellanar_x(o,s*10.5,z)
    for y in PUNTOS_GUIA:
        cut(o,cyl("Ajuste M3",(-40,s*y,94),1.75,10,"X",48))
        cut(o,cyl("Tuerca cautiva",(-41.95,s*y,94),5.8/math.sqrt(3),3.1,"X",6))
    return o


def mordaza(s):
    # Es simétrica y se imprime dos veces. Cada corredera se ajusta guiada
    # por dos M3. Los labios de retorno abrazan el borde superior de la tablet.
    perfil=[(-37,78),(-33.5,78),(-33.5,TECHO+5),(-56.6,TECHO+5),
            (-56.6,TECHO-4.5),(-53.6,TECHO-4.5),(-53.6,TECHO+1),(-37,TECHO+1)]
    y0,y1=sorted((s*86.5,s*113.5))
    o=chasis.prisma("iPad · mordaza superior",chasis.redondear(perfil,.65),y0,y1,"Y")
    for y in PUNTOS_GUIA:
        cut(o,placa("Ranura M3",s,y-1.75,82,y+1.75,96,-38,-32,1.65))
    return o


def espejo_y(original,nombre):
    copia=original.copy()
    copia.data=original.data.copy()
    bpy.context.collection.objects.link(copia)
    copia.name=nombre
    bm=bmesh.new()
    bm.from_mesh(copia.data)
    bmesh.ops.remove_doubles(bm,verts=bm.verts[:],dist=.00006)
    bmesh.ops.dissolve_degenerate(bm,edges=bm.edges[:],dist=.00006)
    bmesh.ops.triangulate(bm,faces=bm.faces[:])
    bmesh.ops.transform(bm,matrix=Matrix.Diagonal(Vector((1,-1,1,1))),verts=bm.verts[:])
    bmesh.ops.reverse_faces(bm,faces=bm.faces[:])
    bm.to_mesh(copia.data)
    bm.free()
    copia.data.update()
    return copia


def comercial(nombre,malla,pos,direccion=(1,0,0)):
    o=bpy.data.objects.new(nombre,malla)
    bpy.context.collection.objects.link(o)
    o.location=pos
    o.rotation_mode="QUATERNION"
    o.rotation_quaternion=Vector((0,0,1)).rotation_difference(Vector(direccion))
    o["imprimible"]=False
    return o


def herrajes():
    acero=equipos.acabado("Accesorio · acero",(.32,.36,.38),.28,.78)
    goma=equipos.acabado("Accesorio · EPDM",(.019,.022,.025),.75)
    m4=tornilleria._revolucion("M4 × 16 avellanado",[(1.7,-16,False),(2,-15.7,False),
        (2,-2.5,False),(4.5,0,False),(1.5,0,True),(1.5,-1.5,True)],acero)
    m3=tornilleria._tornillo(3,10,acero)
    tuerca4=tornilleria._tuerca(4,acero)
    tuerca3=tornilleria._tuerca(3,acero)
    ar=tornilleria._arandela(3,acero)
    for s in (-1,1):
        for z in CENTROS:
            comercial("M4×16 · bastidor",m4,(-43,s*10.5,z),(-1,0,0))
            tuerca=comercial("Tuerca M4 · semitapa",tuerca4,(-32,s*10.5,z),(-1,0,0))
            tuerca.rotation_quaternion=tuerca.rotation_quaternion @ Quaternion((0,0,1),math.pi/6)
        for y in PUNTOS_GUIA:
            comercial("M3×10 · mordaza",m3,(-33.0,s*y,94))
            comercial("Arandela M3 · mordaza",ar,(-33.5,s*y,94))
            comercial("Tuerca M3 · bastidor",tuerca3,(-40.4,s*y,94))
        for z0,z1 in [(-68,-65.1),(TECHO-3.4,TECHO-1.1)]:
            placa("EPDM · frente del borde",s,97,z0,108,z1,-53.6,-50.1,.5).data.materials.append(goma)
        for z0,z1 in [(-69,-64),(88,100)]:
            placa("EPDM · dorso",s,96,z0,105,z1,-44,-43,.6).data.materials.append(goma)
        for y0,y1,z0,z1 in [(77,85,-70,-69),(96,108,TECHO,TECHO+1)]:
            placa("EPDM · canto",s,y0,z0,y1,z1,-50.0,-44.1,.3).data.materials.append(goma)
        placa("EPDM · extremo",s,LARGO/2,-66,127.5,-58.8,-50.0,-44.1,.7).data.materials.append(goma)


def tablet():
    r=equipos.grupo(bpy.context.collection,"iPad Air 5",
        (-44-GROSOR/2,0,SUELO+ALTO/2),"247,6 × 178,5 × 6,1 mm. Referencia sin funda.")
    # Local X = Y en el soporte, local Y = -Z, local Z = -X (hacia usuario).
    r.rotation_euler=Matrix(((0,0,-1),(1,0,0),(0,-1,0))).to_euler()
    gris=equipos.acabado("iPad · aluminio",(.16,.20,.23),.3,.72)
    bisel=equipos.acabado("iPad · marco",(.018,.022,.027),.32)
    vidrio=equipos.acabado("iPad · vidrio",(.058,.088,.115),.22,.26)
    equipos.caja(r,"iPad Air · carcasa",(0,0,-.15),(LARGO,ALTO,GROSOR-.30),9.4,gris,.45)
    equipos.caja(r,"iPad Air · bisel",(0,0,2.86),(LARGO-.6,ALTO-.6,.38),9.1,bisel,.14)
    equipos.caja(r,"iPad Air · pantalla",(0,0,3.065),(228.7,159.6,.024),5.3,vidrio,.008)
    # Posición y resalto exterior del objetivo según el plano de accesorios de
    # Apple. La forma óptica interior se representa de manera simplificada.
    equipos.torno(r,"Óptica trasera · referencia",(-111.12,76.57,0),
                  [(5.7,-5.13),(5.945,-4.93),(5.945,-2.88)],bisel)
    return r


def main(salida,stl):
    scene=bpy.context.scene
    scene.frame_set(1)
    salida.mkdir(parents=True,exist_ok=True)
    stl.mkdir(parents=True,exist_ok=True)
    # Variante de uso montada. Las transformaciones del fotograma 1 se
    # conservan al retirar el despiece del rig principal de esta copia.
    for o in scene.objects:
        if o.animation_data and o.animation_data.action:
            o.animation_data.action=None
    for o in list(scene.objects):
        if o.get("Fabricación")=="03_Semitapa_x2.stl":
            bpy.data.objects.remove(o,do_unlink=True)
    for marcador in list(scene.timeline_markers):
        scene.timeline_markers.remove(marcador)
    scene.frame_end=1
    scene.timeline_markers.new("Montaje con iPad",frame=1)
    scene["Vistas"]="PortaiPad en el bloqueo intermedio de 15°"
    c=generar.coleccion("06  ·  Opción iPad · piezas")
    generar.activar(c)
    base=semitapa()
    copia=base.copy()
    c.objects.link(copia)
    base.location.z,copia.location.z=CENTROS
    izq=bastidor(-1)
    marcos=[izq,espejo_y(izq,"iPad · bastidor derecho")]
    clip=mordaza(-1)
    clips=[clip,espejo_y(clip,"iPad · mordaza superior derecha")]
    carbon=bpy.data.materials.get("Polímero · grafito")
    pet=bpy.data.materials.get("Polímero · verde petróleo")
    naranja=bpy.data.materials.get("Polímero · arcilla")
    partes=[(base,"T1_Semitapa_iPad_x2",2,carbon),(copia,"T1_Semitapa_iPad_x2",2,carbon),
            (marcos[0],"T2_Bastidor_izquierdo_x1",1,pet),(marcos[1],"T3_Bastidor_derecho_x1",1,pet),
            (clips[0],"T4_Mordaza_iPad_x2",2,naranja),(clips[1],"T4_Mordaza_iPad_x2",2,naranja)]
    impresos=set()
    bpy.context.view_layer.update()
    for o,slug,n,mat in partes:
        o.data.materials.clear()
        o.data.materials.append(mat)
        o["Fabricación"]=slug+".stl"
        if slug not in impresos:
            rot=Matrix.Identity(3) if slug.startswith("T1") else Matrix.Rotation(math.pi/2,3,'Y')
            generar.exportar(o,slug,stl/(slug+".stl"),rot)
            impresos.add(slug)
    generar.activar(generar.coleccion("07  ·  Opción iPad · herrajes y calzos"))
    herrajes()
    generar.activar(generar.coleccion("08  ·  iPad de referencia"))
    r=tablet()
    inclinacion_ipad.instalar(stl, angulo=15)
    cam=scene.camera
    cam.data.animation_data_clear()
    centro,q,escala=generar.encuadrar(scene,cam,1,(-3.7,-3.6,1.85))
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D":
                reg=area.spaces.active.region_3d
                reg.view_distance=escala*1.22
                reg.view_location=centro
                reg.view_rotation=q
    if (HERE/"iPad.md").exists():
        t=bpy.data.texts.new("LEEME · accesorio iPad")
        t.write((HERE/"iPad.md").read_text())
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active=None
    bpy.context.preferences.filepaths.save_version=0
    bpy.ops.wm.save_as_mainfile(filepath=str(salida/"ATLAS-con-iPad.blend"), compress=True)
    scene.render.filepath=str(stl.parent/"ipad_montado.png")
    bpy.ops.render.render(write_still=True)
    for o in r.children_recursive:
        o.hide_render=True
    generar.encuadrar(scene,cam,1,(-3.7,-2.55,1.35))
    scene.frame_set(1)
    scene.render.filepath=str(stl.parent/"ipad_soporte.png")
    bpy.ops.render.render(write_still=True)


if __name__=="__main__":
    args=sys.argv[sys.argv.index("--")+1:]
    main(*[Path(p).resolve() for p in args])
