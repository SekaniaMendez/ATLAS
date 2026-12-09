"""Adaptadores T5/T6 y control de inclinación de la pantalla del iPad Air 5.

instalar() actúa sobre la variante ya ensamblada y exporta únicamente las dos
piezas nuevas. Coordenadas de montaje en mm, estado de diseño vertical (0°).
"""
import math
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

import chasis
import equipos
import generar
import tornilleria
from build_print_kit import cyl, cut, join


PIVOTE = (-60.0, 0.0, 87.0)
DESPLAZAMIENTO = (-43.0, 0.0, 0.0)
ANGULOS = (0, 15, 30)
FIJO = 'T5_Puente_fijo_iPad_x1'
MOVIL = 'T6_Puente_movil_iPad_x1'
CONTROL = 'Ajuste · inclinación iPad'
PROPIEDAD = 'Paso de inclinación'


def centro_indice(grados):
    a = math.radians(grados)
    return (PIVOTE[0] + 8*math.cos(a) - 38*math.sin(a), 0,
            PIVOTE[2] - 8*math.sin(a) - 38*math.cos(a))


def _taladro(o, centro, r, largo, eje, lados=64):
    cut(o, cyl('Herramienta de corte',centro,r,largo,eje,lados))


def _placa(nombre, y0, z0, y1, z1, x0, x1, radio=2.5):
    return chasis.prisma(nombre,chasis.rect(y0,z0,y1,z1,radio),x0,x1,'X')


def _fijo():
    o = _placa('iPad · puente fijo T5',-25,7,25,96,-43,-37,4)
    cut(o,_placa('Ventana fija',-16,27,16,75,-44,-36,5))
    perfil = [(-42,10),(-47,11),(-51,17),(-51,33),(-58,40),
              (-69,42),(-75,43.1),(-79,48.3),(-78.4,53.1),(-74,57.5),
              (-64,58.8),(-59,64),(-55.5,74),(-58,77),(-64,79.2),
              (-68.2,83),(-68.6,88.4),(-64.6,94),(-59.2,96),(-48,95),(-41,91)]
    for s in (-1,1):
        y0,y1 = sorted((s*19.0,s*25.0))
        join(o,chasis.prisma('Cartela de sector',chasis.redondear(perfil,2.3),y0,y1,'Y'))
    _taladro(o,PIVOTE,3.3,56,'Y')
    for angulo in ANGULOS:
        _taladro(o,centro_indice(angulo),2.25,56,'Y')
    for y in (-10.5,10.5):
        for z in (16,87):
            _taladro(o,(-40,y,z),2.25,12,'X')
            bpy.ops.mesh.primitive_cone_add(vertices=64,radius1=4.7,radius2=2.1,
                depth=2.6,location=(-41.7,y,z),rotation=(0,math.pi/2,0))
            cut(o,bpy.context.object)
    o['Cara de impresión'] = 'X−37, contacto con las dos semitapas T1.'
    return o


def _movil():
    o = _placa('iPad · puente móvil T6',-18.55,7,18.55,96,-80,-73,3.6)
    cut(o,_placa('Ventana móvil',-10.3,27,10.3,75,-81,-72,4.2))
    # Las caras exteriores planas dejan 0,45 mm por lado entre T5 y T6.
    perfil = [(-77,11),(-72,12),(-70,17),(-69,35),(-61,39),(-52,40.8),
              (-46.4,43.8),(-45.5,50),(-48.2,55),(-55.5,57.8),
              (-62.5,63.7),(-64,72),(-61,77),(-55.5,80),(-52.1,85),
              (-52.9,91),(-58.4,95.4),(-73,95),(-77,91)]
    for s in (-1,1):
        y0,y1=sorted((s*13.1,s*18.55))
        join(o,chasis.prisma('Larguero móvil',chasis.redondear(perfil,2.2),y0,y1,'Y'))
    # Los dos cojinetes integrados atraviesan la horquilla móvil; cierran
    # estructuralmente los largueros y reciben la compresión de ambos pernos.
    for centro,r in ((PIVOTE,6.4),(centro_indice(0),6.0)):
        join(o,cyl('Cojinete integral',centro,r,31,'Y',64))
    _taladro(o,PIVOTE,3.3,46,'Y')
    _taladro(o,centro_indice(0),2.25,46,'Y')
    # El lado de entrada de esta tuerca queda físicamente cerrado por la
    # cartela fija Y−19. Los tres agujeros del sector son menores que la tuerca.
    x,_,z=centro_indice(0)
    _taladro(o,(x,-17.45,z),7.38/math.sqrt(3),4.8,'Y',6)
    for y in (-10.5,10.5):
        for z in (16,87):
            _taladro(o,(-76,y,z),2.25,12,'X')
            _taladro(o,(-73.95,y,z),7.38/math.sqrt(3),5.1,'X',6)
    o['Cara de impresión'] = 'X−80, contacto con ambos bastidores T2/T3.'
    o['Juego lateral por lado [mm]']=.45
    return o


def fijar_angulo(control,grados):
    if grados not in ANGULOS:
        raise ValueError(f'Ángulo disponible: {ANGULOS}')
    control[PROPIEDAD]=ANGULOS.index(grados)
    control.update_tag()
    bpy.context.view_layer.update()


def _control():
    o=bpy.data.objects.new(CONTROL,None)
    bpy.context.collection.objects.link(o)
    o.location=PIVOTE
    o.empty_display_type='PLAIN_AXES'
    o.empty_display_size=7
    o[PROPIEDAD]=0
    o.id_properties_ui(PROPIEDAD).update(min=0,max=2,soft_min=0,soft_max=2,
        description='0 = vertical; 1 = 15°; 2 = 30° hacia arriba')
    driver=o.driver_add('rotation_euler',1).driver
    var=driver.variables.new()
    var.name='paso'
    var.type='SINGLE_PROP'
    var.targets[0].id=o
    var.targets[0].data_path=f'["{PROPIEDAD}"]'
    driver.expression='min(2,max(0,paso))*0.2617993877991494'
    return o


def _vincular_movil(o,control,desplazar=False):
    # Fijar la matriz local alrededor del eje conserva pose, rotación y escala.
    m=o.matrix_world.copy()
    if desplazar:
        m=Matrix.Translation(DESPLAZAMIENTO)@m
    o.parent=control
    o.matrix_parent_inverse=Matrix.Identity(4)
    o.matrix_basis=Matrix.Translation(-Vector(PIVOTE))@m


def _herrajes():
    from accesorio_ipad import comercial
    acabado=equipos.acabado('Accesorio · acero',(.32,.36,.38),.28,.78)
    zinc=equipos.acabado('Accesorio · acero cincado',(.43,.46,.48),.32,.75)
    def metal(nombre,perfil):return tornilleria._revolucion(nombre,perfil,acabado)
    m4=metal('M4 × 16 avellanado',[(1.7,-16,False),(2,-15.7,False),(2,-2.5,False),
                                    (4.5,0,False),(1.5,0,True),(1.5,-1.5,True)])
    tuerca4=tornilleria._tuerca(4,zinc)
    def anillo(nombre,r1,r2,z0,z1,hexagonal=False):
        return tornilleria._revolucion(nombre,[(r2,z0,hexagonal),(r2,z1,hexagonal),
                                    (r1,z1,False),(r1,z0,False)],zinc,True)
    moviles=[]
    for y in (-10.5,10.5):
        for z in (16,87):
            moviles.append(comercial('M4×16 · bastidor al puente T6',m4,(-86,y,z),(-1,0,0)))
            moviles.append(comercial('Tuerca M4 · puente T6',tuerca4,(-76.5,y,z),(-1,0,0)))
    x,_,z=PIVOTE
    eje=metal('M6 × 65 · eje',[(2.6,-65,False),(3,-64.5,False),(3,0,False),
            (5,0,False),(5,5.5,False),(4.65,6,False),(2.9,6,True),(2.9,3,True)])
    w6=anillo('Arandela M6',3.2,6,0,1.6)
    n6=anillo('Autofrenante M6',3.05,10/math.sqrt(3),-6,0,True)
    comercial('M6×65 · pivote del iPad',eje,(x,26.6,z),(0,1,0))
    comercial('Arandela M6 · pivote iPad',w6,(x,25,z),(0,1,0))
    comercial('Arandela M6 · pivote iPad',w6,(x,-26.6,z),(0,1,0))
    comercial('Tuerca autofrenante M6 · pivote',n6,(x,-26.6,z),(0,1,0))
    x,_,z=centro_indice(0)
    moviles.append(comercial('M4×55 · índice del iPad',tornilleria._tornillo(4,55,acabado),
                             (x,25.8,z),(0,1,0)))
    moviles.append(comercial('Arandela M4 · índice iPad',tornilleria._arandela(4,zinc),
                             (x,25,z),(0,1,0)))
    moviles.append(comercial('Tuerca cautiva M4 · índice iPad',tuerca4,(x,-15.05,z),(0,1,0)))
    return moviles


def instalar(carpeta_stl,angulo=15):
    """Añade T5/T6 a la variante con iPad, exporta ambos STL y fija la pose."""
    if bpy.data.objects.get(CONTROL):
        raise ValueError('La escena ya contiene el pivote del iPad.')
    if angulo not in ANGULOS:
        raise ValueError(f'Ángulo disponible: {ANGULOS}')
    grupos={c.name[:2]:c for c in bpy.context.scene.collection.children}
    impresas,comerciales,referencia=(grupos[n] for n in ('06','07','08'))
    bastidores=[o for o in impresas.objects if o.get('Fabricación','').startswith(('T2','T3','T4'))]
    if len(bastidores)!=4: raise ValueError('Se requieren los dos bastidores y las dos mordazas T2–T4.')
    tableta=[o for o in referencia.all_objects if o.parent is None]
    if len(tableta)!=1: raise ValueError('Se requiere una única raíz de iPad.')
    # Las cuatro fijaciones actuales de M4 pasan a unir las mismas T1 con T5.
    moviles=[o for o in comerciales.objects if not o.name.startswith(('M4×16 · bastidor','Tuerca M4 · semitapa'))]
    for o in comerciales.objects:
        if o.name.startswith('M4×16 · bastidor'):o.name='M4×16 · puente T5 a semitapa'
    generar.activar(impresas)
    fijo,movil=_fijo(),_movil()
    ruta=Path(carpeta_stl)
    ruta.mkdir(parents=True,exist_ok=True)
    for o,slug,giro,material in [(fijo,FIJO,math.pi/2,'Polímero · verde petróleo'),
                                 (movil,MOVIL,-math.pi/2,'Polímero · grafito')]:
        o['Fabricación']=slug+'.stl'
        o.data.materials.append(bpy.data.materials[material])
        bpy.context.view_layer.update()
        generar.exportar(o,slug,ruta/(slug+'.stl'),Matrix.Rotation(giro,3,'Y'))
    control=_control()
    generar.activar(comerciales)
    metal_movil=_herrajes()
    bpy.context.view_layer.update()
    for o in bastidores+tableta+moviles: _vincular_movil(o,control,True)
    for o in [movil]+metal_movil: _vincular_movil(o,control)
    fijar_angulo(control,angulo)
    return control
