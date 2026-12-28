"""Pivote indexado del teléfono. Sistema de coordenadas del montaje en mm."""

import math

import bpy
from mathutils import Vector

from chasis import prisma, rect, redondear
from build_print_kit import cyl, cut, join


DESPLAZAMIENTO_CUNA = (56.0, 0.0, 93.5)
PIVOTE = (220.0, 0.0, -7.0)
RADIO_INDICE = 31.0
CARA_CUNA = 174.0 + DESPLAZAMIENTO_CUNA[0]
CENTRO_CUNA = -64.0 + DESPLAZAMIENTO_CUNA[2]
ANGULOS = (-15, 0, 15)
FIJA = 'mensula_foto'
MOVIL = 'balancin_foto'
HOLGURA_LATERAL = .45


def centro_indice(grados):
    a = math.radians(grados)
    return (PIVOTE[0] - RADIO_INDICE * math.cos(a),
            PIVOTE[2] + RADIO_INDICE * math.sin(a))


def _taladro(pieza, centro, radio, largo, eje='Z', lados=64):
    cut(pieza, cyl('Herramienta de corte', centro, radio, largo, eje, lados))


def _mensula():
    # Un arco abierto se fija bajo los dos carriles. Sólo la costilla trasera
    # los une, dejando libre todo el centro de la bandeja de la Raspberry Pi.
    lateral = [(95,48), (98,51), (163,51), (189,35), (198,33),
               (201,32), (201,27), (193,27), (185,28), (159,37), (108,37)]
    planta = lateral + [(x,-y) for x,y in reversed(lateral)]
    planta += [(95,-37),(100,-32),(100,32),(95,37)]
    o = prisma('Ménsula · horquilla frontal', redondear(planta,2.6), -22, -8)
    for s in (-1,1):
        y = s*44
        cut(o,prisma('Alivio entre anclajes',rect(114,y-2.6,148,y+2.6,2.6),
                     -23,-7))
    perfil = [(179,-15), (183,-22), (220,-22), (226,-18), (229,-10),
              (228,-5), (224,.1), (219,1.3), (208,-3.7), (201,-2.6),
              (195,5.8), (189,7.4), (184.5,5.5), (182.5,2), (180,-6)]
    for s in (-1,1):
        y0, y1 = sorted((s*26.5, s*32.5))
        join(o, prisma('Cartela de índice', redondear(perfil,2), y0,y1,'Y'))
    for x in (103,159):
        for y in (-44,44):
            _taladro(o,(x,y,-15),2.25,20)
            # Se conservan la cara de la tuerca Z-12,5 y los M4x25 previos.
            _taladro(o,(x,y,-18.25),7.35/math.sqrt(3),11.5,'Z',6)
    _taladro(o,PIVOTE,3.3,74,'Y')
    for grados in ANGULOS:
        x,z = centro_indice(grados)
        _taladro(o,(x,0,z),2.25,74,'Y')
        # La raíz diagonal rebasa la cara lateral de la cartela. Se enrasan
        # ambos asientos para las arandelas y para una llave de vaso de 7 mm.
        for s in (-1,1):
            _taladro(o,(x,s*43.75,z),6.75,22.5,'Y')
    o['patron_superior_mm'] = '56 × 88 / M4'
    o['cara_superior_z_mm'] = -8
    o['orientacion_impresion'] = 'Base continua Z−22 sobre la cama, ejes de agujeros laterales en Y.'
    return o


def _balancin():
    # El pie está por debajo de los puertos y recibe los dos pernos largos
    # sin comprimir los brazos libres. La ventana descarga su zona central.
    base = rect(182.5,-24.3,CARA_CUNA,24.3,1.8)
    o = prisma('Balancín · pie bajo y frontal',base,-12.5,-1.5)
    ventana = [(194,0),(198,-10.8),(205,-14.5),(213.5,0),
               (205,14.5),(198,10.8)]
    cut(o,prisma('Ventana de aligeramiento',redondear(ventana,2.1),-14,0))
    mitad = 26.5 - HOLGURA_LATERAL
    # La arista X230 llega hasta la base para imprimir sobre esta cara. Las
    # dos paredes suben por fuera del centro y abren un pasillo entre ellas.
    ala = [(182.7,-8.2), (184,-12), (189,-15.4), (221,-15.4),
           (CARA_CUNA,-12), (CARA_CUNA,39.5), (224,39.5), (222.5,32),
           (221.5,19), (219.5,12), (215.5,4.3), (210,.8),
           (190,.8), (185,-1.9)]
    for s in (-1,1):
        y0,y1 = sorted((s*20.9,s*mitad))
        join(o,prisma('Montante lateral',redondear(ala,1.7),y0,y1,'Y'))
    cara = rect(-mitad,CENTRO_CUNA-11.5,mitad,CENTRO_CUNA+11.5,3)
    join(o,prisma('Interfaz de la cuna',cara,CARA_CUNA-7,CARA_CUNA,'X'))
    _taladro(o,PIVOTE,3.3,70,'Y')
    x,z = centro_indice(0)
    _taladro(o,(x,0,z),2.25,70,'Y')
    for y in (-16,16):
        _taladro(o,(CARA_CUNA-3,y,CENTRO_CUNA),2.25,15,'X')
        _taladro(o,(CARA_CUNA-5.75,y,CENTRO_CUNA),7.35/math.sqrt(3),4.5,'X',6)
    o['eje_pivote_xyz_mm'] = PIVOTE
    o['angulo_alrededor_de_y_grados'] = list(ANGULOS)
    o['holgura_por_lado_mm'] = HOLGURA_LATERAL
    o['orientacion_impresion'] = 'Girar +90 grados sobre Y; apoyar la interfaz plana X230.'
    return o


def crear():
    return [(FIJA, _mensula()), (MOVIL, _balancin())]


def herrajes():
    """Mallas comerciales en posición montada, agrupables con la pieza impresa."""
    from equipos import acabado
    from tornilleria import _arandela, _revolucion, _tornillo, _tuerca

    acero = acabado('Herrajes · acero pavonado', (.075,.085,.095), .24, .78)
    cinc = acabado('Herrajes · acero cincado', (.40,.45,.48), .28, .78)
    coleccion = bpy.context.collection
    resultado = []

    def vincular(slug, nombre, malla, centro, direccion):
        obj = bpy.data.objects.new(nombre, malla)
        coleccion.objects.link(obj)
        obj.location = centro
        obj.rotation_mode = 'QUATERNION'
        obj.rotation_quaternion = Vector((0,0,1)).rotation_difference(Vector(direccion))
        obj['imprimible'] = False
        obj['tipo'] = 'Referencia comercial'
        resultado.append((slug,obj))

    def anillo(nombre, interior, exterior, altura, hexagonal=False):
        bajo, alto = (-altura, 0) if hexagonal else (0, altura)
        return _revolucion(nombre, [(exterior,bajo,hexagonal),
                                    (exterior,alto,hexagonal),
                                    (interior,alto,False),
                                    (interior,bajo,False)], cinc, True)

    # El origen está en la cara superior de la cabeza avellanada a ras del raíl.
    def avellanado(largo):
        return _revolucion(f'M4 × {largo} / 90°',
                           [(1.65,-largo,False), (2,-largo+.4,False),
                            (2,-2.5,False), (4.5,0,False), (1.5,0,True),
                            (1.5,-1.4,True)], acero)

    cono = avellanado(25)
    m4_tuerca, m4_arandela = _tuerca(4,cinc), _arandela(4,cinc)
    for x in (103,159):
        for y in (-44,44):
            vincular(FIJA,'M4 × 25 · base / avellanado',cono,(x,y,5),(0,0,1))
            vincular(FIJA,'Tuerca M4 · base',m4_tuerca,(x,y,-12.5),(0,0,1))

    m4_frente = avellanado(14)
    for y in (-16,16):
        vincular(MOVIL,'M4 × 14 · cuna / avellanado',m4_frente,(CARA_CUNA+6,y,CENTRO_CUNA),(1,0,0))
        vincular(MOVIL,'Tuerca M4 · cuna',m4_tuerca,(CARA_CUNA-3.5,y,CENTRO_CUNA),(1,0,0))

    # Eje: M6 x 80 con dos arandelas y tuerca autoblocante de 6 mm.
    eje = _revolucion('M6 × 80 / cilíndrico', [(2.6,-80,False),(3,-79.5,False),
                      (3,0,False),(5,0,False),(5,5.5,False),(4.65,6,False),
                      (2.9,6,True),(2.9,3,True)],acero)
    m6_tuerca = anillo('Tuerca autoblocante M6',3.05,10/math.sqrt(3),6,True)
    m6_arandela = anillo('Arandela M6',3.2,6,1.6)
    x, z = centro_indice(0)
    for slug, pos_x, pos_z, rosca, largo, t, torn, ar, tuerca in (
            (FIJA,PIVOTE[0],PIVOTE[2],6,80,1.6,eje,m6_arandela,m6_tuerca),
            (MOVIL,x,z,4,75,.8,_tornillo(4,75,acero),m4_arandela,m4_tuerca)):
        vincular(slug,f'M{rosca} × {largo} · articulación',torn,
                 (pos_x,32.5+t,pos_z),(0,1,0))
        vincular(slug,f'Arandela M{rosca} · lado cabeza',ar,
                 (pos_x,32.5,pos_z),(0,1,0))
        vincular(slug,f'Arandela M{rosca} · lado tuerca',ar,
                 (pos_x,-32.5-t,pos_z),(0,1,0))
        vincular(slug,f'Tuerca M{rosca} · articulación',tuerca,
                 (pos_x,-32.5-t,pos_z),(0,1,0))
    bpy.context.view_layer.update()
    return resultado
