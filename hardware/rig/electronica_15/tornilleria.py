"""Tornillería y forros comerciales del rig. Dimensiones en milímetros.

Cada conjunto usa el eje Z local hacia la cabeza. El origen está sobre la cara
de montaje. El vástago es nominal y el alojamiento hexagonal de la llave
es una cavidad geométrica. Los conjuntos repetidos comparten mallas.
"""
from collections import defaultdict
from math import acos, cos, pi, sin, sqrt

import bpy

import brazos
import cabezal
import chasis
from equipos import acabado


def _malla(nombre, vertices, caras, material):
    malla = bpy.data.meshes.new(nombre)
    malla.from_pydata(vertices, [], caras)
    malla.update()
    malla.materials.append(material)
    return malla


def _revolucion(nombre, perfil, material, tubo=False):
    # Con 48 generatrices, las seis esquinas del hexágono coinciden con vértices.
    n = 48
    vertices = []
    for radio, z, hexagonal in perfil:
        for i in range(n):
            a = 2*pi*i/n
            r = radio
            if hexagonal:
                desviacion = (a+pi/6) % (pi/3) - pi/6
                r *= cos(pi/6)/cos(desviacion)
            vertices.append((r*cos(a), r*sin(a), z))
    caras = []
    for fila in range(len(perfil) if tubo else len(perfil)-1):
        base, siguiente = n*fila, n*((fila+1) % len(perfil))
        for i in range(n):
            j = (i+1) % n
            caras.append((base+i, base+j, siguiente+j, siguiente+i))
    if not tubo:
        caras.extend((tuple(reversed(range(n))), tuple(range(len(vertices)-n,len(vertices)))))
    return _malla(nombre,vertices,caras,material)


def _tornillo(m, largo, material):
    radio_cabeza = {3:2.75,4:3.5}[m]
    profundidad = {3:1.3,4:2.0}[m]
    radio_llave = {3:2.5,4:3}[m]/sqrt(3)
    perfil = [(m/2-.35, -largo, False), (m/2,-largo+.40,False), (m/2,0,False),
              (radio_cabeza-.15,0,False), (radio_cabeza,.18,False),
              (radio_cabeza,m-.22,False), (radio_cabeza-.22,m,False),
              (radio_llave+.1,m,True), (radio_llave,m-.12,True),
              (radio_llave,m-profundidad,True)]
    return _revolucion(f"Allen M{m} × {largo}",perfil,material)


def _tuerca(m, material):
    alto = {3:2.4,4:3.2}[m]
    exterior = {3:5.5,4:7.0}[m]/sqrt(3)
    # Roscas representadas por su cilindro nominal para mostrar el ensamble.
    interior = m/2 + .025
    perfil = [(exterior-.32,-alto,True), (exterior,-alto+.28,True),
              (exterior,-.28,True), (exterior-.32,0,True),
              (interior+.22,0,False), (interior,-.18,False),
              (interior,-alto+.18,False), (interior+.22,-alto,False)]
    return _revolucion(f"Tuerca hexagonal M{m}",perfil,material,True)


def _autoblocante(acero, nailon):
    # Cara plana contra la arandela en z=0, corona y anillo de nailon hacia fuera.
    radio = 7/sqrt(3)
    perfil = [(2.65,-5,False),(3.03,-4.87,False),(3.33,-4.54,False),
              (3.49,-3.52,False),(radio-.24,-3.15,True),(radio,-2.88,True),
              (radio,-.27,True),(radio-.27,0,True),(2.28,0,False),(2.025,-.2,False),
              (2.025,-3.50,False),(2.025,-4.73,False),(2.14,-4.95,False),
              (2.58,-4.95,False)]
    malla = _revolucion("Tuerca autoblocante M4 · 5 mm",perfil,acero,True)
    malla.materials.append(nailon)
    for cara in malla.polygons:
        if 10 <= cara.index//48 <= 12:
            cara.material_index = 1
    return malla


def _arandela(m, material):
    interior, exterior, t = {3:(1.6,3.5,.5),4:(2.15,4.5,.8)}[m]
    perfil = [(exterior-.08,0,False), (exterior,.08,False),
              (exterior,t-.08,False),(exterior-.08,t,False),
              (interior,t,False),(interior,0,False)]
    return _revolucion(f"Arandela plana M{m}",perfil,material,True)


def _forro(material):
    r_int = 106/(2*pi)
    r_ext = brazos.RADIO_INTERIOR
    # Los cortes dejan un hueco en la división de la abrazadera.
    angulo = acos(1.25/r_int)
    caras = []
    vertices = []
    for i in range(61):
        a = -angulo + 2*angulo*i/60
        base = 4*i
        for radio, z in ((r_int,-8.3),(r_ext,-8.3),(r_ext,8.3),(r_int,8.3)):
            vertices.append((radio*cos(a),radio*sin(a),z))
        if i:
            for j in range(4):
                k = (j+1)%4
                caras.append((base-4+j,base+j,base+k,base-4+k))
    caras.extend(((0,1,2,3),(243,242,241,240)))
    return _malla("EPDM · 1 mm nominal comprimido",vertices,caras,material)


def crear():
    """Devuelve {slug de pieza: raíces móviles de herrajes}."""
    coleccion = bpy.context.collection
    grupos = defaultdict(list)
    acero = acabado("Herrajes · acero pavonado",(.075,.085,.095),.24,.78)
    cinc = acabado("Herrajes · acero cincado",(.40,.45,.48),.28,.78)
    epdm = acabado("Herrajes · EPDM",(.012,.013,.014),.79)
    tuercas = {m:_tuerca(m,cinc) for m in (3,4)}
    nailon = acabado("Herrajes · anillo de nailon",(.034,.053,.113),.42)
    autoblocante = _autoblocante(cinc,nailon)
    arandelas = {m:_arandela(m,cinc) for m in (3,4)}
    tornillos = {}
    forro = _forro(epdm)

    def vincular(nombre, datos=None, raiz=None):
        obj = bpy.data.objects.new(nombre,datos)
        coleccion.objects.link(obj)
        obj.parent = raiz
        obj["imprimible"] = False
        obj["tipo"] = "Referencia comercial"
        return obj

    def juego(slug, nombre, m, largo, origen, giro, asiento_tuerca=None, doble_arandela=False, con_freno=False):
        raiz = vincular(nombre)
        raiz.empty_display_type = "PLAIN_AXES"
        raiz.empty_display_size = 3
        raiz.location = origen
        raiz.rotation_euler.y = giro
        grupos[slug].append(raiz)
        t = .5 if m == 3 else .8
        if (m,largo) not in tornillos:
            tornillos[m,largo] = _tornillo(m,largo,acero)
        eje = vincular(f"Tornillo M{m} × {largo}",tornillos[m,largo],raiz)
        eje.location.z = t
        vincular(f"Arandela M{m} bajo cabeza",arandelas[m],raiz)
        if asiento_tuerca is not None:
            w = -asiento_tuerca
            if doble_arandela:
                w -= t
                a = vincular(f"Arandela M{m} bajo tuerca",arandelas[m],raiz)
                a.location.z = w
            malla = autoblocante if con_freno else tuercas[m]
            tuerca = vincular(malla.name,malla,raiz)
            tuerca.location.z = w

    for z in (16,87):
        for y in (-18,18):
            juego("chasis","Unión de brazo a chasis",4,16,(64,y,z),pi/2,10.5)
        for y in (-27,27):
            juego("brazo","Cierre de abrazadera",4,25,(-11,y,z),-pi/2,18.5)
        for slug, giro in (("brazo",0),("semitapa",pi)):
            f = vincular("Medio forro · EPDM",forro)
            f.location.z = z
            f.rotation_euler.z = giro
            f["espesor_sin_comprimir_mm"] = 1
            grupos[slug].append(f)
    for y in (-49,49):
        for z in cabezal.ALTURAS_ANCLAJE:
            juego("apoyo_cabezal","Unión de cartela a chasis",4,18,(58,y,z),-pi/2,12.2)

    for u,v,d in cabezal.TALADROS:
        if d > 4:
            juego("metal_placa_inclinada","Fijación de la chapa",4,20,
                  cabezal._punto(u,v,0),cabezal.ANGULO,11,doble_arandela=True,con_freno=True)
        else:
            juego("metal_placa_inclinada","Fijación inferior del MID-360",3,8,
                  cabezal._punto(u,v,-3),pi+cabezal.ANGULO)
    for slug, (_,_,_,nivel,guias_y) in chasis.HUELLAS.items():
        for x in chasis.TORNILLOS_X:
            for y in guias_y:
                juego(slug,"Fijación de lámina",3,14,(x,y,nivel+4),0,9.5)
    bpy.context.view_layer.update()
    return dict(grupos)
