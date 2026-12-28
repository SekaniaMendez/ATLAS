"""Cuna horizontal extraíble para iPhone 14 Pro con funda, en mm de montaje.

Los dos M4 avellanados de la interfaz pertenecen al carro. La sujeción del
teléfono usa una mordaza móvil con dos M4 verticales y tuercas antirrotación.
"""
import math

import bmesh
import bpy

import chasis
import tornilleria
from build_print_kit import cut, cyl, join
from equipos import acabado

CUERPO = "cuna_cuerpo"
MORDAZA = "cuna_mordaza"
CENTRO_Z = -64.0
JUNTA_INFERIOR = -103.0
JUNTA_SUPERIOR = -25.0
X_GUIA = 179.5
Y_GUIA = 82.5
CARA_CABEZA = 7.0  # Cota desde la cara que soporta el pad superior.
CARA_TUERCA = -46.0


def _placa(nombre, y0, z0, y1, z1, x0, x1, r=1.0):
    return chasis.prisma(nombre, chasis.rect(y0, z0, y1, z1, r), x0, x1, "X")


def _perfil(nombre, perfil_yz, x0, x1, r=1):
    return chasis.prisma(nombre, chasis.redondear(perfil_yz, r), x0, x1, "X")


def _cono_avellanado(y):
    # Disco superior a X180,1 con Ø9,5, dejando Ø9,3 en la cara de montaje.
    bpy.ops.mesh.primitive_cone_add(vertices=64, radius1=2.23, radius2=4.75,
                                   depth=2.52, location=(178.84, y, CENTRO_Z),
                                   rotation=(0, math.pi / 2, 0))
    return bpy.context.object


def _alojar_tuerca(objeto, signo):
    # Ranura de carga desde el extremo de la cuna. El fondo en V centra la
    # tuerca DIN 934 y sus caras planas impiden que gire al apretar.
    r = 7.4 / math.sqrt(3)
    centro_y = signo * Y_GUIA
    contorno = [(X_GUIA, centro_y - signo*r),
                (X_GUIA+3.7, centro_y-signo*r/2),
                (X_GUIA+3.7, centro_y+signo*9),
                (X_GUIA-3.7, centro_y+signo*9),
                (X_GUIA-3.7, centro_y-signo*r/2)]
    cut(objeto, chasis.prisma("Alojamiento hexagonal accesible", contorno,
                              CARA_TUERCA-3.65, CARA_TUERCA))


def _enganche(objeto, z, superior):
    # Pestañas centrales desplazadas 5 mm hacia el puerto para librar botones.
    # El espacio entre
    # X180 y X194 permite calibrar la profundidad con láminas elastoméricas.
    if superior:
        asiento = (z, z+6)
        labio = (z-3.5, z+5.6)
    else:
        asiento = (z-6, z)
        labio = (z-5.6, z+3.5)
    join(objeto, _placa("Zapata central", -13, asiento[0], 23, asiento[1],
                        174, 197.5, 1.1))
    join(objeto, _placa("Labio retorno", -13, labio[0], 23, labio[1],
                        194, 197.5, 1.2))
    # El reborde hacia la pantalla queda a 1 mm del terminal nominal.
    join(objeto, _placa("Labio del bisel", -13, labio[0], 23, labio[1],
                        174, 180, 1.2))


def _base():
    p = _placa("Cuna · travesaño fijo", -85, -70, 85, -58, 174, 180, 2.2)
    join(p, _placa("Interfaz avellanada", -27, -77, 27, -51, 174, 180, 3.0))
    join(p, _perfil("Nervio hacia la mordaza fija",
                    [(-19,-105), (19,-105), (11.5,-96), (11.5,-82),
                     (20,-74), (-20,-74), (-11.5,-82), (-11.5,-96)], 174,180,1.8))
    _enganche(p, JUNTA_INFERIOR, False)
    cut(p, _placa("Ventana del nervio", -3.8, -96, 3.8, -78.5, 173, 181, 3))
    for s in (-1, 1):
        ly, hy = sorted((s*77, s*89))
        join(p, _placa("Torre lateral", ly, -68.5, hy, -42, 174, 190, 1.25))
        # Los extremos del móvil sólo apoyan en dos pastillas a media altura.
        yy0, yy1 = sorted((s*34, s*69))
        cut(p, _placa("Ventana de travesaño", yy0, -66.5, yy1, -61.5,
                      173,181,2.2))
        # Conserva el montante detrás del conector. Una clavija pequeña puede
        # atravesar ambos extremos con el móvil cerrado en su posición de uso.
        yy0, yy1 = sorted((s*75.5, s*90))
        cut(p, _placa("Paso lateral para clavija", yy0,-75,yy1,-53,
                      181.5,191,0.65))
        cut(p, cyl("Guía M4 vertical", (X_GUIA, s*Y_GUIA, -54), 2.25, 34, "Z", 48))
        _alojar_tuerca(p, s)
        cut(p, cyl("Paso M4 del carro", (177, s*16, CENTRO_Z), 2.25, 9, "X", 64))
        cut(p, _cono_avellanado(s*16))
    return p


def _corredera():
    z = JUNTA_SUPERIOR
    # Travesaño elevado (3,5 mm de desahogo frente al borde nominal fuera de
    # las zapatas), reforzado detrás del móvil y abierto delante de las cámaras.
    p = _placa("Cuna · mordaza superior", -89, z+2.5, 89, z+CARA_CABEZA,
               174, 190, 1)
    faldon = [(-85,z+5), (85,z+5), (72,z-2), (34,z-7.5),
              (-34,z-7.5), (-72,z-2)]
    join(p, _perfil("Refuerzo de la mordaza", faldon, 174, 179.8, 2))
    _enganche(p, z, True)
    # Ventana sobre volumen y silencio. El larguero posterior conserva su alma
    # completa a lo largo del rebaje y la parte del botón queda libre en +Z.
    cut(p, _placa("Acceso a los botones", -58,z+1.5,-13.6,z+9,180.7,192,1))
    for s in (-1, 1):
        cut(p, cyl("Paso de ajuste", (X_GUIA, s*Y_GUIA, z+4.5), 2.25, 13, "Z", 48))
    return p


def _acabar(objeto):
    bm = bmesh.new()
    bm.from_mesh(objeto.data)
    bmesh.ops.remove_doubles(bm, dist=1e-4, verts=list(bm.verts))
    bmesh.ops.dissolve_degenerate(bm, dist=1e-5, edges=list(bm.edges))
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    if any(not e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0:
        bm.free()
        raise ValueError("Malla de cuna abierta: " + objeto.name)
    bm.to_mesh(objeto.data)
    bm.free()
    objeto.data.update()
    objeto["orientacion_impresion"] = "Cara X174 contra la cama: giro -90° alrededor de Y"
    return objeto


def crear():
    """Dos STL: cuerpo fijo y mordaza superior en su posición nominal."""
    base, mordaza = _acabar(_base()), _acabar(_corredera())
    base["funda_nominal_mm_Y_Z_X"] = [152,76,11]
    base["largo_admitido_con_calces_mm"] = [148,153]
    base["espesor_admitido_con_calces_mm"] = [9,12.5]
    mordaza["ancho_de_funda_mm"] = [72,82]
    mordaza["apertura_servicio_mm"] = 88
    return [(CUERPO,base),(MORDAZA,mordaza)]


def herrajes():
    """M4×45, dos parejas de tuercas/arandelas, y pastillas blandas de referencia."""
    cinc = acabado("Cuna · acero cincado", (.34,.39,.44), .24,.8)
    goma = acabado("Cuna · EPDM de apoyo", (.024,.035,.036), .8)
    tornillo = tornilleria._tornillo(4,45,cinc)
    tuerca = tornilleria._tuerca(4,cinc)
    arandela = tornilleria._arandela(4,cinc)
    resultado = []

    def fijacion(slug, nombre, mesh, posicion):
        obj = bpy.data.objects.new(nombre,mesh)
        bpy.context.collection.objects.link(obj)
        obj.location = posicion
        resultado.append((slug,obj))

    def pad(slug, nombre, y0,z0,y1,z1,x0,x1):
        p = _placa(nombre,y0,z0,y1,z1,x0,x1,.35)
        p.data.materials.append(goma)
        resultado.append((slug,p))

    cabeza = JUNTA_SUPERIOR+CARA_CABEZA
    for lado in (-1,1):
        y = lado*Y_GUIA
        fijacion(MORDAZA, "Regulación · M4×45", tornillo,(X_GUIA,y,cabeza+.8))
        fijacion(MORDAZA, "Arandela de ajuste M4", arandela,(X_GUIA,y,cabeza))
        fijacion(CUERPO, "Tuerca cautiva M4", tuerca,(X_GUIA,y,CARA_TUERCA))
        y0,y1 = sorted((lado*76,lado*77))
        pad(CUERPO,"EPDM · tope longitudinal 1 mm",y0,-52.3,y1,-43.5,181.8,189.4)

    for slug,z,signo in [(CUERPO,JUNTA_INFERIOR,1),(MORDAZA,JUNTA_SUPERIOR,-1)]:
        # Dos tacos cortos pueden reubicarse en los 36 mm del asiento para
        # librar un botón elevado. Frente: exclusivamente sobre el borde de funda.
        for y in (-7.5,12.5):
            a,b = sorted((z,z+signo))
            pad(slug,"EPDM · canto 1 mm",y-5,a,y+5,b,181.2,191.8)
            a,b = sorted((z+signo*1.0,z+signo*3.0))
            pad(slug,"EPDM · reborde de funda 1 mm",y-5,a,y+5,b,180,181)
            pad(slug,"EPDM · dorso 2 mm",y-5,a,y+5,b,192,194)
    for _,obj in resultado:
        obj["imprimible"] = False
    bpy.context.view_layer.update()
    return resultado
