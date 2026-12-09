"""Chasis y portaequipos. Unidades de diseño en milímetros."""

import math
import sys
from pathlib import Path

import bpy
import bmesh
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from build_print_kit import box, cyl, join, cut, select

# Las dos líneas de taladros quedan fuera de las cajas y se pueden atornillar
# con los equipos pegados. Las nervaduras dejan libre el escape inferior de la Pi.
HUELLAS = {
    "lamina_pi":        (0,   98.5, 70.3,  5, (-44, 44)),
    "lamina_bateria":  (-73,  75,   80,    5, (-91, -77)),
    "lamina_fusibles": (73,   82,   73,    5, (77, 104)),
}
TORNILLOS_X = (75, 175)
TALADROS_TRASERA = [(y,z) for y in (-18,18) for z in (16,87)] + [
    (y,z) for y in (-49,49) for z in (60,80)
]


def redondear(contorno, recorte=2.5, pasos=5):
    """Recorta esquinas del polígono con curvas de Bézier cuadráticas."""
    vertices = [Vector(p) for p in contorno]
    resultado = []
    for i, p in enumerate(vertices):
        a, b = vertices[i-1] - p, vertices[(i+1) % len(vertices)] - p
        radio = min(recorte, a.length * .30, b.length * .30)
        inicio = p + a.normalized() * radio
        fin = p + b.normalized() * radio
        for k in range(pasos + 1):
            t = k / pasos
            v = (1-t)**2 * inicio + 2*t*(1-t)*p + t*t*fin
            resultado.append(tuple(v))
    return resultado


def prisma(nombre, puntos, bajo, alto, eje="Z"):
    def convertir(p, altura):
        a,b = p
        return {"Z": (a,b,altura), "X": (altura,a,b), "Y": (a,altura,b)}[eje]
    n = len(puntos)
    vertices = [convertir(p,z) for z in (bajo,alto) for p in puntos]
    caras = [tuple(reversed(range(n))),tuple(range(n,2*n))]
    caras.extend((i, (i+1)%n, n+(i+1)%n, n+i) for i in range(n))
    m = bpy.data.meshes.new(nombre)
    m.from_pydata(vertices, [], caras)
    bm = bmesh.new()
    bm.from_mesh(m)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(m)
    bm.free()
    m.update()
    o = bpy.data.objects.new(nombre, m)
    bpy.context.collection.objects.link(o)
    return o


def rect(x0, y0, x1, y1, r):
    return redondear([(x0,y0), (x1,y0), (x1,y1), (x0,y1)], r)


def nervadura(y, cara, inferior, plana=False):
    # Profundidad mayor en el empotramiento, punta redondeada para extracción.
    raiz = [(62, inferior-10), (78, inferior-10), (151, inferior),
            (177, inferior), (181.5, inferior+2), (181.5, cara-1.5),
            (180, cara), (62, cara)]
    if plana:
        raiz = [(62,-8), (177,-8), (181.5,-5), (181.5,cara-1.5),
                (180,cara), (62,cara)]
    return prisma("Carril", redondear(raiz, 1.7), y-5.5, y+5.5, "Y")


def estructura():
    # Cada ala termina junto al carril exterior de su propia lámina vertical.
    # Arriba sólo quedan los apoyos locales de cartelas y abrazadera.
    def lado(extremo):
        return [(0,-8), (58,-8), (69,-15.5), (extremo-5,-15.5),
                (extremo,-11), (extremo,6), (extremo-5,11), (70,11),
                (57,24), (57,82), (53,88), (40,88), (31,97),
                (23,98), (0,98)]

    perfil = lado(111.5) + [(-y,z) for y,z in lado(98.5)[-2:0:-1]]
    o = prisma("Chasis · espina y carriles", redondear(perfil,3.2),58,64,"X")
    for y in (-44,44):
        join(o, nervadura(y,5,-8,plana=True))
    for y in (-91,-77,77,104):
        join(o, nervadura(y,5,-5))
    for x in (103,159):
        for y in (-44,44):
            cut(o,cyl("M4 soporte iPhone",(x,y,-1.5),2.25,19,"Z",48))
            # Avellanado 90° para que la lámina de la Pi asiente sobre el carril.
            bpy.ops.mesh.primitive_cone_add(vertices=64,radius1=2.15,radius2=5.0,
                                           depth=2.85,location=(x,y,4.075))
            cut(o,bpy.context.object)
    for y,z in TALADROS_TRASERA:
        cut(o, cyl("Paso M4", (61,y,z), 2.25,12,"X",48))
    # Los ocho puntos M4 conservan sus bandas de material; las aberturas
    # laterales no invaden los asientos del cabezal situados en Z60 y Z80.
    cut(o,prisma("Ventana de cableado",rect(-28,27,28,73,7),56,67,"X"))
    cut(o,prisma("Ventana inferior",rect(-9,2,9,20,4),56,67,"X"))
    luz = [(34,20), (47,15), (49,18), (49,43), (44,50), (37,50), (34,46)]
    for signo in (-1,1):
        cut(o,prisma("Alivio de ala",redondear([(signo*y,z) for y,z in luz],3),
                     56,67,"X"))
    for _,_,_,nivel,ys in HUELLAS.values():
        for y in ys:
            for x in TORNILLOS_X:
                cut(o,cyl("Paso M3",(x,y,nivel),1.75,42,"Z",48))
                asiento = nivel-5.5
                cut(o,cyl("Alojamiento tuerca M3",(x,y,asiento-12),
                          5.8/math.sqrt(3),24,"Z",6))
    return o


def lamina(slug):
    if slug != "lamina_pi":
        from laterales import lamina as lamina_vertical
        return lamina_vertical(slug, *HUELLAS[slug])

    cy, largo, ancho, nivel, ys = HUELLAS[slug]
    semi_y = 50
    z = nivel+4
    contorno = rect(69, cy-semi_y,181,cy+semi_y,5)
    o = prisma(slug,contorno,nivel,z)
    # Las orejetas se adelantan respecto a la bandeja y permiten meter el
    # tornillo de trípode por debajo de cada asiento.
    perfil = [(143,43),(159,43),(176,42),(193,50),(200,55),(202,59),
              (202,64),(197,70),(187,70),(165,56),(146,50)]
    for lado in (-1,1):
        pts = [(x,lado*y) for x,y in perfil]
        join(o,prisma("Oreja para trípode",redondear(pts,2.2),nivel,z))
        join(o,cyl("Asiento de cámara",(192,lado*60,z+.85),7.6,2.3,"Z",64))
        cut(o,cyl("Paso para 1/4-20 UNC",(192,lado*60,z),3.35,14,"Z",64))
    o["anclajes_futuros"]="Dos pasos Ø6,7 mm para tornillos de trípode 1/4-20 UNC. Entre ejes 120 mm."
    for x in TORNILLOS_X:
        for y in ys:
            cut(o,cyl("Paso M3",(x,y,z),1.75,12,"Z",48))
    apoyo = z+3
    # Cuatro patines elevan la base 3 mm y permiten salida lateral del aire.
    for x in (91,159):
        for y in (-29,29):
            join(o,prisma("Patín",rect(x-10,y-4,x+10,y+4,2),z-.35,apoyo))
    for i in range(7):
        x = 86 + i*13
        cut(o,prisma("Rejilla",rect(x-3,-18,x+3,18,2.8),nivel-1,z+1))
    # Tope posterior y cuatro guías cortas con 0,8 mm por lado. El extremo
    # frontal queda abierto para los puertos y las salidas de cables.
    for s in (-1,1):
        guia = cy+s*(ancho/2+.8+1.1)
        for x in (125-largo/2+8,125+largo/2-8):
            join(o,prisma("Guía lateral",rect(x-5,guia-1.1,x+5,guia+1.1,1),
                         z-.35,apoyo+3.2))
        px = 125-largo/2-.8
        y = cy+s*ancho*.27
        join(o,prisma("Tope de fondo",rect(px-2.2,y-5,px,y+5,1),
                     z-.35,apoyo+3.2))
    o["dimensiones_equipo_XY_mm"] = [largo,ancho]
    o["juego_por_lado_mm"] = .8
    return o


def crear():
    return [("chasis",estructura())] + [(slug,lamina(slug)) for slug in HUELLAS]
