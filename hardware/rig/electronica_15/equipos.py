"""Referencias de ocupación para el rig. Coordenadas locales en milímetros.

Las colecciones permiten ocultar un equipo completo. El origen de cada grupo
está en el centro de su cara de apoyo. Los detalles exteriores son ilustrativos.
"""
from math import cos, pi, radians, sin, sqrt

import bpy
import cabezal
import chasis


def acabado(nombre, color, rugosidad=0.4, metal=0.0, alfa=1.0):
    mat = bpy.data.materials.new(nombre)
    mat.diffuse_color = (*color, alfa)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Roughness"].default_value = rugosidad
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Alpha"].default_value = alfa
    return mat


def grupo(coleccion, nombre, origen, nota):
    sub = bpy.data.collections.new("REF · " + nombre)
    coleccion.children.link(sub)
    raiz = bpy.data.objects.new("REF · " + nombre + " · aproximación", None)
    sub.objects.link(raiz)
    raiz.location = origen
    raiz.empty_display_type = "PLAIN_AXES"
    raiz.empty_display_size = 8
    raiz["Uso"] = "Referencia dimensional y visual"
    raiz["Detalle"] = nota
    return raiz


def objeto(raiz, nombre, geometria, material):
    obj = bpy.data.objects.new(nombre, geometria)
    raiz.users_collection[0].objects.link(obj)
    obj.parent = raiz
    geometria.materials.append(material)
    return obj


def malla(raiz, nombre, vertices, caras, material):
    mesh = bpy.data.meshes.new(nombre)
    mesh.from_pydata(vertices, [], caras)
    mesh.update()
    return objeto(raiz, nombre, mesh, material)


def contorno(largo, ancho, radio, n=8):
    radio = min(radio, largo / 2 - 0.001, ancho / 2 - 0.001)
    puntos = []
    for cuarto, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        x, y = sx * (largo / 2 - radio), sy * (ancho / 2 - radio)
        for i in range(n + 1):
            a = pi / 2 * (cuarto + i / n)
            puntos.append((x + radio * cos(a), y + radio * sin(a)))
    return puntos


def apilar(raiz, nombre, anillos, material, suave=False):
    n = len(anillos[0])
    vertices = [punto for anillo in anillos for punto in anillo]
    caras = [tuple(reversed(range(n)))]
    for j in range(len(anillos) - 1):
        inicio = j * n
        for i in range(n):
            v = inicio + i
            w = inicio + (i + 1) % n
            caras.append((v, w, w + n, v + n))
    caras.append(tuple(range(len(vertices) - n, len(vertices))))
    obj = malla(raiz, nombre, vertices, caras, material)
    if suave:
        for poligono in obj.data.polygons[1:-1]:
            poligono.use_smooth = True
    return obj


def caja(raiz, nombre, centro, medidas, radio, material, chaflan=0.2):
    largo, ancho, alto = medidas
    c = min(chaflan, alto * 0.42, radio * 0.7)
    niveles = [(-alto / 2, c), (-alto / 2 + c, 0), (alto / 2 - c, 0), (alto / 2, c)]
    anillos = [[(x, y, z) for x, y in contorno(largo - 2*d, ancho - 2*d, radio - d)]
               for z, d in niveles]
    obj = apilar(raiz, nombre, anillos, material)
    obj.location = centro
    return obj


def torno(raiz, nombre, centro, perfil, material, n=72, eje_x=False, suave=True):
    angulos = [i * 2 * pi / n for i in range(n)]
    anillos = [[(radio*cos(a), radio*sin(a), z) for a in angulos] for radio, z in perfil]
    obj = apilar(raiz, nombre, anillos, material, suave)
    obj.location = centro
    if eje_x:
        obj.rotation_euler.y = pi/2
    return obj


def trazo(raiz, nombre, puntos, radio, material):
    curva = bpy.data.curves.new(nombre, "CURVE")
    curva.dimensions = "3D"
    curva.resolution_u = 1
    curva.bevel_depth = radio
    curva.bevel_resolution = 2
    curva.use_fill_caps = True
    tramo = curva.splines.new("POLY")
    tramo.points.add(len(puntos) - 1)
    for p, co in zip(tramo.points, puntos):
        p.co = (*co, 1)
    return objeto(raiz, nombre, curva, material)


def texto(raiz, nombre, caracteres, ubicacion, tamano, material, rotacion=(0, 0, 0)):
    curva = bpy.data.curves.new(nombre, "FONT")
    curva.body = caracteres
    curva.size = tamano
    curva.align_x = "CENTER"
    curva.align_y = "CENTER"
    obj = objeto(raiz, nombre, curva, material)
    obj.location, obj.rotation_euler = ubicacion, rotacion
    return obj


def baston(coleccion, goma, metal):
    r = grupo(coleccion, "Bastón", (0, 0, -35), "Tramo representado 249 mm. Sección circular supuesta a partir del perímetro de 106 mm.")
    radio = 106 / (2*pi)
    torno(r, "Tubo · sección circular", (0, 0, 0),
          [(radio-0.6, 0), (radio, 0.55), (radio, 248.45), (radio-0.6, 249)], metal)
    torno(r, "Tapón · cara superior", (0, 0, 0), [(radio-1.25, 248.9), (radio-1.5, 249)], goma)
    return r


def mid360(coleccion, goma, ferrule, sombra):
    r = grupo(coleccion, "Livox Mid-360", cabezal.CENTRO, "65 × 65 × 60 mm. Con M12, 73 mm de largo total. Cara de conexión hacia +X del rig.")
    r.rotation_euler.y = cabezal.ANGULO
    aluminio = acabado("Livox · aluminio microtexturado", (0.48, 0.51, 0.55), 0.28, 0.67)
    disipador = acabado("Livox · fundición satinada", (0.32, 0.345, 0.378), 0.35, 0.64)
    lente = acabado("Livox · ventana óptica", (0.009, 0.015, 0.023), 0.105, 0.42)
    dorado = acabado("M12 · contactos dorados", (0.50, 0.31, 0.085), 0.28, 0.78)
    caja(r, "Junta de la base", (0, 0, 1.2), (64.8, 64.8, 2.4), 5.4, goma, 0.35)
    caja(r, "Cárter inferior", (0, 0, 3.3), (65, 65, 4.5), 5.7, aluminio, 0.5)
    caja(r, "Núcleo del disipador", (0, 0, 15), (63.5, 58.4, 22.2), 6.9, disipador, 2.15)
    # Nueve nervaduras transversales con hombros redondeados, siguiendo el alzado.
    for indice in range(-4, 5):
        x = indice * 6.89
        alto = 31.6 - 5.2*(abs(x)/27.56)**2
        ancho = 63.6 if abs(indice) < 4 else 59.4
        niveles = [(4.3, ancho - 2), (5.4, ancho), (alto - 6.3, ancho),
                   (alto - 3, ancho-2.2), (alto-.8, ancho-7), (alto, ancho-12)]
        anillos = [[(u, v, z) for u, v in contorno(4.65, w, 1.95)] for z, w in niveles]
        aleta = apilar(r, "Nervadura disipadora", anillos, aluminio)
        aleta.location.x = x
    for lado in (-1, 1):
        cubre = caja(r, "Cara de extremo", (lado*31.15, 0, 13.0), (58.6, 19, 2.7), 4.3, aluminio, 0.5)
        cubre.rotation_euler = (pi/2, 0, pi/2)
    texto(r, "Marcado lateral", "LIVOX  Mid-360", (-32.51, 0, 13.5), 4.6, sombra, (pi/2, 0, -pi/2))
    torno(r, "Cuello de la óptica", (0, 0, 0), [(26.3, 27.1), (26.3, 33.2), (25.7, 34.4), (25.7, 35.6)], aluminio)
    torno(r, "Bisel de la ventana", (0, 0, 0), [(25.4, 33.8), (25.8, 34.4), (25.8, 38.7), (24.7, 39.5), (22.0, 39.5)], ferrule)
    for i in range(48):
        a = i*2*pi/48
        pieza = caja(r, "Estriado de la corona", (25.72*cos(a),25.72*sin(a),36.65), (0.45, 1.0, 3.6), 0.16, aluminio, 0.06)
        pieza.rotation_euler.z = a
    # Semidomo con meseta pequeña según el perfil de la ventana del fabricante.
    perfil = []
    for i in range(23):
        a = radians(72.1) * i/22
        perfil.append((22.2*cos(a), 39.5 + 20.5*sin(a)/sin(radians(72.1))))
    torno(r, "Cúpula óptica", (0, 0, 0), perfil, lente, n=112)
    centro = (32.5, 0, 14.3)
    torno(r, "M12 · base hexagonal", centro, [(6.6,0), (6.6,1.45)], ferrule, n=6, eje_x=True, suave=False)
    torno(r, "M12 · cuerpo", centro, [(5.8,1.4), (5.8,7.65), (5.55,8)], ferrule, eje_x=True)
    vueltas = 4
    puntos = []
    for i in range(161):
        a = 2*pi*vueltas*i/160
        puntos.append((34.5 + 4.9*i/160, 5.83*cos(a), 14.3+5.83*sin(a)))
    trazo(r, "M12 · filete helicoidal", puntos, 0.23, ferrule)
    torno(r, "M12 · inserto", centro, [(4.65,7.95), (4.65,8.015)], goma, eje_x=True)
    for i in range(8):
        a = i*2*pi/8 + pi/8
        torno(r, "Contacto ilustrativo", (40.37, 2.9*cos(a), 14.3+2.9*sin(a)), [(0.4,0),(0.37,0.16)], dorado, n=12, eje_x=True)
    return r


def bateria(coleccion):
    y, _, alto, nivel, _ = chasis.HUELLAS["lamina_bateria"]
    r = grupo(coleccion, "Pack de baterías", (125, y, nivel + 8 + alto/2),
              "Pack vertical de 75 × 80 × 20 mm. La salida del cable se comprueba en el pack físico.")
    r.rotation_euler.x = pi/2
    rojo = acabado("Batería · película granate", (0.30, 0.030, 0.045), 0.34, 0.08)
    borde = acabado("Batería · sello del termorretráctil", (0.235, 0.022, 0.033), 0.39)
    # Perfil continuo acanalado por las celdas en la cara superior.
    xs = [-37.5 + i*75/80 for i in range(81)]
    def cota(x):
        a = x/75*8*pi
        return 19.3 - 0.7*cos(a)
    perfil = [(-37.5, 3), (-36, 1), (-33.5, 0), (33.5, 0), (36, 1), (37.5, 3)]
    perfil += [(x, cota(x) - max(0, abs(x)-34)*1.25) for x in reversed(xs)]
    # Recorrido a lo largo de -Y conserva las normales exteriores del perfil XZ.
    anillos = [[(x*factor, y, 10+(z-10)*factor) for x,z in perfil] 
               for y, factor in [(40,0.94),(38.7,0.988),(35.5,1),(-35.5,1),(-38.7,0.988),(-40,0.94)]]
    apilar(r, "Envoltura del pack", anillos, rojo, suave=True)
    for lado in (-1, 1):
        y = lado * 35.6
        puntos = [(x, y, cota(x)-max(0, abs(x)-34)*1.25+0.02) for x in xs]
        trazo(r, "Línea de sellado", puntos, 0.11, borde)
    return r


def fusibles(coleccion, goma, sombra):
    y, _, alto, nivel, _ = chasis.HUELLAS["lamina_fusibles"]
    r = grupo(coleccion, "Caja de fusibles", (125, y, nivel + 8 + alto/2),
              "Caja vertical de 82 × 73 × 40 mm. La tapa ahumada abre hacia el exterior.")
    r.rotation_euler.x = -pi/2
    nylon = acabado("Fusibles · nylon negro", (0.022, 0.024, 0.031), 0.36)
    humo = acabado("Fusibles · policarbonato ahumado", (0.112, 0.135, 0.16), 0.18, 0.04, 0.38)
    dorado = acabado("Fusibles · latón", (0.46, 0.28, 0.075), 0.28, 0.73)
    colores = [acabado("Fusible · "+nombre, rgb, 0.26, 0.04, 0.90)
               for nombre,rgb in [("rojo", (0.50, 0.034, 0.026)), ("ámbar", (0.78, 0.34, 0.018)),
                                  ("azul", (0.034, 0.23, 0.46))]]
    caja(r, "Fondo y reborde de la caja", (0,0,4.1), (82,73,8.2), 5.6, nylon, 1.0)
    caja(r, "Cuerpo del portafusibles", (0,0,11.5), (79.4,70.6,12.4), 5.2, goma, 0.9)
    caja(r, "Junta perimetral", (0,0,17.6), (80.7,71.7,2.3), 5.5, sombra, 0.3)
    for i, x in enumerate((-20, 0, 20)):
        for j, y in enumerate((-13, 13)):
            caja(r, "Alojamiento del fusible", (x,y,20), (13,20,5.9), 2.0, nylon, 0.7)
            caja(r, "Fusible de cuchilla", (x,y,25.4), (7.1,15.6,8.4), 1.15, colores[(i+j)%3], 0.65)
            for signo in (-1,1):
                caja(r, "Punto de prueba", (x,y+signo*4.8,29.63), (2.1,2.5,0.16), 0.45, dorado, 0.035)
    # Cubierta hueca de una pieza. Las paredes y el techo se encuentran en la arista
    # superior y mantienen visibles los fusibles a través del policarbonato.
    niveles = [(18.6,80.2,71.2,5.6),(20.1,80.2,71.2,5.6),(37.6,77.3,68.2,5.4),
               (39.4,74.7,65.8,5.0),(40.0,72.7,63.8,4.8)]
    rings = [[(x,y,z) for x,y in contorno(l,a,radio)] for z,l,a,radio in niveles]
    n = len(rings[0])
    caras = []
    for j in range(len(rings)-1):
        for i in range(n):
            k = (i+1)%n
            caras.append((j*n+i,j*n+k,(j+1)*n+k,(j+1)*n+i))
    caras.append(tuple(range(n*(len(rings)-1),n*len(rings))))
    malla(r, "Tapa de policarbonato", [p for anillo in rings for p in anillo], caras, humo)
    for s in (-1,1):
        caja(r,"Cierre de la cubierta", (s*39.9,0,17.7), (2.0,14.0,6.8), 0.7, nylon, 0.3)
    return r


def raspberry(coleccion, goma, sombra, ferrule):
    r = grupo(coleccion, "Raspberry Pi 5 con carcasa", (125, 0, 13), "Carcasa oficial 98.5 × 70.3 × 33 mm. Color ilustrativo inspirado en la maqueta.")
    lila = acabado("Raspberry Pi · lila mineral", (0.33, 0.28, 0.415), 0.36)
    claro = acabado("Raspberry Pi · tapa lila", (0.47, 0.43, 0.55), 0.35)
    glifo = acabado("Raspberry Pi · serigrafía", (0.24, 0.19, 0.32), 0.52)
    azul = acabado("Raspberry Pi · lengüeta USB 3", (0.016, 0.20, 0.53), 0.35)
    caja(r,"Base moldeada", (-0.2,0.17,5.4), (98.1,69.96,10.8), 8.1, lila, 1.1)
    caja(r,"Junta de carcasa", (0,0,10.9), (97.9,69.75,0.55), 7.9, sombra, 0.07)
    caja(r,"Marco del ventilador", (-0.2,0.17,19.95), (98.1,69.96,17.75), 8.1, claro, 0.6)
    caja(r,"Toma de aire perimetral bajo la tapa", (0,0,29.25), (94.6,66.2,2.25), 7.2, sombra, 0.32)
    caja(r,"Tapa extraíble", (0,0,31.42), (98.5,70.3,3.16), 7.95, claro, 0.7)
    # Frente del conector. Pequeñas superficies metálicas planas mantienen la
    # representación de los conectores dentro de las cotas nominales de la carcasa.
    for y, lengueta in ((-20.1, azul), (-1.1, goma)):
        plinto = caja(r, "Marco de dos USB-A", (48.84,y,14.35), (15.4,16.9,0.45), 1.05, ferrule, 0.10)
        plinto.rotation_euler = (pi/2,0,pi/2)
        for z in (10.45,18.15):
            cara = caja(r,"Boca USB-A", (49.12,y,z), (12.8,5.65,0.10), 0.65, sombra, 0.02)
            cara.rotation_euler = (pi/2,0,pi/2)
            lengua = caja(r,"Lengüeta USB-A", (49.20,y,z+0.62), (9.3,1.15,0.09), 0.22, lengueta, 0.018)
            lengua.rotation_euler = (pi/2,0,pi/2)
    for nombre, x, tam, mat in [("Blindaje RJ45",48.84,(16.4,13.9,0.45),ferrule),
                                ("Boca RJ45",49.12,(13.0,9.8,0.11),sombra)]:
        frente = caja(r, nombre, (x,19.2,13.3), tam, 0.8, mat, 0.025)
        frente.rotation_euler = (pi/2,0,pi/2)
    for x, ancho, alto in ((-34,9.3,3.5),(-11.1,8.2,4.0),(4.1,8.2,4.0)):
        for nombre, y, w, h, mat in [("Blindaje lateral",-34.88,ancho+1.25,alto+1.0,ferrule),
                                     ("Boca lateral",-35.045,ancho,alto,sombra)]:
            conector = caja(r,nombre,(x,y,10.5),(w,h,0.20),min(h/2-0.1,1.15),mat,0.035)
            conector.rotation_euler.x = pi/2
    texto(r,"Identificación del equipo","Raspberry Pi 5",(0,0,33.025),4.0,glifo)
    return r


def crear():
    """Crea cinco referencias agrupadas dentro de la colección activa de Blender."""
    coleccion = bpy.context.collection
    goma = acabado("Equipo · polímero grafito", (0.019,0.023,0.028), 0.52)
    sombra = acabado("Equipo · interior oscuro", (0.0055,0.0075,0.011), 0.57)
    ferrule = acabado("Equipo · acero niquelado", (0.44,0.49,0.52), 0.25, 0.78)
    metal = acabado("Bastón · aluminio negro anodizado", (0.033,0.041,0.050), 0.39, 0.63)
    return [baston(coleccion,goma,metal),mid360(coleccion,goma,ferrule,sombra),
            bateria(coleccion),fusibles(coleccion,goma,sombra),raspberry(coleccion,goma,sombra,ferrule)]


def iphone():
    """Añade la referencia del iPhone 14 Pro apaisado con funda.

    X local sigue el largo del móvil (+Y del rig), Y local su ancho (+Z del
    rig), y Z local va de la pantalla hacia las cámaras (+X del rig).
    """
    r = grupo(bpy.context.collection, "iPhone 14 Pro con funda", (186.5, 0, -64),
              "Funda estimada de 152 × 76 × 11 mm. Cámaras orientadas al exterior. "
              "El relieve y las posiciones ópticas son referencias visuales.")
    r.rotation_euler = (pi/2, 0, pi/2)
    funda = acabado("iPhone · elastómero verde bosque", (.047,.091,.066), .52)
    nodes = funda.node_tree.nodes
    grano = nodes.new("ShaderNodeTexNoise")
    grano.inputs["Scale"].default_value = 220
    grano.inputs["Detail"].default_value = 2
    relieve = nodes.new("ShaderNodeBump")
    relieve.inputs["Strength"].default_value = .22
    relieve.inputs["Distance"].default_value = .065
    funda.node_tree.links.new(grano.outputs["Fac"], relieve.inputs["Height"])
    funda.node_tree.links.new(relieve.outputs["Normal"],nodes["Principled BSDF"].inputs["Normal"])
    marco = acabado("iPhone · canto de goma", (.025,.052,.041), .42)
    metal = acabado("iPhone · aros de acero grafito", (.135,.146,.161), .23, .84)
    cristal = acabado("iPhone · cristal óptico", (.011,.023,.045), .09, .46)
    vidrio = acabado("iPhone · pantalla en reposo", (.009,.014,.023), .14, .38)
    negro = acabado("iPhone · interior", (.006,.007,.010), .51)
    blanco = acabado("iPhone · difusor de flash", (.73,.68,.55), .31, .10)
    caja(r, "Funda · perímetro absorbente", (0,0,0), (151.75,75.45,10.60), 11.9, marco, 1.05)
    caja(r, "Funda · dorso texturizado", (0,0,4.72), (152,76,1.56), 12.4, funda,.52)
    caja(r, "Funda · labio del cristal", (0,0,-4.70), (152,76,1.34), 12.4, marco,.44)
    caja(r, "Bisel frontal", (0,0,-5.39), (147.3,71.55,.16), 10.6, negro,.03)
    caja(r, "Cristal frontal", (0,0,-5.465), (143.8,67.9,.07), 9.8, vidrio,.015)
    caja(r, "Dynamic Island", (-59.3,0,-5.507), (4.6,14.9,.025), 2.26, negro,.005)

    # La isla está junto al extremo superior del teléfono, a un lado de las mordazas.
    ix, iy = -53.7, -15.7
    caja(r, "Contorno protector de las cámaras", (ix,iy,5.81), (36.8,37.0,1.72), 8.15, marco,.54)
    caja(r, "Base de las ópticas", (ix,iy,6.47), (34.0,34.2,.60), 7.20, metal,.22)
    # Las dos ópticas en línea siguen el eje largo del móvil en esta orientación.
    for indice,(dx,dy) in enumerate(((-8.35,-7.95),(8.35,-7.95),(0,8.25)),1):
        centro = (ix+dx, iy+dy, 0)
        torno(r, f"Objetivo {indice} · aro protector", centro,
              [(7.42,6.67),(7.58,6.92),(7.58,7.34),(7.31,7.58),(6.49,7.58)], metal)
        torno(r, f"Objetivo {indice} · ventana", centro,
              [(6.76,7.56),(6.62,7.61),(6.37,7.66)], cristal)
        torno(r, f"Objetivo {indice} · diafragma", centro,
              [(3.17,7.658),(3.04,7.676)], negro)
    for nombre,dx,dy,radio,material in [
        ("Flash True Tone",-11.7,7.7,2.44,blanco),
        ("Escáner LiDAR",11.75,7.75,2.45,negro),
        ("Micrófono trasero",9.95,13.05,.65,negro)]:
        torno(r,nombre,(ix+dx,iy+dy,0),[(radio+.22,6.72),(radio,6.86)],material,n=40)

    for nombre, x,y, largo in [("Volumen +",-33.7,37.78,9.5),("Volumen −",-19.4,37.78,9.5),
                               ("Silencio",-48.7,37.78,5.5),("Botón lateral",-24.5,-37.78,16.0)]:
        caja(r, nombre, (x,y,-.15), (largo,.44,2.45), .19, marco, .13)
    # El puerto Lightning y las rejillas se muestran en el extremo inferior.
    abertura = caja(r,"Recorte del puerto Lightning",(75.86,0,0),(4.35,12.2,.26),1.95,negro,.045)
    abertura.rotation_euler.y=pi/2
    for signo in (-1,1):
        for i in range(4):
            y=signo*(10.7+2.05*i)
            torno(r,"Rejilla acústica",(75.83,y,0),[(.66,0),(.62,.13)],negro,n=20,eje_x=True)
    return r
