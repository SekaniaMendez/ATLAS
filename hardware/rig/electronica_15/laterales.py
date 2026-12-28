"""Láminas laterales de taladrado libre. Sistema de montaje expresado en mm."""

import bmesh
import chasis
from build_print_kit import cyl, cut, join


def lamina(slug, cy, largo, ancho, nivel, ys):
    """Respaldo macizo con zapata integrada y cuatro pasos M3 sólo en el pie.

    largo y ancho son el tamaño del dorso del equipo en X y Z. El campo útil
    incluye el rectángulo completo, con un margen adicional alrededor.
    """
    if slug not in ("lamina_bateria", "lamina_fusibles"):
        raise ValueError(f"Lámina lateral desconocida: {slug}")
    bateria = slug == "lamina_bateria"
    signo = -1 if cy < 0 else 1
    centro_x = 125.0
    fondo = abs(cy)
    trasera = fondo - 4.0
    cota_apoyo = nivel + 8.0
    x0, x1 = centro_x - largo/2, centro_x + largo/2
    z1 = cota_apoyo + ancho
    exterior_pie = max(abs(y) for y in ys) + 6.0

    def intervalo(a, b):
        return sorted((signo*a, signo*b))

    def planta(nombre, xmin, xmax, u0, u1, z0, z2, radio):
        ymin, ymax = intervalo(u0, u1)
        return chasis.prisma(nombre, chasis.rect(xmin, ymin, xmax, ymax, radio),
                             z0, z2)

    pieza = planta(slug, 69.5, 180.0, trasera, exterior_pie,
                   nivel, nivel + 4, 3.8)

    # Las esquinas redondeadas quedan fuera del rectángulo nominal de la caja.
    superficie = chasis.rect(x0 - 2.5, nivel + .3, x1 + 2.5, z1 + 2.5, 2.2)
    y0, y1 = intervalo(trasera, fondo)
    join(pieza, chasis.prisma("Respaldo para perforar", superficie, y0, y1, "Y"))

    # La zapata del fusible termina antes de la tapa exterior. Las orejas
    # laterales conservan 4 mm de espesor en toda la huella de cada arandela.
    vuelo = 20.0 if bateria else 17.5
    join(pieza, planta("Zapata", x0 - 2, x1 + 2, trasera, fondo + vuelo,
                       nivel + 3.65, cota_apoyo, 1.7))
    for x in (75, 175):
        for y in ys:
            cut(pieza, cyl("Taladro vertical del pie M3", (x, y, nivel + 2),
                           1.75, 7, "Z", 64))

    bm = bmesh.new()
    bm.from_mesh(pieza.data)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=1e-5)
    bmesh.ops.dissolve_degenerate(bm, edges=list(bm.edges), dist=1e-5)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    if any(not e.is_manifold for e in bm.edges) or bm.calc_volume(signed=True) <= 0:
        bm.free()
        raise ValueError(f"Malla abierta o invertida: {slug}")
    bm.to_mesh(pieza.data)
    bm.free()
    pieza.data.update()
    pieza["campo_para_marcar_XZ_mm"] = [x0, x1, cota_apoyo, z1]
    pieza["espesor_uniforme_respaldo_mm"] = 4.0
    pieza["caras_respaldo_Y_mm"] = [signo*trasera, signo*fondo]
    pieza["montaje_chasis"] = "Cuatro M3; el equipo se fija tras marcar y perforar el respaldo."
    pieza["orientacion_impresion"] = (
        f"Cara interior |Y|={trasera:g} sobre la cama; rotar {signo*90:+d} grados en X"
    )
    return pieza
