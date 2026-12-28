"""Compone las dos vistas transparentes del rig en una lámina PNG (Pillow)."""

import argparse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


PAPEL = '#F4F5F1'
TINTA = '#193236'
PETROLEO = '#31575A'
NARANJA = '#B64B27'


def fuente(tamano, negrita=False):
    """Emplea fuentes de sistema y admite macOS y Linux."""
    candidatas = [
        ('/System/Library/Fonts/Avenir Next.ttc', 0 if negrita else 5),
        ('/usr/share/fonts/truetype/dejavu/DejaVuSans' +
         ('-Bold.ttf' if negrita else '.ttf'), 0),
    ]
    for ruta, indice in candidatas:
        if Path(ruta).is_file():
            return ImageFont.truetype(ruta, tamano, index=indice)
    return ImageFont.load_default(size=tamano)


def componer_vista(lamina, archivo, marco, fondo):
    dibujo = ImageDraw.Draw(lamina)
    x, y, ancho, alto = marco
    dibujo.rectangle((x, y, x + ancho - 1, y + alto - 1), fill=fondo)
    with Image.open(archivo) as original:
        vista = original.convert('RGBA')
    caja = vista.getchannel('A').getbbox()
    if caja is None:
        raise ValueError(f'La vista está completamente vacía: {archivo}')
    vista = vista.crop(caja)
    margen_x, margen_y = 26, 19
    factor = min((ancho - 2 * margen_x) / vista.width,
                 (alto - 2 * margen_y) / vista.height)
    tamano = (round(vista.width * factor), round(vista.height * factor))
    vista = vista.resize(tamano, Image.Resampling.LANCZOS)
    centro = (x + (ancho - vista.width) // 2, y + (alto - vista.height) // 2)
    lamina.paste(vista, centro, vista)


def componer(montado, despiece, salida, detalle=False, ipad=False):
    lamina = Image.new('RGB', (1800, 1100), PAPEL)
    d = ImageDraw.Draw(lamina)
    d.text((58, 29), 'ATLAS', font=fuente(107, True), fill=TINTA, anchor='lt',
           stroke_width=0)
    d.line((411, 37, 411, 119), fill='#A8B7B3', width=2)
    subtitulo = 'Montaje del\niPhone 14 Pro' if detalle else 'Rig compacto\nde captura'
    if ipad:
        subtitulo = 'Soporte trasero\npara iPad Air'
    d.multiline_text((447, 32), subtitulo, font=fuente(38),
                     fill=TINTA, spacing=-5)

    # Las cifras comparten línea de base y las unidades conservan su escala.
    if ipad:
        indicadores = [(930, '0° / 15° / 30°', 'Ángulo de la pantalla'),
                       (1260, '2 mordazas', 'Ajuste del borde superior'),
                       (1550, '2 collares', 'Fijación al bastón')]
        pies = [('Pantalla hacia arriba', ('El ajuste intermedio de 15° orienta la pantalla',
                                          'hacia quien lleva el bastón.')),
                ('Soporte regulable', ('La articulación se bloquea en tres posiciones.',
                                      'Las dos orejas para cámaras quedan libres.'))]
    elif detalle:
        indicadores = [(895, '−15° / 0° / +15°', 'Bloqueos del teléfono'),
                       (1265, 'Ø6,7 mm', 'Dos pasos en la lámina'),
                       (1515, '¼-20 UNC', 'Tornillo compatible')]
        pies = [
            ('Sujeción del iPhone', ('Dos tornillos regulan la mordaza. Junto a la Raspberry Pi,',
                                'la lámina ofrece dos puntos para una cámara adicional.')),
            ('Acceso trasero', ('La horquilla deja paso a USB y Ethernet. El pasador',
                                  'fija la inclinación en −15°, 0° o +15°.'))]
    else:
        indicadores = [(965, '103 mm', 'Reducción de altura'),
                       (1230, '15°', 'Inclinación del LiDAR'),
                       (1495, '2 anclajes', 'Para cámaras futuras')]
        pies = [
            ('Conjunto montado', ('El iPhone cubre el frente de la Raspberry Pi.',
                                  'Batería y fusibles quedan de canto a sus dos lados.')),
            ('Opción con iPad', ('La tableta se sujeta a las dos abrazaderas traseras.',
                               'Las dos orejas de trípode quedan libres en el frente.'))]
    for x, valor, etiqueta in indicadores:
        d.text((x, 44), valor, font=fuente(39, True), fill=TINTA, anchor='lt')
        d.text((x, 99), etiqueta, font=fuente(20), fill=PETROLEO, anchor='lt')
    d.line((62, 164, 1738, 164), fill=TINTA, width=2)

    componer_vista(lamina, montado, (62, 191, 925, 682), '#DCE5E4')
    componer_vista(lamina, despiece, (1007, 191, 731, 682), '#E8ECE7')
    for x, (titulo, lineas) in zip((62, 1007), pies):
        d.text((x, 903), titulo, font=fuente(42, True), fill=TINTA, anchor='lt')
        d.text((x, 970), lineas[0], font=fuente(25), fill=PETROLEO, anchor='lt')
        d.text((x, 1008), lineas[1], font=fuente(25), fill=PETROLEO, anchor='lt')
    d.line((62, 1070, 1738, 1070), fill='#A8B7B3', width=1)
    d.line((62, 1070, 205, 1070), fill=NARANJA, width=4)
    lamina.save(salida, format='PNG', optimize=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('montado', type=Path)
    parser.add_argument('despiece', type=Path)
    parser.add_argument('salida', type=Path)
    parser.add_argument('--detalle', action='store_true',
                        help='Dos vistas del teléfono y su pivote.')
    parser.add_argument('--ipad', action='store_true', help='Vistas del soporte trasero para tableta.')
    args = parser.parse_args()
    componer(args.montado, args.despiece, args.salida, args.detalle, args.ipad)
