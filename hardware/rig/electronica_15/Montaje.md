# ATLAS · Rig compacto de captura

El iPhone 14 Pro con funda es la cámara de captura. Va apaisado delante de la Raspberry Pi 5 y cubre toda su cara frontal. Las tres ópticas miran hacia el exterior. La separación permite ventilar y conectar los cables por detrás del teléfono. Una mordaza superior ajusta el teléfono y dos topes laterales impiden que se deslice a lo largo. El soporte completo pivota y se bloquea en tres posiciones. La lámina de la Pi incorpora dos orejas libres para una futura cámara o placa adaptadora.

Visto desde el frente de los puertos USB y Ethernet, la batería queda a la izquierda, la Raspberry Pi 5 horizontal en el centro y la caja de fusibles a la derecha. La batería y los fusibles van **de canto**, con su borde inferior a la misma altura que la base de la Pi. La tapa de fusibles queda hacia el exterior. Cada equipo lateral se presenta contra un respaldo macizo de 4 mm con un pie independiente. Los agujeros de la cara vertical se marcan con la pieza real y se hacen después de imprimir.

El MID-360 queda 55 mm más bajo que en la versión con las cajas horizontales. Su base desciende 15° hacia el exterior del bastón y el M12 mira en ese mismo sentido. Las cajas de referencia en Blender muestran la posición de montaje para marcar los taladros.

En Blender, el fotograma **1** muestra el montaje y el **72** muestra el despiece. En la colección de piezas impresas, el objeto **Ajuste · inclinación iPhone** tiene una propiedad entera llamada **Paso de inclinación**. Los valores −1, 0 y +1 representan los tres agujeros del índice. En la pose inicial el teléfono apunta horizontalmente.

## Dimensiones del conjunto

Envolvente del rig equipado con el iPhone a 0°, incluidas las abrazaderas y la tornillería. Se excluye el tubo del bastón.

| Medida | iPhone bajo la Pi | iPhone delante de la Pi |
| --- | ---: | ---: |
| Altura total | 266,7 mm | 163,7 mm |
| Ancho lateral | 211,5 mm | 211,5 mm |
| Fondo del conjunto | 226,2 mm | 277,7 mm |

Si ya imprimiste el rig compacto de cajas verticales, basta con sustituir la **08 ménsula** y el **09 balancín**. Se reutilizan ambos labios del iPhone, los herrajes y la lámina de la Raspberry Pi con sus dos pasos para trípode. En la postura horizontal, el centro de la funda está a 242,5 mm del eje del bastón. La revisión frontal recorta 103 mm de altura y aumenta 51,5 mm el fondo.

## Medidas de referencia

| Elemento | Cota de diseño |
| --- | --- |
| Bastón circular | Circunferencia 106 mm, diámetro nominal 33,74 mm |
| Sujeción | Dos abrazaderas de 18 mm de alto, separadas 71 mm entre centros. Comprobar un tramo recto de al menos 89 mm |
| Abrazaderas | Diámetro interior 35,50 mm, dos juntas abiertas de 2 mm por collar. Forro de EPDM de 1 mm nominal |
| Caja de fusibles | 82 × 73 × 40 mm |
| Batería | 75 × 80 × 20 mm |
| Carcasa oficial de la Pi 5 | 98,5 × 70,3 × 33 mm |
| MID-360 | Cuerpo de 65 × 65 × 60 mm, más el conector. Base centrada a 132 mm del eje del bastón, en Z82 |
| Chapa del sensor | Aluminio de 124 × 124 × 3 mm, esquinas achaflanadas. Cuatro pasos Ø3,4 mm en rectángulo de 48 × 36 mm y cuatro Ø4,5 mm en cuadrado de 98 mm |
| Batería vertical | Campo para marcar de 75 × 80 mm, con 20 mm de espesor de pack hacia fuera. Borde inferior en Z13 y superior en Z93 |
| Fusibles verticales | Campo para marcar de 82 × 73 mm, con 40 mm de profundidad de caja hacia fuera. Borde inferior en Z13 y superior en Z86 |
| Montaje de ambos respaldos | Sección maciza de 4 mm, lisa para taladrar. Cada pie lleva cuatro pasos M3 de fijación al chasis |
| Funda del iPhone, supuesto de partida | 152 × 76 × 11 mm, sin contar el relieve óptico. Medir largo, ancho y grosor de la funda puesta |
| Ajustes de la cuna | Ancho de 72 a 82 mm por tornillo. Largo de 148 a 153 mm y grosor de 9 a 12,5 mm mediante calzos de goma |
| Inclinación del iPhone | −15°, 0° y +15° alrededor de un eje M6, con pasador roscado M4 de bloqueo |
| Montaje futuro junto a la Pi | Dos orejas con pasos Ø6,7 mm, a 120 mm entre centros. Espesor local de 6 mm. Admiten tornillo metálico de trípode de ¼″-20 UNC desde abajo |

Las medidas de los equipos definen su envolvente. La forma de las tapas, los conectores y los fusibles internos es una aproximación visual. El modelo supone un tubo circular de sección constante a ambas alturas. Si el bastón real continúa por encima del LiDAR, tapa parte del barrido hacia atrás. Con el diámetro nominal y la posición del centro óptico, el tubo abarca unos 13° de azimut. Su altura determina qué elevaciones quedan afectadas.

## Peso y complejidad

El rig frontal requiere 14 piezas impresas de 11 diseños y 42 tornillos. Si ya está fabricado el rig compacto con el iPhone abajo, se pueden reutilizar 12 de las 14 piezas. La cantidad de uniones facilita cambiar un módulo de forma independiente, a costa de más tiempo de montaje.

| Concepto con el iPhone delante | Masa aproximada |
| --- | ---: |
| PETG impreso | 515–537 g |
| Chapa de aluminio de 3 mm | 123 g |
| Tornillería de acero modelada | 160 g |
| MID-360, iPhone 14 Pro, placa Pi 5 y carcasa con ventilador | 582 g |
| Subtotal con iPhone | 1,38–1,40 kg |
| Incremento con portaiPad inclinable, herrajes e iPad Air 5 Wi-Fi | 0,69–0,70 kg |
| Subtotal con ambos dispositivos | 2,07–2,10 kg |

Para obtener el peso de marcha, sumar bastón, batería, caja de fusibles, cables, fundas, gomas y sujeción de las dos cajas. Los valores son estimaciones de diseño. El PETG se estimó por secciones de los STL de 0,2 mm de altura de capa, boquilla de 0,4 mm, cinco perímetros de 0,45 mm, cuatro a cinco capas de tapa y relleno de 20–25 %. Se consideró macizo el espesor de 4 mm de los respaldos laterales. Densidad de cálculo 1,27 g/cm³. La estimación corresponde a pieza terminada, antes de añadir soportes de impresión y purgas. El montaje previo con iPhone inferior consumía aproximadamente 525–549 g de PETG bajo los mismos supuestos. [Ficha de PETG Prusament](https://prusament.com/wp-content/uploads/2022/10/PETG_Prusament_TDS_2021_10_EN.pdf)

Se utilizaron 265 g del MID-360, 206 g del iPhone 14 Pro y aproximadamente 45 + 66 g de Pi 5 y carcasa con ventilador. [Livox](https://www.livoxtech.com/mid-360/specs) · [Apple](https://support.apple.com/es-es/111849) · [Pi 5, Farnell](https://export.farnell.com/raspberry-pi/rpi5-8gb-single/rpi-5-board-2-4ghz-8gb-arm-cortex/dp/4256000) · [Carcasa, Adafruit](https://www.adafruit.com/product/5816)

## Piezas y herrajes

Los once STL están en milímetros, apoyados en Z0 y orientados para imprimir. El sufijo indica cuántas copias hacen falta. El conjunto utiliza **14 piezas impresas**. El chasis ocupa 113,5 × 210 mm en cama y llega a 123,5 mm de altura en la orientación suministrada.

Para dividir la pieza 01, usa el [chasis en tres piezas atornilladas](chasis_dividido/README.md). La mayor mide 120 × 132 × 123,5 mm. Esta variante conserva las demás piezas y añade cuatro tornillos M4×20, ocho arandelas y cuatro tuercas autoblocantes M4.

| Archivo | Cantidad |
| --- | ---: |
| 01_Chasis | 1 |
| 02_Brazo | 2 |
| 03_Semitapa | 2 |
| 04_Lamina_Pi | 1 |
| 05_Lamina_bateria | 1 |
| 06_Lamina_fusibles | 1 |
| 07_Apoyo_cabezal | 2 |
| 08_Mensula_foto | 1 |
| 09_Balancin_foto | 1 |
| 10_Cuna_iPhone | 1 |
| 11_Mordaza_iPhone | 1 |

| Unión | Tornillería métrica |
| --- | --- |
| Cierre de las dos abrazaderas | 4 M4×25 Allen, 4 arandelas M4 y 4 tuercas hexagonales M4 |
| Dos brazos al chasis | 4 M4×16 Allen, 4 arandelas M4 y 4 tuercas hexagonales M4 |
| Dos apoyos inclinados al chasis | 4 M4×18 Allen, 4 arandelas M4 y 4 tuercas hexagonales M4 de 3,2 mm de alto |
| Chapa a los dos apoyos | 4 M4×20 Allen, 8 arandelas M4 y 4 tuercas autoblocantes M4 |
| MID-360 a la chapa | 4 M3×8 Allen y 4 arandelas M3 de 0,5 mm |
| Tres láminas al chasis | 12 M3×14 Allen, 12 arandelas M3 y 12 tuercas hexagonales M3 |
| Ménsula del iPhone a los carriles | 4 M4×25 de cabeza avellanada a 90° (a ras) y 4 tuercas M4 |
| Balancín a la cuna | 2 M4×14 de cabeza avellanada a 90° (a ras) y 2 tuercas M4 |
| Eje e índice del iPhone | 1 M6×80 con 2 arandelas y 1 tuerca autoblocante M6. Para el índice, 1 M4×75 con 2 arandelas y 1 tuerca M4 |
| Mordaza ajustable | 2 M4×45 Allen, 2 arandelas M4 y 2 tuercas hexagonales M4 |

Se han dibujado arandelas M4 de Ø9 × 0,8 mm y M3 de Ø7 × 0,5 mm. Comprobar las dimensiones de los herrajes comprados. Para el forro, recortar cuatro tiras de EPDM de 1 mm, una por media abrazadera. Ajustar el largo de cada tira al arco interior y dejar libres los planos de cierre. El iPhone cubre los 70,3 × 33 mm del frente de la carcasa en las tres posiciones de inclinación. El espacio para una clavija frontal de USB o Ethernet supera 37 mm en el caso más ajustado del modelo. Para sacar la Pi, desconectar los cables, retirar el eje y el pasador y separar el bloque móvil con su cuna. Retirar los cuatro M3 de su lámina, elevarla 4 mm y deslizarla hacia el frente. Las láminas de los costados salen lateralmente con el iPhone montado.

Entre la cara de puertos laterales de la Pi y el respaldo de la batería quedan 33,85 mm. Elegir el conector y el radio de salida del cable dentro de ese espacio.

La Pi lleva cuatro almohadillas de cinta de doble cara de 1 mm. La tornillería entre los equipos laterales y sus respaldos se elige al medir el soporte o las orejas que se vayan a utilizar.

## Impresión y montaje

1. **Probar la abrazadera.** Imprimir primero un brazo y una semitapa en PETG o ASA. Como punto de partida para boquilla de 0,4 mm, usar capa de 0,2 mm y al menos cinco perímetros en las piezas que soportan carga. Con el forro puesto, presentar ambas mitades en las dos alturas elegidas. Ajustar los M4 alternando lados y comprobar el agarre y la luz entre mitades. Revisar la tolerancia del eje de los agujeros y el ajuste de las tuercas con esa misma impresora.
2. **Imprimir el resto.** El chasis se imprime sobre su cara trasera, cada apoyo del sensor sobre un lateral, la lámina de la Pi sobre la base y los dos soportes verticales con su respaldo contra la cama. Para poder perforar después, configurar ambos respaldos con relleno sólido en el espesor completo de 4 mm. Revisar en el laminador los puentes de agujeros horizontales y las entradas de las tuercas. Retirar restos de impresión de los alojamientos antes del montaje.
3. **Fabricar la chapa.** Usar el DXF a escala 1:1 en mm y desbarbar ambos lados. Colocar el MID-360 en contacto directo con la cara plana limpia del aluminio. Los M3×8 entran desde debajo de la chapa. Con 3 mm de metal y arandelas de 0,5 mm, penetran 4,5 mm en roscas de 5 mm. Medir esa proyección con los tornillos reales antes de introducirlos en el sensor.
4. **Montar el chasis.** Insertar las tuercas de las bridas de los brazos y atornillarlos a la trasera del chasis. Para volver a apretar el brazo inferior, extraer la lámina de la Pi y así liberar el acceso de la llave Allen. Antes de instalar la lámina de la Pi, fijar la ménsula del iPhone desde arriba con los M4×25 avellanados. Comprobar que las cuatro cabezas quedan a ras. Sujetar la lámina inferior sobre sus dos carriles, con tuercas bajo los carriles. Pegar la Pi en los cuatro patines con cinta de 1 mm. El hueco bajo la base y la ranura perimetral de la tapa sirven para ventilar.
5. **Marcar y montar las cajas laterales.** Presentar cada equipo vertical sobre el patín de su lámina. Usar los puntos de fábrica de la caja de fusibles y los del estuche o soporte externo del pack para marcar los centros. Reservar espacio para conectores, arandelas y la apertura de la tapa. Cerca del borde de la chapa del LiDAR quedan 7 mm detrás del respaldo. En esa zona, limitar a 6 mm el saliente de cabeza, tuerca o punta, para conservar 1 mm de holgura. Retirar el equipo antes de perforar la lámina. Desbarbar y probar la tornillería con el conjunto en la mano. Si el pack está envuelto en termorretráctil, fijarlo mediante un portabatería o abrazadera externa atornillada a la lámina. Para colocar cada módulo, apoyar el pie en sus dos carriles y fijar con cuatro M3×14. Al desmontar, desconectar los cables, retirar esos cuatro tornillos, levantar ligeramente el pie y sacar la lámina hacia el exterior.
6. **Instalar el cabezal.** Precargar las tuercas en las ranuras laterales de cada apoyo y fijar ambos al chasis. Atornillar la chapa con el sensor ya montado a los dos apoyos. Dejar libre el acceso al M12 y llevar el cable hacia el bastón, por debajo de la ventana óptica. Los ojales de los brazos permiten sujetar el mazo y descargar el esfuerzo de los conectores.
7. **Ensamblar la cuna.** Montar el balancín entre las dos caras de la ménsula con el M6×80 y su autoblocante. Fijar la cuna al balancín con los M4×14 avellanados antes de poner el teléfono. En la posición de captura elegida, introducir el M4×75 a través de ambas caras y del balancín y colocar su tuerca. Para cambiar de ángulo, sujetar el teléfono, retirar ese tornillo, girar y volver a atravesar los tres elementos.
8. **Ajustar a la funda.** Colocar pastillas de EPDM en los cantos de ambas mordazas y en los topes laterales. Para los 11 mm de grosor nominal, usar 1 mm en el lado de la pantalla y 2 mm en el lado del dorso. Con otras fundas, mantener 1 mm delante y elegir entre 0,5 y 4 mm detrás para llenar los 14 mm entre labios. Los topes de los extremos tienen 154 mm entre sí. Para una funda de 152 mm de largo corresponden dos calzos de 1 mm, uno por extremo. Las gomas deben tocar el borde de la funda y dejar libres lentes, botones y cristal. Para introducir el teléfono, abrir la mordaza hasta 88 mm, colocar la funda desde el frente y bajarla sobre el labio inferior. Ajustar después la mordaza móvil y alternar los dos M4×45 hasta eliminar el juego. Confirmar que el teléfono no se corre ni se inclina dentro de la cuna.
El puerto Lightning queda accesible por el extremo. Se comprobó el paso de una galga de 8 × 14 mm con 36 mm de recorrido. Verificar el cuerpo del enchufe que se vaya a usar.

9. **Comprobar la captura.** Revisar el encuadre del iPhone con el lente que se va a usar y la inclinación elegida. Para fusionar imagen y nube de puntos, volver a calibrar la posición y la orientación relativas con el cabezal rebajado. Repetir la calibración al cambiar el índice o el asiento del teléfono.

Para una cámara futura con rosca de trípode se puede usar cualquiera de los dos pasos junto a la Pi. Elegir la longitud del tornillo de ¼″-20 según los 6 mm de apoyo, la arandela y la profundidad admisible de la cámara. Si la cámara utiliza otro patrón, las dos orejas permiten atornillar una placa adaptadora. La compatibilidad de su envolvente y su peso dependen del modelo que se elija.

El prototipo requiere comprobar el cierre y el radio de curvatura de los cables reales, la retención con la masa completa, la vibración y la temperatura de los equipos en uso. Las cotas de acople y las mallas se han comprobado digitalmente. La carga admisible depende también del material, la orientación de capa, el tubo y la impresión concreta.

## Planos de fabricante

La carcasa oficial y su refrigeración están descritas en el [plano de Raspberry Pi, página 5](https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008159-DS-1-case-for-raspberry-pi-5-product-brief.pdf#page=5). Las roscas y su profundidad se muestran en el [plano mecánico de Livox](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf#page=21). La chapa de aluminio sigue la [recomendación de disipación de Livox](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf#page=11).

El iPhone 14 Pro mide 147,5 × 71,5 × 7,85 mm sin funda. Las medidas adicionales de la funda proceden del supuesto indicado en la tabla. [Especificaciones de Apple](https://support.apple.com/es-es/111849)
