# ATLAS · Chasis 01 en tres piezas

Esta variante sustituye únicamente a `01_Chasis_x1.stl` del [rig compacto de 15°](../Montaje.md). Cada parte cabe dentro de 140 × 140 × 140 mm. Una vez unidas, las alas recuperan los 210 mm de ancho del original.

[Kit para imprimir](ATLAS-Chasis-01-para-imprimir.zip) · [Guía de taller](Guia-chasis-01.pdf) · [Modelo editable](ATLAS-Chasis-01.blend)

![Despiece con el ala de batería en naranja y la de fusibles en azul](Despiece.png)

## Qué imprimir

Usa las **dos planchas 3MF** o **un ejemplar de cada STL**, al 100 % y en milímetros. Las planchas contienen geometría sin perfil de máquina. La altura indicada en la última columna corresponde a la orientación de impresión.

| Plancha | Pieza | Base (mm) | Altura (mm) |
| --- | --- | ---: | ---: |
| [01A](01A_Centro.3mf) | [01A · Centro](01A_Centro_x1.stl) | 120 × 132 | 123,5 |
| [01BC](01BC_Alas.3mf) | [01B · Batería](01B_Ala_bateria_x1.stl) | 117,5 × 47,5 | 27 |
| 01BC | [01C · Fusibles](01C_Ala_fusibles_x1.stl) | 117,5 × 60,5 | 27 |

En una cama útil de 140 × 140 mm, el centro deja 4 mm por lado en el eje más justo. Revisa el espacio disponible si añades borde de adhesión o falda. Las alas están separadas 8 mm en la segunda plancha. Si usas la plancha antigua `01_Chasis_y_bateria.3mf` del kit con iPad, omite solo el chasis 01. Conserva la lámina 05 y las dos semitapas T1.

Mantén las caras de apoyo suministradas. El centro descansa sobre la trasera y las alas sobre la cara plana de los carriles. Como punto de partida para PETG con boquilla de 0,4 mm, usa capas de 0,2 mm y cinco perímetros. Revisa los puentes de los taladros y los huecos de las guías en la vista por capas.

## Unión

Se añaden **4 tornillos Allen M4×20 de cabeza cilíndrica, 8 arandelas planas M4 de Ø9 × 0,8 mm y 4 tuercas autoblocantes M4 de 5 mm de alto**. Cada tornillo lleva una arandela bajo la cabeza y otra bajo la tuerca. La punta sobresale 2,4 mm de la tuerca con estas medidas nominales.

1. Con los carriles hacia ti y la ventana grande hacia arriba, coloca 01B a la izquierda y 01C a la derecha. Los carriles del ala de batería están más juntos.
2. Antes de instalar las láminas, encaja las guías del centro en las cavidades de las alas. Cada guía sobresale 2,5 mm y tiene 0,30 mm de juego por lado. Retira rebabas si las caras no asientan a ras.
3. Pasa dos tornillos por ala desde el lado de los carriles. Coloca detrás la segunda arandela y la tuerca con el anillo de nailon hacia fuera. Aprieta alternando los dos tornillos de cada lado, sin deformar el plástico.
4. Comprueba con una regla que los seis carriles queden a la misma altura. Presenta 04, 05 y 06 sin forzarlas. Retíralas para continuar con el [orden de montaje del rig](../Montaje.md#impresión-y-montaje). Prueba primero el ajuste sin equipos y después la carga de forma gradual antes de usarlo en campo.

![Chasis montado](Montado.png)

## Archivos de diseño y comprobación

En Blender, el fotograma 1 muestra el conjunto y el 72 el despiece. La colección de tornillería es solo de referencia. Para regenerar las piezas con Blender 5.2 desde esta carpeta, indica una carpeta de destino independiente si deseas conservar los archivos actuales.

```sh
blender -b --factory-startup --python-exit-code 1 --python dividir.py -- /tmp/atlas-chasis-01-prueba
blender -b --factory-startup --python-exit-code 1 --python comprobar.py -- /tmp/atlas-chasis-01-prueba
```

El primer script genera los STL, las dos planchas, el archivo de Blender y las vistas. El segundo vuelve a colocar los STL en el montaje de referencia y busca interferencias con las otras 13 piezas impresas, comprueba los 24 pasos originales y el acceso a los cuatro M4 nuevos. La verificación digital no mide la resistencia, la vibración ni las tolerancias de la impresión real.
