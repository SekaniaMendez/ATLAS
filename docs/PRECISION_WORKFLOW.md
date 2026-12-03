# Recorrido, referencias y comprobación de precisión

Esta versión añade ajuste **offline** del recorrido, reintegración fina desde RAW,
compensación de traslación acotada y corrección en vivo mediante revisitas a referencias
estructurales guardadas. El mapa usa un marco métrico local.
No se impone que paredes y suelos sean perfectamente rectos ni ortogonales.

## Capturar con el iPhone o iPad por Wi-Fi

```sh
./startFusion.sh --without-gnss --without-camera
```

La Mac y el visor deben compartir Wi-Fi o el internet compartido del teléfono.
La guía llega por el mismo stream que el mapa; no necesita USB. Requiere la
versión de ATLAS Viewer que entiende referencias estructurales. La cámara RGB
conserva su configuración y sincronización independientes; la guía no verifica
la calibración de cámara ni convierte un mapa en topográfico.

1. Espera el inicio del seguimiento y apunta hacia una esquina con suelo visible. ATLAS
   busca hasta dos caras verticales independientes en cada sector (paredes o caras
   planas de pilares) y una superficie horizontal inferior con soporte medido.
2. Sostén el equipo con la mano. En **Mapa** aparecen el ID de la candidata, su marcador
   y una barra. La Mac confirma al menos ocho segundos de estabilidad en cinco ventanas
   independientes. Con el primer análisis se necesitan aproximadamente 10–12 segundos.
   El piso y la cara principal se comprueban durante la toma. Para la segunda cara
   bastan tres ventanas independientes en las que coincidan la orientación, la
   posición del plano y la zona cubierta por los puntos. Las tres pueden estar separadas
   por ventanas en las que la cara apenas asoma o queda oculta.
3. La guía tolera hasta 8 cm de desplazamiento y 5° de cambio de orientación durante la
   toma. En medio segundo de IMU comprueba el pico de giro (0,18 rad/s), la desviación
   de la gravedad (1,3 m/s²) y la vibración RMS (0,065 rad/s y 0,45 m/s²). Al superar
   un límite se muestra el motivo y se congela el progreso. Estos límites solo rigen la
   toma de la referencia.
4. Al volver en un máximo de 15 segundos, se contrastan la posición, la orientación
   y los planos del sector. Una coincidencia permite reanudar desde el progreso
   validado. Si el sector cambia o caduca, se descarta su evidencia pendiente.
   Las referencias ya guardadas, el mapa confirmado y el registro RAW se conservan.

Si falta una vista, la tarjeta puede indicar **Segunda cara (2/3 vistas)**. El
número cuenta las observaciones de esa cara. Si ya se midió algún fragmento,
una diana turquesa señala dónde ampliar el encuadre. Las indicaciones de izquierda
y derecha usan el frente seleccionado del sensor (por defecto, el lado del cable).
Si todavía falta localizar otra cara, encuadra una esquina o el lateral de un pilar.
Para añadir el piso, incluye su unión con la pared. Puedes girar el equipo desde
el mismo sitio para seguir la indicación. Durante el giro se pausa el conteo.
Al estabilizarse, la captura puede continuar si reconoce el sector, con hasta
12 cm de desplazamiento y 60° de giro respecto a la pose inicial de la toma.

### Corregir la deriva al regresar

El rango indica cuántas direcciones independientes de traslación puede medir una
referencia. Una vez que el equipo se aleja al menos 3 m y vuelve a 2 m de la pose guardada,
mantén visible el mismo sector durante dos ventanas nuevas de unos dos segundos.
Se puede verificar la revisita caminando despacio, con poses fiables y hasta 1 m
de desplazamiento y 0,35 rad de giro dentro de cada ventana.
ATLAS ajusta las muestras actuales y las guardadas en ambos sentidos, comprueba
que hay suficiente solapamiento y rechaza ubicaciones ambiguas.

| Geometría persistente | Qué puede corregir al regresar |
| --- | --- |
| Una cara vertical, 1/3 | La distancia a esa cara y la orientación de su normal. Se conservan las dos componentes de posición sobre el plano y el giro alrededor de la normal. |
| Piso y pared, 2/3 | La altura, la distancia perpendicular a la pared y la orientación determinada por ambos planos. El avance paralelo a la unión de pared y piso sigue dado por la odometría. |
| Dos caras verticales independientes, 2/3 | La posición en las dos direcciones normales y la orientación. El desplazamiento a lo largo de la intersección queda libre. |
| Piso y dos caras independientes, 3/3 | La posición y orientación completas, si los puntos permiten un ajuste bien condicionado. |

La corrección parcial conserva las componentes libres de la pose que ya muestra el
mapa, incluidas las correcciones de revisitas anteriores. Cada plano que interviene
en el ajuste debe tener muestras repartidas por la zona compartida. Si al regresar
a una referencia 3/3 solo se ven el piso y la pared principal, dos ventanas que
confirmen ambos planos permiten corregir la altura y la distancia a la pared.
Si las mediciones se contradicen o la coincidencia es ambigua, se descarta el ajuste.
Una referencia parcial puede ampliarse al observar otra superficie persistente.

Las correcciones aceptadas se distribuyen según la distancia recorrida y el giro
desde el ancla o el último cierre. Detenerse a observar una pared conserva la
misma corrección mientras el sensor permanece quieto. El visor, la trayectoria
CSV, los marcos guardados y las exportaciones del mapa usan esas coordenadas. La odometría interna y los
índices del archivo de color siguen en su marco de adquisición. El archivo de
vóxeles vuelve a agrupar en la rejilla corregida los puntos que caen en una
misma celda. La estimación del recorrido sigue siendo local.

En `lidar/slam_session.txt`, `live_loop_attempts` cuenta ventanas contrastadas y
`live_loop_closures` cuenta correcciones aplicadas. `live_loop_partial_closures`
cuenta cuántas de ellas fueron parciales. También se guardan el ID, el rango, el
desplazamiento y el giro de la última corrección y el motivo del último intento. Una coincidencia
fallida permite continuar capturando. Con `--no-live-loop-closure` se mantiene
la guía y se desactiva la corrección. Con `--no-structural-references` también
se desactiva la guía. Los marcos se guardan en `lidar/referencias.json`; el
límite histórico es de 64 por sesión.

## Máscara del montaje

El frente elegido es **el lado del cable: −X nativo del MID-360**, de acuerdo con
el diagrama de coordenadas del [manual oficial](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf).
La selección se calcula antes de rotar el barrido al mapa.

El modo de trabajo recomendado es `--lidar-view cable-front --lidar-view-scope map`:
se conserva el campo de 360° para calcular el movimiento y se recorta la cobertura
visible/exportada a las celdas que se observaron hacia el cable. Una zona ya
observada se conserva cuando giras; no es un recorte fijo en los ejes del mundo.
Las observaciones de seguimiento siguen participando en el mapa interno y en
la estimación de su geometría. El RAW conserva todas las direcciones.

Para excluir el lado contrario también del cálculo del movimiento:

```sh
./startFusion.sh --without-gnss --without-camera \
  --lidar-view cable-front --lidar-view-scope all
```

La máscara estricta de 180° falló en la reproducción del último recorrido casi
al inicio, mientras el mismo RAW con 360° completó 5294 poses. Por eso no debe
confundirse una máscara del operador con una mejora automática del seguimiento.
`--lidar-view all` desactiva el recorte. `--lidar-min-range 0.85` conserva el filtro
de cercanía acordado; se puede configurar entre 0.1 y 5 m.

## Después de capturar

Ctrl+C una sola vez y espera el cierre. `startFusion.sh` conserva RAW, trayectoria,
mapa y referencias. `startAtlas.sh` también conserva ahora RAW aunque elimine el
PLY intermedio tras una conversión geométrica válida.

Ejecuta `refineAtlas.sh` con RAW, trayectoria y mapa de **la misma sesión**. El
[procedimiento offline](OFFLINE_REFINEMENT.md) detalla el comando, los rechazos de
cierres, la reintegración a 2.5 cm y los controles. Una celda de 2.5 cm no significa
2.5 cm de exactitud. Los resultados siempre van a un directorio nuevo.

Para volver a extraer CAD del resultado elegido:

```sh
./createCAD.sh output/refinement/mi-recorrido-refinado/map_refined.ply \
  output/cad/mi-recorrido-refinado
```

La compensación de movimiento en vivo usa una trayectoria local acotada y vuelve
a velocidad constante si no tiene evidencia suficiente. No integra aceleración
sin límite ni sustituye un sistema LIO completo. Detalles y pruebas en
[MOTION_COMPENSATION.md](MOTION_COMPENSATION.md). Para comparar se puede usar
`--no-motion-compensation`; para desactivar la guía, `--no-structural-references`.

## Red y medidas reales

La MLP local tiene 12 entradas, 16 neuronas ocultas y tres clases: otro, pared y
suelo. Se ejecuta en C++ sin un servicio externo. El primer entrenamiento usa
cuatro capturas y etiquetas geométricas provisionales: no había etiquetas
humanas en las tres colecciones guardadas. Su acuerdo con esas reglas no mide
reconocimiento semántico real. [Entrenamiento y evaluación](STRUCTURAL_LEARNING.md).

La predicción no confirma una referencia ni altera un plano por sí sola. Aún
hace falta etiquetar paredes, muebles, suelos y contraejemplos en varios lugares.

Para una comprobación externa, identifica un punto físico y el origen del marco,
o mide perpendicularmente a la pared. Anota la distancia de cinta/distanciómetro,
las coordenadas seleccionadas en el mapa y la tolerancia. El formato y la
herramienta están en [Controles reales](OFFLINE_REFINEMENT.md#controles-reales-respecto-a-un-marco).
Sin medidas, la exactitud externa permanece desconocida. Un solo escalar no
resuelve la orientación ni la posición completas del modelo.

## Validación de esta implementación

La reproducción de `20261101-212056-3351twxh` completó 535.646 s y 5294 poses,
sin pérdidas de seguimiento. Con seguimiento 360° y cobertura frontal,
la trayectoria es idéntica al control y la salida conserva 200779 de 231626
celdas internas. El refinamiento elegido está en
`output/refinement/20261101-212056-offline-v3`: siete cierres validados y
1131440 muestras a 2.5 cm. La corrección máxima del recorrido es 3.22 cm;
es una corrección calculada, no una medición de error real.

La guía se comprobó con el extractor real y la red: una escena sintética quieta
confirma tras cinco ventanas disjuntas; las primeras observaciones del RAW real
detectan una pared cercana pero la rechazan como referencia por estar a unos
39 cm de distancia perpendicular. No se fabricaron marcos para esa captura.
La red sigue siendo provisional y las referencias requieren una nueva toma
guiada con cobertura adecuada. Pasan las 27 pruebas C++, además de pruebas de
entrenamiento, refinamiento, arranque y protocolo Swift/TCP. La versión del visor
quedó instalada y abierta en el iPad Air M1.

La comparación offline muestra más detalle, especialmente en la escalera, pero
no menor dispersión en todos los planos. Los controles siguen sin verificar
hasta introducir medidas externas. Los planos CAD anteriores no se sustituyeron
automáticamente; deben reextraerse del resultado seleccionado.
