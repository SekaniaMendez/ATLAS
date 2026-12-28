# Guía YOLO durante la captura

Al ejecutar `./startFusion.sh` con la cámara del montaje y RGB sincronizado, ATLAS carga el modelo local YOLOE. Con las dependencias YOLO disponibles en el entorno de captura, ejecuta `tools/fusion/setup_survey_yolo.sh` una vez para preparar los pesos. Con `./startFusion.sh --dry-run`, verifica que `yolo.unavailable_reason` sea `null`. Esto comprueba la presencia de los recursos. La inferencia de campo se ejecuta en la Mac. La terminal indica si faltan la cámara, las dependencias o el modelo. El estado y los contadores quedan en `semantic/status.json`.

La guía reconoce personas, puertas, ventanas, sillas, mesas, armarios, estantes, sofás, monitores, vehículos, tomas y tableros eléctricos. Para un objeto con soporte LiDAR, pide otro ángulo hasta reunir tres exposiciones con soporte y direcciones distintas, con al menos 20° entre las vistas extremas. Cada vista necesita por lo menos 30 retornos y dos retornos en el 60 % de las celdas de una cuadrícula 5 × 5 de su máscara visible. La indicación «cobertura visible suficiente» se refiere a la cara observada del objeto. Para medir un reverso u otra cara hay que verla con los sensores.

Para probar pesos ajustados en la guía, ejecuta `./startFusion.sh --modelo-guia ruta/guia-objetos.pt` desde el entorno Python con las dependencias de YOLO. Esta opción acepta un checkpoint YOLOE de segmentación que conserve los prompts de texto.

## Seleccionar detalle para el octree

La guía aprovecha las máscaras de puertas, ventanas, tomas y tableros eléctricos para elegir dónde buscar más detalle en la [reconstrucción posterior](RECONSTRUCCION_DENSA.md#recuperar-detalle-guiado-por-yolo). El criterio es independiente del indicador de cobertura visible. Un objeto pequeño puede justificar más detalle aunque una foto no llegue a treinta retornos.

1. Tras erosionar la máscara y comprobar la profundidad, se descartan las muestras que recibieron voto de persona. Se exigen cuatro retornos de primer plano y una confianza mínima de 0,40 por vista.
2. Se agrupan observaciones de la misma clase y segmento a un máximo de 30 cm del centro inicial. Se requieren tres exposiciones diferentes con más de 8° de separación entre direcciones y al menos 20° de apertura total. Una detección debe alcanzar 0,60 de confianza.
3. Se eligen solo las celdas de 50 mm con retornos en al menos dos de esas vistas. Cada vista aporta como máximo un voto por celda. Al cerrar la guía se guarda la selección en `semantic/detail.json`. La reconstrucción la usa solo al pedir `--yolo-detail`.

El cálculo conserva hasta 128 objetos en seguimiento, 12 vistas por objeto y 1.024 celdas por vista. Las celdas ya confirmadas permanecen aunque se retire el objeto del seguimiento. Al alcanzar el límite de 100.000 celdas guardadas se interrumpe la selección adicional y se informa en `detail_limited` en el estado final.

### Modelo opcional para tomas eléctricas

Si dispones del modelo de segmentación de tomas del ensayo local, puedes activarlo con la siguiente orden.

```sh
./startFusion.sh --modelo-tomas output/malla-fotografica/ensayo-tomas-tableros/modelo/tomas-tableros-s.pt
```

Este modelo debe incluir la clase `electrical outlet`. Añade una segunda inferencia a 960 píxeles por exposición procesada, con mayor coste de CPU y posibles omisiones si se llena la cola. YOLOE sigue procesando las personas y los demás objetos a 640 píxeles. Cuando hay detecciones del especialista, se usan para la clase de tomas en ese encuadre. Si falla, se informa en la terminal y continúa la guía general. Con `--dry-run` puedes revisar las rutas antes de la captura. Los pesos del ensayo son locales.

## Filtrado de personas

El visor, los PLY y la nube `mediciones.laz` omiten retornos asociados a personas con confianza de al menos 0.60. ATLAS asocia cada muestra a su exposición con el reloj, el seguimiento y el perfil de montaje aceptados por la proyección RGB. Erosiona la máscara y exige soporte de profundidad en primer plano. La exclusión identifica la medición por pose y coordenadas originales, incluso después de una corrección de trayectoria. Observaciones de otra exposición en ese lugar pueden aportar una superficie real.

La detección cubre los lotes procesados dentro del campo de visión compartido. Una cámara ocluida, un fallo del detector, la falta de sincronización, el movimiento rápido o una calibración imprecisa reducen su alcance. La cola de inferencia es acotada para que los sensores sigan grabando. El resumen `semantic/filter-summary.json` incluye las solicitudes que encontraron la cola llena y el número de observaciones únicas identificadas como persona. `votes_person` cuenta muestras clasificadas antes de reducir la nube por vóxeles. El comentario `yolo_person_points_excluded` de `mediciones.ply` cuenta los representantes de vóxel que efectivamente se omitieron. El archivo RAW y el mapa interno del estimador conservan las mediciones originales.
