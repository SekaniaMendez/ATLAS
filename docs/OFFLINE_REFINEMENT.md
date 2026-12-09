# Refinamiento offline de capturas conservadas

`refineAtlas.sh` valida revisitas, intenta un ajuste SE(3) conservador y vuelve a integrar los **puntos RAW medidos**. No inicia sensores ni modifica la captura original. Requiere el entorno preparado con `./scripts/setupGeometry.sh`.

```sh
./refineAtlas.sh \
  --raw output/fusion/20261101-212056-3351twxh/lidar/raw \
  --trajectory output/diagnostics/20261101-gate-recovery/candidate-v4/trajectory.csv \
  --map output/diagnostics/20261101-gate-recovery/candidate-v4/map.ply \
  --output output/refinement/mi-recorrido-refinado
```

El destino debe ser nuevo. Los datos intermedios requieren espacio de disco: para la captura de ejemplo se recomienda reservar al menos 4 GB. Las particiones temporales se eliminan al completar el proceso; si falla, quedan dentro del destino para diagnóstico. Los RAW originales siempre permanecen intactos.

## Qué se comprueba

El lector reproduce el formato `ATLCAP01` de `CaptureCodec.cpp` y `BinaryIO.hpp`: longitud y CRC32 de cada registro, secuencia, reloj, offsets de los puntos, identidad de sensor y contador final. Un archivo truncado o corrupto se rechaza. El SHA256 debe coincidir en las dos lecturas.

Los keyframes son ventanas locales de 0,4 segundos, espaciadas por movimiento o tiempo, con un máximo explícito de 512. La búsqueda de revisitas se limita a posiciones previas cercanas, separadas por tiempo y recorrido; no es reconocimiento global de lugares desconocidos.

Para aceptar un cierre se requiere:

- Ajuste ICP robusto en ambos sentidos con transformación recíproca consistente.
- Validación sobre consultas reservadas que no participaron en el ajuste, contra las superficies completas observadas. La distancia euclídea limita cada correspondencia a 15 cm; el error punto-plano debe ser pequeño.
- Solapamiento bidireccional, soporte repartido en al menos seis regiones de un metro y varias direcciones de normales. Una puerta o pared aislada no puede justificar un cierre.
- Confirmación independiente con keyframes vecinos y una corrección espacial compatible.
- Límites de corrección respecto a la trayectoria inicial. Si la optimización global no converge o rompe esos límites, se conserva la trayectoria inicial.

El grafo optimiza rotaciones y traslaciones SE(3), mantiene fija la primera pose y combina aristas odométricas con cierres validados mediante pérdida robusta. `loops.json` conserva los candidatos aceptados/rechazados y sus motivos. Cero cierres aceptados es un resultado válido: no se fuerza el cierre de habitaciones ni de recorridos.

## Reintegración y detalle

Por defecto se usa `--voxel-m 0.025`: **2,5 cm de muestreo, no 2,5 cm de exactitud**. Se conservan solo puntos finitos, dentro de 0,85–40 m, sin etiquetas MID-360 de baja confianza.

Cada punto se transforma con su timestamp de adquisición. Las poses se interpolan con SLERP y traslación lineal entre poses aceptadas. Se rechazan tiempos fuera de trayectoria, huecos mayores de 250 ms y cambios de segmento. Este paso no reconstruye la orientación IMU a alta frecuencia: el movimiento rápido entre poses todavía limita el detalle.

La nube inicial proporciona una envolvente conservadora de soporte estático de 7,5 cm. Solo se densifican regiones ya respaldadas por el lienzo temporal; este procedimiento no recupera superficies ausentes de ese mapa. Dentro de cada voxel se exige un mínimo de tres observaciones temporales distintas, separadas en bloques de 0,2 s, y cambio de posición del sensor de al menos 8 cm. Los duplicados del mismo bloque no cuentan como observaciones adicionales. El representante final es **una observación real transformada**, elegida cerca de la mediana robusta: no se añaden puntos artificiales ni superficies de cierre.

El trabajo se divide en 128 archivos temporales; una partición grande se subdivide antes de cargarla. La reducción limita cada lectura a 64 MiB. La memoria también incluye la nube estable de entrada, el índice espacial y las poses; no depende de almacenar todos los puntos RAW a la vez.

Para capturas históricas, `--view-mask all` conserva todas las direcciones por defecto. `--view-mask cable-front` conserva únicamente `x<=0` en coordenadas nativas del MID-360, hacia el conector, **antes** de transformar las poses. Elegirlo explícitamente permite reprocesar con esa máscara, pero no recupera una zona que el sensor no midió. La máscara de captura en vivo es independiente.

## Archivos resultantes

- `map_refined.ply`: puntos medidos seleccionados, reflectividad y número de observaciones; coordenadas locales originales en metros. No contiene RGB inventado.
- `trajectory_refined.csv`: trayectoria conservada o ajustada, sin reiniciar el marco de referencia.
- `loops.json`: verificaciones, cierres y resultado del grafo.
- `reintegration.json`: filtros, soporte rechazado, observaciones y conteos.
- `comparison.json`: consistencia geométrica con el mapa anterior y controles independientes.
- `refinement_report.json`: estado, hashes y limitaciones. Un fallo deja `failed` o `interrupted`.

Las distancias nube-a-nube describen consistencia con el mapa anterior; no son verdad topográfica ni demuestran por sí solas una mejora de precisión. Las geometrías CAD deben volver a extraerse del resultado elegido, conservando su procedencia.

## Controles reales respecto a un marco

Crear una plantilla sin medidas inventadas:

```sh
build/structure-venv/bin/python -m tools.refinement.controls \
  --template output/controles-reales.json
```

Un marco usa `origin_m` y `axes_columns`, literalmente tres vectores `[ejeX, ejeY, ejeZ]` que se cargan como **columnas**. Es compatible con los marcos locales persistidos por ATLAS. El origen proyectado sobre una pared puede ser virtual: antes de medir hasta él hay que identificarlo físicamente y marcar `physical_reference_identified: true`.

Cada control `point_to_reference` declara `reference_frame_id`, un punto con `coordinate_frame: "map"` o `"reference"`, `xyz_m`, `measured_distance_m` y `tolerance_m`. Las métricas admitidas son:

- `distance_to_origin`: distancia del punto al origen del marco.
- `perpendicular_distance_to_plane`: distancia perpendicular a la pared `wall_normal · p + wall_offset_m = 0`.
- `height_difference`: diferencia absoluta según Z del mapa, suponiendo que el SLAM se inicializó con gravedad. Nunca se usa el eje Z del marco de pared, que puede ser su normal.

La medida debe proceder de cinta, distanciómetro u otro control independiente, no de la propia nube. Para comparar después del refinamiento puede añadirse `refined_point` con el mismo objeto de coordenadas, seleccionando de nuevo el mismo punto físico. Si falta esa identificación, el error posterior permanece desconocido; no se inventa una correspondencia.

```sh
build/structure-venv/bin/python -m tools.refinement.controls \
  --input output/controles-reales.json \
  --output output/validacion-controles.json
```

La opción `--controls output/controles-reales.json` del refinador incluye esa validación en el informe. `before_status` describe el control sobre el mapa inicial y `after_status` el mapa refinado; `status` corresponde a este último. Sin seleccionar el punto final, el estado final permanece `unknown`, aunque el control inicial pase. Un fallo conocido no se oculta por otros controles todavía pendientes. Sin medidas reales el estado es `unknown`, nunca «error cero». Un único escalar valida esa distancia: **no determina una pose completa de seis grados de libertad ni georreferencia el mapa**. Esta versión no usa los controles como priors ocultos ni ajusta automáticamente la escala.

## Verificación

```sh
OMP_NUM_THREADS=1 build/structure-venv/bin/python -m unittest discover -s tests/refinement -v
```

Las pruebas cubren CRC y footer, tiempos por punto y huecos, cierre sintético real frente a una puerta plana desplazada, anclaje SE(3), ausencia de cierre forzado, duplicados temporales, diversidad de vistas y controles ausentes o expresados en otro marco. La ejecución real y sus métricas quedan en el destino de cada refinamiento; no se declara exactitud externa sin controles.

## Marcos persistentes después del ajuste

`--references ruta/referencias.json` transforma también los marcos persistentes. Para cada marco se requiere `confirmed_timestamp_ns` dentro de la trayectoria continua. Se aplica `C(t)=T_refinada(t)·inv(T_original(t))` a su origen, sus tres ejes y a su plano. Se escribe `references_refined.json` con hashes y procedencia. Un marco sin timestamp válido se rechaza; no se mezcla silenciosamente con el mapa corregido. Sin un archivo de marcos no se inventan referencias.

Es una corrección anclada al instante de confirmación, no una nueva estimación global de la pared a partir de todas sus observaciones. Para validar posteriormente se puede usar:

```sh
build/structure-venv/bin/python -m tools.refinement.controls \
  --input output/controles-reales.json \
  --references output/referencias-originales.json \
  --refined-references output/refinement/mi-recorrido-refinado/references_refined.json \
  --refined-map
```

Los ejes y planos importados tienen prioridad geométrica; la confirmación humana `physical_reference_identified` puede declararse en el archivo de controles para esos IDs.

## Detalle local de objetos eléctricos y topográficos

ATLAS puede evaluar tomas, cajas, paneles, conductos, cables visibles, trípodes, estaciones totales y prismas en las fotografías registradas. La búsqueda usa YOLOE-11s con máscaras por píxel y nombres de clase. El instalador prepara el entorno independiente, el repositorio de Ultralytics y los pesos con sus sumas de verificación.

```sh
tools/fusion/setup_survey_yolo.sh
./createPhotoRoute.sh RUTA_SESION DESTINO_NUEVO --detalle-objetos
```

Si ya existe una malla con `recorrido.glb` y `registro-camaras.npz`, se puede procesar directamente. La opción `--cable-tiles` busca también mazos e hilos pequeños en recortes solapados a la resolución original. El comando de creación de recorridos ya activa esos recortes al seleccionar `--detalle-objetos`.

```sh
build/structure-venv/bin/python -m tools.refinement.refine_survey_objects \
  RUTA_SESION CARPETA_MALLA DESTINO_NUEVO --cable-tiles
```

Por defecto se analiza una de cada 20 fotografías con pose y se buscan vistas adicionales alrededor de las detecciones. Un objeto visible solo entre muestras puede pasar inadvertido. Para revisar todas las fotos con pose se usa `--stride 1`. Para repetir un ensayo se pueden indicar números de foto con `--frames`.

Los postes y las tapas de registro compiten con las clases de interés durante la detección. En las 165 fotos registradas del recorrido corto, este vocabulario eliminó nueve falsas detecciones. En el recorrido grande conservó las máscaras del trípode real en las siete fotos de control y las 502 celdas de soporte del sector eléctrico ensayado. En otras escenas todavía se confundieron un cargador de vehículos con un trípode y un cubo de limpieza con una estación total. Una detección topográfica requiere corroborar el objeto en las fotos.

La máscara debe coincidir sobre la primera superficie visible desde al menos dos posiciones separadas 10 cm y con una apertura de 4° o más. La extracción recupera los retornos originales de esas regiones sin decimación. El refinador evalúa pasos de **40, 20, 10, 5, 2,5 y 1,25 mm** dentro de las celdas con soporte. Exige repetición desde distintas posiciones y una reducción del error en observaciones reservadas. El tamaño de celda es la separación de la cuadrícula. La exactitud métrica del objeto requiere un control físico independiente.

El destino contiene las máscaras en píxeles nativos en `detecciones.json`, los objetos y sus celdas de soporte en `regiones.json`, y los retornos representativos en `capa-lidar/detalle.ply` (metros, SLAM con Z hacia arriba). `capa-lidar/metricas.json` indica el paso mínimo aceptado por objeto y cuántas observaciones lo respaldan. El modelo texturizado se abre con `recorrido.glb`. Su informe `recorrido.json` registra qué cambios de geometría pasaron la comprobación sobre la superficie. Este proceso se ejecuta después de guardar la captura.

El reconocimiento es de vocabulario abierto. Un error semántico puede repetirse desde varias vistas, como ocurrió al identificar un poste como prisma. Para publicar una revisión, se pueden conservar en una copia de `regiones.json` los componentes verificados en las fotos y ejecutar de nuevo solo las etapas geométricas. La extracción comprueba el identificador de sesión y la capa conserva la huella del plan.

```sh
build/structure-venv/bin/python -m tools.refinement.adaptive_observations \
  RUTA_SESION RETORNOS_NUEVOS --regions REGIONES_REVISADAS.json
build/structure-venv/bin/python -m tools.refinement.semantic_voxel_detail \
  REGIONES_REVISADAS.json RETORNOS_NUEVOS CAPA_NUEVA
build/structure-venv/bin/python -m tools.fusion.mesh_survey_detail \
  CARPETA_MALLA/recorrido.glb CAPA_NUEVA recorrido-revisado.glb
```
