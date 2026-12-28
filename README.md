# ATLAS

ATLAS captura nubes de puntos con el LiDAR Livox MID-360 y la IMU. Con el iPhone sincronizado, asigna color a los retornos visibles y usa YOLO para orientar el recorrido y filtrar personas. Guarda cada nube en **`~/Dev/PC_DATA/`** para que **Hephaestus** pueda reconstruir el modelo 3D.

## Preparar la Mac

Desde la raíz del repositorio, crea el entorno de captura una sola vez y compila el ejecutable de campo. Si ya tienes `build/atlas-capture/bin/python` con las dependencias, puedes omitir el primer comando.

```sh
conda env create --prefix "$PWD/build/atlas-capture" --file environment.yml
git submodule update --init --recursive
cmake --preset mac-release -DATLAS_ENABLE_LIVOX=ON -DATLAS_ENABLE_UI_STREAM=ON
cmake --build --preset mac-release
tools/fusion/setup_survey_yolo.sh
./startFusion.sh --dry-run
```

Los lanzadores buscan primero el intérprete indicado en `ATLAS_CAPTURE_PYTHON` (ruta absoluta), luego el entorno local `build/atlas-capture` y finalmente el Python activo. La configuración de captura usa Python 3.11. Para generar LAZ se necesitan NumPy y `laspy[lazrs,laszip]`. La guía requiere además los pesos locales, PyTorch, Ultralytics, OpenCV y CLIP. Si falta la guía, la captura continúa y lo indica en la terminal.

Tras actualizar el código, recompila la Mac y la [app de iOS](apps/ios/ATLASViewer/README.md). El supervisor comprueba que el ejecutable exporte el RGB en el mismo orden que los puntos SLAM.

## Capturar

- `./startFusion.sh` captura LiDAR, IMU y cámara en el montaje iPhone 14 Pro + MID-360. Usa GNSS si está disponible. Por defecto copia los JPEG y poses al terminar.
- `./startAtlas.sh` captura LiDAR e IMU sin cámara. Conserva la reflectividad incluso en ausencia de RGB.
- `./startFusion.sh --dry-run` muestra el plan, el intérprete, los recursos de YOLO y el destino sin consultar sensores. Con `--check` comprueba también el entorno y la conexión de campo.

Mantén quieto el montaje hasta que el visor indique **Seguimiento activo**. Con cámara, realiza giros suaves con pausas para sincronizar el RGB. Sigue las indicaciones de [cobertura de YOLO](docs/GUIA_YOLO.md) para observar las zonas pendientes. Al terminar pulsa **Ctrl+C una vez** y espera el cierre y la verificación del LAZ.

## Entrega a Hephaestus

Ambos lanzadores publican `~/Dev/PC_DATA/<sesión>-<id>.laz`. El mensaje **LAZ verificado** indica el archivo que debes abrir en Hephaestus. En el mismo volumen, `mediciones.laz` y el archivo de entrega son dos nombres del mismo archivo.

| Lanzador | Acceso desde la sesión |
| --- | --- |
| `./startFusion.sh` | `output/fusion/<sesión>/mediciones.laz` |
| `./startAtlas.sh` | `output/<sesión>/mediciones.laz` |

Comprueba que `atlas-session.json` indique `status: complete`. Para la reconstrucción basta con transferir el LAZ. Incluye XYZ en metros locales, reflectividad, RGB y dos indicadores por punto, `has_color` y `color_source`. Conserva la carpeta de sesión si necesitas auditar las mediciones o repetir la calibración. El visor del iPhone puede mostrar una selección más pequeña que la nube entregada.

Consulta el [formato LAZ y ejemplo de lectura](docs/CAPTURE_SESSION.md), la [captura conjunta](docs/FUSION_SESSION.md), la [reproducción del registro crudo](docs/CAPTURE_AND_SYNCHRONIZATION.md) y la [verificación del recorrido](docs/PRECISION_WORKFLOW.md).

## Color multivista opcional

Con el entorno de captura preparado, activa la fusión al iniciar una sesión nueva.

```sh
./startFusion.sh --rgb-multivista
```

La captura y el visor del iPhone funcionan igual que antes. Después de copiar los JPEG y publicar el LAZ habitual, la Mac crea `~/Dev/PC_DATA/<sesión>-<id>-multivista.laz`. En la carpeta de sesión se accede mediante `mediciones-multivista.laz`. La opción requiere cámara, perfil RGB y originales. No está disponible con `--stream-only`. Sin esta opción se conserva el flujo habitual.

El segundo archivo mantiene los XYZ, el orden, la reflectividad y el RGB directo. Combina en espacio lineal las fotos en las que se observa el punto, con control de profundidad y pesos robustos. Usa al menos dos vistas a menos de 9 m. Para puntos que aún carecen de color admite tres o más vistas a menos de 16 m. Estas distancias son profundidades en la cámara. `rgb_views` cuenta los JPEG fusionados por punto. Un cero conserva la medición original. Los colores fusionados siguen siendo provisionales (`color_source=2`).

Consulta `rgb_multiview` en `session.json` o `atlas-session.json`. `recovered` cuenta los puntos sin RGB que obtuvieron color y `missing` los pendientes. El registro automático estima la relación entre relojes mediante las asociaciones RGB de esa captura, interpola la trayectoria LiDAR dentro de cada segmento y contrasta los giros con ARKit. La sincronización y el montaje siguen sin certificar. Si faltan observaciones fiables, se indica el motivo y el LAZ habitual permanece disponible.

### Consistencia temporal opcional

Para contrastar distintas pasadas al cerrar la sesión, usa `./startFusion.sh --rgb-temporal`. La opción incluye la fusión multivista. Produce el derivado `-multivista-temporal.laz` y lo vincula como `mediciones-multivista-temporal.laz` en la sesión. El primer LAZ y la captura en vivo conservan su comportamiento. El resumen `rgb_multiview.temporal` separa los descartes por objeto y por zona.

- En una captura normal el filtro usa las horas de las asociaciones entre puntos y fotografías de `lidar/rgb_archive.sqlite`. Busca zonas con mediciones de superficie en una pasada y rayos que las atraviesan en otra. Son candidatos a cambio de ocupación. Solo se excluyen observaciones si también discrepa el color entre visitas con varias vistas estables. Si falta evidencia suficiente se conserva la fusión habitual.
- Al reprocesar una nube clasificada, añade `--rgb-temporal --vehicle-masks ruta/al/archivo.npz` a `tools/fusion/multiview_export.py`. Las instancias de vehículos usan clase 72 e `instance_id` positivo. Las máscaras deben corresponder a la misma sesión y a los JPEG originales. El NPZ contiene `config` en JSON con `session` y `size` (ancho), y por número de secuencia decimal una matriz uint8 de máscaras de vehículos empaquetadas con `numpy.packbits` en el último eje. Las sesiones normales no guardan este archivo.
- El análisis por instancia contrasta siluetas, trayectoria de la cámara y tiempos de los puntos. Puede indicar llegada, salida o movimiento. Los cortes temporales se estiman entre observaciones. Un fallo de máscara aislado no descarta una pasada. El movimiento se evalúa en una secuencia corta, sin identificar matrículas ni enlazar trayectorias fuera de campo. El análisis sin máscaras no asigna identidades a los objetos.

Para repetir la fusión de una sesión cerrada desde la raíz de ATLAS, sustituye las rutas del ejemplo. Si la captura es parcial, comprueba primero qué parte de la trayectoria y de las imágenes quedó guardada. El comando compara la nube con el PLY de mediciones y exige un destino nuevo.

```sh
session=output/fusion/MI_SESION
build/atlas-capture/bin/python tools/fusion/multiview_export.py \
  --session "$session" --cloud "$session/mediciones.laz" \
  --output "$session/revision-multivista.laz"
```

También puedes indicar `--registry registro-camaras.npz` para usar poses externas de esa sesión. El registro debe incluir `session` con el nombre de carpeta, `seq`, `valid` y matrices `M` de cámara OpenGL a mundo SLAM en metros, sin el desplazamiento de piso del visor. Se omiten los números de foto incluidos en `excluded` si existe. `--measurements resultado.npz` guarda índices, colores y número de vistas para el comparador de Hephaestus.

## Reconstrucción opcional

Tras cerrar una sesión, puedes [recuperar detalle del RAW y crear un octree COPC](docs/RECONSTRUCCION_DENSA.md) para Open3D. La reconstrucción conserva las mediciones originales, usa celdas de 25 mm y refina a 12,5 mm en cambios de superficie, referencias y zonas elegidas. Con `--yolo-detail` también aprovecha las [observaciones multivista de puertas, ventanas, tomas y tableros](docs/GUIA_YOLO.md#seleccionar-detalle-para-el-octree). Cada punto nuevo requiere tres barridos distintos. Los dos lanzadores mantienen el registro por vóxeles y el LAZ habitual.

## Desarrollo

- `core/` contiene los adaptadores de sensores, la sincronización, el almacenamiento, el SLAM y la comunicación con el visor.
- `apps/` contiene el capturador, las herramientas de calibración, la reproducción de mediciones y el visor iOS.
- `tools/` contiene los supervisores, la calibración, la percepción en vivo y la exportación LAZ.
- `hardware/` y `config/` contienen los diseños de montaje y los perfiles de los equipos.

Las configuraciones C++ viven junto a la interfaz o en la carpeta `src/` de cada módulo. Las distancias se expresan en metros y cada campo temporal indica su unidad.

```sh
build/atlas-capture/bin/python -m unittest discover -s tests/capture
build/atlas-capture/bin/python -m unittest discover -s tests/fusion
cmake --preset mac-debug -DATLAS_BUILD_TESTS=ON
cmake --build --preset mac-debug
ctest --test-dir build/mac-debug --output-on-failure
```

ATLAS se distribuye bajo la [licencia del proyecto](LICENSE). Los componentes de terceros incluyen sus propias licencias.
