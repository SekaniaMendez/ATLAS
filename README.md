# ATLAS

ATLAS graba recorridos con el LiDAR Livox MID-360 y la IMU, integra cámara y GNSS cuando están disponibles y muestra la captura en vivo en ATLAS Viewer. El operador puede revisar el seguimiento y la cobertura mientras todavía está en el sitio.

## Capturar en la Mac

La captura y el diagnóstico usan el Python activo. Si usás Miniconda, podés usar `base`. Desde la raíz del repositorio:

```sh
conda activate base
git submodule update --init --recursive
cmake --preset mac-release -DATLAS_ENABLE_LIVOX=ON -DATLAS_ENABLE_UI_STREAM=ON
cmake --build --preset mac-release
```

- `./startAtlas.sh` inicia un recorrido LiDAR/IMU con seguimiento y visor en vivo.
- `./startFusion.sh` añade el iPhone y, cuando está disponible, GNSS. Conserva las fotos originales y las poses para reprocesar el recorrido.
- `./startFusion.sh --dry-run` muestra la configuración sin encender los sensores.
- `tools/fusion/setup_survey_yolo.sh` prepara los pesos locales de segmentación cuando el Python activo cuenta con las dependencias YOLO. Con cámara sincronizada, la [guía YOLO](docs/GUIA_YOLO.md) informa qué zonas visibles conviene volver a observar y filtra puntos asociados a personas.

La captura LiDAR/IMU y la opción `--dry-run` usan la biblioteca estándar. La segmentación YOLO requiere PyTorch, Ultralytics, OpenCV y CLIP. El inventario `environment.yml` recoge las versiones que se probaron con Python 3.11. La compatibilidad de esos paquetes con Python 3.14 se debe verificar por separado.

Al pulsar **Ctrl+C** esperá a que termine de escribir la sesión y de copiar las fotos del iPhone. Las instrucciones de campo cubren [captura conjunta](docs/FUSION_SESSION.md), [captura y reproducción de datos crudos](docs/CAPTURE_AND_SYNCHRONIZATION.md) y [verificación del recorrido](docs/PRECISION_WORKFLOW.md).

## Entrega a reconstrucción

La unidad de intercambio es **la carpeta de sesión**. Copiala completa. El programa de reconstrucción abre `atlas-session.json`, que indica el estado del recorrido y ubica los archivos por rutas relativas. La nube principal es un **PLY en metros**, en el marco local del SLAM. Las observaciones LiDAR/IMU, la trayectoria, los relojes, las calibraciones y los originales de cámara se conservan por separado para que puedan volver a procesarse. [Formato de la sesión](docs/CAPTURE_SESSION.md).

El repositorio independiente **ATLAS-Reconstruction** lee esa carpeta sin acceder a los sensores. Allí se generan las mallas GLB para Unreal Engine, los archivos CAD y las exportaciones LAS/LAZ. El levantamiento adquiere un sistema de coordenadas geográfico cuando se aplica una georreferenciación medida.

## Componentes

- `core/` contiene los adaptadores de sensores, la sincronización, el almacenamiento, el SLAM y la comunicación con el visor.
- `apps/` contiene el capturador, las herramientas de calibración, la reproducción de mediciones y el visor iOS.
- `tools/` contiene los supervisores de captura, la calibración y la percepción en vivo.
- `hardware/` y `config/` contienen los diseños de montaje y los perfiles de los equipos.

## Desarrollo

La configuración C++ de cada módulo vive en un archivo `*_config.hpp` junto a su interfaz o en su carpeta `src/` para uso interno. Las distancias se expresan en metros y cada campo de tiempo indica su unidad. Recompilá el ejecutable después de cambiar los valores predeterminados.

```sh
cmake --preset mac-debug -DATLAS_BUILD_TESTS=ON
cmake --build --preset mac-debug
ctest --test-dir build/mac-debug --output-on-failure
```

ATLAS se distribuye bajo la [licencia del proyecto](LICENSE). Los componentes de terceros incluyen sus propias licencias.
