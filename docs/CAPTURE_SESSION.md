# Sesión de captura ATLAS v1

Con Python 3 disponible (por ejemplo, Miniconda base), ejecuta `./startAtlas.sh` para registrar el MID-360 con SLAM y visor en vivo. `Ctrl+C` cierra el RAW de LiDAR e IMU y conserva la nube PLY y la trayectoria. La opción `--keep-source` guarda además el mapa de voxels.

`./startFusion.sh` coordina el MID-360, el iPhone y el GNSS cuando está disponible. Por defecto conserva las fotos JPEG originales, sus parámetros y las poses de ARKit. Espera a que termine la copia antes de desconectar el iPhone. `--stream-only` mantiene el visor RGB y omite la grabación de originales. `--without-camera` permite trabajar sólo con LiDAR y el visor. `--georeference-config ARCHIVO` incluye el perfil medido para el ajuste posterior.

Copia la carpeta entera de la sesión al equipo que ejecutará la reconstrucción. El punto de entrada es `atlas-session.json`. Los archivos grandes se leen directamente desde las rutas relativas de ese índice.

| Campo | Significado |
| --- | --- |
| `schema`, `version` | Valores `atlas-session` y `1`. |
| `session_id`, `started_utc`, `finished_utc` | UUID y tiempos UTC del supervisor. El último valor aparece al finalizar. |
| `status` | `capturing` durante la adquisición, `complete` tras un cierre correcto, `partial` si hubo errores y `cancelled` para una cancelación previa a la captura. |
| `point_cloud` | `path` hacia el PLY, `format: ply`, `units: m`, `frame: slam_local`. La nube usa el marco local del recorrido. |
| `raw` | Ruta del archivo `events.atlas` (ATLCAP01), marcos de sensor, tiempos de origen y tiempo de llegada monotónico relativo en la Mac. Para `atlas_capture inspect` o `replay`, pasa el directorio que contiene el archivo. |
| `trajectory`, `slam_report` | Poses en el marco SLAM local con tiempo LiDAR y diagnóstico del seguimiento. Mantén separados los intervalos con distinto `segment_id`. |
| `camera`, `gnss` | Estado y archivos de los sensores solicitados. La cámara usa el reloj monotónico del iPhone y guarda sus poses en el marco local de ARKit. El registro GNSS distingue épocas GPS/UTC del tiempo de llegada a la Mac. |
| `calibration` | Configuración Livox y archivos de calibración de cámara, perfil RGB, alineación temporal y montaje GNSS disponibles para el recorrido. Consulta dentro de cada perfil su estado de verificación. |
| `capture_report` | Ruta a `session.json`, con opciones y diagnóstico del supervisor. |
| `semantic_status` | Ruta al estado de segmentación semántica, cuando se ha ejecutado. |

Para declarar una captura completa, el supervisor comprueba la cabecera RAW, cada fila del PLY, el recuento de vértices y la trayectoria. Los archivos ausentes se representan con `null`. Un consumidor puede usar `status`, la presencia de cada archivo y el informe de captura para elegir los datos que necesita. Los relojes de los sensores sólo se relacionan mediante una alineación medida.

En sesiones anteriores al índice, los mismos datos se encuentran en `raw/events.atlas`, `mediciones.ply`, `trayectoria.csv` y `slam_session.txt`, o bajo `lidar/` para captura conjunta. En algunas sesiones antiguas el exportador eliminó el PLY intermedio. En esos casos puede regenerarse desde el RAW mediante `atlas_capture replay` con SLAM.
