# Nube LAZ y sesión de captura ATLAS v2

Los dos lanzadores crean **`~/Dev/PC_DATA/`** si hace falta y publican allí **`<sesión>-<id>.laz`**. El nombre usa hasta 50 caracteres de la carpeta de sesión y los primeros ocho caracteres del UUID. ATLAS conserva las nubes existentes. Hephaestus puede leer cada LAZ sin la carpeta de fotos, los sensores ni el SDK de Livox.

En el mismo volumen, `mediciones.laz` dentro de la sesión es un enlace físico a esa nube. Eliminar uno de los nombres conserva el otro. Una escritura directa sobre el archivo afecta a ambos, así que guarda los resultados de reconstrucción con otro nombre. Si la sesión se guarda en otro volumen, ATLAS conserva allí una copia independiente.

## Qué contiene la nube

La salida usa [LAS 1.4](https://www.asprs.org/wp-content/uploads/2019/07/LAS_1_4_r15.pdf) comprimido en LAZ, formato de punto 7. Cada punto representa una medición estable de la vista SLAM seleccionada tras el filtrado de captura. El límite de puntos del visor móvil no se aplica al LAZ.

| Campo | Interpretación |
| --- | --- |
| `x`, `y`, `z` | Metros en `slam_local`, Z vertical. Escala de 0,001 m y origen local sin desplazamiento. El redondeo agrega como máximo 0,5 mm por eje. La precisión del levantamiento depende de los sensores y del registro. |
| `intensity` | Reflectividad original del MID-360, de 0 a 255, sin normalizar. |
| `classification` | Código LAS por punto. ATLAS deja el valor 0 (sin clasificación asignada). La guía YOLO se usa durante la captura. |
| `red`, `green`, `blue` | RGB de cámara, de 8 a 16 bits por canal mediante multiplicación por 257. Para normalizar, divide por 65535. |
| `has_color` | Byte adicional. Vale 1 para RGB observado, incluido el negro. Vale 0 para puntos sin observación RGB, con canales a cero. |
| `color_source` | Byte adicional. 0 sin color, 1 RGB directo de la nube SLAM, 2 RGB provisional asociado por proyección. Si hay ambos, prevalece el directo. |
| `return_number`, `number_of_returns` | Valores 1 y 1 con numeración sintética declarada en la cabecera. La reducción por vóxeles pierde la agrupación por pulso. |
| `gps_time` | Cero. La nube agregada carece de tiempo GPS individual. |

El registro GNSS queda separado. El LAZ carece de CRS geodésico. El perfil habitual del iPhone usa color **provisional** del flujo RGB en vivo. ATLAS comprueba el perfil, la sincronización, el campo de visión y la profundidad antes de asociar píxeles. La calibración actual sigue pendiente de verificación. Usa ese color como información visual para distinguir materiales y contornos. Conserva la geometría LiDAR de las zonas sin color. Las fotos JPEG originales permiten revisar la proyección más adelante.

### Lectura por bloques con laspy

```python
from pathlib import Path

import laspy
import numpy as np

carpeta = Path.home() / "Dev" / "PC_DATA"
ruta = carpeta / "sesion-id.laz"  # Sustituye por el nombre que indica «LAZ verificado».
with laspy.open(ruta) as nube:
    for bloque in nube.chunk_iterator(65_536):
        xyz_m = np.column_stack((bloque.x, bloque.y, bloque.z))
        con_rgb = bloque["has_color"] == 1
        provisional = bloque["color_source"] == 2
        rgb = np.column_stack((bloque.red, bloque.green, bloque.blue))
        rgb = rgb.astype(np.float32) / 65535
        print(len(xyz_m), int(con_rgb.sum()), int(provisional.sum()))
```

En el entorno de Hephaestus, puedes conservar los atributos al pasar cada bloque a Open3D. Esta conversión mantiene todos los puntos y deja la máscara disponible para las operaciones que usan color.

```python
import numpy as np
import open3d as o3d

def a_open3d(bloque):
    tensor = o3d.core.Tensor.from_numpy
    xyz_m = np.column_stack((bloque.x, bloque.y, bloque.z))
    nube = o3d.t.geometry.PointCloud(tensor(xyz_m))
    rgb = np.column_stack((bloque.red, bloque.green, bloque.blue))
    nube.point.colors = tensor(rgb.astype(np.float32) / 65535)
    for campo in ("intensity", "has_color", "color_source"):
        nube.point[campo] = tensor(bloque[campo].copy().reshape(-1, 1))
    return nube
```

Para estimar normales en una parte de la nube, consulta la [lectura por regiones con margen y la reconstrucción densa](RECONSTRUCCION_DENSA.md). Los bloques secuenciales del ejemplo anterior sirven para procesar atributos y no garantizan que estén presentes todos los vecinos espaciales.

## Cierre y comprobaciones

Pulsa **Ctrl+C** una vez. El supervisor comprueba la cabecera RAW y la trayectoria. Lee el PLY de mediciones por bloques, valida los atributos y, cuando hay proyección RGB, coteja en cada fila las coordenadas y la reflectividad con la nube de color completa antes de cuantizar. Comprueba también el recuento de puntos coloreados. Si el mapa carece de coincidencias RGB, se conserva la geometría con `has_color=0`.

Antes de publicar, ATLAS vuelve a leer el LAZ temporal y compara su cabecera, recuento y huella SHA-256 de los registros descomprimidos con los datos enviados al compresor. Un fallo de validación impide publicar la nube y conserva las fuentes. Un fallo de transferencia al teléfono puede dejar una sesión parcial con un LAZ válido. Revisa `session.json` antes de usarla.

## Índice local

`atlas-session.json` usa rutas relativas a la sesión. La excepción es `point_cloud.published_path`, que registra la ruta absoluta de entrega en la Mac. Al trasladar la sesión, usa `point_cloud.path` para abrir su `mediciones.laz`. Las entradas ausentes tienen valor `null`.

| Campo | Significado |
| --- | --- |
| `schema`, `version` | `atlas-session`, versión 2. En v1 el campo principal apuntaba al PLY. |
| `session_id`, `started_utc`, `finished_utc` | UUID y tiempos UTC del supervisor. |
| `status` | `capturing` durante la adquisición, `complete` tras el cierre correcto, `partial` ante errores o `cancelled` para cancelación previa. |
| `point_cloud` | Ruta al LAZ verificado, formato, marco, unidad, escala, tamaño en bytes, `points`, `colored_points` y `provisional_colored_points`. |
| `source_ply` | `mediciones.ply` o `lidar/mediciones.ply`, según el lanzador. |
| `raw` | Archivo `events.atlas` (ATLCAP01) con mediciones originales y tiempos por sensor. Para `atlas_capture inspect` o `replay` pasa el directorio que lo contiene. |
| `trajectory`, `slam_report` | Poses con tiempo LiDAR y diagnóstico del seguimiento. Separa los intervalos con distinto `segment_id`. |
| `camera`, `gnss` | Estado y archivos de los sensores solicitados. El iPhone usa reloj monotónico y marco ARKit local. El GNSS distingue épocas GPS/UTC de la llegada a la Mac. |
| `calibration` | Configuración Livox, calibraciones, perfil RGB, alineación temporal y montaje GNSS disponibles. |
| `capture_report` | Ruta a `session.json`, con opciones, errores y diagnóstico. |
| `semantic_status`, `semantic_filter` | Estado de YOLO y resumen del filtrado de observaciones cuando están disponibles. |

El índice v2 cambia el formato principal. Los lectores escritos para una sesión v1 que exigen `point_cloud.format=ply` necesitan actualizarse. Las sesiones antiguas en disco se conservan sin cambios.
