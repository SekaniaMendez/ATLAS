# Reconstrucción densa después de la captura

El SLAM de campo mantiene sus vóxeles de 8 cm en la entrada, 20 cm para registro y 5 cm para el mapa estable. La reconstrucción vuelve a las mediciones originales una vez cerrada la sesión. Puede generar dos archivos independientes para Hephaestus.

| Archivo | Uso |
| --- | --- |
| `densa.laz` | Conserva los registros originales en el mismo orden y añade retornos verificados. |
| `densa.copc.laz` | Organiza la misma nube en un octree [COPC 1.0](https://copc.io/) para consultar zonas y niveles de detalle. Cambia el orden de los registros. |

## Generar la nube

Desde la raíz de ATLAS, tras configurar el preset Release y el entorno de captura según el [README](../README.md), sustituye la ruta de sesión y elige un destino nuevo. El directorio padre del destino debe existir.

```sh
cmake --build --preset mac-release --target atlas_dense atlas_capture
PY=build/atlas-capture/bin/python
SESION=output/fusion/mi-sesion
"$PY" tools/capture/reconstruct.py "$SESION" output/densa.laz --copc
```

El modo adaptativo está activo por defecto en la reconstrucción posterior. Si ya tenías instalado `atlas_dense`, recompílalo con el comando anterior. Para repetir la versión uniforme de 25 mm, añade `--uniform` y elige otro destino.

### Elegir dónde recuperar más detalle

El proceso busca dos tipos de zonas automáticamente. Identifica cambios de superficie en las mediciones estables y, si hay un archivo `referencias.json`, da prioridad a un cubo de 60 cm de lado centrado en cada referencia con al menos tres observaciones independientes. Para omitir esas referencias usa `--no-references`. El detector geométrico sigue activo.

Para una instalación, marco u otro elemento que conozcas, añade `--detail-box` con las coordenadas locales mínimas XYZ y máximas XYZ en metros. Puedes indicar varias cajas en la misma orden. El siguiente ejemplo prioriza una zona de 1 × 1 × 2 m junto al origen.

```sh
"$PY" tools/capture/reconstruct.py "$SESION" output/detalle.laz --copc \
  --detail-box -0.5 -0.5 0 0.5 0.5 2
```

La prioridad se aplica a las celdas completas de 50 mm que intersectan la caja, con ambos límites incluidos. Así se evita partir la evidencia dentro de una misma celda. El borde de la zona refinada puede extenderse hasta una celda fuera de la caja. Las demás partes de la nube se conservan.

### Recuperar detalle guiado por YOLO

En una sesión de fusión con [guía YOLO](GUIA_YOLO.md), el clasificador guarda las celdas respaldadas por varias vistas en `semantic/detail.json` al terminar. Para incluir esas celdas, recompila `atlas_dense` y agrega la opción al final de la orden.

```sh
"$PY" tools/capture/reconstruct.py "$SESION" output/guiada.laz --copc --yolo-detail
```

La reconstrucción reutiliza la selección y lee los retornos RAW. La posición de cada punto proviene del LiDAR y pasa por la misma confirmación de tres barridos. Únicamente se refinan a 12,5 mm las celdas de 50 mm que existen en el mapa estable. Las cajas, referencias y cambios geométricos ya seleccionados mantienen su prioridad. Las personas y vehículos no son objetivos del refinamiento. El RAW puede contener retornos transitorios y este paso no vuelve a ejecutar el filtro de personas.

El resumen incluye `yolo_requested_cells` (celdas propuestas), `yolo_cells` (celdas adicionales del mapa), `yolo_added` (puntos adicionales verificados) y `yolo_limited` (límite de celdas alcanzado). Un resultado de cero es válido si faltan observaciones o si la geometría ya cubría esas celdas.

Para comparar, repite el proceso con otro nombre de destino y sin `--yolo-detail`. Si tienes el archivo de un reprocesamiento de la misma sesión, puedes indicarlo como `--yolo-detail ruta/detalle.json`. El identificador debe coincidir con el nombre de la carpeta de sesión. El archivo registra coordenadas anteriores a las correcciones por revisita. Si se aplicó un cierre de bucle, el programa rechaza esta opción para evitar desplazar el detalle. En ese caso, o si no existe el archivo, sigue disponible la reconstrucción adaptativa habitual.

### Archivos de origen

Para una sesión de LiDAR sin cámara se usa la misma orden con su carpeta. El script usa `mediciones.laz` de la sesión. Si está en otra ubicación, añade `--source /ruta/al/original.laz`. En sesiones anteriores puede recuperar la base desde `mediciones.ply` y, si existe, `modelo_completo_rgb.ply`. Un PLY parcial del visor se omite. El script comprueba XYZ y reflectividad contra el PLY original antes de procesar los retornos.

Los archivos originales, el manifiesto y los enlaces a PC_DATA quedan intactos. La nube densa se publica después de releerla y comprobar el recuento y la huella de sus registros. Si falla la fase COPC, la densa ya verificada queda disponible. Puedes crear solo el índice de cualquier LAZ original o denso de ATLAS con este comando.

```sh
"$PY" tools/capture/copc_export.py output/densa.laz output/indice.copc.laz --adaptive
```

La reconstrucción usa memoria proporcional al número de celdas estables de la base. La exportación COPC requiere que los puntos y los vectores de índices quepan en RAM. Estas dos operaciones son posteriores a la captura, fuera del proceso de YOLOE.

## Qué puntos se añaden

1. El lector comprueba el RAW `events.atlas`, el informe `slam_session.txt` y la trayectoria `trayectoria.csv`. Usa ventanas nominales de 100 ms y celdas de mapa de 5 cm. Respeta el rango y las máscaras de vista de la sesión y filtra los códigos de baja confianza del MID-360.
2. Para cada retorno suma su desfase al tiempo de paquete. Interpola la posición entre poses aceptadas y usa el giro de la IMU, corregido para coincidir con la orientación en ambos extremos. Omite intervalos sin cobertura de IMU, entre segmentos, mayores de 150 ms o fuera de la trayectoria. Nunca prolonga poses para completar una sesión interrumpida. El resumen indica `source_fatal_error` si el registro informó un fallo fatal.
3. Cada celda ocupada de 50 mm admite ocho subceldas de 25 mm. En las zonas prioritarias, cada una de ellas admite otras ocho de 12,5 mm. Las ramas finas se crean al observar puntos. La resolución es el lado de la celda, sin implicar esa exactitud ni una separación uniforme entre puntos.
4. Para cada subcelda sin punto guardado se toma el primer retorno válido por intervalo de la trayectoria. Tres retornos de un mismo barrido cuentan una sola vez. Se requieren tres intervalos distintos del mismo segmento, con un máximo de diez intervalos entre observaciones consecutivas. Un salto mayor o un cambio de segmento reinicia la evidencia pendiente.
5. Se conserva la medición que minimiza la suma de distancias 3D a las otras dos, junto con su reflectividad. Es el medoide. Si el nivel de 25 mm ya confirmó esa medición, se marca su subcelda fina como cubierta para evitar duplicarla. Las demás subceldas se confirman por separado. Si ninguna reúne tres observaciones, se mantiene el resultado de 25 mm.
6. Los registros originales conservan su RGB y sus indicadores. Los nuevos tienen `has_color=0` y `color_source=0`. El RAW de LiDAR no almacena RGB asociado. La restricción a celdas de la base reduce la incorporación de elementos transitorios, aunque no repite la segmentación de personas ni garantiza la eliminación de objetos móviles. El método mejora el muestreo **dentro del área ya respaldada**. No corrige la deriva ni reconstruye áreas sin observaciones.

En el resumen JSON, `added_25mm` indica las altas del primer nivel. `added_12_5mm` cuenta las altas adicionales en el nivel fino. Las zonas explícitas y referencias tienen prioridad sobre el detector al contabilizar `region_added` y `geometry_added`. Si se encuentra un ejemplo de tres retornos distintos, `example_mm` contiene tres filas de X, Y, Z en milímetros y reflectividad. `selected` identifica la fila conservada, empezando en cero.

### Cómo decide el detector geométrico

Se usa un representante por celda estable de 50 mm. Para cada representante se evalúan 16 posiciones, incluida la propia, en un radio de 20 cm. Se ajusta un plano local por componentes principales. Se exige extensión en dos direcciones, dispersión normal de al menos 15 mm, variación estructurada de la altura sobre el plano y al menos tres muestras a más de 8 mm de cada lado. Los [umbrales de selección](../tools/capture/adaptive.py) son heurísticos. Buscan pliegues y cambios de superficie y pueden omitir detalles aislados. Las cajas manuales permiten priorizar esos casos sin relajar la confirmación por barridos.

### Qué hace el octree COPC

Al preparar una vista parcial, se conserva la muestra general de cada celda del nivel y se adelanta como máximo una medición prioritaria en cada octante aún sin cubrir. `copc.extra_promotions` cuenta puntos movidos a niveles más tempranos. La consulta completa contiene exactamente los registros del LAZ denso, en otro orden. La exportación independiente con `--adaptive` calcula la prioridad sobre el LAZ suministrado y admite `--detail-box`. Para recuperar mediciones nuevas hace falta reconstruir desde el RAW.

## Abrir zonas en Hephaestus

El siguiente ejemplo se ejecuta desde la raíz de ATLAS en un entorno con laspy, lazrs, NumPy y Open3D.

```python
from tools.capture.open3d_cloud import load_region

nube = load_region("output/densa.copc.laz", [-5, -5, -2, 5, 5, 3],
                    normal_radius=0.15, max_nn=30)
print(nube.point.positions.shape)
print(nube.point.has_color.shape)
```

Los seis límites inclusivos están en metros locales, en orden mínimo XYZ y máximo XYZ. Se añade un margen del ancho del radio para [estimar las normales con Open3D](https://www.open3d.org/docs/release/python_api/open3d.t.geometry.PointCloud.html) antes de recortar la zona. Un lote secuencial de laspy puede cortar los vecindarios. Para una vista previa se puede pasar `resolution=0.25`, que solicita niveles del octree. Para evaluar geometría usa la resolución completa, que es la predeterminada.

## Comparar alternativas

```sh
"$PY" tools/capture/compare_geometry.py "$SESION/mediciones.laz" output/densa.laz
"$PY" tools/capture/reconstruct.py "$SESION" output/uniforme.laz --uniform
"$PY" tools/capture/compare_geometry.py "$SESION/mediciones.laz" output/densa.laz --uniform output/uniforme.laz
"$PY" tools/capture/benchmark_registration.py "$SESION/lidar/raw" output/prueba-indices
"$PY" tools/fusion/benchmark_references.py "$SESION" --seconds 20
```

La comparación de geometría requiere el LAZ denso en orden original. Mide ocupación de celdas de 25 y 12,5 mm, además de la distancia al segundo vecino incluyendo el propio punto en la búsqueda. En capturas reales ajusta planos con un 70 % aleatorio de la base y mide residuos en el 30 % reservado y en los puntos nuevos por separado. Cada grupo aporta hasta 50.000 consultas. Solo entran en el cálculo los parches con suficiente soporte plano. Ambos grupos pueden representar superficies diferentes. Son indicadores de consistencia interna y requieren puntos de control externos para evaluar exactitud absoluta.

El comparador de registro alterna tres rondas sin espera. Se puede limitar el tiempo de llegada del RAW con `--seconds`. Registra desde el inicio de la lectura de eventos hasta el drenaje del SLAM, excluyendo la exportación. Compara los SHA-256 de la trayectoria y el PLY en todas las ejecuciones. También se puede hacer una sola reproducción con el árbol experimental.

```sh
build/mac-release/apps/atlas_capture replay "$SESION/lidar/raw" --slam --speed 0 --search-backend ikd
```

El modo experimental `ikd` implementa un árbol k-d incremental en C++ sobre celdas ocupadas. Actualiza altas y bajas, compacta y reequilibra subárboles. El hash sigue alojando las mediciones. Para aislar el coste del índice, se conserva la misma ventana cúbica, orden de vecinos y selección por celda que con `voxel`. La memoria adicional del índice del mapa de registro figura en `matching_kd_index_bytes`, fuera del presupuesto de bloques. Este experimento no reproduce el estimador de [FAST-LIO2](https://arxiv.org/abs/2107.06829) ni su búsqueda de vecinos sobre puntos individuales.

Para validar contra geometría conocida, genera una escena con `build/mac-release/apps/atlas_capture synth-room output/sala-raw`. La siguiente prueba de integración genera la sala automáticamente, comprueba ambos índices y verifica la separación entre segmentos.

```sh
ATLAS_APP_DIR=build/mac-release/apps "$PY" -m unittest discover -s tests/capture -p test_reconstruct.py
```

Usa `compare_geometry.py --synthetic-room` únicamente en esa escena. Mide distancia de cada punto a las caras finitas de la sala y del obstáculo. También lanza 50.000 rayos sin ruido en direcciones uniformes desde el origen y cuenta las intersecciones visibles con una medición a 3 o 5 cm.

El comparador de YOLOE necesita fotos de la sesión de fusión y pesos locales. Acepta `--raw` para crear carga simultánea con otra grabación. Elige una duración que cubra la inicialización del seguimiento y toda la inferencia. Usa el detector real en CPU con dos hilos. Alterna inferencia aislada y simultánea con ambos índices a velocidad 1×. Compara etiquetas, confianzas y máscaras. Excluye arranque, decodificación, colas, proyección 3D y comunicaciones con el teléfono. La detección de objetos y el registro de referencias estructurales por planos son procesos distintos.
