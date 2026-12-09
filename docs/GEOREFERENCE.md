# Georreferenciar una captura con controles GNSS

`tools/gnss/georeference.py` coloca una nube SLAM en un marco local **Este,
Norte, Arriba (ENU)** vinculado a WGS84. Ajusta rumbo y traslación con controles
RTK FIX y conserva la escala métrica y la vertical del SLAM. Exporta una copia;
el PLY y la trayectoria originales permanecen intactos.

Esta etapa hace una **transformación rígida global**. No elimina deformaciones
ni deriva interna del mapa. Para corregirlas habría que optimizar las poses
con las observaciones GNSS y reconstruir la nube a partir de los escaneos.
El informe declara `internal_drift_corrected: false`.

## Antes de procesar una captura real

El Z1 y el MID-360 deben haber recorrido juntos, sujetos al mismo montaje.
Mientras el GNSS esté separado, sus posiciones no describen la antena del rig
que lleva el LiDAR y no se pueden usar para ajustar ese recorrido.

Son obligatorias estas verificaciones, registradas en un archivo de calibración:

- **Montaje rígido y brazo 3D:** medir desde el origen del LiDAR hasta el punto
  físico al que se refiere la posición GNSS, expresado en los ejes del LiDAR.
  La altura del LiDAR sobre el suelo sirve como dato de montaje, pero no
  sustituye las tres componentes de este brazo ni su incertidumbre. Una
  distancia de maqueta o un cero predeterminado no son una medición.
- **Referencia de antena y altura:** esta versión exige posiciones referidas al
  punto de referencia de antena (`antenna_reference_point`). Hay que comprobar
  si el Z1 ya está aplicando una altura de bastón o compensación de inclinación.
  El programa no vuelve a restar una altura de antena ni acepta posiciones de
  la punta del bastón como si fueran de la antena.
- **Datum y altura elipsoidal:** confirmar el datum de la base/correcciones y la
  conversión de altura del receptor. El rótulo WGS84 del registro por sí solo no
  demuestra el datum real de la base RTK. Los campos originales de verificación
  del registrador permanecen sin modificar; la declaración medida se conserva
  por separado en esta calibración.
- **Relojes:** medir la relación entre la marca temporal LiDAR y UTC, su deriva,
  incertidumbre e intervalo de validez. La hora de recepción HTTP, la hora de
  inicio de dos procesos y el tiempo de ida y vuelta de red no son sustitutos.
  Una conexión GNSS por Wi-Fi no sincroniza por sí misma el MID-360.
- **Vertical SLAM:** confirmar que el mapa está alineado con gravedad. Además de
  la declaración, se comprueba el `slam_session.txt` de la captura: inicialización
  estacionaria de gravedad, fuente de reloj coherente y seguimiento válido al
  finalizar, sin error fatal.

No se estiman automáticamente las calibraciones faltantes ni se cambia una
bandera a `true` para que la exportación continúe. Pasar las comprobaciones del
archivo sólo valida sus declaraciones; no constituye una medición física.

## Archivo de calibración

Esquema 1; la siguiente es una **plantilla incompleta y deliberadamente inválida**.
Sustituir cada `null` por el valor medido y marcar una verificación sólo después
de realizarla. Los números temporales son enteros de nanosegundos, no segundos
ni valores de coma flotante.

```json
{
  "schema_version": 1,
  "rigid_mount_verified": false,
  "lever_arm_verified": false,
  "lidar_to_gnss_reference_m": [null, null, null],
  "lever_arm_uncertainty_m": null,
  "gnss_reference_point": "antenna_reference_point",
  "datum_reference_verified": false,
  "datum": "WGS84",
  "height_reference_verified": false,
  "height_reference": "ellipsoidal",
  "slam_gravity_verified": false,
  "clock_alignment": {
    "verified": false,
    "lidar_clock_source": null,
    "lidar_reference_ns": null,
    "utc_reference_ns": null,
    "rate": null,
    "uncertainty_ns": null,
    "valid_from_lidar_ns": null,
    "valid_to_lidar_ns": null
  }
}
```

`lidar_clock_source` debe coincidir con el informe de captura: `0` sin
sincronización del sensor, `1` PTP o `2` GPS. Incluso con PTP/GPS hace falta
verificar la correspondencia y la incertidumbre; el código de fuente no basta.
Un reloj de fuente `0` sólo sirve con una relación medida para esa sesión.

La relación afín se define así:

```text
UTC_ns = utc_reference_ns + rate × (LiDAR_ns − lidar_reference_ns)
```

Los enteros de referencia se restan antes de convertir diferencias a coma
flotante, para conservar precisión con marcas temporales grandes. Se exige
incertidumbre temporal ≤50 ms, deriva de frecuencia ≤100 ppm e intervalo medido
que cubra toda la trayectoria. El brazo admite incertidumbre ≤0,1 m. Estos son
límites de admisión, no objetivos de exactitud.

## Ejecutar

Desde la raíz del repositorio, usando el entorno con NumPy y SciPy existente:

```sh
build/calibration-venv/bin/python tools/gnss/georeference.py \
  --check-calibration config/gnss_calibracion_medida.json
```

Esta comprobación sólo lee el archivo; no escribe, no accede al receptor y no
puede combinarse con opciones de captura. Devuelve código `0` si las
declaraciones son válidas y `2` si falta alguna o está fuera de rango.

Para una captura simultánea ya terminada:

```sh
build/calibration-venv/bin/python tools/gnss/georeference.py \
  --fixes output/sesion/gnss/fixes.csv \
  --trajectory output/sesion/lidar/trayectoria.csv \
  --cloud output/sesion/lidar/nube.ply \
  --calibration config/gnss_calibracion_medida.json \
  --output output/sesion/georeferencia
```

Las rutas del ejemplo se sustituyen por los archivos de **la misma captura**.
`--output` debe ser una carpeta nueva. `--slam-report ARCHIVO` permite indicar
el informe explícitamente; por defecto se busca `slam_session.txt` al lado de
la trayectoria. La nube debe ser PLY ASCII de puntos, con propiedades `x y z`;
se conservan sus demás propiedades escalares, incluidos los colores.

La trayectoria debe contener `timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw`, con cuaternión
unitario que rota LiDAR → mapa. Se exige orden temporal estricto. El `fixes.csv`
procede de `tools/gnss/record_z1.py`; no se usan columnas de recepción de red.

El proceso devuelve `0` sólo con `status: "georeferenced"` y
`georeferenced_lidar: true` en `georeference.json`. Una captura rechazada devuelve
`2` y registra el motivo. Las automatizaciones deben comprobar también esos
campos del informe antes de presentar un resultado como georreferenciado.

## Ajuste, controles y rechazo

1. Se admiten únicamente épocas nuevas RTK FIX con `SOL_COMPUTED`, posición,
   tiempo, coherencia de época y calidad utilizables; se descartan FLOAT, épocas
   repetidas o anteriores, correcciones de más de 5 s, soluciones de más de 2 s
   y sigmas del receptor mayores de 0,15 m horizontal o 0,30 m vertical.
2. Se convierten latitud, longitud y altura elipsoidal WGS84 a ECEF y después a
   ENU, con origen en la primera posición que supera esos controles. Ese origen
   define las coordenadas locales; no es una certificación independiente de esa
   observación. Se limita la extensión local a 2 km.
3. Se interpola la posición SLAM linealmente y su actitud con SLERP, en el
   instante GNSS convertido al reloj LiDAR. No se extrapola y se rechazan huecos
   de poses mayores de 0,5 s. El punto previsto de antena es
   `p_antena_mapa = p_LiDAR_mapa + R_mapa_LiDAR × brazo_LiDAR_antena`.
4. Se requieren al menos seis épocas utilizables. Cada tercera época se reserva
   para validación y nunca entra al ajuste ni a su selección de atípicos. Las
   posiciones de ajuste necesitan una extensión horizontal de al menos 2 m;
   las reservadas, 0,5 m y ubicaciones distintas de las de ajuste. Un receptor
   inmóvil no hace observable el rumbo del mapa.
5. RANSAC y mínimos cuadrados ponderados estiman un giro sobre la vertical y
   tres componentes de traslación, con escala fija 1. Los pesos combinan sigma
   del receptor, incertidumbre del brazo e incertidumbre temporal multiplicada
   por la velocidad prevista de la antena. Hay un piso de sigma de 1 cm para
   evitar confianza infinita en un cero informado.
6. Se exige consenso de al menos el 70 % de las épocas de ajuste, al menos tres
   controles aceptados y extensión suficiente. Se evalúan **todas** las épocas
   reservadas: máximo residual ≤0,35 m, percentil 95 ≤0,25 m, residual normalizado
   ≤4,5 y sigma condicional de rumbo ≤2°. Se conservan residuos y atípicos.

Las épocas reservadas comprueban coherencia sin reutilizarlas en el ajuste,
pero proceden del mismo receptor y pueden compartir errores sistemáticos.
Superar estos límites no certifica exactitud centimétrica ni topográfica.
Una calibración incorrecta puede ser poco observable en un movimiento sencillo;
por eso los controles físicos y temporales son requisitos previos, incluso si
un ajuste numérico parece bueno.

## Archivos y capa de puntos especiales

| Archivo | Contenido |
| --- | --- |
| `georeference.json` | Resultado, razones de rechazo, origen geodésico, R/t mapa → ENU, escala, residuos de validación, calibración y hashes de entradas. |
| `cloud_enu.ply` | Copia de los puntos en metros ENU; sólo se exporta con ajuste aceptado. |
| `trajectory_enu.csv` | Poses transformadas a ENU; conserva las marcas de tiempo LiDAR originales. |
| `control_points.csv` | Referencias GNSS expresadas en el **mapa SLAM original**, para superponer a la nube original. |
| `control_points_enu.csv` | Referencias GNSS expresadas en **ENU**, para superponer a `cloud_enu.ply`. |
| `control_points.json` | Observaciones con tiempo, origen de cada fila, calidad, sigmas, posición GNSS de referencia, antena prevista por SLAM y residuos. Puede conservar diagnóstico de un ajuste rechazado; comprobar `global_fit_accepted`. |

Los CSV de visualización sólo se producen tras aceptar el ajuste global. Su
contrato es:

```text
id,timestamp_ns,x_m,y_m,z_m,quality,state,sigma_horizontal_m,sigma_vertical_m,residual_m,coordinate_frame,source_cloud_sha256
```

`quality` es `rtk_fixed`; `state` distingue `accepted`, `validation` y `rejected`
(atípico excluido del ajuste). Un marcador `rejected` no es un ancla aplicada.
`coordinate_frame` es `slam_local` o `enu_local_m` y el hash SHA-256 debe coincidir
con el PLY que se visualiza. Nunca se dibujan grados de latitud/longitud como
si fueran metros de la nube. La cantidad máxima es 10.000 épocas por ajuste.

El punto GNSS representa la **referencia de antena** y se conserva como una
capa especial. No se mezcla con superficies medidas por el LiDAR ni se exporta
como una pared, suelo u objeto. `antenna_map_m` es la predicción del SLAM usando
el brazo; `reference_enu_m` es la observación GNSS; `reference_map_m` es esa misma
observación transformada de vuelta al marco original para visualizar el error.
El vector residual es predicción menos referencia, expresado en ENU.

## Verificación automatizada y fundamentos

```sh
build/calibration-venv/bin/python -m unittest discover -s tests/gnss -v
```

Las pruebas sintéticas incluyen un recorrido curvo con rotación del brazo,
desfase y deriva temporal conocidos, recuperación de la transformación,
atípicos de entrenamiento, error en una época reservada, reloj y brazo
incorrectos, incertidumbre/calibración no verificada, datos antiguos/repetidos,
trayectoria inmóvil, huecos temporales y conservación de los originales. No
sustituyen un ensayo físico con puntos de comprobación independientes.

Referencias: [PROJ: conversión geodésica a ECEF](https://proj.org/en/stable/operations/conversions/cart.html)
y [PROJ: marco topocéntrico ENU](https://proj.org/en/stable/operations/conversions/topocentric.html)
describen las convenciones de coordenadas. El formato
[BESTPOS de NovAtel](https://docs.novatel.com/OEM7/Content/Logs/BESTPOS.htm)
explica las alturas, sigmas y la limitación de interpretar el campo de datum
en una solución RTK; el receptor Z1 observado emite registros compatibles.
