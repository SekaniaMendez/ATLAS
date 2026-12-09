# Reproducir una nube y sus controles GNSS en ATLAS Viewer

```sh
build/mac-release/apps/atlas_geometry_preview \
  --input output/fusion/SESION/georeference/cloud_enu.ply \
  --control-points output/fusion/SESION/georeference/control_points_enu.csv
```

El visor nativo recibe nube, superficies y controles en capas distintas. Los
controles aceptados aparecen como cruces y rombos dorados; los reservados para
validación, cian; los rechazados, rojos. La capa GNSS no se recorta al ocultar
el techo. Los marcadores son observaciones de control, no puntos de superficie
ni una confirmación de precisión absoluta. Sus dimensiones son sólo visuales.

`--control-points` es opcional. El CSV debe contener:

```text
id,timestamp_ns,x_m,y_m,z_m,quality,state,sigma_horizontal_m,sigma_vertical_m,residual_m,coordinate_frame,source_cloud_sha256
```

- `coordinate_frame` debe ser `slam_local` o `enu_local_m`, igual en todas las
  filas. El SHA-256 de cada fila debe coincidir con los bytes exactos del PLY de
  entrada. No se aceptan latitud/longitud como coordenadas métricas.
- Usar `control_points.csv` con la nube SLAM original y
  `control_points_enu.csv` con `cloud_enu.ply`. No intercambiarlos.
- `state` es `accepted`, `validation` o `rejected`; `quality` es `rtk_fixed`.
  Sigma y residual deben ser finitos y no negativos. Máximo 10.000 puntos.
- Los identificadores originales se conservan en el CSV. El stream asigna IDs
  numéricos por fila para dibujar esta instantánea completa.

El archivo se valida antes de abrir TCP. Un archivo ausente, marco desconocido,
hash incorrecto o valores inválidos detienen el inicio; nunca se reinterpretan.
El proceso es una reproducción de archivos: no inicia Livox ni consulta el Z1.
No aplica ajustes GNSS en vivo. `Ctrl+C` lo detiene sin modificar las entradas.
`--no-bonjour` desactiva el anuncio de descubrimiento para pruebas locales;
la conexión manual al puerto elegido sigue disponible.

Protocolo: ATLS `SensorStatus`, flags/subtipo `3`. Prefijo de 16 bytes:
`u16 version=1, u16 replacement=1, u32 frame(1 local/2 ENU), u32 count, u32 reserved=0`.
Cada punto ocupa 40 bytes: `u32 id, u32 flags, u64 timestamp_ns, float xyz[3],
float sigma_h, float sigma_v, float residual`. Flags: aceptado=1, validación=2,
rechazado=4 (uno solo), RTK FIX=8. Todo little-endian. Una instantánea vacía limpia
la capa. Los clientes antiguos ignoran el subtipo. Desconexión, cambio a nube de
sensor, mapa vacío, pérdida de seguimiento o tres segundos sin actualización
limpian los marcadores del cliente actualizado.

Pruebas con datos sintéticos, sin hardware:

```sh
cmake --build --preset mac-release --target atlas_GnssWire_test atlas_geometry_preview
build/mac-release/tests/atlas_GnssWire_test build/gnss-wire-fixture.bin
bash tests/ios/run_gnss_control_tests.sh build/gnss-wire-fixture.bin
python3 tests/ios/test_gnss_control_stream.py
```

La última prueba abre sólo un servidor de reproducción temporal, usa una conexión
TCP local y omite Bonjour. Verifica aparición, limpieza y reaparición de controles;
no instala la app ni demuestra que una sesión real esté georreferenciada.
