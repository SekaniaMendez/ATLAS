# Captura conjunta: MID-360, Z1 y cámara

`./startFusion.sh` abre ATLAS Viewer, inicia el MID-360 y la cámara trasera 1×
del iPhone 14 Pro y muestra en **Mapa** exclusivamente los puntos con RGB de cámara.
Usa el perfil provisional del montaje de las cajas del 23 de noviembre. Conserva
el montaje rígido en la posición calibrada. Cada recorrido se guarda en una
carpeta nueva dentro de `output/fusion` en la Mac.

Durante un recorrido normal, el iPhone envía las imágenes en vivo a la Mac para
colorear el mapa. Al terminar, la Mac envía al teléfono un PLY binario con XYZ
y RGB válido, que puedes abrir en **Mapa → Ajustes → Abrir mapa RGB guardado**.
Cada punto ocupa 16 bytes. Si el mapa supera los ocho millones de puntos, el
teléfono recibe una muestra de ocho millones y la Mac conserva todos los puntos.
Cada recorrido tiene su propio archivo. Si la transferencia falla, la ruta de
la copia compacta en la Mac aparece en la terminal y en `session.json`.

Para guardar también las fotos originales y las poses de ARKit para calibrar o
reprocesar el recorrido, ejecuta `./startFusion.sh --save-camera-originals`.
En ese modo, las capturas quedan en `ATLASCaptures` en el iPhone y el supervisor
copia la carpeta a la Mac al terminar.

## Prueba con una foto 360° de Insta360

Con la ONE X2 encendida en modo **U-Disk**, abre `DCIM` desde la Mac. Exporta una
foto con **Insta360 Studio → Exportar → Foto 360°** para obtener un JPG
equirectangular completo de proporción 2:1. Usa una foto y una nube de la misma
escena estática.

En `alineacion.json`, coloca el centro de la cámara en metros en las coordenadas
del mapa. Marca dos o más detalles que se reconozcan tanto en la foto como en la
nube. Separa sus direcciones y mide sus píxeles desde la esquina superior izquierda
del JPG a resolución completa. Estos valores ilustran el formato y deben
sustituirse por los de la prueba:

```json
{
  "center_m": [0.2, 0.1, 1.5],
  "references": [
    {"pixel": [3012, 1440], "map_m": [0.3, 2.4, 1.7]},
    {"pixel": [4558, 1602], "map_m": [2.3, 0.2, 1.3]}
  ]
}
```

```sh
build/calibration-venv/bin/python -m tools.fusion.colorize_panorama \
  foto-360.jpg /ruta/a/lidar/mediciones.ply alineacion.json mapa-insta360.ply
```

El comando informa del error angular de las referencias y exporta los puntos
que reciben color. La visibilidad se estima con la profundidad de los retornos
LiDAR próximos en la imagen. Copia el PLY resultante a los documentos de ATLAS
Viewer y ábrelo en **Mapa → Ajustes → Abrir mapa RGB guardado**.

## MID-360 por el puente Wi-Fi de una Raspberry Pi

Conecta el Ethernet del MID-360 a la Raspberry Pi en el equipo de captura. La Pi
crea la red Wi-Fi de campo y puentea su interfaz Ethernet con el punto de acceso
en la misma subred. Mantén desactivado el aislamiento entre clientes para que
el iPad Air pueda abrir el mapa servido por la Mac. El puente debe pasar el
descubrimiento UDP por difusión, además de los comandos, puntos e IMU.

Con el perfil actual, el MID-360 usa `192.168.1.133`. Pon la Wi-Fi de la Mac en
`192.168.1.1/24` y asigna otras direcciones de la misma subred a la Pi y al iPad.
Por ejemplo, `192.168.1.2` para la Pi y `192.168.1.3` para el iPad. Si la Pi usa
DHCP, excluye las direcciones fijas del rango de asignación. En ATLAS Viewer,
abre **Mapa → Ajustes**, conecta a `192.168.1.1` y permite acceso a la red local.

Comprueba el enlace desde la Mac sin grabar:

```sh
./startFusion.sh --lidar-wifi-bridge --wireless-viewer --without-gnss --tapa-abierta --check
```

Para capturar con toda la cobertura horizontal del LiDAR, quita `--check` y añade
`--lidar-view all`. El modo `./startAtlas.sh --lidar-wifi-bridge` también acepta
ese puente y genera su visor de geometría cuando termina la captura. La Mac
ejecuta el SLAM y conserva los datos recibidos. Para validar el montaje, compara
una captura breve por Wi-Fi con una por Ethernet y revisa la continuidad de la
trayectoria y de los retornos. La ONE X2 puede grabar en su tarjeta durante ambas.

## Mallas fotográficas durante el recorrido

Con el iPhone y el MID-360 en el montaje configurado, ejecuta:

```sh
./startFusion.sh --sectores-foto
```

Este modo conserva los JPEG originales y las poses en el iPhone y los copia al terminar. Durante la marcha, la Mac usa las imágenes RGB transmitidas y los retornos LiDAR asociados a cada exposición para escribir mallas provisionales. Tras iniciar el seguimiento, realiza giros suaves hasta que el RGB se sincronice. Mantén el objeto en el encuadre y desplázate en arco para ver sus costados. La terminal muestra el número de sector y de vistas incorporadas.

Para ver la malla a medida que caminas, abre **Malla** en la app ATLAS Viewer actualizada del iPhone que captura. En un segundo iPad abre en Safari la dirección local que imprime la terminal, con el puerto `47778`. El visor lee los sectores por HTTP y permite girarlos con un dedo y acercarlos con dos. Así el iPhone mantiene su conexión de captura en el puerto `47777`. Ambos dispositivos deben poder alcanzar la dirección de la Mac en la red local.

### Tomas, tableros y caras pendientes durante la captura

Ejecuta `./startFusion.sh --clasificar-en-vivo` en la Mac y abre **Malla → Objetos** en el iPhone. En el iPad puedes usar **Objetos** en la misma página de Safari. La Mac analiza las fotos que el escáner publica al incorporar una vista al sector. El visor muestra la foto analizada y sus contornos. Si la inferencia se retrasa, el clasificador da prioridad a la vista más reciente. La captura de LiDAR y la inferencia corren en procesos separados.

Una toma puede estar identificada con RGB y continuar pendiente de medición. Con suficientes retornos dentro del contorno, el visor estima el centro en coordenadas locales de SLAM y el ancho y alto de la superficie visible. La lista de caras distingue las superficies observadas de las pendientes. Al volver a mirar el frente desde otro ángulo, la trasera sigue pendiente. En una toma empotrada puede quedar oculta durante todo el recorrido.

Para las tomas de pared, el clasificador también reúne los retornos de distintas exposiciones del mismo tramo de seguimiento SLAM. Compara la posición y los contornos entre fotos y estima el plano de la pared usando los retornos que rodean la toma. Publica una malla local del frente cuando encuentra retornos salientes compatibles. El acumulador agrupa puntos en celdas de 5 mm y limita las aristas a 3,5 cm. Estas escalas gobiernan la triangulación provisional. La precisión de la medida depende del registro entre cámara y LiDAR y de la distribución de los retornos.

Abre la ficha de la toma y pulsa **Ver en malla 3D**. Alterna **Última vista** y **Acumulado** para comparar el mismo detalle desde el mismo encuadre. Los puntos de una foto pueden aparecer antes de que haya suficientes para formar triángulos. El visor indica el próximo ángulo con respecto a la última foto utilizada de esa toma. Desplázate en arco por el lado accesible de la pared, manteniendo la toma en cuadro. Un ángulo que ya tenga una foto puede seguir pendiente si allí faltan retornos que sostengan la superficie. Las observaciones y la superficie en coordenadas SLAM quedan en `objetos-en-vivo/observaciones` y `objetos-en-vivo/superficies` dentro de la sesión.

Para ubicar un logo, selecciona **Marcar rótulo** y toca puntos a lo largo del contorno del emblema en la foto congelada. Cierra la selección con **Medir rótulo**. La selección se guarda en la Mac junto con el identificador de la vista. Su tamaño en metros requiere retornos que cubran la región. Para medir la placa completa, marca el contorno de la placa.

Los polígonos, fotografías de referencia, medidas provisionales y soporte quedan vinculados por sector y marca de tiempo. La carpeta `objetos-en-vivo/observaciones` de la sesión conserva cada observación. `sectores-foto/sector-N/TIMESTAMP.pts` contiene sus retornos proyectados en registros little-endian de cinco números float32 (píxeles u, v y posición SLAM x, y, z en metros). Los puntos y caras del lado oculto quedan pendientes para trabajo posterior.

El modo de clasificación usa el entorno `build/yolo-venv`, los activos de `build/yolo-assets` y el modelo del ensayo en `output/malla-fotografica/ensayo-tomas-tableros/modelo/tomas-tableros-s.pt`. Puedes seleccionar otro checkpoint de tomas con `--modelo-tomas`. La instalación local de YOLO se prepara con `tools/fusion/setup_survey_yolo.sh`. El clasificador utiliza el detector ajustado para ubicar las tomas y el original para tableros. Cuando ambos detectan la misma toma con suficiente solape utiliza el contorno original.

Para inspeccionar una captura guardada desde un navegador de la Mac, ejecuta `python3 tools/fusion/live_photo_server.py --sectors /ruta/a/sectores-foto` y abre la dirección indicada. Para verla en un iPad, añade `--bind IP_WIFI_DE_LA_MAC` usando la dirección de la interfaz compartida con el iPad.

También puedes abrir otra terminal en la raíz de ATLAS y ejecutar el visor en Blender:

```sh
/Applications/Blender.app/Contents/MacOS/Blender --factory-startup --python tools/fusion/watch_photo_sectors_blender.py -- --latest output/fusion
```

El visor crea una escena en Blender y comprueba las publicaciones de la Mac cada medio segundo. Abre los cuatro sectores más recientes, actualiza sus fotografías y centra la vista al empezar un sector nuevo. Puedes girar la vista con los controles de Blender. Usa `--sectors /ruta/de/la/sesion/sectores-foto` en lugar de `--latest output/fusion` para seguir una sesión concreta. Los sectores anteriores se conservan en disco. En el iPhone, la pestaña Mapa muestra los puntos RGB.

Cada `sectores-foto/sector-N/sector.obj` se puede importar también en Blender en metros, con Y hacia delante y Z hacia arriba. Conserva el material MTL y las fotos TGA en la misma carpeta. Los sectores comparten el marco local de la odometría.

La exportación crea triángulos entre retornos cercanos que se proyectan sobre celdas vecinas de una misma foto. Añade parches de nuevas posiciones de cámara y omite caras cuyo centro ya está cubierto en la misma celda de 3,5 cm. Empieza otro sector tras un cambio de segmento de seguimiento, al alejarse más de 2 m del inicio del sector o tras ocho vistas. Cada sector puede contener varios objetos. La malla en vivo usa la resolución del flujo RGB. El refinamiento de contornos pequeños con los originales y la inspección desde fotos reservadas se realizan después del recorrido.

### Reproducir una sesión y reunir los sectores

Para probar una sesión anterior que conserve RAW completo, originales de cámara, trayectoria SLAM y asociaciones en `lidar/rgb_archive.sqlite`, ejecuta desde la raíz:

```sh
cmake --build build/mac-release --target atlas_photo_replay
build/calibration-venv/bin/python tools/fusion/replay_photo_sectors.py "$SESION" "$DESTINO_NUEVO"
build/calibration-venv/bin/python tools/fusion/pack_photo_sectors.py "$DESTINO_NUEVO" "$DESTINO_NUEVO/recorrido.glb" --obj-zip "$DESTINO_NUEVO/recorrido-OBJ.zip"
```

La reproducción recorre el RAW hasta el marcador de cierre, estima el desfase provisional de relojes a partir de las asociaciones de esa sesión, interpola poses dentro de segmentos válidos y proyecta retornos próximos a cada exposición. Usa el mismo triangulador y agrupador que la captura en vivo. Trata todo el tramo con seguimiento disponible y guarda sus recuentos en `replay.json`. El GLB reúne una malla seleccionable por sector. El paquete OBJ mantiene el eje Z vertical y las unidades en metros. Para empaquetar una captura nueva también puedes pasar su carpeta `sectores-foto` directamente al empaquetador una vez terminada la adquisición.

Para medir el procesamiento, añade `--benchmark synchronous` al comando de reproducción. `replay.json` incluye tiempos de preparación, lectura y proyección, y latencia del triangulador con escritura de OBJ, MTL y foto por vista publicada. Otra ejecución con `--benchmark live-queue` y un destino nuevo usa la cola asíncrona de captura. El tiempo de oferta en esta segunda ejecución mide la entrega al trabajador y la huella de archivos permite comparar qué fotos publicó cada modo. Ambas pruebas recorren el archivo a la máxima velocidad y usan la trayectoria guardada. La latencia de adquisición, sincronización, SLAM y visualización en el dispositivo requiere una medición con sensores conectados.

Puedes comprobar en segundo plano que Blender recibe cada actualización, conserva las coordenadas UV y carga las fotos del material:

```sh
/Applications/Blender.app/Contents/MacOS/Blender --background --factory-startup --python-exit-code 1 --python tests/fusion/check_blender_photo_sectors.py -- "$DESTINO_NUEVO"
```

### Reconstruir el recorrido fotográfico completo

Después de copiar los originales del iPhone, ejecuta en la raíz de ATLAS:

```sh
./createPhotoRoute.sh output/fusion/20261123-141551-imj9rxax output/malla-fotografica/nueva-prueba
```

La sesión debe contener las fotos con poses ARKit, la calibración del montaje, el mapa `lidar/mediciones.ply` de un segmento, la trayectoria LiDAR y las asociaciones de reloj en `lidar/rgb_archive.sqlite`. El comando usa los entornos de cámara y geometría en `build/calibration-venv` y `build/structure-venv`. Estima las poses de cámara en el marco del mapa, reconstruye una superficie continua cerca de las mediciones y elige fotos con vista directa de cada zona. Al terminar publica en una carpeta nueva `recorrido.glb`, `recorrido-OBJ.zip`, `registro-camaras.npz` y los sectores con su informe en `superficies/report.json`.

Si tienes detalles revisados de la **misma sesión**, añade `--details archivo.json`. Las rutas de sus archivos se resuelven desde ese JSON. Con cilindros revisados, el proceso busca fotos donde el fondo adyacente quede visible y corrige la textura que pudiera duplicar el objeto. Puedes reservar fotos con `--exclude-frames 679 1551 2651`. La reserva se aplica al registro y a la selección de texturas del recorrido automático. Los detalles externos conservan las fotos con las que se construyeron.

Para ejecutar solo el registro de cámaras, usa el comando siguiente. Cada estimación utiliza el movimiento relativo de ARKit y anclas LiDAR de una ventana de seis segundos del mismo segmento. Las fotos reservadas pueden recibir una pose estimada sin emplearlas como anclas.

```sh
build/calibration-venv/bin/python tools/fusion/register_route_cameras.py "$SESION" poses-camara.npz
```


### Comprobación automática de las texturas desde otras vistas

Al cerrar una sesión con `./startFusion.sh --sectores-foto`, la Mac espera a que termine la copia de las fotos y reconstruye la malla en `malla-fotografica/` dentro de la sesión. `./createPhotoRoute.sh SESION DESTINO_NUEVO` aplica la misma comprobación al reconstruir un recorrido guardado. El ajuste se realiza después de la captura.

El proceso localiza superficies visibles en varias fotos, registra sus detalles y prepara materiales candidatos. Desde las poses de otras cámaras, compara las fotografías con la malla anterior y la exportada. Comprueba detalle, color y discontinuidades en el borde. Excluye las fotos de textura y de ajuste, separa selección y confirmación, y audita también posiciones intermedias, extremas o de otro paso. Si ninguna zona supera las tres fases, entrega la malla original. Si hay zonas aprobadas, vuelve a comprobar el conjunto que se entrega después de retirar las candidatas descartadas. Los detalles locales ya revisados conservan su material.

El GLB se abre en Blender y el ZIP contiene el OBJ, MTL y las texturas. En `comprobacion/resumen.json` figuran los materiales publicados y los informes de cada ronda. En `comprobacion/vistas-*/` hay comparaciones fotográficas por zona. Una mejora de detalle expresa la reducción del error de intensidad en los bordes y las texturas. Las pruebas de color miden diferencias RGB. Ambas métricas comparan imágenes y dependen de la iluminación y de la posición de cámara disponible.

Para verificar una malla guardada sin reconstruir el mapa, usa el siguiente comando desde la raíz de ATLAS.

```sh
python3 tools/fusion/verify_photo_route.py SESION RUTA_CON_POSES_Y_SECTORES DESTINO_NUEVO
```

Si las poses y los sectores están en una carpeta y la última edición del mismo modelo está en otra, añade `--model-dir CARPETA_CON_GLB_Y_OBJ`. Una lista de fotogramas en `reservas-externas.json` dentro de la ruta permite apartarlos para una comprobación externa. Para excluirlos también de una nueva reconstrucción inicial, indica los mismos números en `--exclude-frames`.

Para repetir un ajuste local previamente revisado puedes usar las texturas, planos y polígonos de soporte de ese levantamiento. Las entradas del ensayo Subaru están en `output/malla-fotografica/recorrido-20261123-subaru/materiales`.

```sh
build/structure-venv/bin/python tools/fusion/apply_photo_patches.py \
  RUTA_REFINADA/recorrido.glb SESION RUTA_REFINADA/registro-camaras.npz \
  DESTINO_NUEVO MATERIAL_1/patch.json MATERIAL_2/patch.json --obj
```

## Preparar y arrancar

### Recorrido con la tapa cerrada

En una Mac con Amphetamine instalado en `/Applications`, `./startFusion.sh`
gestiona el modo de tapa cerrada durante la adquisición y la copia del iPhone.
Conecta el LiDAR por Ethernet y la Mac al hotspot. Si vas a trabajar en batería,
desconecta el cargador antes de arrancar. Espera la confirmación de Amphetamine
en la terminal y **Seguimiento activo** en el iPhone antes de cerrar la tapa.
Al terminar, abre la Mac, pulsa **Ctrl+C** y espera **Datos conservados**.

Durante el recorrido, el supervisor usa una sesión de Amphetamine sin
temporizador. Si sustituyó una sesión manual con tiempo restante, al finalizar
restablece los minutos que queden. Para trabajar con los ajustes de energía
que hayas seleccionado por tu cuenta, usa `./startFusion.sh --tapa-abierta`.
Si macOS entra en reposo durante la adquisición, el supervisor registra la
duración de la pausa en `session.json`.

### Sólo visor por Wi-Fi o Internet compartido, sin USB

Para escanear con LiDAR y ver el mapa en el iPhone/iPad sin capturar cámara ni GNSS:

```sh
./startFusion.sh --without-gnss --wireless-viewer
```

Conecta la Mac al Wi-Fi del Internet compartido del iPhone, o conecta ambos a la
misma red Wi-Fi. Si usas el iPad como visor, conéctalo también a esa misma red.
Abre ATLAS → Mapa en el iPhone o iPad y permite Red local. En Ajustes
puedes pulsar **Buscar Mac en la red** o escribir la IP Wi-Fi de la Mac que imprime
el script. Ese botón también permite abandonar una IP manual guardada de otra red.
El puerto del mapa es 47777. No se usa la dirección Ethernet del LiDAR ni la IP
del propio teléfono; el script excluye también la interfaz de Internet por USB.

`--wireless-viewer` es un alias de `--without-camera`. Omite descubrir, abrir,
controlar o copiar archivos del iPhone mediante Xcode/CoreDevice. No requiere
reinstalar la app; hay que abrirla manualmente y mantenerla en primer plano.
El LiDAR sigue conectado por Ethernet a la Mac, que ejecuta SLAM y guarda todos
los datos de la medición. La pérdida del visor no detiene la captura en la Mac.

Durante el seguimiento, una revisita validada corrige la trayectoria y el mapa
visibles en las direcciones que midió la referencia. Por ejemplo, un piso y
una pared pueden corregir la altura y la distancia a la pared. El visor indica
cuántas correcciones se aplicaron, la referencia utilizada y su rango. Con
`--no-live-loop-closure` se pueden guardar referencias y comparar el recorrido
sin aplicar estas correcciones. `--no-structural-references` desactiva ambas
funciones. `--dry-run` muestra los argumentos que recibirá el ejecutable.

En el iPad, **Mapa** muestra un selector **Nube / Estructuras / Mixto**. La primera
vez elige Estructuras; después recuerda tu elección. Estructuras muestra los
planos detectados y usa temporalmente la nube disponible mientras llegan las
superficies. Mixto combina ambos. En el iPhone se elige desde **Capas**. Recibir
RGB no cambia el modo elegido. El techo empieza oculto; se puede mostrar desde
Capas. Arrastrar con un dedo inclina la vista sin perder el seguimiento.
Estos modos usan la misma conexión de red del mapa y no necesitan USB.

El filtro de proximidad descarta por defecto los retornos a menos de **85 cm**
del LiDAR antes de usarlos en el SLAM. Es un radio en todas las direcciones:
también excluye paredes u otros objetos dentro de ese radio. La grabación RAW
conserva los datos originales completos para poder reconstruir con otro filtro.

### Captura conjunta con cámara

Desde la raíz del repositorio:

```sh
./startFusion.sh --check
./startFusion.sh
```

Antes del arranque:

1. Alimentar el MID-360 y conectar su Ethernet a la Mac. La configuración activa
   es `config/livox/mid360.json`; la IP local indicada debe estar presente en la
   interfaz de la Mac y los puertos Livox y TCP 47777 deben estar libres.
2. Para registrar GNSS, conectar también el Z1. El script intenta localizarlo en
   `192.168.10.12:80`. Si el receptor es indispensable, usar `--with-gnss`;
   si se trabaja sólo con la cámara y el LiDAR, se puede usar el arranque normal.
3. Conectar la Mac al punto de acceso personal del iPhone, o ambos a una Wi-Fi
   que permita comunicación directa. Dejar el iPhone desbloqueado, emparejado con
   Xcode y con permisos de Cámara y Red local. Mantener ATLAS en primer plano.
   La app mantiene encendida la pantalla del iPhone durante la captura RGB.
4. El script comunica al iPhone la IP Wi-Fi de la Mac cuando hay una sola.
   También admite `--viewer-host` y descubrimiento por Bonjour.
5. Fijar rígidamente teléfono, LiDAR y antena si se pretende ajustar ese recorrido
   con GNSS. Mantener el conjunto quieto durante la inicialización del SLAM.

Cada arranque (también `--check`) identifica el adaptador Ethernet actual, comprueba
su enlace, IP/máscara, la ruta directa al MID-360 y su respuesta a un ping corto,
además de los puertos locales. No depende de que el adaptador sea `en7` o `en8`.
Si falla, se detiene antes de iniciar cámara o captura e indica el servicio de red
que debe revisarse; no cambia automáticamente la configuración de la Mac.
`--dry-run` sigue sin consultar sensores ni red.

`--check` comprueba también dependencias, disponibilidad del dispositivo
y lecturas del Z1. No inicia capturas ni modifica el receptor; tampoco verifica
la calibración, los permisos de cámara ni la recepción real de puntos LiDAR.
Si hay otra sesión ocupando los puertos, cerrarla desde su propia terminal. El
script no termina procesos ajenos ni cambia interfaces de red.

En el modo RGB, ATLAS espera una imagen nueva con seguimiento ARKit normal.
La terminal confirma «Cámara 1× transmitiendo RGB en vivo» y arranca el LiDAR. Verificar
también que el mapa se actualiza en el dispositivo antes de comenzar a caminar.

Para terminar, pulsar **Ctrl+C una vez** en la terminal y esperar «Datos conservados».
El supervisor cierra la captura, valida el mapa y transfiere el PLY al iPhone si
hay puntos con RGB. Mantener el iPhone conectado durante la transferencia. Si se bloquea o pasa a segundo plano, la cámara no continúa grabando:
la sesión se marca incompleta y conserva lo recibido.

## Opciones de uso

```sh
# Inspeccionar el plan, sin consultar sensores ni abrir la app.
./startFusion.sh --dry-run

# Prueba de 30 segundos después del arranque de los componentes.
./startFusion.sh --seconds 30

# Carpeta elegida: debe ser nueva.
./startFusion.sh --output output/fusion/prueba-patio-01

# IP de la Mac alcanzable desde el iPhone; sustituir por la de la red actual.
./startFusion.sh --viewer-host 192.168.100.160

# Registrar una altura medida. 1.20 es un ejemplo, no un valor del montaje.
./startFusion.sh --lidar-height-m 1.20

# Elegir explícitamente un dispositivo; acepta iPad si realmente lleva la cámara.
./startFusion.sh --device UDID_DEL_DISPOSITIVO
```

La selección automática usa el único iPhone disponible. Un iPad usado sólo como
visor puede conectarse al mapa sin que el script active su cámara. Seleccionar un
iPad explícitamente lo convierte en la fuente de imágenes de esa sesión y exige
su propia calibración si se pretende fusionar sus colores con el LiDAR.

`--seconds 0` es el valor por defecto y espera Ctrl+C. `--gnss-host`, `--gnss-port`,
`--gnss-timeout` y `--gnss-interval` permiten ajustar la conexión de recepción.
Para aislar componentes durante una prueba existen `--without-camera` y
`--without-gnss`; esas omisiones quedan registradas en el manifiesto.

## Archivos y estado final

La carpeta por defecto es `output/fusion/FECHA-HORA-identificador/`:

| Ruta | Contenido |
| --- | --- |
| `session.json` | UUID común, opciones, procesos, estado final, errores y ubicación exacta de la captura del iPhone. |
| `lidar/raw/` | Registro original de LiDAR e IMU. |
| `lidar/mediciones.ply` | Puntos exportados por la captura. |
| `lidar/modelo_completo_rgb.ply` | Exportación mixta opcional del supervisor Python en modo manual. |
| `lidar/rgb_archive.sqlite` | Archivo incremental RGB en disco, sin límite fijo de puntos. |
| `lidar/modelo_rgb_provisional.ply` | Con `--rgb-preview`: copia con los puntos estables que recibieron RGB de cámara, incluidos los negros. |
| `lidar/modelo_rgb_provisional.json` | Cantidad de puntos, estado y procedencia de esa copia de color no verificado. |
| `lidar/mapa*` | Exportación del mapa SLAM. |
| `lidar/trayectoria.csv` | Poses aceptadas con sus marcas temporales LiDAR y `segment_id` para separar recuperaciones. |
| `lidar/slam_session.txt` | Resultado del seguimiento y diagnóstico de la captura SLAM. |
| `gnss/raw.jsonl`, `gnss/fixes.csv` | Respuestas originales del Z1 y posiciones normalizadas. |
| `gnss/session.json` | Épocas y estado del registro GNSS. |
| `lidar/Mapa-*.ply` | Copia binaria para el visor del iPhone. |
| `camera/` | En modo de grabación de originales, copia de la carpeta completa del iPhone: JPEG, JSON por imagen, `poses.jsonl`, calibración, manifiesto y `complete.json`. |
| `logs/` | Diagnósticos independientes de LiDAR, GNSS y, cuando se solicita, georreferenciación. |

La cámara incluye `mac_session_id` en su manifiesto. Antes de declarar la copia
completa se comprueba que pertenece al recorrido, que existen las imágenes y sus
metadatos, y que las poses tienen secuencia y tiempos válidos con el total declarado.
La carpeta del iPhone se conserva; no se borra después de copiarla.

`recorded` indica cierre de la adquisición solicitada; no certifica calidad
geométrica, RTK FIX, calibración ni precisión topográfica. `partial` incluye el
motivo y conserva los originales. `cancelled` indica que se canceló antes de
completar el arranque. Los códigos de salida son 0, 2 y 130, respectivamente.

Si `camera.state` es `needs_recovery`, revisar el error y la ruta
`camera.ack.recording_directory` de `session.json`. Abrir/desbloquear ATLAS para
recuperar esa carpeta desde `Documents/ATLASCaptures/`; puede haber una copia
parcial en la Mac, que no debe sobrescribirse. Si la cámara nunca alcanzó a crear
carpeta, el estado lo indica y no se presenta como una grabación completa.

## Altura, color y puntos de control GNSS

`--lidar-height-m` registra la distancia medida del origen LiDAR al suelo. No
ajusta los puntos ni sustituye el brazo 3D entre LiDAR y referencia de antena.
El marco geográfico necesita también datum, referencia de altura y relación de
relojes verificadas. Las posiciones de un Z1 que no recorre junto al LiDAR no
describen la trayectoria del sensor.

En el modo de calibración `--without-rgb-preview`, se guardan las imágenes y poses para calibrar y
procesar después. La contribución RGB al mapa/filtro queda pendiente. Se puede
proporcionar `--camera-alignment RUTA_JSON` únicamente con una medición verificada
y vigente; se exige incertidumbre ≤15 ms y un intervalo de validez de hasta una
hora. También sigue siendo necesario un perfil espacial de cámara verificado.
Una propuesta de correlación temporal no se promueve automáticamente a verificada.
Consultar [calibración de cámara](../tools/calibration/README.md) y
[fusión cámara/LiDAR](CAMERA_LIDAR_FUSION.md).

### Color provisional del recorrido

El script utiliza el perfil de las cajas para colorear el mapa del visor y guardar
la nube RGB. El SLAM usa las mediciones geométricas para el seguimiento. Para
grabar material destinado a otra calibración, usa `--without-rgb-preview`.
El visor muestra **«RGB provisional · calibración pendiente»**. Sólo se colorean
retornos dentro de la imagen, con seguimiento de cámara normal, la lente y
transformación esperadas y una diferencia temporal admitida para esta vista
(50 ms incluyendo incertidumbre). No acredita precisión ni cubre toda la escena.

Al iniciar la captura RGB, la app abre **Mapa**. La nube contiene únicamente
puntos con color de cámara, incluido el negro observado. La Mac selecciona esos
puntos antes de aplicar el límite por actualización y enviarlos al iPhone.
El SLAM y el detector de referencias conservan la geometría LiDAR que necesitan.

Con el iPhone 14 Pro y la lente trasera 1×, la vista en vivo recibe RGB de
640 × 480 a un máximo de 5 imágenes por segundo. La app adapta los parámetros
de proyección al tamaño transmitido y reutiliza el perfil del montaje. En un
enlace lento se omiten imágenes mientras termina el envío anterior. Con `--save-camera-originals`, la carpeta
`camera/` conserva por separado las fotos en la resolución nativa de la captura.

La línea cian sigue las poses aceptadas del sensor. **Capas → Guía de referencias**
muestra el identificador, el avance y el marcador del candidato cuando hay
evidencia del sector. Ambas guías funcionan mientras se espera la sincronización
RGB y se dibujan sobre la nube. El PLY contiene los puntos coloreados.

Mientras avanza la captura de una referencia, el iPhone resalta en **magenta**
los puntos RGB visibles que coinciden con las muestras usadas al ajustar la pared.
La tarjeta indica **Puntos magenta · pared en captura** cuando hay puntos que
mostrar. Si se pausa o se guarda la referencia, los puntos recuperan su color de
cámara. También puedes ocultar el resaltado en **Capas → Guía de referencias**.
El PLY y las imágenes guardan el RGB original.

Después de una toma de movimiento y de ejecutar `estimate_time_offset.py`, crear
un archivo nuevo desde sus fuentes originales:

```sh
python3 tools/fusion/rgb_preview.py --continuous \
  --candidate output/calibration/TOMA/time_offset_unverified.json \
  --session output/fusion/TOMA/session.json \
  --profile ID_DEL_PERFIL_DEL_MONTAJE \
  --output output/calibration/TOMA/rgb_preview.json

./startFusion.sh --without-gnss --rgb-preview \
  --rgb-preview-config output/calibration/TOMA/rgb_preview.json
```

La app actualizada selecciona el perfil indicado, activa el envío RGB y abre
**Mapa** mediante la orden privada de inicio; el supervisor espera su confirmación
antes de abrir el stream LiDAR. El archivo conserva los
indicadores de calibración no verificada, identifica el iPhone, fija la
transformación y guarda hashes de las fuentes. No se combina con
`--camera-alignment`.

Por defecto ahora se usa **sincronización continua**. El JSON anterior fija el
montaje y sus fuentes, pero su desfase y su fecha de caducidad no se reutilizan:
el motor espera movimiento compartido nuevo, compara las poses ARKit con el
IMU y vuelve a estimar desfase y deriva durante el recorrido. No hay corte fijo
a los 15 minutos. Primero deja inicializar SLAM quieto; después realiza giros
suaves, variados y con pausas durante unos 20–30 segundos. La app muestra
«RGB: esperando movimiento», «RGB sincronizado» o «RGB en pausa», junto con
los contadores. La calibración espacial y el color siguen siendo provisionales.

Si se pierde telemetría o la incertidumbre temporal supera el presupuesto,
se suspende la asociación de color nuevo, conservando los colores anteriores,
la geometría y las imágenes. El siguiente movimiento suficiente permite
reajustar el reloj. Una cola acotada intenta recuperar las imágenes y scans de
los primeros 45 segundos; no garantiza recuperar todos los puntos de ese intervalo.
Una nueva unión física entre iPhone y LiDAR sí exige recalibrar su posición.
El perfil incluido con el script usa exclusivamente sincronización continua.
Para reproducir el modo de reloj fijo se requiere `--rgb-fixed-sync` y un
`--rgb-preview-config` de una medición de movimiento dentro de sus 15 minutos de vigencia.

El archivo `lidar/rgb_archive.sqlite` guarda el RGB en disco sin el anterior
tope de 250.000 voxeles. Su límite es el espacio disponible. El visor mantiene
hasta 2.000.000 voxeles coloreados en memoria (`--rgb-display-voxels`, hasta
5.000.000); los descartes de visualización se cuentan, y no recortan el archivo.
Los voxeles eliminados del mapa por movimiento se eliminan también del RGB.
Al pulsar Ctrl+C, espera el cierre y la transferencia de los archivos; no cierres Terminal.
El supervisor vigila espacio en Mac/iPhone y reserva espacio para la finalización.
La Terminal distingue `SLAM INICIALIZANDO` (apoyar y mantener quieto) de
`SLAM activo` (ya se pueden hacer giros para sincronizar RGB), e informa los
puntos del mapa y los colores guardados. La cámara grabando por sí sola no
confirma que haya un mapa. Cuando haya cero puntos con RGB válido, el área del
mapa seguirá vacía y el estado del visor indicará si está esperando sincronía.

Si el MID-360 está apoyado pero presenta vibración, la inicialización comprueba
también dos segundos de medias estables en bloques de 100 ms. Mantiene controles
de gravedad, sesgo y picos de giro, continuidad temporal y límites de vibración;
un tramo con movimiento vuelve a dejar la inicialización en espera. Los datos
IMU originales siguen usándose para el seguimiento. El aviso «Movimiento brusco»
se calcula por separado con suavizado de 50 ms y persistencia de 20 ms, para no
confundir ruido entre muestras con movimiento. El iPhone ya retira el aviso tres
segundos después del último evento; esta corrección sólo requiere actualizar la
Mac y volver a iniciar la captura, no reinstalar ATLAS Viewer.

La base SQLite usa transacciones y WAL para preservar registros comprometidos;
no sustituye los archivos originales ni garantiza recuperación del SLAM entero
ante un corte de alimentación.

El archivo `lidar/modelo_rgb_provisional.ply` contiene únicamente puntos con RGB
válido, incluyendo negro. Si no hubo color válido, tiene cero vértices y estado
`no_colored_points`. Incluye campos `red`, `green`, `blue` y `has_color`.
El JSON indica conteos y procedencia. Sólo se colorea lo observado
por la cámara y alineado temporalmente; 400 m² de área no garantizan cobertura
RGB completa, precisión ni cierre de bucles. Son nubes para reconstrucción 3D,
no una malla. El SLAM sigue siendo el prototipo local anterior.
El visor geométrico de escritorio actual todavía ignora esos atributos RGB al
reabrir un PLY. La vista en vivo del iPhone sí usa los colores.

GNSS se registra como observaciones de control: no modifica el SLAM en vivo.
Con una calibración GNSS medida se puede solicitar un ajuste al terminar:

```sh
./startFusion.sh --georeference-config config/gnss_calibracion_medida.json
```

El archivo se valida antes de capturar. El ajuste posterior sólo acepta épocas
RTK FIX utilizables, correspondencia temporal medida, brazo de antena verificado
y una trayectoria suficiente; reserva posiciones para comprobar residuos.
Exporta una copia rígida en ENU y puntos especiales de control, conservando los
originales. No corrige la deriva interna del mapa. Un código de proceso 0 no basta:
el supervisor exige informe aceptado y los cuatro artefactos de salida.
Consultar el contrato, los límites y la plantilla deliberadamente incompleta en
[georreferenciación](GEOREFERENCE.md). Sin calibración no se inventan medidas ni se
presenta la nube como georreferenciada.

## Verificación sin sensores

```sh
python3 -m unittest discover -s tests/fusion -v
bash tests/ios/run_capture_control_tests.sh
```

Las pruebas del supervisor usan procesos Python temporales que reciben SIGINT;
las de CoreDevice simulan el transporte. Cubren cierre conjunto, fallos de inicio
y ejecución, Ctrl+C, preservación de procesos ajenos, estados antiguos, progreso
real de imágenes, carpeta/sesión incorrecta, copia incompleta y rechazo del ajuste
sin informe o artefactos. No sustituyen una prueba física de adquisición.
El protocolo privado de control se documenta en
[control de captura del iPhone](IPHONE_CAPTURE_CONTROL.md).

## Prueba física de recepción del 30 de octubre de 2026

La sesión `output/fusion/20261030-120445-8efpd8k6` se ejecutó con
`--without-gnss --seconds 15`, MID-360 e iPhone 14 Pro. Terminó con
`state: recorded`, salida LiDAR 0 y `camera.state: copied`: el script inició,
detuvo y recuperó la cámara sin intervención manual.

Se verificaron el cierre y CRC del registro LiDAR (3.721.152 puntos y 3.721
muestras IMU), los 84 JPEG y sus metadatos, y las 1.000 poses de cámara sin
pérdidas. El mapa terminó en seguimiento, con 177 poses aceptadas y 12.772
puntos exportados. El movimiento fue mínimo: esta prueba valida la adquisición
estacionaria, no un recorrido ni la calibración. RGB recibió 86 fotogramas en la
Mac, pero no coloreó puntos porque los relojes y el montaje siguen sin verificar.

Una primera prueba quedó parcial y se conserva en
`output/fusion/20261030-120006-39i8jdyq`. Permitió corregir el temporizador de
control de la cámara; sus imágenes se recuperaron tras detenerla manualmente.

### Saturación de procesamiento

La cola de entrada y el límite de bloques del mapa son límites distintos. El
motor mantiene el detector de pérdida de paquetes: nunca continúa una trayectoria
como válida tras `Input queue overflow`. A partir de un 25 % de ocupación de cola,
difiere el trabajo RGB opcional y las nuevas instantáneas de visualización; RGB
se reanuda al bajar al 12,5 %. Los paquetes crudos se siguen registrando.

Si se desborda la cola con un mapa estable y recuperación habilitada, el motor
descarta el atraso de procesamiento e intenta recuperar seguimiento usando datos
frescos. El registro RAW independiente conserva los paquetes recibidos. Si el
motor declara un fallo fatal, el supervisor detiene los sensores y la cámara,
cierra los archivos y muestra el motivo en la terminal y en `session.json`.
El visor conectado muestra el motivo si alcanza a recibir el estado final
y lo conserva durante los reintentos de conexión.
La sesión queda parcial. Si falla el grabador RAW también se informa del fallo,
y el archivo puede estar incompleto.

Tras una interrupción dentro de la misma sesión del sensor se conserva el sesgo
IMU ya medido. Se descarta sólo el historial de integración: hacen falta muestras
nuevas que cubran el siguiente barrido, pero no otra calibración estacionaria.
No se interpola el movimiento del hueco y la recuperación de posición sigue
requiriendo coincidencias geométricas verificadas. Un reinicio del reloj/sensor
sigue invalidando la sesión; no reutiliza esa calibración automáticamente.

Las consultas de vecindad reutilizan bloques dentro de cada consulta y la
cobertura del visor usa índices de celdas visibles, evitando recorrer espacios
vacíos repetidamente. Se conserva el orden de los puntos, la resolución y los
umbrales geométricos. Cada bloque reserva filas de ocho vóxeles a medida que se
observan. Los metadatos de bloques y las filas asignadas pueden ocupar hasta 4 GiB en el
mapa de 5 cm y 256 MiB en el mapa de correspondencias. Los índices admiten hasta
2.560.000 y 64.000 bloques respectivamente. Se aplica el primer límite que alcance el mapa.
Las muestras y la evidencia temporal
consumen memoria adicional. En `lidar/slam_session.txt` se guardan los bloques
y los bytes utilizados por cada mapa junto a sus límites. Al llegar al 90 % de
cualquiera de esos presupuestos, la terminal avisa para poder cerrar el tramo.

El límite de 300.000 celdas de evidencia temporal se aplica a candidatos y soporte
provisional, separado del mapa confirmado. La presión aplaza candidatos nuevos
después de limpiar los vencidos y mantiene el SLAM activo; no borra el mapa para
hacer espacio. Se cuenta en `temporal_capacity_deferred` en `logs/lidar.log`.
Si el siguiente barrido supera el presupuesto del mapa o se agota la capacidad
de la trayectoria, el capturador detiene la sesión y guarda el último mapa,
el RAW recibido y las imágenes. El supervisor muestra la causa del cierre.

### Recuperación automática del seguimiento

El capturador en vivo y `atlas_capture replay --slam` habilitan por defecto
la recuperación en el mismo mapa. Ambos admiten `--no-auto-recovery` para
reproducir la captura con los reintentos automáticos desactivados. Al integrar
la biblioteca directamente se elige con `automatic_recovery_enabled`.

Si una pose converge contra el mapa pero su error supera por poco el límite
para incorporar puntos, el motor puede contrastarla con hasta tres barridos
fiables de los últimos 350 ms. El segundo ajuste parte de la predicción de
movimiento y debe tener geometría observable, al menos 50 % de correspondencias
y un RMS dentro del límite de mapeo (4 cm por defecto). Para actualizar el
mapa, las dos estimaciones deben coincidir dentro de 3 cm y 0,012 rad.
Los contadores `registration_recent_scan_checks` y
`registration_recent_scan_agreements` del informe indican cuántos contrastes
se intentaron y cuántos dieron una pose aceptada.

Tras perder seguimiento, el motor congela la integración de puntos y color nuevo,
conserva el mapa aceptado y busca una coincidencia local con su geometría estable.
Si una alineación ordinaria agota las iteraciones, dispone de un reintento acotado
antes de declarar la pérdida, siempre que no haya atraso de procesamiento. No
se relajan sus controles de calidad. Si aun así no converge y sus indicadores
geométricos siguen dentro de los límites, descarta ese barrido y prueba uno nuevo
dentro del horizonte de predicción existente (como máximo 0,30 s desde la última
pose aceptada). Mientras tanto congela mapa, color y posición visible. Sólo un
barrido nuevo que supere todos los controles puede reanudar; el hueco queda
registrado en la trayectoria. Una falta de IMU, geometría degenerada u otro fallo
entra directamente en recuperación estricta, igual que un reintento agotado.
Durante la recuperación, el giro medido por
un IMU continuo guía la orientación de búsqueda; un hueco de IMU invalida esa guía.
La vía ordinaria exige al menos 50 % de correspondencias. Si un barrido converge
con un 40–50 % de solapamiento, ATLAS también puede verificar la parte visible
del mapa por separado. Divide los retornos en dos conjuntos de parches de 25 cm.
Cada conjunto debe aportar al menos 200 correspondencias en 16 regiones, cumplir
el 40 % de solapamiento y producir poses que concuerden a 2,5 cm y 0,015 rad.
Ambas vías exigen un error RMS de hasta 4 cm (o el límite configurado si es
menor), geometría observable, ausencia de alternativas ambiguas y tres poses
consistentes en barridos independientes. La búsqueda inicial se limita
a un metro de la última pose que superó la calidad necesaria para actualizar el
mapa, aunque después el seguimiento haya aceptado poses marginales. Si no basta, las referencias históricas
cercanas buscan alrededor de sus propias posiciones registradas, también dentro
de un metro, y se rechazan resultados históricos que discrepen entre sí. Esto
permite volver a la zona fiable anterior cuando se avanzó mientras el mapa
temporal estaba pausado. No reconstruye ni interpola el tramo perdido.
Esa posición fiable sólo se reutiliza dentro del mismo segmento y reloj, sin
ser futura, y a menos de 3 m en horizontal y 1 m en vertical de la última pose
aceptada; fuera de ese alcance se usa la última pose como origen local.
Toda alternativa histórica debe quedar además a menos de 3 m en horizontal y
1 m en vertical del origen de búsqueda. La altura recuperada tampoco puede
diferir más de 1 m de la última pose aceptada. Estos límites reducen la
ambigüedad entre plantas; no sustituyen una localización global.
Se consultan como máximo dos snapshots y cuatro referencias estructurales
cercanas. Si aumenta la cola de sensores, se aplaza el lote sin aceptar un
resultado cuya comprobación de ambigüedad haya quedado incompleta.
Si existen más referencias estructurales elegibles que ese presupuesto, el
banco histórico no puede autorizar la recuperación; la búsqueda primaria contra
el mapa estable sigue disponible.
La muestra inicial de 1.200 puntos propone hipótesis. Una solución convergida
con al menos 40 % de coincidencias y hasta `min(6 cm, 1,5 × límite final)` puede
pasar a la comprobación de 2.500 puntos. Durante la verificación de una vista
parcial, cada conjunto contrasta hasta 2.500 puntos con el mapa congelado.
Una hipótesis ya validada se confirma con barridos separados al
menos 250 ms; una búsqueda sin coincidencia sigue limitada a una vez por segundo.
Se mantienen las tres confirmaciones y los límites de consistencia de posición
y orientación, permitiendo movimiento lento durante esa comprobación.
La Terminal muestra **RECUPERANDO SEGUIMIENTO**; el visor actualizado muestra
**Recuperando seguimiento**. Vuelve despacio cerca de la última posición aceptada,
orienta el conjunto hacia la zona ya escaneada y mantenlo quieto. Reanuda sólo
después de varias lecturas consistentes. Los datos originales y la cámara siguen
grabando mientras los capturadores estén funcionando.

La búsqueda es local y acotada, no un cierre de bucles ni una relocalización desde
cualquier lugar. Si falta geometría distintiva, estás demasiado lejos o no llegan
datos LiDAR/IMU válidos, conserva el mapa y sigue esperando. Cambios de reloj o
sensor y errores de almacenamiento no se ocultan como recuperación.

### Vista superior y línea del recorrido

ATLAS Viewer actualizado sigue por defecto la última posición SLAM válida desde
arriba. Mantiene el zoom y muestra una línea cian con un marcador de posición.
Arrastrar con **un dedo** gira e inclina la vista sin perder el seguimiento;
pellizcar cambia el zoom y también mantiene el seguimiento. Arrastrar con **tres
dedos** desplaza el mapa para explorarlo y pausa el seguimiento. **Seguir** vuelve
a centrar la vista desde arriba, conservando el zoom. Los ángulos elegidos no se
reinician al caminar. El techo permanece oculto por defecto sólo en la visualización.

La vista se queda en la última posición válida durante una pérdida. La línea se
corta ante pérdidas, cambios de segmento, desconexiones o pausas del flujo; no
une posiciones mediante movimiento supuesto. El visor conserva hasta 10.000
posiciones de visualización con separación mínima de 5 cm. La trayectoria completa
de poses aceptadas sigue guardándose en la Mac en `lidar/trayectoria.csv`.
Esta función necesita la app y el capturador actualizados; sigue funcionando por
Wi-Fi o Internet compartido sin USB.

`trayectoria.csv` contiene únicamente poses aceptadas. La columna `segment_id`
cambia tras cada recuperación; no se interpolan poses durante el hueco. El ajuste
GNSS respeta esos segmentos. `slam_session.txt` registra intentos y recuperaciones,
y `session.json` advierte de las interrupciones. Recuperar el seguimiento permite
continuar el mapa; no reconstruye automáticamente las zonas recorridas mientras
se había perdido.
