# ATLAS Viewer for iPhone

Native SwiftUI + Metal viewer for point clouds processed by ATLAS on the Mac.
The app discovers the Mac with Bonjour (`_atlas._tcp`) and also supports a
manual IPv4 address. The binary TCP stream uses port `47777`.

The paired Apple Watch can display the current reference instruction and give
haptic feedback for a saved reference or lost tracking.
[Using ATLAS Watch](../../../docs/STRUCTURAL_REFERENCE_GUIDE_IOS.md#atlas-watch)

The app opens directly on the map. Use **Ajustes** for the connection,
calibration and camera controls. With `./startFusion.sh` running on the Mac,
check point coverage as you walk. The Mac associates visible LiDAR returns
with synchronized camera pixels. When available, the
[YOLO guide](../../../docs/GUIA_YOLO.md) uses these observations
to flag missing views and filter returns associated with people. The Mac
saves the LAZ point cloud for reconstruction in Hephaestus.

For sensor-frame LiDAR on a physical iPhone, enabling the camera in Settings
starts ARKit and offers provisional camera RGB or a calibration overlay using the selected rigid
LiDAR-to-camera profile. SLAM maps use an orbital view on both iPhone and
Simulator. LiDAR-only maps show reflectivity. RGB maps rely on a fixed,
calibrated camera mount and time alignment.

## Test without a MID-360

From the repository root:

```sh
cmake --preset mac-debug -DATLAS_ENABLE_UI_STREAM=ON
cmake --build --preset mac-debug
./build/mac-debug/apps/atlas_ui_demo
```

Then open `ATLASViewer.xcodeproj` in Xcode, select your development team and
your connected iPhone, and press Run. Accept the local-network permission. The
app should discover the demo automatically. The camera starts disabled, so the
animated sphere can be inspected in the orbital view on a physical iPhone.

If Bonjour discovery does not find the Mac, enter the Mac's Wi-Fi IPv4 address
in the app and tap **Conectar**. Both devices must be on the same local network,
and macOS must allow incoming connections for the executable.
USB lets Xcode install and launch the app; it does not create a tunnel for this
TCP stream. The viewer still needs the Mac's reachable network address.

## Use the MID-360

```sh
cmake --preset mac-debug \
  -DATLAS_ENABLE_LIVOX=ON \
  -DATLAS_ENABLE_UI_STREAM=ON
cmake --build --preset mac-debug
./build/mac-debug/apps/atlas_livox_probe config/livox/mid360.json
```

The MID-360 may remain connected to the Mac over Ethernet while the iPhone and
Mac communicate over Wi-Fi. This command publishes filtered points in the
sensor frame and retains the camera modes described below.

## View the local SLAM map

Use an optimized build for live SLAM:

```sh
cmake --preset mac-release -DATLAS_ENABLE_LIVOX=ON -DATLAS_ENABLE_UI_STREAM=ON
cmake --build --preset mac-release
./build/mac-release/apps/atlas_livox_probe config/livox/mid360.json --slam
```

Keep the sensor still during initialization, then move it slowly while retaining
overlap with observed surfaces. Rebuild the iPhone app from this project so it
recognizes world-frame snapshots. The heading changes to **ATLAS · Mapa SLAM**;
the point count and advancing `frame` counter confirm reception. Check the
visible geometry to verify rendering: **Conectado a ATLAS** alone confirms TCP.
The separate SLAM indicator reports **Inicializando**, **Seguimiento activo**
or **Seguimiento perdido**. A lost state leaves the last valid map visible;
the frame counter may still advance as that snapshot is retransmitted. Expand
**Detalle del seguimiento** for the estimator's reason and accepted/rejected
scan counts. A temporary rejection can recover; consult the specific reason
before restarting. Older servers without telemetry show **Estado no disponible**.

Each snapshot replaces the displayed map, with up to 50,000 sampled points
every 250 ms. The full saved map is unaffected by this display limit. Camera
overlay controls are disabled for world coordinates; camera recording remains
independent. The command above produces a local metric map with reflectivity. See the
[SLAM prototype guide](../../../docs/SLAM_PROTOTYPE.md) for recording, replay,
exports and current tracking limitations.

### Live surfaces and reference axes

During LiDAR capture, **Capas del mapa** lets you switch between **Nube**,
**Estructuras** and **Mixto**. The Mac estimates planes from the measured
points to help check coverage. The preview uses a distinct color per surface.
Use **Ejes de cada superficie** to see local X/Y/Z axes in red/green/blue.
IDs and axes are recomputed for each snapshot. Switch to **Nube** or
**Mixto** to inspect curves and details outside the planes.

An empty map, tracking loss or reconnect clears the geometry. A completed old
calculation cannot restore a cleared snapshot. After three seconds without a new
geometry update the meshes disappear; repeating a frozen map timestamp does not
refresh them. Queues retain only the latest pending map and geometry message.

To test from saved measurements without starting the Livox SDK:

```sh
./build/mac-release/apps/atlas_geometry_preview \
  --input output/SESSION/mediciones.ply
```

Connect the app to the Mac as usual. The preview simulates advancing capture
timestamps; `--exercise-clears` adds empty/lost/recovery transitions. It leaves
the original file untouched. See the [preview guide](../../geometry_preview/README.md)
for details on GNSS control points and tests.

## Controls

- Drag to orbit and pinch to zoom in SLAM mode or when the camera view is off.
- **Demo** returns to the local sample cloud.
- In the orbital view, points can carry reflectivity or camera RGB. Sensor-frame Livox
  quality tags can mark suspect points in orange or red. Meaningful camera RGB
  alignment needs a suitable fixed mounting and calibration verification.
- The device menu selects a preliminary MID360-to-camera calibration profile.
  A physical iPhone automatically selects its known hardware identifier and the
  choice is persisted. Profiles live in
  `ATLASViewer/Resources/iphone-mid360-calibrations.json`.

## Camera calibration profiles

These profiles apply to sensor-frame camera modes, not the orbital SLAM map.
The included iPhone profiles are initial mounting estimates, not final optical
calibrations. `iphone14pro-mid360-v0` uses the supplied bracket measurements:
the MID360 body spans approximately 65–115 mm from the top of the phone. Every
profile remains marked `verified: false` until an RGB/LiDAR overlay is adjusted
against real edges and planes. ARKit supplies camera intrinsics at runtime;
these files describe only the rigid LiDAR-to-camera extrinsic transform.

The transform maps Livox coordinates into ARKit's native camera coordinates.
The current mount convention places the MID360 optical hemisphere (`+Z`) toward
the top of the iPhone, its connector toward the screen, and Livox `+X` toward
the rear-camera viewing direction. The GPU frustum test keeps only points in
front of the camera and inside the current ARKit image bounds.
The calibration overlay uses the latest camera frame. For persistent RGB maps,
`./startFusion.sh` streams camera images to the Mac during the scan. At shutdown,
the Mac sends a compact PLY with observed colors to the iPhone. Open it under
**Mapa → Ajustes → Abrir mapa RGB guardado**.

## Record camera keyframes

For a manual recording, tap **Grabar fotos y poses**, then **Detener grabación**. Native
JPEG keyframes (up to 5 fps, one image in flight), ARKit timestamps/intrinsics/
local poses, tracking status and the selected calibration profile are saved under
Files → On My iPhone → ATLAS Viewer → ATLASCaptures. Lens/profile changes are
disabled during capture. Pausing/restarting ARKit ends the capture session.

By default, `./startFusion.sh` keeps the original images and pose log. The
supervisor copies them to the Mac after recording. Use `--stream-only` to
skip the originals. A complete camera recording has `complete.json`. See
[capture and synchronization](../../../docs/CAPTURE_AND_SYNCHRONIZATION.md).

## Stream format (version 1)

Each TCP message starts with a 32-byte little-endian header. Point-cloud
messages are followed by 16 bytes per point: `Float32 x/y/z`, reflectivity,
Livox tag, and two reserved bytes. For point-cloud messages, header flag bit 0
marks a complete snapshot in the fixed SLAM frame. The receiver replaces the
previous map, including when an empty snapshot clears it. The Mac also replaces
pending world snapshots instead of concatenating them. Sensor-frame streams
filter invalid or distant points; world snapshots filter invalid coordinates
without applying a distance cutoff around the initial origin. Both modes bound
the pending queue and the number of displayed points.

SLAM telemetry uses the previously reserved `SensorStatus` type `2`, with
header flags `1` identifying the SLAM subtype. Its versioned payload carries
tracking state, fatal-error flag, accepted/rejected scan counts and bounded
UTF-8 diagnostic text. Earlier viewers recognize and ignore type `2`, so
telemetry does not interrupt their point stream. It is independent of sensor
warning banners and is sent alongside map snapshots, including the final state.

Sensor-warning messages use type `3` and carry a 12-byte payload: warning code,
severity, measured value, and threshold. The viewer currently presents these
as a temporary banner. Abrupt IMU acceleration/rotation warnings are available
immediately. The protocol supports the `2.5 m/s` warning, but the current SLAM
engine does not yet feed its velocity estimate into that warning path.

Geometry uses `SensorStatus` type `2`, subtype/header flags `2`; older viewers
ignore this subtype without disrupting their point stream. The header count is
the surface count, and timestamp identifies the source SLAM map. Payload v1 is:

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0 | uint16 | Geometry version, 1 |
| 2 | uint16 | Bit 0 complete replacement (required), bit 1 budget-limited |
| 4, 8, 12 | uint32 × 3 | Surface, vertex and index counts |
| 16 | uint64 | Source revision, increasing for replacements and clears |
| 24 | uint32 | Input point count |
| 28 | float32 | Extraction time in milliseconds |

Next are 84-byte surface records: ID, kind (1 horizontal, 2 vertical, 3 inclined,
4 reserved freeform), origin XYZ, 9 basis floats in column order, area, fit RMS,
support count, first vertex, vertex count, first index, index count. Then come all
packed XYZ Float32 vertices **in map coordinates** and UInt32 indices **local to
each surface's vertex range**. All values are little-endian. Maximum counts are
32 surfaces / 30,000 vertices / 90,000 indices; the decoder validates payload
lengths, finite values, right-handed orthonormal frames and triangle indices
before replacing the model. Zero surfaces/vertices/indices is a valid clear.

## ONE X2 desde el iPhone o el iPad Air

En **Mapa → ONE X2 → Buscar ONE X2**, concede permiso de Bluetooth y selecciona la cámara por su nombre. Mantén el iPhone o el iPad en la red Wi-Fi de ATLAS. Para el levantamiento selecciona video 360° estándar en la cámara, inserta una microSD y pulsa **Iniciar grabación** en ATLAS Viewer. Espera a que aparezca **Grabando** antes de caminar. Puedes volver al mapa durante la toma. Al terminar, entra de nuevo en **ONE X2** y pulsa **Detener grabación**. El visor comprueba el estado consultando la cámara. Si pierdes la conexión, revisa su pantalla antes de repetir el comando.

En una compilación sin el SDK puedes buscar la cámara y hacer el mismo recorrido iniciando y deteniendo el video con su botón físico. La grabación de la microSD y el levantamiento LiDAR son independientes. Conserva los videos originales con la carpeta del levantamiento para su asociación posterior. Esta primera integración controla video por Bluetooth y deja la calibración para otra etapa.

### Habilitar el control en una compilación de dispositivo

La búsqueda usa CoreBluetooth. Para habilitar los comandos se necesita el módulo Bluetooth de la distribución oficial del SDK iOS de Insta360 (API 1.11.x), que se obtiene en el [portal de Insta360](https://www.insta360.com/sdk/apply). Desde esta carpeta, con el paquete descomprimido:

```sh
sh scripts/install-insta360.sh "/ruta/Frameworks/INSCameraServiceSDK.xcframework/ios-arm64/INSCameraServiceSDK.framework"
```

Abre ATLASViewer.xcodeproj y ejecuta ATLASViewer en un iPhone o iPad físico (iOS o iPadOS 17 o posterior). El proyecto enlaza, incorpora y firma el framework en las compilaciones de dispositivo. El paquete del fabricante queda en Vendor/Insta360, excluido de Git. El simulador permite comprobar la interfaz.
