#!/bin/bash
# Start a SLAM session; Ctrl+C closes capture and exports compact geometry.
set -euo pipefail

usage() {
  cat <<'HELP'
Uso: ./startAtlas.sh [--keep-source] [--lidar-wifi-bridge] [--no-live-loop-closure] [--check | --help]

Sin opciones: comprueba la red local e inicia el SLAM del MID-360.
Al pulsar Ctrl+C crea geometría GLB, marcos JSON y un visor HTML en output/fecha-hora-XXXXXX/.
El PLY intermedio se elimina solo tras validar el modelo y si la captura terminó sin errores.
Si algo falla, conserva las mediciones para recuperar la sesión.
El RAW LiDAR/IMU siempre se conserva para refinamiento posterior.
Por defecto, el SLAM corrige la pose al verificar una revisita a una referencia estructural guardada.
Mantén el equipo quieto hasta ver state=tracking. Espera a que termine la reconstrucción.

  --keep-source  Conserva también el PLY y el archivo de voxels (necesario para etiquetar).
  --lidar-wifi-bridge    Recibe el MID-360 por el puente Ethernet a Wi-Fi de la Raspberry Pi.
  --no-live-loop-closure  Desactiva las correcciones por revisita y mantiene la guía de referencias.
  --live-loop-closure     Activa las correcciones por revisita (predeterminado).
  --check        Comprueba entorno, configuración, IP y puertos sin iniciar una sesión.
  --help         Muestra esta ayuda.

Preparar el entorno de geometría: ./scripts/setupGeometry.sh
HELP
}

ATLAS_CHECK_ONLY=false
ATLAS_KEEP_SOURCE=false
ATLAS_LIDAR_WIFI_BRIDGE=false
ATLAS_LOOP_OPTION=--live-loop-closure
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) ATLAS_CHECK_ONLY=true ;;
    --keep-source) ATLAS_KEEP_SOURCE=true ;;
    --lidar-wifi-bridge) ATLAS_LIDAR_WIFI_BRIDGE=true ;;
    --live-loop-closure|--no-live-loop-closure) ATLAS_LOOP_OPTION="$1" ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done

ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
ATLAS_PROBE="$ATLAS_ROOT/build/mac-release/apps/atlas_livox_probe"
ATLAS_CONFIG="$ATLAS_ROOT/config/livox/mid360.json"
ATLAS_GEOMETRY_PYTHON="$ATLAS_ROOT/build/structure-venv/bin/python"
cd -- "$ATLAS_ROOT"

if [[ ! -x "$ATLAS_PROBE" ]]; then
  printf 'Falta el ejecutable Release: %s\nCompílalo desde la carpeta del proyecto:\n' "$ATLAS_PROBE" >&2
  printf '%s\n' '  cmake --preset mac-release -DATLAS_ENABLE_LIVOX=ON -DATLAS_ENABLE_UI_STREAM=ON' \
    '  cmake --build --preset mac-release' >&2
  exit 1
fi
if ! command -v python3 >/dev/null 2>&1; then
  printf 'Se necesita python3 para comprobar la configuración de red.\n' >&2
  exit 1
fi
if [[ ! -x "$ATLAS_GEOMETRY_PYTHON" ]] || \
    ! "$ATLAS_GEOMETRY_PYTHON" -c 'import open3d, numpy, scipy, shapely' >/dev/null 2>&1; then
  printf '%s\n' 'Falta el entorno de geometría. Prepáralo antes de capturar:' \
    "  $ATLAS_ROOT/scripts/setupGeometry.sh" >&2
  exit 1
fi
if [[ ! -f "$ATLAS_ROOT/tools/structure/analyze.py" || ! -f "$ATLAS_ROOT/tools/structure/run_session.py" ]]; then
  printf 'Faltan los programas de reconstrucción en tools/structure/.\n' >&2
  exit 1
fi
# Share the Ethernet/link/route/ping/port checks with startFusion.sh.
python3 - "$ATLAS_CONFIG" "$ATLAS_PROBE" "$ATLAS_LIDAR_WIFI_BRIDGE" <<'PY'
from pathlib import Path
import sys
sys.path.insert(0, "tools/fusion")
from preflight import check_local_network, check_probe_options, PreflightError

wifi_bridge = sys.argv[3] == "true"
try:
    check_probe_options(Path(sys.argv[2]), Path.cwd())
    network = check_local_network(Path(sys.argv[1]), wifi_bridge=wifi_bridge)
except PreflightError as error:
    print(f"ATLAS: {error}", file=sys.stderr)
    sys.exit(1)
host_ip = network["host_ip"]
link = network["wifi_bridge" if wifi_bridge else "ethernet"]
transport = "Puente Wi-Fi" if wifi_bridge else "Ethernet"
print(f"{transport} verificado: {link['service']} ({link['interface']}) · "
      f"{host_ip} → MID-360 {link['lidar_ip']} responde · puertos libres")

# Wi-Fi, phone tethering and USB can use different interfaces and addresses.
print("iPhone/iPad: usa Bonjour o la IP de la Mac en la red que comparten:")
for item in network["viewer_addresses"]:
    purpose = " (enlace del MID-360)" if item["address"] == host_ip else ""
    print(f"  {item['interface']}: {item['address']}{purpose}")
print("En ATLASViewer: Mapa > Ajustes > IP de la Mac. En hotspot usa la IP de la Mac, no la del teléfono.")

PY

if "$ATLAS_CHECK_ONLY"; then
  printf 'Comprobaciones locales correctas. No se inició ninguna captura.\n'
  exit 0
fi

# The supervisor forwards Ctrl+C to the probe's own process group, waits for its
# export, then starts geometry reconstruction. It never captures during --check.
if "$ATLAS_KEEP_SOURCE"; then
  exec python3 "$ATLAS_ROOT/tools/structure/run_session.py" --root "$ATLAS_ROOT" --keep-source "$ATLAS_LOOP_OPTION"
fi
exec python3 "$ATLAS_ROOT/tools/structure/run_session.py" --root "$ATLAS_ROOT" "$ATLAS_LOOP_OPTION"
