#!/bin/bash
# Capture MID-360 data and publish a portable session on shutdown.
set -euo pipefail

usage() {
  cat <<'HELP'
Uso: ./startAtlas.sh [--keep-source] [--lidar-wifi-bridge] [--no-live-loop-closure] [--check | --help]

Sin opciones: comprueba la red local e inicia el SLAM del MID-360.
Al pulsar Ctrl+C publica la nube en ~/Dev/PC_DATA/<sesión>-<id>.laz y conserva el RAW
LiDAR/IMU, PLY, trayectoria y atlas-session.json en output/fecha-hora-XXXXXX/.
Espera a que el sensor termine de escribir.
Por defecto, el SLAM corrige la pose al verificar una revisita a una referencia estructural guardada.
Mantén el equipo quieto hasta ver state=tracking.

  --keep-source  Guarda además el mapa de voxels para inspección posterior.
  --lidar-wifi-bridge    Recibe el MID-360 por el puente Ethernet a Wi-Fi de la Raspberry Pi.
  --no-live-loop-closure  Desactiva las correcciones por revisita y mantiene la guía de referencias.
  --live-loop-closure     Activa las correcciones por revisita (predeterminado).
  --check        Comprueba entorno, configuración, IP y puertos sin iniciar una sesión.
  --help         Muestra esta ayuda.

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
cd -- "$ATLAS_ROOT"

if [[ ! -x "$ATLAS_PROBE" ]]; then
  printf 'Falta el ejecutable Release: %s\nCompílalo desde la carpeta del proyecto:\n' "$ATLAS_PROBE" >&2
  printf '%s\n' '  cmake --preset mac-release -DATLAS_ENABLE_LIVOX=ON -DATLAS_ENABLE_UI_STREAM=ON' \
    '  cmake --build --preset mac-release' >&2
  exit 1
fi
source "$ATLAS_ROOT/scripts/capturePython.sh"
# Share the Ethernet/link/route/ping/port checks with startFusion.sh.
"$ATLAS_CAPTURE_PYTHON" - "$ATLAS_CONFIG" "$ATLAS_PROBE" "$ATLAS_LIDAR_WIFI_BRIDGE" <<'PY'
from pathlib import Path
import sys
sys.path.insert(0, "tools/fusion")
from preflight import check_local_network, check_probe_options
from laz_export import check_laz_dependencies

wifi_bridge = sys.argv[3] == "true"
try:
    check_laz_dependencies()
    check_probe_options(Path(sys.argv[2]), Path.cwd())
    network = check_local_network(Path(sys.argv[1]), wifi_bridge=wifi_bridge)
except RuntimeError as error:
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
# final files and publishes the session manifest.
if "$ATLAS_KEEP_SOURCE"; then
  exec "$ATLAS_CAPTURE_PYTHON" "$ATLAS_ROOT/tools/capture/run_session.py" --root "$ATLAS_ROOT" --keep-source "$ATLAS_LOOP_OPTION"
fi
exec "$ATLAS_CAPTURE_PYTHON" "$ATLAS_ROOT/tools/capture/run_session.py" --root "$ATLAS_ROOT" "$ATLAS_LOOP_OPTION"
