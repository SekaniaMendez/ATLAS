#!/bin/bash
# Derive compact editable CAD contours from an existing SLAM snapshot.
set -euo pipefail
ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf '%s\n' 'Uso: ./createCAD.sh archivo.ply [directorio_nuevo]' \
    'Exporta DXF R12: superficies 3D, contornos y proyección 2D, sin nube de puntos.' \
    'Metros locales del SLAM. Conserva el original; no inventa zonas sin medir.'
  exit 0
fi
if [[ $# -lt 1 || $# -gt 2 ]]; then
  printf 'Uso: ./createCAD.sh archivo.ply [directorio_nuevo]\n' >&2
  exit 2
fi
ATLAS_PYTHON="$ATLAS_ROOT/build/structure-venv/bin/python"
if [[ ! -x "$ATLAS_PYTHON" ]]; then
  printf 'Prepara las dependencias con: %s/scripts/setupGeometry.sh\n' "$ATLAS_ROOT" >&2
  exit 1
fi
ATLAS_DESTINATION="${2:-$(dirname -- "$1")/cad-$(date +%Y%m%d-%H%M%S)}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
exec "$ATLAS_PYTHON" "$ATLAS_ROOT/tools/structure/export_cad_compatible.py" \
  --input "$1" --output "$ATLAS_DESTINATION"
