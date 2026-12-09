#!/bin/bash
# Offline only: never starts hardware or overwrites a capture.
set -euo pipefail
ATLAS_REFINE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
ATLAS_REFINE_PYTHON="$ATLAS_REFINE_ROOT/build/structure-venv/bin/python"
if [[ ! -x "$ATLAS_REFINE_PYTHON" ]]; then
  printf '%s\n' 'Prepara el entorno con ./scripts/setupGeometry.sh' >&2
  exit 1
fi
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export PYTHONPATH="$ATLAS_REFINE_ROOT${PYTHONPATH:+:$PYTHONPATH}"
exec "$ATLAS_REFINE_PYTHON" -m tools.refinement.pipeline "$@"
