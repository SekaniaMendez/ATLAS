#!/bin/bash
# One owner for GNSS, raw LiDAR/IMU, SLAM and the iPhone camera capture.
set -euo pipefail
ATLAS_FUSION_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
if [[ "${OSTYPE:-}" == darwin* && -d /Applications/Amphetamine.app ]]; then
    set -- --tapa-cerrada "$@"
fi
source "$ATLAS_FUSION_ROOT/scripts/capturePython.sh"
exec "$ATLAS_CAPTURE_PYTHON" "$ATLAS_FUSION_ROOT/tools/fusion/run_session.py" --iphone-rgb "$@"
