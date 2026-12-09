#!/bin/bash
# One owner for GNSS, raw LiDAR/IMU, SLAM and the iPhone camera capture.
set -euo pipefail
ATLAS_FUSION_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
if [[ "${OSTYPE:-}" == darwin* && -d /Applications/Amphetamine.app ]]; then
    set -- --tapa-cerrada "$@"
fi
exec python3 "$ATLAS_FUSION_ROOT/tools/fusion/run_session.py" --iphone-rgb "$@"
