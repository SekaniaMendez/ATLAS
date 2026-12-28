#!/bin/bash
# Reconstruct a saved camera/LiDAR survey in a new directory.
set -euo pipefail
ATLAS_ROUTE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" >/dev/null && pwd -P)"
exec python3 "$ATLAS_ROUTE_ROOT/tools/fusion/create_photo_route.py" "$@"
