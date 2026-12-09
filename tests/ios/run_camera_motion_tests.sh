#!/bin/bash
set -euo pipefail
ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." >/dev/null && pwd -P)"
ATLAS_TEST_BUILD="$ATLAS_ROOT/build/camera-motion-tests"
mkdir -p -- "$ATLAS_TEST_BUILD"
xcrun swiftc -swift-version 5 -module-cache-path "$ATLAS_TEST_BUILD/module-cache" \
  "$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASViewer/Camera/CameraFusionEncoder.swift" \
  "$ATLAS_ROOT/tests/ios/CameraMotionHistoryTests.swift" \
  -o "$ATLAS_TEST_BUILD/camera-motion-tests"
exec "$ATLAS_TEST_BUILD/camera-motion-tests"
