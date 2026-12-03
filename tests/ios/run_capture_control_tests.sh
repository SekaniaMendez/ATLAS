#!/bin/bash
set -euo pipefail
ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." >/dev/null && pwd -P)"
ATLAS_TEST_BUILD="$ATLAS_ROOT/build/iphone-capture-control-tests"
ATLAS_APP="$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASViewer"
mkdir -p -- "$ATLAS_TEST_BUILD"
xcrun swiftc -swift-version 5 -module-cache-path "$ATLAS_TEST_BUILD/module-cache" \
  "$ATLAS_APP/Networking/ConnectionEndpoint.swift" \
  "$ATLAS_APP/Networking/CaptureControlCommand.swift" \
  "$ATLAS_APP/Camera/CameraCaptureControl.swift" \
  "$ATLAS_ROOT/tests/ios/CaptureControlTests.swift" \
  -o "$ATLAS_TEST_BUILD/capture-control-tests"
exec "$ATLAS_TEST_BUILD/capture-control-tests"
