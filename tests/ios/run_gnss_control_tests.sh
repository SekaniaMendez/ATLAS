#!/bin/bash
set -euo pipefail
ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." >/dev/null && pwd -P)"
ATLAS_TEST_BUILD="$ATLAS_ROOT/build/iphone-gnss-tests"
mkdir -p -- "$ATLAS_TEST_BUILD"
xcrun swiftc -swift-version 5 -module-cache-path "$ATLAS_TEST_BUILD/module-cache" \
  "$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASViewer/Networking/AtlasWireProtocol.swift" \
  "$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASViewer/Models/LiveGeometryModel.swift" \
  "$ATLAS_ROOT/tests/ios/GnssControlProtocolTests.swift" -o "$ATLAS_TEST_BUILD/gnss-tests"
exec "$ATLAS_TEST_BUILD/gnss-tests" "$@"
