#!/bin/bash
# Native strict-wire and ordering tests. Optional argument: a full C++ ATLS frame.
set -euo pipefail
ATLAS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." >/dev/null && pwd -P)"
ATLAS_TEST_BUILD="$ATLAS_ROOT/build/iphone-reference-tests"
mkdir -p -- "$ATLAS_TEST_BUILD"
xcrun swiftc -swift-version 5 \
  -module-cache-path "$ATLAS_TEST_BUILD/module-cache" \
  "$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASWatchShared/WatchGuideSnapshot.swift" \
  "$ATLAS_ROOT/tests/ios/WatchGuideTests.swift" \
  -o "$ATLAS_TEST_BUILD/watch-guide-tests"
"$ATLAS_TEST_BUILD/watch-guide-tests"
xcrun swiftc -swift-version 5 \
  -module-cache-path "$ATLAS_TEST_BUILD/module-cache" \
  "$ATLAS_ROOT/apps/ios/ATLASViewer/ATLASViewer/Networking/AtlasWireProtocol.swift" \
  "$ATLAS_ROOT/tests/ios/StructuralReferenceProtocolTests.swift" \
  -o "$ATLAS_TEST_BUILD/reference-tests"
exec "$ATLAS_TEST_BUILD/reference-tests" "$@"
