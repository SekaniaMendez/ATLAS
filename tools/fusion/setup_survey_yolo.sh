#!/bin/sh
# Verify the active Python detector and stage checked model weights for field use.
set -eu
ATLAS_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
assets="$ATLAS_ROOT/build/yolo-assets"
mkdir -p "$assets" "$ATLAS_ROOT/build/yolo-config"

. "$ATLAS_ROOT/scripts/capturePython.sh"
"$ATLAS_CAPTURE_PYTHON" -c 'import clip, cv2, torch, ultralytics; assert ultralytics.__version__ == "8.3.240", ultralytics.__version__'

tmp=$(mktemp -d "$assets/.descarga.XXXXXXXX")
trap 'rmdir "$tmp" 2>/dev/null || true' EXIT
fetch() {
    file="$1"
    digest="$2"
    target="$assets/$file"
    if [ ! -e "$target" ]; then
        curl --fail --location --retry 2 --output "$tmp/$file" "https://github.com/ultralytics/assets/releases/download/v8.3.0/$file"
        (cd "$tmp" && echo "$digest  $file" | shasum -a 256 -c -)
        mv -n "$tmp/$file" "$target"
    fi
    (cd "$assets" && echo "$digest  $file" | shasum -a 256 -c -)
}
fetch yoloe-11s-seg.pt 8e439445c87338b79d9ce21dec109f4621e26df67e94d26ea1a98c1e64dce3e3
fetch mobileclip_blt.ts a67804d1b0f07b8b9a20c1761ec0847f34660f5fa338ec70e8f3fce68ed95e54
