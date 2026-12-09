#!/bin/sh
# Install the pinned survey detector and model weights under the ATLAS build tree.
set -eu
root=$(cd "$(dirname "$0")/../.." && pwd)
src="$root/build/yolo-src"
assets="$root/build/yolo-assets"
envdir="$root/build/yolo-venv"
mkdir -p "$assets" "$root/build/yolo-config"

if [ ! -d "$src" ]; then
    git clone --depth 1 --branch v8.3.240 https://github.com/ultralytics/ultralytics.git "$src"
fi
if [ "$(git -C "$src" rev-parse HEAD)" != "914e7e3b7cbfadfa287e3bc00f0b31b0c546a3d1" ]; then
    echo "build/yolo-src no contiene la versión fijada v8.3.240." >&2
    exit 1
fi
if [ ! -x "$envdir/bin/python" ]; then
    python3.11 -m venv "$envdir"
fi
"$envdir/bin/python" -m pip install --disable-pip-version-check "$src" \
    "git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40" \
    "torch==2.9.1" "torchvision==0.24.1"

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
