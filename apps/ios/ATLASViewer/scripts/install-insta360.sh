#!/bin/sh
set -eu
framework=${1:?Indica la ruta al INSCameraServiceSDK.framework de ios-arm64}
name=INSCameraServiceSDK
if [ "$(basename "$framework")" != "$name.framework" ] || [ ! -f "$framework/Modules/module.modulemap" ] ||
   [ ! -f "$framework/Info.plist" ] ||
   ! xcrun vtool -show-build "$framework/$name" | grep -Eq 'platform +IOS$'; then
    echo "Se requiere el framework dinámico de iOS para dispositivo del SDK Bluetooth." >&2
    exit 1
fi
vendor="$(dirname "$0")/../Vendor/Insta360"
mkdir -p "$vendor"
if [ -e "$vendor/$name.framework" ]; then
    echo "Ya existe una instalación en $vendor. Muévela antes de reemplazarla." >&2
    exit 1
fi
stage=$(mktemp -d "$vendor/install.XXXXXX")
trap 'rm -rf "$stage"' EXIT
ditto "$framework" "$stage/$name.framework"
mv "$stage/$name.framework" "$vendor/"
cat > "$stage/Device.xcconfig" <<'CONFIG'
ATLAS_INSTA360_ENABLED[sdk=iphoneos*] = YES
FRAMEWORK_SEARCH_PATHS[sdk=iphoneos*] = $(inherited) "$(SRCROOT)/Vendor/Insta360"
OTHER_LDFLAGS[sdk=iphoneos*] = $(inherited) -framework INSCameraServiceSDK
OTHER_SWIFT_FLAGS[sdk=iphoneos*] = $(inherited) -Xcc -DTO_B_SDK=1
SWIFT_ACTIVE_COMPILATION_CONDITIONS[sdk=iphoneos*] = $(inherited) ATLAS_INSTA360_SDK
CONFIG
mv "$stage/Device.xcconfig" "$vendor/"
echo "Control de la ONE X2 habilitado para la próxima compilación en dispositivo."
