#!/bin/sh
set -eu
name=INSCameraServiceSDK.framework
destination="${TARGET_BUILD_DIR:?}/${FRAMEWORKS_FOLDER_PATH:?}/$name"
if [ "${ATLAS_INSTA360_ENABLED:-}" != YES ]; then
    if [ -d "$destination" ]; then rm -rf "$destination"; fi
    exit 0
fi
mkdir -p "$(dirname "$destination")"
rsync -a --delete --exclude Headers --exclude PrivateHeaders --exclude Modules "$SRCROOT/Vendor/Insta360/$name/" "$destination/"
if [ "${CODE_SIGNING_ALLOWED:-}" != NO ] && [ -n "${EXPANDED_CODE_SIGN_IDENTITY:-}" ]; then
    /usr/bin/codesign --force --sign "$EXPANDED_CODE_SIGN_IDENTITY" --preserve-metadata=identifier,entitlements "$destination"
fi
