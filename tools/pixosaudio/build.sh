#!/bin/bash
# Build PixOSAudio.driver (arm64 iOS AudioServerPlugIn) into tools/pixosaudio/out/PixOSAudio.driver (gitignored), signed ad hoc.
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/sdk/MacOSX14.0.sdk}
rm -rf out && mkdir -p out/PixOSAudio.driver
"$CCT/clang" -target arm64-apple-ios16.0 -isysroot "$SDK" -bundle -undefined dynamic_lookup -fblocks -O2 -Wall -Wextra \
	-o out/PixOSAudio.driver/PixOSAudio pixosaudio.c
cp Info.plist out/PixOSAudio.driver/Info.plist
"$CCT/ldid" -S out/PixOSAudio.driver/PixOSAudio
echo "built $(pwd)/out/PixOSAudio.driver ($(stat -c%s out/PixOSAudio.driver/PixOSAudio) bytes)"
