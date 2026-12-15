#!/bin/bash
# Build pixbright (arm64 iOS) from pixbright.c and sign it ad hoc with ent.plist. -fno-constant-cfstrings: CFSTR must not bind
# __CFConstantStringClassReference at launch (CoreFoundation is loaded later, by the dlopen of CoreBrightness; run bl5 crashed). Output: tools/pixbright/pixbright (gitignored).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/sdk/MacOSX14.0.sdk}
"$CCT/clang" -target arm64-apple-ios16.0 -isysroot "$SDK" -undefined dynamic_lookup -fno-constant-cfstrings -fblocks -O2 -Wall -Wextra -o pixbright pixbright.c
"$CCT/ldid" -Sent.plist pixbright
echo "built $(pwd)/pixbright ($(stat -c%s pixbright) bytes)"
