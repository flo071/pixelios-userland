#!/bin/bash
# Build pixtone (arm64 iOS) from pixtone.c and sign it ad hoc. Output: tools/pixtone/pixtone (gitignored).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/sdk/MacOSX14.0.sdk}
"$CCT/clang" -target arm64-apple-ios16.0 -isysroot "$SDK" -undefined dynamic_lookup -O2 -Wall -Wextra -o pixtone pixtone.c 2>&1 | grep -v 'built for macOS' || true
"$CCT/ldid" -S pixtone
echo "built $(pwd)/pixtone ($(stat -c%s pixtone) bytes)"
