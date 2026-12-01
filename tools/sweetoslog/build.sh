#!/bin/bash
# Build sweetoslog (arm64 iOS) from sweetoslog.c and sign it ad hoc with ent.plist (the diagnosticd stream entitlements; which one
# diagnosticd checks on iOS 16 is not verified, so all candidates are listed). Output: tools/sweetoslog/sweetoslog (gitignored).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/sdk/MacOSX14.0.sdk}
"$CCT/clang" -target arm64-apple-ios16.0 -isysroot "$SDK" -undefined dynamic_lookup -fblocks -O2 -Wall -Wextra -framework CoreFoundation -o sweetoslog sweetoslog.c
"$CCT/ldid" -Sent.plist sweetoslog
echo "built $(pwd)/sweetoslog ($(stat -c%s sweetoslog) bytes)"
