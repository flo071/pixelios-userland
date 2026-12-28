#!/bin/bash
# Build pixhang.dylib (arm64 iOS, ad-hoc signed): main-thread hang witness (see pixhang.m).
# Output: tools/pixhang/pixhang.dylib (gitignored). Install: /usr/local/lib/pixhang.dylib (dev overlay or root).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/theos/sdks/iPhoneOS16.5.sdk}
CC=${CC:-/usr/bin/clang-21}
"$CC" -target arm64-apple-ios16.0 -isysroot "$SDK" -B "$CCT" --ld-path="$CCT/ld" -O2 -Wall -Wextra -Wno-unused-parameter -fno-objc-arc \
	-dynamiclib -install_name /usr/local/lib/pixhang.dylib -o pixhang.dylib pixhang.m \
	-framework Foundation -lobjc
"$CCT/ldid" -S pixhang.dylib
echo "built $(pwd)/pixhang.dylib ($(stat -c%s pixhang.dylib) bytes)"
