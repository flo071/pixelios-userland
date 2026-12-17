#!/bin/bash
# Build pixhome.dylib (arm64 iOS, ad-hoc signed): SpringBoard's home indicator as a plain pill (see pixhome.m).
# Output: tools/pixhome/pixhome.dylib (gitignored). Install: /usr/local/lib/pixhome.dylib (dev overlay or root).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/theos/sdks/iPhoneOS16.5.sdk}
CC=${CC:-/usr/bin/clang-21}
"$CC" -target arm64-apple-ios16.0 -isysroot "$SDK" -B "$CCT" --ld-path="$CCT/ld" -O2 -Wall -Wextra -Wno-unused-parameter -fno-objc-arc \
	-dynamiclib -install_name /usr/local/lib/pixhome.dylib -o pixhome.dylib pixhome.m \
	-framework Foundation -framework QuartzCore -framework CoreGraphics -lobjc
"$CCT/ldid" -S pixhome.dylib
echo "built $(pwd)/pixhome.dylib ($(stat -c%s pixhome.dylib) bytes)"
