#!/bin/bash
# Build pixxr.dylib (arm64 iOS, ad-hoc signed): AegirPoster without extended-range CAMetalLayer formats (see pixxr.m).
# Output: tools/pixxr/pixxr.dylib (gitignored). Install: /usr/local/lib/pixxr.dylib (dev overlay or root).
set -euo pipefail
cd "$(dirname "$0")"
A=${PIXELIOS_ARTIFACTS:-$HOME/pixelios-artifacts}
CCT=${CCT:-$A/localbuild/theos/toolchain/linux/iphone/bin}
SDK=${SDK:-$A/localbuild/theos/sdks/iPhoneOS16.5.sdk}
CC=${CC:-/usr/bin/clang-21}
"$CC" -target arm64-apple-ios16.0 -isysroot "$SDK" -B "$CCT" --ld-path="$CCT/ld" -O2 -Wall -Wextra -Wno-unused-parameter -fno-objc-arc \
	-dynamiclib -install_name /usr/local/lib/pixxr.dylib -o pixxr.dylib pixxr.m \
	-framework Foundation -framework QuartzCore -lobjc
"$CCT/ldid" -S pixxr.dylib
echo "built $(pwd)/pixxr.dylib ($(stat -c%s pixxr.dylib) bytes)"
