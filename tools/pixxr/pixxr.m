/*
 * pixxr: keep AegirPoster (Astronomy lock-screen poster) alive on PixOS (cheetah). Injected through the sweetenv boot-arg
 * (xnu 0110): sweetenv=...;AegirPoster:DYLD_INSERT_LIBRARIES=/usr/local/lib/pixxr.dylib
 *
 * ClockKitUI gives its CAMetalLayer an extended-range pixel format (MTLPixelFormatBGRA10_XR family, 552-555 in the SDK's
 * MTLPixelFormat.h). QuartzCore rejects it with the uncaught exception CAMetalLayerInvalid "unsupported extended range
 * format" (our Metal device has no XR formats; without a device the check fails too), and AegirPoster aborts in a loop
 * (kernel repo log cycle-20261217T180116Z, pixexc probe). pixxr maps those formats to BGRA8Unorm (80) / BGRA8Unorm_sRGB (81)
 * before QuartzCore sees them. Loses the extended range only.
 */
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <unistd.h>

static void
say(const char *fmt, ...)
{
	char msg[256], line[320];
	va_list ap;
	int n, fd;

	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	n = snprintf(line, sizeof(line), "PIXXR: [%d %s] %s\n", (int)getpid(), getprogname(), msg);
	if (n <= 0) {
		return;
	}
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	(void)write(STDERR_FILENO, line, (size_t)n);
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		(void)write(fd, line, (size_t)n);
		(void)close(fd);
	}
}

static void (*orig_set_pf)(id, SEL, NSUInteger);

static void
my_set_pf(id self, SEL _cmd, NSUInteger pf)
{
	static unsigned n;
	NSUInteger use = pf;

	if (pf == 552 || pf == 554) {
		use = 80;
	} else if (pf == 553 || pf == 555) {
		use = 81;
	}
	if (use != pf && n++ < 8) {
		say("CAMetalLayer %p pixelFormat %lu -> %lu", self, (unsigned long)pf, (unsigned long)use);
	}
	orig_set_pf(self, _cmd, use);
}

__attribute__((constructor)) static void
pixxr_init(void)
{
	Class c = objc_getClass("CAMetalLayer");
	Method m = c != Nil ? class_getInstanceMethod(c, @selector(setPixelFormat:)) : NULL;

	if (m == NULL) {
		say("no CAMetalLayer setPixelFormat:");
		return;
	}
	orig_set_pf = (void (*)(id, SEL, NSUInteger))method_setImplementation(m, (IMP)my_set_pf);
	say("hook in");
}
