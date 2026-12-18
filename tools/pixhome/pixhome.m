/*
 * pixhome: make the home indicator visible on PixOS (cheetah). Injected into SpringBoard through the sweetenv boot-arg
 * (xnu 0110): sweetenv=...;SpringBoard:DYLD_INSERT_LIBRARIES=/usr/local/lib/pixhome.dylib
 *
 * The indicator is MTLumaDodgePillView: a CABackdropLayer with no colour or contents of its own whose whole look is
 * CoreAnimation's homeAffordanceBase filter ("luma dodge" of the backdrop). CA's GLES renderer, our display path, does not
 * draw that filter (CA's Metal library has home_affordance_base_lph), so the pill was invisible in apps. pixhome swaps the
 * filter for a plain mid-grey rounded layer that reads on light and dark content.
 * Evidence (kernel repo, logs; xnu 0518 pill probe, Safari open by sweetscript): stand-in pill band 180 vs 224 around it with
 * 217/310 mid-grey samples (cycle-20261217T170203Z); without it the band equals its surroundings (cycle-20261217T172029Z).
 *
 * PIXHOME_MODE: absent or 2 = stand-in pill (default), 1 = only drop the filter, 0 = log only.
 * PIXHOME_FILTERLOG=1 (2026-12-18, blur on CA's Metal compositor): log every distinct (setter, layer class, filter types,
 * backdrop enabled) once, at most 300 lines - does SpringBoard hand CA backdrop layers with blur filters at all?
 */
#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#import <objc/message.h>
#import <objc/runtime.h>

#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static void
smtl_log(const char *fmt, ...)	/* one line to the console (the USB log) and stderr */
{
	char msg[384], line[448];
	va_list ap;
	int n, fd;

	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	n = snprintf(line, sizeof(line), "PIXHOME: [%d %s] %s\n", (int)getpid(), getprogname(), msg);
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

static int mode, filterlog;
static IMP orig_filters, orig_comp, orig_back, orig_bounds;
static const char pill_key = 0;

static void
pill_shape(CALayer *l)
{
	CGRect b = l.bounds;

	l.cornerRadius = b.size.height / 2;
}

static void
make_plain_pill(CALayer *l)
{
	SEL en = sel_registerName("setEnabled:");
	CGFloat grey[4] = { 0.62, 0.62, 0.62, 0.95 };	/* visible on light and dark content; a stand-in for the luma dodge */
	CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
	CGColorRef c = CGColorCreate(cs, grey);

	if ([l respondsToSelector:en]) {
		((void (*)(id, SEL, BOOL))objc_msgSend)(l, en, NO);	/* CABackdropLayer.enabled: stop capturing the backdrop */
	}
	l.backgroundColor = c;
	CGColorRelease(c);
	CGColorSpaceRelease(cs);
	objc_setAssociatedObject(l, &pill_key, @YES, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
	pill_shape(l);
}

static void
my_bounds(CALayer *self, SEL _cmd, CGRect r)
{
	((void (*)(id, SEL, CGRect))orig_bounds)(self, _cmd, r);
	if (mode == 2 && objc_getAssociatedObject(self, &pill_key) != nil) {
		pill_shape(self);
	}
}

static NSString *
ftype(id f)
{
	SEL s = sel_registerName("type");

	if (f == nil || ![f respondsToSelector:s]) {
		return nil;
	}
	return ((id (*)(id, SEL))objc_msgSend)(f, s);
}

static int
is_home(id f)
{
	return [ftype(f) isEqual:@"homeAffordanceBase"];
}

static void
report(CALayer *l, const char *what, id f)
{
	static int n;

	if (n++ < 8) {
		CGRect b = l.bounds;

		smtl_log("%s %s on %s %p %.0fx%.0f at %.0f,%.0f bg %d contents %d sublayers %lu delegate %s (mode %d)", what,
		    [[ftype(f) description] UTF8String], object_getClassName(l), (void *)l, b.size.width, b.size.height,
		    l.position.x, l.position.y, l.backgroundColor != NULL, l.contents != nil, (unsigned long)[l.sublayers count],
		    l.delegate != nil ? object_getClassName(l.delegate) : "-", mode);
	}
}

static void
filter_log(CALayer *l, const char *what, NSArray *a)
{
	static NSMutableSet *seen;
	static unsigned n;
	NSMutableString *k;
	SEL en = sel_registerName("isEnabled");

	if (!filterlog || n >= 300) {
		return;
	}
	k = [NSMutableString stringWithFormat:@"%s on %s:", what, object_getClassName(l)];
	for (id f in a) {
		id r = [f respondsToSelector:sel_registerName("valueForKey:")] && [ftype(f) isEqual:@"gaussianBlur"] ?
		    [f valueForKey:@"inputRadius"] : nil;

		[k appendFormat:@" %@%@", ftype(f) ?: [f description], r != nil ? [NSString stringWithFormat:@"(r=%@)", r] : @""];
	}
	if ([l respondsToSelector:en]) {
		[k appendFormat:@" enabled=%d", ((BOOL (*)(id, SEL))objc_msgSend)(l, en)];
	}
	@synchronized ([CALayer class]) {
		if (seen == nil) {
			seen = [[NSMutableSet alloc] init];
		}
		if ([seen containsObject:k]) {
			return;
		}
		[seen addObject:k];
		n++;
	}
	smtl_log("%s", [k UTF8String]);
}

static NSArray *
strip(CALayer *l, const char *what, NSArray *a)
{
	NSMutableArray *out = nil;

	filter_log(l, what, a);

	for (id f in a) {
		if (is_home(f)) {
			report(l, what, f);
			if (mode >= 1) {
				if (mode == 2) {
					make_plain_pill(l);
				}
				if (out == nil) {
					out = [NSMutableArray arrayWithArray:a];
				}
				[out removeObjectIdenticalTo:f];
			}
		}
	}
	return out != nil ? out : a;
}

static void
my_filters(CALayer *self, SEL _cmd, NSArray *a)
{
	((void (*)(id, SEL, NSArray *))orig_filters)(self, _cmd, strip(self, "filters", a));
}

static void
my_back(CALayer *self, SEL _cmd, NSArray *a)
{
	((void (*)(id, SEL, NSArray *))orig_back)(self, _cmd, strip(self, "backgroundFilters", a));
}

static void
my_comp(CALayer *self, SEL _cmd, id f)
{
	if (f != nil) {
		filter_log(self, "compositingFilter", @[ f ]);
	}
	if (is_home(f)) {
		report(self, "compositingFilter", f);
		if (mode >= 1) {
			f = nil;
			if (mode == 2) {
				make_plain_pill(self);
			}
		}
	}
	((void (*)(id, SEL, id))orig_comp)(self, _cmd, f);
}

__attribute__((constructor)) static void
pixhome_init(void)
{
	const char *m = getenv("PIXHOME_MODE");
	Class c = objc_getClass("CALayer");

	mode = m != NULL ? atoi(m) : 2;
	filterlog = getenv("PIXHOME_FILTERLOG") != NULL;
	orig_filters = method_setImplementation(class_getInstanceMethod(c, @selector(setFilters:)), (IMP)my_filters);
	orig_back = method_setImplementation(class_getInstanceMethod(c, @selector(setBackgroundFilters:)), (IMP)my_back);
	orig_bounds = method_setImplementation(class_getInstanceMethod(c, @selector(setBounds:)), (IMP)my_bounds);
	orig_comp = method_setImplementation(class_getInstanceMethod(c, @selector(setCompositingFilter:)), (IMP)my_comp);
	smtl_log("hooks in (mode %d, filter log %d)", mode, filterlog);
}
