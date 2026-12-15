/*
 * pixbright: hand the brightness slider value to the kernel backlight service (cheetah, xnu patch 0482).
 *
 * CoreBrightness (in backboardd) turns the slider into a logical brightness and target nits correctly, and logs it (run bl4,
 * cycle-20261215T200200Z: "DisplaySetProperty: DisplayBrightness = 0.155080 (nits=23.484343)"), but without Apple's display driver
 * (IOMobileFramebuffer) its later stages scale the result to 0 ("EDRGetDisplayMaxLuminance ... val=1.000000", "PowerNitsReal =
 * 0.000000"): what it writes to the backlight service is 0, and -[BrightnessSystemClient copyPropertyForKey:@"DisplayBrightness"]
 * also answers { Brightness = 0; Nits = 0; NitsPhysical = 0 } (runs bl7/bl8; DisplayBrightnessFactor reads 1, so the factor is not it).
 * So this helper streams backboardd's os_log (the LoggingSupport SPI that tools/sweetoslog uses, declarations from WebKit's
 * ActivityStreamSPI.h) and, for each "DisplaySetProperty: DisplayBrightness = <b> (nits=<n>)" line, sets the property
 * SweetSliderBrightness (float 0..1) on the SweetBacklight service. The kernel decides what the panel does with it.
 * Bring-up stopgap until CoreBrightness's own output is fixed; everything is looked up with dlsym (a missing piece is a GAP line).
 *
 *   pixbright [-v]      -v also logs every value sent
 *
 * Lines go through kern.sweetulog (xnu patch 0452). Diagnostics/bring-up for the cheetah (Pixel 7 Pro) port, source only.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

typedef struct os_activity_stream_s *os_activity_stream_t;
enum { OS_ACTIVITY_STREAM_PROCESS_ONLY = 0x1, OS_ACTIVITY_STREAM_DEBUG = 0x20, OS_ACTIVITY_STREAM_INFO = 0x100 };
enum { OS_ACTIVITY_STREAM_TYPE_LOG_MESSAGE = 0x0400, OS_ACTIVITY_STREAM_TYPE_LEGACY_LOG_MESSAGE = 0x0480 };
struct os_log_message_s {               /* opaque here: only its address is passed to os_log_copy_formatted_message */
	uint64_t trace_id;
	const uint8_t *image_uuid;
	const char *image_path;
	const char *format;
	const void *buffer;
	size_t buffer_sz;
	const void *privdata;
	size_t privdata_sz;
	const char *subsystem;
	const char *category;
};
struct os_activity_stream_entry_s {     /* as in tools/sweetoslog: the union sits at +48 (run oslog1) */
	uint32_t type;
	int32_t pid;
	uint64_t proc_id;
	const uint8_t *proc_imageuuid;
	const char *proc_imagepath;
	uint64_t activity_id;
	uint64_t parent_id;
	union {
		struct os_log_message_s log_message;
		uint8_t pad[512];
	};
};
_Static_assert(__builtin_offsetof(struct os_activity_stream_entry_s, log_message) == 48, "union at +48");
typedef struct os_activity_stream_entry_s *os_activity_stream_entry_t;
typedef bool (^os_activity_stream_block_t)(os_activity_stream_entry_t entry, int error);
typedef os_activity_stream_t (*stream_for_pid_f)(int32_t pid, uint32_t flags, os_activity_stream_block_t block);
typedef void (*stream_resume_f)(os_activity_stream_t stream);
typedef char *(*copy_fmt_f)(struct os_log_message_s *msg);
extern int proc_listallpids(void *buf, int bufsize);
extern int proc_name(int pid, void *buf, uint32_t bufsize);

typedef unsigned int io_object_t;
static io_object_t s_svc;
static int (*s_setprop)(io_object_t, CFStringRef, CFTypeRef);
static int s_verbose;

static void
ulog(const char *fmt, ...)
{
	char line[300];
	va_list ap;
	int p = snprintf(line, sizeof(line), "pixbright: ");

	va_start(ap, fmt);
	vsnprintf(line + p, sizeof(line) - (size_t)p, fmt, ap);
	va_end(ap);
	if (sysctlbyname("kern.sweetulog", NULL, NULL, line, strlen(line)) != 0) {
		printf("%s\n", line);
		fflush(stdout);
	}
}

/* called for every formatted backboardd message */
static void
handle(const char *m)
{
	static const char key[] = "DisplaySetProperty: DisplayBrightness = ";
	const char *p = strstr(m, key);

	if (p == NULL) {
		return;
	}
	float b = strtof(p + sizeof(key) - 1, NULL);
	const char *np = strstr(p, "(nits=");
	float nits = np != NULL ? strtof(np + 6, NULL) : -1.0f;
	static float last = -1.0f;

	if (!(b >= 0.0f && b <= 1.0f) || fabsf(b - last) < 0.002f) {
		return;
	}
	CFNumberRef num = CFNumberCreate(NULL, kCFNumberFloatType, &b);
	int r = s_setprop(s_svc, CFSTR("SweetSliderBrightness"), num);
	CFRelease(num);
	last = b;
	if (s_verbose || r != 0) {
		ulog("slider %.4f (CoreBrightness nits %.1f) sent, IORegistryEntrySetCFProperty %d", b, nits, r);
	}
}

int
main(int argc, char **argv)
{
	s_verbose = argc > 1 && strcmp(argv[1], "-v") == 0;
	void *ls = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);
	void *iok = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
	stream_for_pid_f for_pid = (stream_for_pid_f)dlsym(ls ? ls : RTLD_DEFAULT, "os_activity_stream_for_pid");
	stream_resume_f resume = (stream_resume_f)dlsym(ls ? ls : RTLD_DEFAULT, "os_activity_stream_resume");
	copy_fmt_f copy_fmt = (copy_fmt_f)dlsym(ls ? ls : RTLD_DEFAULT, "os_log_copy_formatted_message");
	CFMutableDictionaryRef (*matching)(const char *) = (CFMutableDictionaryRef (*)(const char *))dlsym(iok ? iok : RTLD_DEFAULT, "IOServiceMatching");
	io_object_t (*getsvc)(unsigned, CFDictionaryRef) = (io_object_t (*)(unsigned, CFDictionaryRef))dlsym(iok ? iok : RTLD_DEFAULT, "IOServiceGetMatchingService");

	s_setprop = (int (*)(io_object_t, CFStringRef, CFTypeRef))dlsym(iok ? iok : RTLD_DEFAULT, "IORegistryEntrySetCFProperty");
	if (for_pid == NULL || resume == NULL || copy_fmt == NULL || matching == NULL || getsvc == NULL || s_setprop == NULL) {
		ulog("GAP: LoggingSupport/IOKit symbol missing (stream %p resume %p fmt %p match %p get %p set %p)", (void *)for_pid,
		    (void *)resume, (void *)copy_fmt, (void *)matching, (void *)getsvc, (void *)s_setprop);
		return 1;
	}
	for (int i = 0; i < 600 && s_svc == 0; i++) {   /* the service registers early; wait up to 60 s anyway */
		s_svc = getsvc(0, matching("SweetBacklight"));
		if (s_svc == 0) {
			usleep(100000);
		}
	}
	if (s_svc == 0) {
		ulog("GAP: no SweetBacklight service (boot-arg sweetbacklight unset?)");
		return 1;
	}
	ulog("up: backboardd os_log DisplayBrightness -> SweetBacklight SweetSliderBrightness");
	/* attach to backboardd, and again when it restarts (2 s rescan) */
	dispatch_source_t t = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
	dispatch_source_set_timer(t, dispatch_time(DISPATCH_TIME_NOW, 0), 2 * NSEC_PER_SEC, NSEC_PER_SEC / 10);
	dispatch_source_set_event_handler(t, ^{
		static int32_t cur;
		static int32_t pids[4096];
		int n = proc_listallpids(pids, sizeof(pids));
		bool alive = false;

		for (int i = 0; i < n && i < 4096; i++) {
			char nm[64] = { 0 };
			if (pids[i] > 0 && proc_name(pids[i], nm, sizeof(nm)) > 0 && strcmp(nm, "backboardd") == 0) {
				alive = pids[i] == cur;
				if (!alive) {
					cur = pids[i];
					os_activity_stream_t st = for_pid(cur, OS_ACTIVITY_STREAM_PROCESS_ONLY | OS_ACTIVITY_STREAM_INFO |
					    OS_ACTIVITY_STREAM_DEBUG, ^bool (os_activity_stream_entry_t e, int err) {
						if (err != 0 || e == NULL) {
							return true;
						}
						if (e->type == OS_ACTIVITY_STREAM_TYPE_LOG_MESSAGE || e->type == OS_ACTIVITY_STREAM_TYPE_LEGACY_LOG_MESSAGE) {
							char *m = copy_fmt(&e->log_message);
							if (m != NULL) {
								handle(m);
								free(m);
							}
						}
						return true;
					});
					if (st != NULL) {
						resume(st);
						ulog("attached to backboardd pid %d", cur);
					} else {
						ulog("GAP: os_activity_stream_for_pid(%d) failed", cur);
					}
					alive = true;
				}
				break;
			}
		}
		(void)alive;
	});
	dispatch_resume(t);
	dispatch_main();
}
