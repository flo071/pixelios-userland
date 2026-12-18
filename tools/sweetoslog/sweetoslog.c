/*
 * sweetoslog: stream the unified log (os_log) of named processes to stdout (a launchd job points stdout at /dev/console, which
 * reaches the kernel's USB log on this port). iOS ships no /usr/bin/log (observed: "SWEETLOG: cannot exec /usr/bin/log",
 * cycle-20261121T165644Z), but the streaming SPI that `log stream` uses is in LoggingSupport.framework. Declarations follow
 * WebKit's Source/WebKit/Platform/spi/Cocoa/ActivityStreamSPI.h (Apple, open source); everything is looked up with dlsym, so
 * a missing symbol is a printed GAP line, not a crash.
 *
 *   sweetoslog [-d] [-n MAXLINES] NAME...     NAME = process name as proc_name() reports it (e.g. mediaserverd bluetoothd)
 *
 * -d adds debug-level messages (default: default + info). Processes that start later or restart are picked up by a 2 s rescan.
 * Read-only: it only receives log messages. Diagnostics for the cheetah (Pixel 7 Pro) port, source only (no prebuilt binary in git).
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <time.h>
#include <signal.h>
#include <sys/sysctl.h>
#include <sys/stat.h>
#include <dlfcn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef struct os_activity_stream_s *os_activity_stream_t;
typedef uint64_t os_activity_id_t;
enum {
	OS_ACTIVITY_STREAM_PROCESS_ONLY = 0x1, OS_ACTIVITY_STREAM_DEBUG = 0x20, OS_ACTIVITY_STREAM_INFO = 0x100,
};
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
struct os_activity_stream_entry_s {     /* ActivityStreamSPI.h: os_activity_stream_entry_s up to the union (union at +48; a first
					 * build with a trace_id field here put it at +64 and crashed in os_log_copy_formatted_message, run oslog1) */
	uint32_t type;
	int32_t pid;
	uint64_t proc_id;
	const uint8_t *proc_imageuuid;
	const char *proc_imagepath;
	os_activity_id_t activity_id;
	os_activity_id_t parent_id;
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

static stream_for_pid_f s_for_pid;
static stream_resume_f s_resume;
static copy_fmt_f s_copy_fmt;
static uint32_t s_flags = OS_ACTIVITY_STREAM_PROCESS_ONLY | OS_ACTIVITY_STREAM_INFO;
static long s_max = 20000, s_lines;
static int32_t s_attached[256];
static int s_nattached;
static volatile long s_seen[256], s_types_log, s_types_other, s_errs;   /* heartbeat counters */


/* Output (run oslog4: printf to the launchd-provided stdout stopped for good after ~500 lines, the 10 s heartbeat never printed while
 * the process lived, so a console write blocked and every later printf waited on the stdio lock). Every line now goes through one
 * non-blocking write(2) to our own /dev/console fd: on EAGAIN it retries for at most ~20 ms, then drops the line and counts it. */
static int s_con = -1;
static int s_prio;           /* 1 = this line bypasses the rate limit */
static volatile long s_dropped;

static void
out(const char *fmt, ...)
{
	char line[1600];
	va_list ap;

	va_start(ap, fmt);
	int n = vsnprintf(line, sizeof(line) - 1, fmt, ap);
	va_end(ap);
	if (n < 0) {
		return;
	}
	if (n > (int)sizeof(line) - 2) {
		n = (int)sizeof(line) - 2;
	}
	line[n++] = '\n';
	/* rate limit (run oslog5: the console stopped taking our writes for good after ~1500 lines in the first seconds while other writers
	 * went on): at most 25 lines per second, the rest dropped and counted */
	static uint64_t win_start;
	static int win_lines;
	uint64_t now = clock_gettime_nsec_np(CLOCK_MONOTONIC);

	if (now - win_start >= 1000000000ull) {
		win_start = now;
		win_lines = 0;
	}
	if (++win_lines > 95 && !s_prio) {
		s_dropped++;
		return;
	}
	/* kernel patch 0452: kern.sweetulog prints the line through kernel printf (the USB log carries that reliably; console writes
	 * stopped reaching the log, runs oslog4-7). The console below is only the fallback for a kernel without the sysctl. */
	static int ulog_ok = 1;

	if (ulog_ok) {
		line[n - 1] = 0;        /* the kernel adds the newline */
		/* runs bt1/bt2 (2026-12-15): lines over ~300 bytes arrived cut and glued to the next one in the USB log (the inclusion
		 * policy text of VirtualAudio was lost), so long messages go out in pieces of CHUNK bytes, each after the first marked "+| " */
		enum { CHUNK = 200 };
		if (n - 1 > CHUNK) {
			char piece[CHUNK + 8];
			int ok = 1;

			for (int o = 0; o < n - 1 && ok; o += CHUNK) {
				int len = n - 1 - o < CHUNK ? n - 1 - o : CHUNK;
				int p = o ? snprintf(piece, sizeof(piece), "+| ") : 0;

				memcpy(piece + p, line + o, (size_t)len);
				piece[p + len] = 0;
				ok = sysctlbyname("kern.sweetulog", NULL, NULL, piece, (size_t)(p + len + 1)) == 0;
			}
			if (ok) {
				return;
			}
		} else if (sysctlbyname("kern.sweetulog", NULL, NULL, line, (size_t)n) == 0) {
			return;
		}
		ulog_ok = 0;
		line[n - 1] = '\n';
	}
	if (s_con < 0) {
		s_con = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	}
	int fd = s_con >= 0 ? s_con : 1;
	size_t off = 0;

	for (int tries = 0; off < (size_t)n && tries < 20; ) {
		ssize_t w = write(fd, line + off, (size_t)n - off);

		if (w > 0) {
			off += (size_t)w;
		} else if (w < 0 && (errno == EAGAIN || errno == EINTR)) {
			tries++;
			usleep(1000);
		} else {
			break;
		}
	}
	if (off < (size_t)n) {
		s_dropped++;
	}
}

/* Device census (run pa3: the PixOSAudio bundle is on the phone and mediaserverd loads 10 plug-ins, but no line of ours shows):
 * every 30 s, the HAL's device list through the CoreAudio client API (AudioObject* in CoreAudio.framework, looked up with dlsym),
 * one row per device: id, name, UID, transport type, output stream count.
 * Opt-in with -c since run pa5: a client sees only the virtual devices (VirtualAudioDevice_Default + its aggregate, no physical
 * device), and each census made bluetoothd log "Received connection to BTAudio.xpc from unknown client pid 38, ignoring"
 * (~335000 bluetoothd lines in that run, kernel rows dropped from the USB log). */
static int s_census;
typedef uint32_t AOID;
typedef struct { uint32_t sel, scope, elem; } AOAddr;
typedef int32_t (*ao_size_f)(AOID, const AOAddr *, uint32_t, const void *, uint32_t *);
typedef int32_t (*ao_get_f)(AOID, const AOAddr *, uint32_t, const void *, uint32_t *, void *);
#define FCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))

static void
census(void)
{
	static ao_size_f gsize;
	static ao_get_f gget;
	static int tried;

	if (!tried) {
		tried = 1;
		void *h = dlopen("/System/Library/Frameworks/CoreAudio.framework/CoreAudio", RTLD_NOW);

		gsize = (ao_size_f)dlsym(h ? h : RTLD_DEFAULT, "AudioObjectGetPropertyDataSize");
		gget = (ao_get_f)dlsym(h ? h : RTLD_DEFAULT, "AudioObjectGetPropertyData");
		out("OSLOG CENSUS: CoreAudio %s, size %p get %p", h ? "loaded" : "not loaded", (void *)gsize, (void *)gget);
	}
	if (gsize == NULL || gget == NULL) {
		return;
	}
	AOAddr devs = { FCC('d', 'e', 'v', '#'), FCC('g', 'l', 'o', 'b'), 0 };
	uint32_t sz = 0;
	int32_t e = gsize(1, &devs, 0, NULL, &sz);

	if (e != 0 || sz == 0) {
		out("OSLOG CENSUS: device list error %d size %u", e, sz);
		return;
	}
	AOID ids[64];
	uint32_t n = sz / 4 > 64 ? 64 : sz / 4;

	sz = n * 4;
	e = gget(1, &devs, 0, NULL, &sz, ids);
	out("OSLOG CENSUS: %u devices (err %d)", sz / 4, e);
	for (uint32_t i = 0; i < sz / 4; i++) {
		char name[96] = "?", uid[96] = "?";
		CFStringRef cs = NULL;
		uint32_t cz = sizeof(cs), tt = 0, tz = 4, so = 0;
		AOAddr an = { FCC('l', 'n', 'a', 'm'), FCC('g', 'l', 'o', 'b'), 0 };

		if (gget(ids[i], &an, 0, NULL, &cz, &cs) == 0 && cs != NULL) {
			CFStringGetCString(cs, name, sizeof(name), kCFStringEncodingUTF8);
			CFRelease(cs);
		}
		cs = NULL;
		cz = sizeof(cs);
		AOAddr au = { FCC('u', 'i', 'd', ' '), FCC('g', 'l', 'o', 'b'), 0 };

		if (gget(ids[i], &au, 0, NULL, &cz, &cs) == 0 && cs != NULL) {
			CFStringGetCString(cs, uid, sizeof(uid), kCFStringEncodingUTF8);
			CFRelease(cs);
		}
		AOAddr at = { FCC('t', 'r', 'a', 'n'), FCC('g', 'l', 'o', 'b'), 0 };

		(void)gget(ids[i], &at, 0, NULL, &tz, &tt);
		AOAddr as = { FCC('s', 't', 'm', '#'), FCC('o', 'u', 't', 'p'), 0 };

		(void)gsize(ids[i], &as, 0, NULL, &so);
		out("OSLOG CENSUS: dev %u name '%s' uid '%s' transport '%c%c%c%c' out-streams %u", ids[i], name, uid,
		    (tt >> 24) & 0xff ? (int)(tt >> 24) & 0xff : '.', (tt >> 16) & 0xff ? (int)(tt >> 16) & 0xff : '.',
		    (tt >> 8) & 0xff ? (int)(tt >> 8) & 0xff : '.', tt & 0xff ? (int)tt & 0xff : '.', so / 4);
	}
}

static bool
attached(int32_t pid)
{
	for (int i = 0; i < s_nattached; i++) {
		if (s_attached[i] == pid) {
			return true;
		}
	}
	return false;
}

static void
attach(int32_t pid, const char *name)
{
	if (s_nattached >= (int)(sizeof(s_attached) / sizeof(s_attached[0]))) {
		return;
	}
	s_attached[s_nattached++] = pid;
	char label[64];

	snprintf(label, sizeof(label), "%s", name);
	char *lab = strdup(label);
	os_activity_stream_t st = s_for_pid(pid, s_flags, ^bool (os_activity_stream_entry_t e, int err) {
		{
			int slot = -1;

			for (int i = 0; i < s_nattached; i++) {
				if (s_attached[i] == pid) {
					slot = i;
				}
			}
			if (slot >= 0) {
				s_seen[slot]++;
			}
		}
		if (err != 0 || e == NULL) {
			s_errs++;
			out("OSLOG %s[%d]: stream error %d", lab, pid, err);
			return true;
		}
		if (e->type != OS_ACTIVITY_STREAM_TYPE_LOG_MESSAGE && e->type != OS_ACTIVITY_STREAM_TYPE_LEGACY_LOG_MESSAGE) {
			s_types_other++;
			return true;
		}
		s_types_log++;
		if (s_lines >= s_max) {
			if (s_lines++ == s_max) {
				out("OSLOG: line cap %ld reached", s_max);
				}
			return true;
		}
		s_lines++;
		/* only the formatted text: the subsystem/category offsets inside os_log_message_s are not known for iOS 16 (reading them at
		 * +64/+72 faulted, run oslog2) */
		char *m = s_copy_fmt(&e->log_message);

		/* mediaserverd's process-state chatter and a repeating HAL error hid the routing lines (run ulog1: 7146 lines dropped) */
		if (m != NULL && strcmp(lab, "mediaserverd") == 0 && (strstr(m, "state update") != NULL || strstr(m, "Update skipped") != NULL ||
		    strstr(m, "Update delivered") != NULL || strstr(m, "Hit the server") != NULL || strstr(m, "HALS_AHPPlugIn.cpp:117") != NULL ||
		    strstr(m, "RBSProcess") != NULL || strstr(m, "Received state update") != NULL ||
		    /* run pa6 (-d): BT device property getters (388 lines) and AudioQueue property dumps were most of the debug burst */
		    strstr(m, "Device_Bluetooth_Aspen.cpp:558") != NULL || strstr(m, "AQIONode.cpp:873") != NULL ||
		    strstr(m, "AlternateVAD.cpp:1") != NULL || strstr(m, "AudioIssueDetectorManager") != NULL ||
		    /* run bt5 (2026-12-15): per-buffer AudioQueue lines and reporter dumps filled the kernel's 100 lines/s while a tone
		     * played, and the pixtone lines were dropped with them */
		    strstr(m, "AudioQueueObject.cpp:4940") != NULL || strstr(m, "AudioQueueObject.cpp:5893") != NULL ||
		    strstr(m, "AudioQueueObject.cpp:5927") != NULL || strstr(m, "CAReportingClient") != NULL ||
		    strstr(m, "CMSUtility_GetCurrentConsolidatedPlayingState") != NULL || strstr(m, "MediaSafetyNet") != NULL ||
		    /* the routing trace's per-alternate-VAD checks and mode rejections (thousands per activation, run bt3) */
		    strstr(m, "alternate device specification") != NULL || strstr(m, "Failed to build an alternate") != NULL ||
		    (strstr(m, "Mode ") != NULL && strstr(m, "is disallowed in abstract route") != NULL))) {
			free(m);
			return true;
		}
		/* backboardd is chatty; for the brightness bring-up (run bl4, 2026-12-15) keep only CoreBrightness-related lines */
		if (m != NULL && strcmp(lab, "backboardd") == 0 && strcasestr(m, "bright") == NULL && strcasestr(m, "nits") == NULL &&
		    strcasestr(m, "slider") == NULL && strcasestr(m, "backlight") == NULL && strcasestr(m, "lux") == NULL &&
		    strcasestr(m, "curve") == NULL && strcasestr(m, "aab") == NULL && strcasestr(m, "ramp") == NULL &&
		    strcasestr(m, "edr") == NULL && strcasestr(m, "dimm") == NULL && strstr(m, "ALS") == NULL &&
		    strstr(m, "CB") == NULL && strcasestr(m, "display") == NULL &&
		    /* CA's own Metal compositor (2026-12-17): its texture-from-IOSurface and surface checks log through os_log */
		    strcasestr(m, "metal") == NULL && strstr(m, "MTL") == NULL && strcasestr(m, "surface") == NULL &&
		    strcasestr(m, "texture") == NULL && strcasestr(m, "render") == NULL &&
		    /* CA_PRINT_BACKDROPS / CA_PRINT_OFFSCREENS (2026-12-18): why CA draws no blur passes on cheetah */
		    strcasestr(m, "backdrop") == NULL && strcasestr(m, "offscreen") == NULL &&
		    strcasestr(m, "blur") == NULL && strcasestr(m, "filter") == NULL) {
			free(m);
			return true;
		}
		/* bluetoothd is chatty (862 of 1489 lines in run oslog5): keep only its audio lines */
		if (m != NULL && strcmp(lab, "bluetoothd") == 0 && strcasestr(m, "a2dp") == NULL && strcasestr(m, "avdtp") == NULL &&
		    strcasestr(m, "audio") == NULL && strcasestr(m, "codec") == NULL && strcasestr(m, "stream") == NULL &&
		    strcasestr(m, "route") == NULL && strcasestr(m, "sbc") == NULL && strcasestr(m, "aac") == NULL &&
		    /* run pa8: A2DP never came up (no AVDTP, phpB "destination is connected: 0"); keep connection/profile decisions */
		    strcasestr(m, "profile") == NULL && strcasestr(m, "connect") == NULL && strcasestr(m, "l2cap") == NULL &&
		    strcasestr(m, "airpods") == NULL && strcasestr(m, "e5:f1") == NULL && strcasestr(m, "owner") == NULL) {
			free(m);
			return true;
		}
		/* bluetoothd's XPC session chatter (pa5: 310x BTAudio.xpc reject lines) */
		if (m != NULL && strcmp(lab, "bluetoothd") == 0 && (strstr(m, "MBFramework XPC message") != NULL ||
		    strstr(m, "AudioDeviceManager received new xpc") != NULL || strstr(m, "AudioDeviceManager removing xpc") != NULL)) {
			free(m);
			return true;
		}

		/* the plug-in's own lines and the routing decisions are never dropped (run pa2: 8608 lines dropped in the start burst) */
		s_prio = m != NULL && (strstr(m, "PixOSAudio") != NULL || strstr(m, "VirtualAudio_PlugIn") != NULL || strstr(m, "AQMEIO_HAL") != NULL ||
		    strstr(m, "LoadPlugIns") != NULL || strstr(m, "PredictedRout") != NULL || strstr(m, "RoutingManager") != NULL ||
		    strstr(m, "Port_Bluetooth") != NULL || strstr(m, "Device_Bluetooth") != NULL || strstr(m, "pixtone") != NULL ||
		    strstr(m, "cmsSetIsActive") != NULL || strstr(m, "inclusion policy") != NULL || strstr(m, "RouteUtilities") != NULL ||
		    strstr(m, "activate") != NULL || strstr(m, "Activate") != NULL ||
		    (strcmp(lab, "bluetoothd") == 0 && (strcasestr(m, "a2dp") != NULL || strcasestr(m, "avdtp") != NULL ||
		    strcasestr(m, "start") != NULL || strcasestr(m, "suspend") != NULL)));
		out("OSLOG %s[%d] %.1400s", lab, pid, m ? m : "(no text)");
		s_prio = 0;
		free(m);
		return true;
	});
	if (st == NULL) {
		out("OSLOG GAP: os_activity_stream_for_pid(%d %s) returned NULL (entitlement or diagnosticd?)", pid, name);
		return;
	}
	s_resume(st);
	out("OSLOG: attached %s pid %d", name, pid);
}

int
main(int argc, char **argv)
{
	int a = 1;

	/* runs oslog4-6: output stopped for good after 42..1500 lines while other console writers went on, heartbeat included. A
	 * background process writing to a terminal with TOSTOP gets SIGTTOU and is stopped; ignore it (and SIGTTIN), own session. */
	signal(SIGTTOU, SIG_IGN);
	signal(SIGTTIN, SIG_IGN);
	(void)setsid();

	for (; a < argc && argv[a][0] == '-'; a++) {
		if (strcmp(argv[a], "-d") == 0) {
			s_flags |= OS_ACTIVITY_STREAM_DEBUG;
		} else if (strcmp(argv[a], "-c") == 0) {
			s_census = 1;
		} else if (strcmp(argv[a], "-n") == 0 && a + 1 < argc) {
			s_max = strtol(argv[++a], NULL, 10);
		}
	}
	if (a >= argc) {
		out("usage: sweetoslog [-d] [-c] [-n MAX] NAME...");
		return 2;
	}
	void *h = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);

	s_for_pid = (stream_for_pid_f)dlsym(h ? h : RTLD_DEFAULT, "os_activity_stream_for_pid");
	s_resume = (stream_resume_f)dlsym(h ? h : RTLD_DEFAULT, "os_activity_stream_resume");
	s_copy_fmt = (copy_fmt_f)dlsym(h ? h : RTLD_DEFAULT, "os_log_copy_formatted_message");
	if (s_for_pid == NULL || s_resume == NULL || s_copy_fmt == NULL) {
		out("OSLOG GAP: LoggingSupport %s, os_activity_stream_for_pid %p resume %p os_log_copy_formatted_message %p",
		    h ? "loaded" : dlerror(), (void *)s_for_pid, (void *)s_resume, (void *)s_copy_fmt);
		return 1;
	}
	out("OSLOG: sweetoslog up, %d names, flags %#x, cap %ld lines", argc - a, s_flags, s_max);
	{
		static const char *const chk[] = { "/System/Library/Audio/Plug-Ins/HAL/PixOSAudio.driver/PixOSAudio",
		                                   "/System/Library/Audio/Plug-Ins/HAL/PixOSAudio.driver/Info.plist",
		                                   "/Library/Audio/Plug-Ins/HAL/VirtualAudio.plugin/VirtualAudio" };
		for (unsigned i = 0; i < sizeof(chk) / sizeof(chk[0]); i++) {
			struct stat st;

			if (stat(chk[i], &st) == 0) {
				out("OSLOG: file %s present, %lld bytes, mode %o", chk[i], (long long)st.st_size, st.st_mode & 07777);
			} else {
				out("OSLOG: file %s MISSING (errno %d)", chk[i], errno);
			}
		}
	}
	char **names = argv + a;
	int nnames = argc - a;
	dispatch_source_t t = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());

	dispatch_source_set_timer(t, dispatch_time(DISPATCH_TIME_NOW, 0), 2 * NSEC_PER_SEC, NSEC_PER_SEC / 10);
	dispatch_source_set_event_handler(t, ^{
		static int32_t pids[4096];
		int n = proc_listallpids(pids, sizeof(pids)) ;

		for (int i = 0; i < n && i < 4096; i++) {
			char nm[64] = { 0 };

			if (pids[i] <= 0 || attached(pids[i]) || proc_name(pids[i], nm, sizeof(nm)) <= 0) {
				continue;
			}
			for (int k = 0; k < nnames; k++) {
				if (strcmp(nm, names[k]) == 0) {
					attach(pids[i], nm);
				}
			}
		}
	});
	dispatch_resume(t);
	/* heartbeat (run oslog3: output stopped after ~1 min while the process kept using CPU): every 10 s, entries per attached pid,
	 * log vs other entry types, stream errors and printed lines, on a queue of its own */
	dispatch_source_t hb = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_global_queue(QOS_CLASS_UTILITY, 0));

	dispatch_source_set_timer(hb, dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), 10 * NSEC_PER_SEC, NSEC_PER_SEC);
	dispatch_source_set_event_handler(hb, ^{
		char row[512];
		int o = snprintf(row, sizeof(row), "OSLOG HB: log %ld other %ld errs %ld printed %ld dropped %ld |", s_types_log, s_types_other, s_errs, s_lines, s_dropped);

		for (int i = 0; i < s_nattached && o < (int)sizeof(row) - 24; i++) {
			o += snprintf(row + o, sizeof(row) - (size_t)o, " %d:%ld", s_attached[i], s_seen[i]);
		}
		out("%s", row);
		static int tick;

		if (s_census && tick++ % 3 == 1) {
			census();
		}
	});
	dispatch_resume(hb);
	dispatch_main();
}
