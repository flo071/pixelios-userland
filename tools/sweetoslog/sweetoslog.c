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
#include <dispatch/dispatch.h>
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
		if (err != 0 || e == NULL) {
			printf("OSLOG %s[%d]: stream error %d\n", lab, pid, err);
			fflush(stdout);
			return true;
		}
		if (e->type != OS_ACTIVITY_STREAM_TYPE_LOG_MESSAGE && e->type != OS_ACTIVITY_STREAM_TYPE_LEGACY_LOG_MESSAGE) {
			return true;
		}
		if (s_lines >= s_max) {
			if (s_lines++ == s_max) {
				printf("OSLOG: line cap %ld reached\n", s_max);
				fflush(stdout);
			}
			return true;
		}
		s_lines++;
		/* only the formatted text: the subsystem/category offsets inside os_log_message_s are not known for iOS 16 (reading them at
		 * +64/+72 faulted, run oslog2) */
		char *m = s_copy_fmt(&e->log_message);

		printf("OSLOG %s[%d] %.400s\n", lab, pid, m ? m : "(no text)");
		fflush(stdout);
		free(m);
		return true;
	});
	if (st == NULL) {
		printf("OSLOG GAP: os_activity_stream_for_pid(%d %s) returned NULL (entitlement or diagnosticd?)\n", pid, name);
		fflush(stdout);
		return;
	}
	s_resume(st);
	printf("OSLOG: attached %s pid %d\n", name, pid);
	fflush(stdout);
}

int
main(int argc, char **argv)
{
	int a = 1;

	setvbuf(stdout, NULL, _IOLBF, 0);
	for (; a < argc && argv[a][0] == '-'; a++) {
		if (strcmp(argv[a], "-d") == 0) {
			s_flags |= OS_ACTIVITY_STREAM_DEBUG;
		} else if (strcmp(argv[a], "-n") == 0 && a + 1 < argc) {
			s_max = strtol(argv[++a], NULL, 10);
		}
	}
	if (a >= argc) {
		printf("usage: sweetoslog [-d] [-n MAX] NAME...\n");
		return 2;
	}
	void *h = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);

	s_for_pid = (stream_for_pid_f)dlsym(h ? h : RTLD_DEFAULT, "os_activity_stream_for_pid");
	s_resume = (stream_resume_f)dlsym(h ? h : RTLD_DEFAULT, "os_activity_stream_resume");
	s_copy_fmt = (copy_fmt_f)dlsym(h ? h : RTLD_DEFAULT, "os_log_copy_formatted_message");
	if (s_for_pid == NULL || s_resume == NULL || s_copy_fmt == NULL) {
		printf("OSLOG GAP: LoggingSupport %s, os_activity_stream_for_pid %p resume %p os_log_copy_formatted_message %p\n",
		    h ? "loaded" : dlerror(), (void *)s_for_pid, (void *)s_resume, (void *)s_copy_fmt);
		return 1;
	}
	printf("OSLOG: sweetoslog up, %d names, flags %#x, cap %ld lines\n", argc - a, s_flags, s_max);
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
	dispatch_main();
}
