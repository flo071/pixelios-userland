/*
 * sweet_drm_csf.c - the libdrm + panthor DRM uAPI that Mesa's panfrost/panthor backend (Mesa 26.3.1 + tools/mesa-csf patches, -Ddarwin-drm=true)
 * calls, implemented on PixOS's IOKit user client SweetMaliCSF (pixelios-kernel xnu patches 0425 + 0426) for the gs201 Mali-G710.
 *
 * Mapping (kernel selectors: iokit/Kernel/arm/SweetMaliCSF.cpp):
 *   drmGetVersion            -> "panthor" 1.0 (the lowest version: no TIMESTAMP/USER_MMIO/PRIORITIES/MMU queries, panthor_kmod.c:204-323)
 *   DEV_QUERY GPU/CSIF_INFO  -> 0 query (struct sweet_csf_info)
 *   VM_CREATE / DESTROY      -> the client's one VM (made at open); id 1
 *   VM_BIND MAP / UNMAP      -> 3 vmBind / 4 vmUnbind (synchronous; WAIT syncs are waited on the CPU first, SIGNAL syncs are signalled after)
 *   BO_CREATE / GEM_CLOSE    -> 1 boNew / 2 boClose;  BO_MMAP_OFFSET -> a token (handle << 20), mapped by darwin_drm_bo_map with
 *                               IOConnectMapMemory64(kIOMapWriteCombineCache): the GPU maps everything non-cacheable, so the CPU side is too
 *   BO_SYNC                  -> 9 boCacheSync
 *   GROUP_CREATE / DESTROY   -> 5 groupCreate / 6 groupDestroy (one queue per group, as gallium's csf_init_context asks)
 *   GROUP_SUBMIT             -> 7 submit (stream VA + size) -> seqno; SIGNAL syncs become "pending (group, seqno)"
 *   syncobjs / timelines     -> userland objects; completion through 8 wait (group, seqno, timeout)
 *   TILER_HEAP_CREATE        -> userland: one BO bound above Mesa's user VA half (0x800000000000+), heap context (64 bytes, zero) +
 *                               initial chunks linked like panthor_heap.c:140-200 (next = prev_va | chunk_size >> 12). No growth (no OOM path yet).
 *   PRIME import             -> 11 importSurface (stage d6, 2026-11-27): sweet_drm_csf_register_surface(fd, IOSurface id, size) marks a
 *                               stand-in fd (a temp file whose lseek(SEEK_END) is the size Mesa reads, pan_kmod.c); drmPrimeFDToHandle on it
 *                               imports the surface's memory as a BO of this client (one handle per surface id, like one GEM handle per dma-buf)
 *   PRIME export             -> a stand-in fd per call (pipe read end); DMA_BUF_IOCTL_EXPORT/IMPORT_SYNC_FILE on it read/set the BO's
 *                               implicit fence. panthor_kmod does that dance on every submit and wait that touches an imported or exported
 *                               BO (panthor_kmod.c bo_get_sync_point / bo_attach_sync_point); without it the batch was dropped (run d6
 *                               20261127T073554Z: "drmPrimeHandleToFD() failed (err=78)", the surface was neither sampled nor written).
 *                               GAP: a CPU sync_wait() on such a sync file returns at once (poll on a pipe at EOF); Mesa's bo_wait of a
 *                               shared BO therefore does not wait. glFinish waits on the context fence instead, which is what the test uses.
 *   sync files               -> userland emulation (below)
 * Build: tools/mesa-csf/build-test.sh. Userland only; publication review 2026-11-29 (kernel repo docs/reviews/cheetah-pub-userland-r1.md).
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "drm-uapi/drm.h"
#include <stdarg.h>
#include "drm-uapi/panthor_drm.h"
#include "drm-uapi/dma-buf.h"
#include "xf86drm.h"
#include "darwin_drm.h"

/*
 * One line to the kernel log. Once the user client is open the line goes through its selector 10 (IOLog, kernel patch 0426): the
 * /dev/console path (O_NONBLOCK) dropped most of the emulation's lines once the console buffer was full (run 2026-11-26: the kernel
 * trace showed BOs 7..14 being created while not one emulation line arrived). Before the client is open, and if that call fails:
 * one write per line straight to /dev/console (stderr of a launchd job did not reach it, observed run csf14).
 */
static int dbg_klog(const char *b, size_t n);
static void dbg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/*
 * trc(): the per-call trace (user-client calls, waits, syncobj ops, maps, submits). Off unless SWEET_DRM_TRACE=1 is in the
 * environment: every line is one IOLog over the USB console, and with ~9000 lines the 50-dispatch loop took 37.8 s instead of
 * 1.9 s (run 2026-11-26 214952Z, log back-pressure). dbg() stays for failures.
 */
static int trc_on = -1;
#define trc(...) do { if (trc_on < 0) { const char *e_ = getenv("SWEET_DRM_TRACE"); trc_on = e_ && e_[0] == '1'; } \
	if (trc_on) dbg(__VA_ARGS__); } while (0)
static void dbg(const char *fmt, ...)
{
	static int con = -1;
	char b[384];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	if (n <= 0)
		return;
	if (n >= (int)sizeof(b))
		n = (int)sizeof(b) - 1;
	if (dbg_klog(b, (size_t)n) == 0)
		return;
	if (con < 0)
		con = open("/dev/console", O_WRONLY | O_NOCTTY | O_NONBLOCK);
	if (con >= 0)
		(void)!write(con, b, (size_t)n);
}

typedef unsigned int mach_port_t;
typedef int kern_return_t;
#ifndef kIOReturnBadArgument
#define kIOReturnBadArgument ((kern_return_t)0xe00002c2)	/* IOKit/IOReturn.h: iokit_common_err(0x2c2) */
#endif
typedef mach_port_t io_connect_t;
extern mach_port_t mach_task_self_;

static const void *(*pIOServiceMatching)(const char *);
static mach_port_t (*pIOServiceGetMatchingService)(mach_port_t, const void *);
static kern_return_t (*pIOServiceOpen)(mach_port_t, mach_port_t, uint32_t, io_connect_t *);
static kern_return_t (*pIOConnectCallMethod)(io_connect_t, uint32_t, const uint64_t *, uint32_t, const void *, size_t, uint64_t *, uint32_t *, void *, size_t *);
static kern_return_t (*pIOConnectMapMemory64)(io_connect_t, uint32_t, mach_port_t, uint64_t *, uint64_t *, uint32_t);
static kern_return_t (*pIOConnectUnmapMemory64)(io_connect_t, uint32_t, mach_port_t, uint64_t, uint64_t);

struct sweet_csf_info {	/* bsd/dev/sweet_mali_csf.h (patch 0425) */
	uint32_t gpu_id, csf_id, l2_features, core_features, tiler_features, mem_features, mmu_features, as_present;
	uint32_t thread_max_threads, thread_features, thread_max_workgroup, thread_max_barrier, texture_features[4];
	uint64_t shader_present, tiler_present, l2_present;
	uint32_t coherency_features, gpu_features;
	uint32_t iface_version, group_num, cs_per_group, cs_regs, cs_scoreboards, cs_features;
	uint64_t timestamp_freq;
	uint32_t panel_surface_id;	/* patch 0460: the framebuffer's panel surface (fSurface), 0 if none */
};

#define MAX_BO		4096
#define MAX_SYNC	4096
#define MAX_GRP		8
#define MAX_QUEUE	3	/* PanVK subqueues: vertex/tiler, fragment, compute (kernel CORE_CS_MAX/CSF_MAX_QUEUES) */
#define MAX_HEAP	8
#define HEAP_VA		0x800000000000ull	/* above Mesa's user half (panthor_kmod_dev_query_user_va_range) */
#define HEAP_STRIDE	0x100000000ull
#define MAP_OPTS	0x401u			/* kIOMapAnywhere | kIOMapWriteCombineCache */
#define MAP_OPTS_FIXED	0x20000400u		/* kIOMapOverwrite | kIOMapWriteCombineCache: map at the address we pass */

static pthread_mutex_t lk = PTHREAD_MUTEX_INITIALIZER;
static io_connect_t conn;
static int dev_fd = -1;
static struct sweet_csf_info info;
static struct { uint64_t size, mapsz; void *cpu; uint32_t surf, fgrp, fcs; uint64_t fseq, wmark; } bo[MAX_BO + 1];
/* Our own CPU-mapping arena. IOKit's kIOMapAnywhere allocator hands two live BOs the same user address (it does
 * not see the mmap arena and vice versa), so the shim picks the address itself: a monotonic range above the app's
 * mappings (load ~0x100000000, shared cache ~0x1xx000000), probed with mmap before it is handed to IOKit. */
#define BO_VA_BASE	0x600000000ull
static uint64_t bo_va_next = BO_VA_BASE;
/* Freed mapping ranges, reused newest-first (PanVK frees and re-allocates the per-command-buffer chunk BOs every
 * frame, ~328 KB/frame in the 1440x3120 panel path; a monotonic arena grew past 160 MB and died with EXC_GUARD). */
#define BO_FREE_MAX	512
static struct { uint64_t addr, size; } bo_free[BO_FREE_MAX];
static unsigned bo_free_n;

/* lk held: a range that is free in the mmap arena (IOKit no longer maps it) and big enough, or 0 */
static uint64_t bo_free_take(uint64_t need)
{
	for (unsigned i = bo_free_n; i > 0; i--) {
		unsigned k = i - 1;
		uint64_t addr = bo_free[k].addr, size = bo_free[k].size;
		void *probe;

		if (size < need) {
			continue;
		}
		probe = mmap((void *)(uintptr_t)addr, (size_t)need, PROT_NONE, MAP_ANON | MAP_PRIVATE, -1, 0);
		if (probe == MAP_FAILED) {
			continue;
		}
		if ((uint64_t)(uintptr_t)probe != addr) {	/* something else took it: drop the entry */
			munmap(probe, (size_t)need);
			bo_free[k] = bo_free[bo_free_n - 1];
			bo_free_n--;
			continue;
		}
		munmap(probe, (size_t)need);
		if (size - need >= 0x10000) {			/* keep the remainder */
			bo_free[k].addr = addr + need;
			bo_free[k].size = size - need;
		} else {
			bo_free[k] = bo_free[bo_free_n - 1];
			bo_free_n--;
		}
		return addr;
	}
	return 0;
}

/* lk held */
static void bo_free_put(uint64_t addr, uint64_t size)
{
	if (addr == 0 || size == 0) {
		return;
	}
	if (bo_free_n == BO_FREE_MAX) {
		bo_free[0] = bo_free[bo_free_n - 1];	/* drop the oldest */
		bo_free_n--;
	}
	bo_free[bo_free_n].addr = addr;
	bo_free[bo_free_n].size = size;
	bo_free_n++;
}   /* wmark: GPU writes submitted (dma-buf IMPORT with WRITE) */
/* surf: IOSurface id of an import (selector 11), else 0. fgrp/fseq: the BO's implicit fence (the dma-buf reservation of Linux), set by
 * DMA_BUF_IOCTL_IMPORT_SYNC_FILE on a prime fd of it; fgrp 0 = none */
#define MAX_SFD	32
static struct { int fd; uint32_t id; uint64_t size; } sfd[MAX_SFD];	/* registered stand-in fds; fd 0 = free (never a stand-in) */
/*
 * grp 0 = nothing pending. xp[]: earlier pending signals of OTHER queues on the same syncobj that must also land before it
 * counts as reached (a DRM timeline point waits for its whole fence chain). PanVK signals one queue syncobj from all three
 * subqueues per submit (points 1, 2, 3) and waits for the last point; keeping only the last (group, queue, seqno) made
 * vkQueueWaitIdle return when the compute subqueue was done while the fragment subqueue still ran, sweet_vk reset its
 * command pool, PanVK rewrote the stream the GPU was executing, and the subqueues' progress counters stopped matching
 * (FitnessWidget hang: fragment waited for compute > 8 with compute at 7; kernel repo log cycle-20261217T104438Z).
 * vdef: the value the main signal reached while xp[] entries were still pending.
 */
#define SO_XP 4
static struct { int used; uint32_t grp, cs; uint64_t seq, pend_val, val, vdef; unsigned xn; struct { uint32_t grp, cs; uint64_t seq; } xp[SO_XP]; } so[MAX_SYNC + 1];
static struct { int used; uint32_t nq; uint64_t last_seq[MAX_QUEUE]; } grp[MAX_GRP + 1];
static struct { int used; uint32_t bo; uint64_t va, size; } heap[MAX_HEAP + 1];

static int fail(int e) { errno = e; return -1; }

__attribute__((visibility("default"))) uint64_t sweet_drm_csf_arena_used(void) { return bo_va_next - BO_VA_BASE; }
uint32_t sweet_drm_csf_panel_id(void) { return info.panel_surface_id; }	/* patch 0460: framebuffer panel surface */
int sweet_drm_csf_log(const char *line, size_t n);	/* for the test: its result lines through the same path as the trace */
static int dbg_klog(const char *b, size_t n);
int sweet_drm_csf_log(const char *line, size_t n) { return dbg_klog(line, n); }

/* selector 10 of SweetMaliCSF (0426): one trace line through IOLog; -1 = not open yet or refused (the caller falls back to /dev/console) */
static int dbg_klog(const char *b, size_t n)
{
	if (!conn || !pIOConnectCallMethod || n == 0 || n > 255)
		return -1;
	return pIOConnectCallMethod(conn, 10, NULL, 0, b, n, NULL, NULL, NULL, NULL) ? -1 : 0;
}

/*
 * SWEET_CSF_STATS=1: user-client calls per selector, counted with the time spent in them, one line every 10 s through the kernel log
 * (1 boNew, 2 boClose, 3 vmBind, 4 vmUnbind, 7 submit, 8 wait). The iTensor Pixel 9 Pro port found CoreAnimation making ~115 BO
 * create / bind / unbind / destroy calls a frame at 70-100 us each (its Mesa patches 0012/0013); this tells whether we do the same.
 */
static int stats_on = -1;
static uint64_t st_n[16], st_ns[16], st_t0;

static uint64_t now_ns(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);	/* = Mesa's os_time_get_nano() */
	return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

static void stats_note(uint32_t sel, uint64_t ns)
{
	uint64_t t = now_ns();
	char b[240];
	int k;

	if (sel < 16) {
		st_n[sel]++;
		st_ns[sel] += ns;
	}
	if (st_t0 == 0)
		st_t0 = t;
	if (t - st_t0 < 10000000000ull)
		return;
	k = snprintf(b, sizeof(b), "sweet_drm_csf: [%d %s] calls in %llu ms: boNew %llu (%llu us) boClose %llu (%llu us) bind %llu (%llu us) "
	    "unbind %llu (%llu us) submit %llu (%llu us) wait %llu (%llu us)\n", (int)getpid(), getprogname(), (unsigned long long)((t - st_t0) / 1000000),
	    (unsigned long long)st_n[1], (unsigned long long)(st_ns[1] / 1000), (unsigned long long)st_n[2], (unsigned long long)(st_ns[2] / 1000),
	    (unsigned long long)st_n[3], (unsigned long long)(st_ns[3] / 1000), (unsigned long long)st_n[4], (unsigned long long)(st_ns[4] / 1000),
	    (unsigned long long)st_n[7], (unsigned long long)(st_ns[7] / 1000), (unsigned long long)st_n[8], (unsigned long long)(st_ns[8] / 1000));
	if (k > 0)
		(void)dbg_klog(b, (size_t)k < sizeof(b) ? (size_t)k : sizeof(b) - 1);
	memset(st_n, 0, sizeof(st_n));
	memset(st_ns, 0, sizeof(st_ns));
	st_t0 = t;
}

/* long-wait witness (2026-12-26): time spent inside selector 8 and its last results, read by so_wait_point */
static uint64_t w8_ns, w8_calls;
static uint32_t w8_last_kr, w8_last_g, w8_last_cs;
static uint64_t w8_last_seq, w8_last_to;

static kern_return_t call(uint32_t sel, const uint64_t *in, uint32_t nin, uint64_t *out, uint32_t nout)
{
	static unsigned traced;
	uint32_t n = nout;
	kern_return_t kr;
	int tr = sel != 8 && traced < 300;	/* d3 diagnostics: every user-client call except the wait poll, enter + return */

	if (tr) {
		traced++;
		trc("sweet_drm_csf: call %u sel %u in0 %#llx enter\n", traced, sel, nin ? (unsigned long long)in[0] : 0ull);
	}
	if (stats_on < 0) {
		const char *e = getenv("SWEET_CSF_STATS");

		stats_on = e && e[0] == '1';
	}
	if (stats_on) {
		uint64_t t0 = now_ns();

		kr = pIOConnectCallMethod(conn, sel, in, nin, NULL, 0, out, out ? &n : NULL, NULL, NULL);
		stats_note(sel, now_ns() - t0);
	} else {
		kr = pIOConnectCallMethod(conn, sel, in, nin, NULL, 0, out, out ? &n : NULL, NULL, NULL);
	}
	if (tr)
		trc("sweet_drm_csf: call sel %u -> %#x\n", sel, kr);
	return kr;
}

static kern_return_t call8(const uint64_t *in);
/* a blocking CPU wait outside so_wait_point (10 s timeout); logs when it took over 1 s (long-wait witness) */
static kern_return_t call8_block(const char *where, const uint64_t *in)
{
	static unsigned n;
	uint64_t t0 = now_ns();
	kern_return_t kr = call8(in);
	uint64_t ns = now_ns() - t0;

	if (ns >= 1000000000ull && n < 20) {
		n++;
		dbg("sweet_drm_csf: [%d %s] long wait %s: grp %llu cs %llu seq %llu took %llu ms -> %#x\n", (int)getpid(), getprogname(), where,
		    (unsigned long long)in[0], (unsigned long long)in[3], (unsigned long long)in[1], (unsigned long long)(ns / 1000000), (uint32_t)kr);
	}
	return kr;
}

/* selector 8 with the long-wait witness's bookkeeping */
static kern_return_t call8(const uint64_t *in)
{
	uint64_t t0 = now_ns();
	kern_return_t kr = call(8, in, 4, NULL, 0);

	w8_ns += now_ns() - t0;
	w8_calls++;
	w8_last_kr = (uint32_t)kr;
	w8_last_g = (uint32_t)in[0];
	w8_last_seq = in[1];
	w8_last_to = in[2];
	w8_last_cs = (uint32_t)in[3];
	return kr;
}

static int kr_errno(kern_return_t kr)
{
	switch ((uint32_t)kr) {
	case 0: return 0;
	case 0xe00002d6: return ETIMEDOUT;	/* kIOReturnTimeout */
	case 0xe00002bd: return ENOMEM;		/* kIOReturnNoMemory */
	case 0xe00002be: return ENOSPC;		/* kIOReturnNoResources */
	case 0xe00002d5: return EBUSY;		/* kIOReturnBusy */
	default: return EINVAL;
	}
}

static int open_client(void)
{
	void *k;
	mach_port_t svc;

	if (conn)
		return 0;
	k = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
	if (!k)
		return fail(ENODEV);
	pIOServiceMatching = (const void *(*)(const char *))dlsym(k, "IOServiceMatching");
	pIOServiceGetMatchingService = (mach_port_t (*)(mach_port_t, const void *))dlsym(k, "IOServiceGetMatchingService");
	pIOServiceOpen = (kern_return_t (*)(mach_port_t, mach_port_t, uint32_t, io_connect_t *))dlsym(k, "IOServiceOpen");
	pIOConnectCallMethod = (kern_return_t (*)(io_connect_t, uint32_t, const uint64_t *, uint32_t, const void *, size_t, uint64_t *, uint32_t *, void *, size_t *))
	    dlsym(k, "IOConnectCallMethod");
	pIOConnectMapMemory64 = (kern_return_t (*)(io_connect_t, uint32_t, mach_port_t, uint64_t *, uint64_t *, uint32_t))dlsym(k, "IOConnectMapMemory64");
	pIOConnectUnmapMemory64 = (kern_return_t (*)(io_connect_t, uint32_t, mach_port_t, uint64_t, uint64_t))dlsym(k, "IOConnectUnmapMemory64");
	if (!pIOServiceMatching || !pIOServiceGetMatchingService || !pIOServiceOpen || !pIOConnectCallMethod || !pIOConnectMapMemory64 || !pIOConnectUnmapMemory64)
		return fail(ENODEV);
	svc = pIOServiceGetMatchingService(0, pIOServiceMatching("SweetMaliCSF"));
	if (!svc || pIOServiceOpen(svc, mach_task_self_, 0, &conn))
		return fail(ENODEV);
	{
		size_t sz = sizeof(info);

		if (pIOConnectCallMethod(conn, 0, NULL, 0, NULL, 0, NULL, NULL, &info, &sz))
			return fail(ENODEV);
		/* M4b-2 probe: the panel surface the framebuffer scans out, and its geometry through the import path. */
		if (info.panel_surface_id) {
			uint64_t in = info.panel_surface_id, out[6] = { 0 };

			dbg("sweet_drm_csf: panel surface id %u\n", info.panel_surface_id);
			if (call(11, &in, 1, out, 6) == 0)
				dbg("sweet_drm_csf: panel surface %u: bo %llu len %#llx bpr %llu %llux%llu fmt %#llx\n", info.panel_surface_id,
				    (unsigned long long)out[0], (unsigned long long)out[1], (unsigned long long)out[2], (unsigned long long)out[3],
				    (unsigned long long)out[4], (unsigned long long)out[5]);
			else
				dbg("sweet_drm_csf: panel surface %u import refused\n", info.panel_surface_id);
		} else {
			dbg("sweet_drm_csf: no panel surface id in the CSF query\n");
		}
	}
	return 0;
}

/* the "device fd" Mesa dup()s: /dev/null, after the user client opened */
int sweet_drm_csf_open(void)
{
	pthread_mutex_lock(&lk);
	if (open_client() != 0) {
		pthread_mutex_unlock(&lk);
		return -1;
	}
	if (dev_fd < 0)
		dev_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
	pthread_mutex_unlock(&lk);
	return dev_fd;
}

/* ---- syncobjs ---- */
/* 0 = signalled, 1 = still pending (poll again), -1 = the kernel refused the (group, queue, seqno) */
static void mq_sync_dump(const char *why);
static int so_xpoll(uint32_t h, uint64_t timeout_us)	/* poll the extra pending signals; returns how many are still pending */
{
	unsigned k = 0;

	for (unsigned i = 0; i < so[h].xn; i++) {
		uint64_t in[4] = { so[h].xp[i].grp, so[h].xp[i].seq, k == 0 ? timeout_us : 0, so[h].xp[i].cs };
		kern_return_t kr = call8(in);

		if ((uint32_t)kr == 0xe00002d6u)
			so[h].xp[k++] = so[h].xp[i];	/* still running: keep (an unknown seqno counts as long done) */
	}
	so[h].xn = k;
	return (int)k;
}

/* queue an extra pending signal; with the list full the oldest is waited for on the CPU first */
static void so_xpush(uint32_t h, uint32_t g, uint32_t cs, uint64_t seq)
{
	if (so[h].xn == SO_XP) {
		uint64_t in[4] = { so[h].xp[0].grp, so[h].xp[0].seq, 10000000, so[h].xp[0].cs };

		(void)call8_block("xpush (pending list full)", in);
		memmove(&so[h].xp[0], &so[h].xp[1], sizeof(so[h].xp[0]) * (SO_XP - 1));
		so[h].xn--;
	}
	so[h].xp[so[h].xn].grp = g;
	so[h].xp[so[h].xn].cs = cs;
	so[h].xp[so[h].xn].seq = seq;
	so[h].xn++;
}

static __thread int so_unlock_ok;	/* set by drmSyncobjWait / TimelineWait: so_poll may drop lk for the kernel wait */

static int so_poll(uint32_t h, uint64_t timeout_us)
{
	uint64_t in[4];
	kern_return_t kr = 0;
	int xpending = so[h].xn ? so_xpoll(h, timeout_us) : 0;

	if (so[h].grp) {
		in[0] = so[h].grp;
		in[1] = so[h].seq;
		in[2] = xpending ? 0 : timeout_us;
		in[3] = so[h].cs;
		if (so_unlock_ok && in[2] != 0) {
			/*
			 * drmSyncobjWait / TimelineWait only (2026-12-26): the kernel wait runs without lk, so a second thread (SweetMetal's
			 * completion queue waiting for a fence) no longer stops the render thread's submits for the whole wait. The syncobj
			 * may change meanwhile: its result is used only if it still names the same job.
			 */
			pthread_mutex_unlock(&lk);
			kr = call8(in);
			pthread_mutex_lock(&lk);
			if (!so[h].used || so[h].grp != (uint32_t)in[0] || so[h].seq != in[1] || so[h].cs != (uint32_t)in[3])
				return (so[h].grp || so[h].xn) ? 1 : 0;
		} else {
			kr = call8(in);
		}
		if (kr == 0) {
			if (xpending) {
				if (so[h].pend_val > so[h].vdef)
					so[h].vdef = so[h].pend_val;
			} else {
				so[h].val = so[h].pend_val;
			}
			so[h].grp = 0;
		} else if ((uint32_t)kr != 0xe00002d6u) {
			return -1;	/* EINVAL: no job with that seqno on that queue, polling cannot help */
		}
	}
	if (!xpending && so[h].vdef) {
		if (so[h].vdef > so[h].val)
			so[h].val = so[h].vdef;
		so[h].vdef = 0;
	}
	if (!so[h].grp && !xpending)
		return 0;
	{	/* kIOReturnTimeout: the job has not landed yet */
		static uint64_t key, since;
		static int dumped;
		uint64_t k = ((uint64_t)so[h].grp << 56) | ((uint64_t)so[h].cs << 48) | so[h].seq, t = now_ns();

		if (k != key) {
			key = k;
			since = t;
			dumped = 0;
		} else if (!dumped && t - since > 3000000000ull) {
			dumped = 1;
			mq_sync_dump("job pending over 3 s");
		}
	}
	return 1;
}

/*
 * DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE: the point only has to have a fence attached (submitted), not be signaled (drm.h:926).
 * Mesa's panthor_kmod_vm_sync_unlock asserts exactly that with a zero timeout right after GROUP_SUBMIT; treating it as a real
 * wait failed whenever the job had not finished within the call, and the test aborted (runs 2026-11-26 195929Z, 201750Z,
 * 202721Z, each time right at a stalled job). Caller holds lk.
 */
static int so_available(uint32_t h, uint64_t point)
{
	if (h == 0 || h > MAX_SYNC || !so[h].used)
		return fail(EINVAL);
	if (so[h].val >= point || (so[h].grp && so[h].pend_val >= point))
		return 0;
	return fail(ETIME);
}

static void mq_sync_dump(const char *why);
/*
 * Long-wait witness (2026-12-26, run cycle-20261226T213914Z: backboardd stood ~10 s twice in so_wait_point with no kernel stall
 * line): a CPU wait over 1 s logs how long of it was spent inside the kernel's wait (selector 8), how many polls it took and the
 * last poll's result, so a GPU job that runs long (kernel time ~ wall time) and a poll that returns at once (spinning) can be told apart.
 */
static void so_wait_witness(const char *how, uint32_t h, uint64_t point, uint64_t t0, uint64_t ns0, uint64_t calls0)
{
	static unsigned n;
	uint64_t wall = now_ns() - t0;

	if (wall < 1000000000ull || n >= 40)
		return;
	n++;
	dbg("sweet_drm_csf: [%d %s] long wait %s: so %u point %llu after %llu ms, %llu ms in the kernel wait over %llu polls; val %llu "
	    "pending grp %u cs %u seq %llu -> %llu, xn %u; last poll grp %u cs %u seq %llu timeout %llu us -> %#x\n", (int)getpid(), getprogname(),
	    how, h, (unsigned long long)point, (unsigned long long)(wall / 1000000), (unsigned long long)((w8_ns - ns0) / 1000000),
	    (unsigned long long)(w8_calls - calls0), (unsigned long long)so[h].val, so[h].grp, so[h].cs, (unsigned long long)so[h].seq,
	    (unsigned long long)so[h].pend_val, so[h].xn, w8_last_g, w8_last_cs, (unsigned long long)w8_last_seq,
	    (unsigned long long)w8_last_to, w8_last_kr);
}

static int so_wait_point_inner(uint32_t h, uint64_t point, uint64_t abs_ns);
static int so_wait_point(uint32_t h, uint64_t point, uint64_t abs_ns)
{
	uint64_t t0 = now_ns(), ns0 = w8_ns, calls0 = w8_calls;
	int r = so_wait_point_inner(h, point, abs_ns);

	so_wait_witness(r == 0 ? "done" : "FAILED", h, point, t0, ns0, calls0);
	return r;
}

static int so_wait_point_inner(uint32_t h, uint64_t point, uint64_t abs_ns)
{
	uint64_t t0 = now_ns();
	int dumped = 0;

	for (;;) {
		uint64_t t = now_ns(), us;

		if (h == 0 || h > MAX_SYNC || !so[h].used)
			return fail(EINVAL);
		if (so[h].val >= point && !so[h].xn && !(so[h].grp && so[h].pend_val <= so[h].val))
			return 0;
		if (!so[h].grp && !so[h].xn)
			return fail(ETIME);	/* nothing pending that could reach the point */
		us = abs_ns > t ? (abs_ns - t) / 1000 : 0;
		trc("sweet_drm_csf: wait so %u point %llu val %llu pending grp %u cs %u seq %llu -> %llu, poll %llu us\n", h, (unsigned long long)point,
		    (unsigned long long)so[h].val, so[h].grp, so[h].cs, (unsigned long long)so[h].seq, (unsigned long long)so[h].pend_val,
		    (unsigned long long)(us > 1000000 ? 1000000 : us));
		if (so_poll(h, us > 1000000 ? 1000000 : us) < 0) {
			dbg("sweet_drm_csf: wait so %u point %llu: kernel refused grp %u cs %u seq %llu\n", h, (unsigned long long)point,
			    so[h].grp, so[h].cs, (unsigned long long)so[h].seq);
			return fail(EINVAL);
		}
		if (so[h].val >= point && !so[h].xn)
			return 0;
		if (!dumped && now_ns() - t0 > 3000000000ull) {
			dumped = 1;
			mq_sync_dump("CPU wait over 3 s");
		}
		if (now_ns() >= abs_ns)
			return fail(ETIME);
	}
}

int drmSyncobjCreate(int fd, uint32_t flags, uint32_t *handle)
{
	(void)fd;
	pthread_mutex_lock(&lk);
	for (uint32_t h = 1; h <= MAX_SYNC; h++)
		if (!so[h].used) {
			memset(&so[h], 0, sizeof(so[h]));
			so[h].used = 1;
			so[h].val = (flags & DRM_SYNCOBJ_CREATE_SIGNALED) ? 1 : 0;
			*handle = h;
			pthread_mutex_unlock(&lk);
			return 0;
		}
	pthread_mutex_unlock(&lk);
	return fail(ENOSPC);
}

int drmSyncobjDestroy(int fd, uint32_t h)
{
	(void)fd;
	if (h == 0 || h > MAX_SYNC)
		return fail(EINVAL);
	so[h].used = 0;
	return 0;
}

int drmSyncobjWait(int fd, uint32_t *handles, unsigned n, int64_t timeout_nsec, unsigned flags, uint32_t *first)
{
	(void)fd;
	trc("sweet_drm_csf: SyncobjWait n %u h0 %u abs %lld now %llu flags %#x\n", n, n ? handles[0] : 0, (long long)timeout_nsec,
	    (unsigned long long)now_ns(), flags);
	for (unsigned i = 0; i < n; i++) {
		pthread_mutex_lock(&lk);
		so_unlock_ok = 1;
		int r = (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) ? so_available(handles[i], 1) :
		    so_wait_point(handles[i], 1, (uint64_t)timeout_nsec);
		so_unlock_ok = 0;
		pthread_mutex_unlock(&lk);
		if (r == 0 && !(flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL)) {
			if (first)
				*first = i;
			return 0;
		}
		if (r != 0 && (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL))
			return -errno;	/* libdrm returns -errno (panthor_kmod tests ret != -ETIME) */
	}
	if (first)
		*first = 0;
	return (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL) ? 0 : (errno = ETIME, -ETIME);
}

int drmSyncobjTimelineWait(int fd, uint32_t *handles, uint64_t *points, unsigned n, int64_t timeout_nsec, unsigned flags, uint32_t *first)
{
	(void)fd;
	trc("sweet_drm_csf: SyncobjTimelineWait n %u h0 %u p0 %llu abs %lld now %llu flags %#x\n", n, n ? handles[0] : 0,
	    (unsigned long long)(n && points ? points[0] : 0), (long long)timeout_nsec, (unsigned long long)now_ns(), flags);
	for (unsigned i = 0; i < n; i++) {
		pthread_mutex_lock(&lk);
		so_unlock_ok = 1;
		int r = (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_AVAILABLE) ? so_available(handles[i], points ? points[i] : 1) :
		    so_wait_point(handles[i], points ? points[i] : 1, (uint64_t)timeout_nsec);
		so_unlock_ok = 0;
		pthread_mutex_unlock(&lk);
		if (r == 0 && !(flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL)) {
			if (first)
				*first = i;
			return 0;
		}
		if (r != 0 && (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL))
			return -errno;	/* libdrm returns -errno (panthor_kmod tests ret != -ETIME) */
	}
	if (first)
		*first = 0;
	return (flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL) ? 0 : (errno = ETIME, -ETIME);
}

int drmSyncobjReset(int fd, const uint32_t *handles, uint32_t n)
{
	(void)fd;
	for (uint32_t i = 0; i < n; i++)
		if (handles[i] && handles[i] <= MAX_SYNC) {
			so[handles[i]].val = 0;
			so[handles[i]].grp = 0;
			so[handles[i]].xn = 0;
			so[handles[i]].vdef = 0;
		}
	return 0;
}

int drmSyncobjSignal(int fd, const uint32_t *handles, uint32_t n)
{
	(void)fd;
	for (uint32_t i = 0; i < n; i++)
		if (handles[i] && handles[i] <= MAX_SYNC) {
			so[handles[i]].val = so[handles[i]].val ? so[handles[i]].val : 1;
			so[handles[i]].grp = 0;
			so[handles[i]].xn = 0;
		}
	return 0;
}

int drmSyncobjTimelineSignal(int fd, const uint32_t *handles, uint64_t *points, uint32_t n)
{
	(void)fd;
	for (uint32_t i = 0; i < n; i++)
		if (handles[i] && handles[i] <= MAX_SYNC && points[i] > so[handles[i]].val) {
			so[handles[i]].val = points[i];
			so[handles[i]].grp = 0;
		}
	return 0;
}

int drmSyncobjQuery2(int fd, uint32_t *handles, uint64_t *points, uint32_t n, uint32_t flags)
{
	(void)fd;
	(void)flags;
	pthread_mutex_lock(&lk);
	for (uint32_t i = 0; i < n; i++) {
		if (!handles[i] || handles[i] > MAX_SYNC) {
			pthread_mutex_unlock(&lk);
			return fail(EINVAL);
		}
		if (so_poll(handles[i], 0) < 0) {
			pthread_mutex_unlock(&lk);
			return fail(EINVAL);
		}
		points[i] = so[handles[i]].val;
	}
	pthread_mutex_unlock(&lk);
	return 0;
}

int drmSyncobjQuery(int fd, uint32_t *handles, uint64_t *points, uint32_t n)
{
	return drmSyncobjQuery2(fd, handles, points, n, 0);
}

int drmSyncobjTransfer(int fd, uint32_t dst, uint64_t dst_point, uint32_t src, uint64_t src_point, uint32_t flags)
{
	(void)fd;
	(void)src_point;
	(void)flags;
	if (!dst || dst > MAX_SYNC || !src || src > MAX_SYNC)
		return fail(EINVAL);
	pthread_mutex_lock(&lk);
	trc("sweet_drm_csf: transfer so %u p%llu -> so %u p%llu: src val %llu pending grp %u cs %u seq %llu -> %llu\n", src, (unsigned long long)src_point,
	    dst, (unsigned long long)dst_point, (unsigned long long)so[src].val, so[src].grp, so[src].cs, (unsigned long long)so[src].seq,
	    (unsigned long long)so[src].pend_val);
	if (so[src].grp || so[src].xn) {
		/* the whole chain moves: dst is reached when every pending signal of src has landed */
		memcpy(so[dst].xp, so[src].xp, sizeof(so[dst].xp));
		so[dst].xn = so[src].xn;
		so[dst].vdef = 0;
		if (so[src].grp) {
			so[dst].grp = so[src].grp;
			so[dst].cs = so[src].cs;
			so[dst].seq = so[src].seq;
		} else {	/* main already landed: the newest extra carries dst's point */
			so[dst].xn--;
			so[dst].grp = so[dst].xp[so[dst].xn].grp;
			so[dst].cs = so[dst].xp[so[dst].xn].cs;
			so[dst].seq = so[dst].xp[so[dst].xn].seq;
		}
		so[dst].pend_val = dst_point ? dst_point : 1;
	} else {
		uint64_t v = dst_point ? dst_point : 1;

		/* the source point is already signaled: so is dst. Clear an older pending job too, or a later export/wait still sees
		 * that one (run 202721Z: ctx->syncobj kept seq 2 after the transfer of a finished seq 3, the fence waited on seq 2) */
		if (v > so[dst].val)
			so[dst].val = v;
		so[dst].grp = 0;
		so[dst].cs = 0;
		so[dst].xn = 0;
	}
	pthread_mutex_unlock(&lk);
	return 0;
}

int drmSyncobjHandleToFD(int fd, uint32_t h, int *o) { (void)fd; (void)h; (void)o; return fail(ENOSYS); }
int drmSyncobjFDToHandle(int fd, int o, uint32_t *h) { (void)fd; (void)o; (void)h; return fail(ENOSYS); }
/*
 * Sync files. Linux hands out a dma-fence fd; here a sync file is the read end of a pipe (unique inode, so a reused fd number cannot
 * match an old entry) plus a snapshot of the exported syncobj's state: pending on (group, seqno) or already signaled. Mesa's only use
 * so far is panfrost_fence_create: export ctx->syncobj, import into a fresh binary syncobj, close the fd, wait on the syncobj
 * (pan_fence.c). Without it every fence was NULL and the compute test failed with "export failed" (run 2026-11-26).
 */
#define MAX_SYNCFILE 64
static struct { int fd; ino_t ino; uint32_t grp, cs; uint64_t seq; int signaled; } sf[MAX_SYNCFILE];
static unsigned sf_next;

/* a new stand-in fd: the read end of a pipe (its inode tells a reused fd number apart); *ino its inode. 0 or -1 + errno */
static int standin_fd(int *out, ino_t *ino)
{
	int pfd[2];
	struct stat st;

	if (pipe(pfd) != 0)
		return -1;
	close(pfd[1]);
	if (fstat(pfd[0], &st) != 0) {
		close(pfd[0]);
		return -1;
	}
	*out = pfd[0];
	*ino = st.st_ino;
	return 0;
}

/* lk held: record a sync file for (grp, queue, seq); grp 0 = signaled */
static void sf_record(int fd, ino_t ino, uint32_t g, uint32_t cs, uint64_t seq)
{
	unsigned i = sf_next++ % MAX_SYNCFILE;

	sf[i].fd = fd;
	sf[i].ino = ino;
	sf[i].grp = g;
	sf[i].cs = cs;
	sf[i].seq = seq;
	sf[i].signaled = !g;
}

/* lk held: index of the sync file behind fd, or -1 */
static int sf_find(int fd)
{
	struct stat st;

	if (fd < 0 || fstat(fd, &st) != 0)
		return -1;
	/* newest first: Darwin hands a closed pipe's inode out again (run e4d 20261127T102734Z: an older record with the same fd number and
	 * inode answered first, its BO was gone -> EBADF -> panfrost_batch_submit failed, the panel twin blits were dropped) */
	for (unsigned k = 1; k <= MAX_SYNCFILE; k++) {
		int i = (int)((sf_next - k) % MAX_SYNCFILE);

		if (sf[i].ino != 0 && sf[i].fd == fd && sf[i].ino == st.st_ino)
			return i;
	}
	return -1;
}

int drmSyncobjExportSyncFile(int fd, uint32_t h, int *s)
{
	int nfd;
	ino_t ino;

	(void)fd;
	if (!h || h > MAX_SYNC || !s)
		return fail(EINVAL);
	if (standin_fd(&nfd, &ino) != 0)
		return -1;
	pthread_mutex_lock(&lk);
	if (!so[h].used) {
		pthread_mutex_unlock(&lk);
		close(nfd);
		return fail(EINVAL);
	}
	/* nothing pending: the fence is complete (a never-submitted context counts as idle) */
	sf_record(nfd, ino, so[h].grp, so[h].cs, so[h].seq);
	trc("sweet_drm_csf: export so %u -> syncfile fd %d grp %u seq %llu\n", h, nfd, so[h].grp, (unsigned long long)so[h].seq);
	pthread_mutex_unlock(&lk);
	*s = nfd;
	return 0;
}

int drmSyncobjImportSyncFile(int fd, uint32_t h, int s)
{
	int i;

	(void)fd;
	if (!h || h > MAX_SYNC)
		return fail(EINVAL);
	pthread_mutex_lock(&lk);
	i = sf_find(s);
	if (i < 0 || !so[h].used) {
		pthread_mutex_unlock(&lk);
		dbg("sweet_drm_csf: import syncfile fd %d: %s\n", s, i < 0 ? "not one of ours" : "bad syncobj");
		return fail(EINVAL);
	}
	/* binary semantics, as a dma-fence import into a syncobj: point 1 once the snapshot's job is done */
	if (sf[i].signaled) {
		so[h].val = so[h].val ? so[h].val : 1;
		so[h].grp = 0;
	} else {
		so[h].grp = sf[i].grp;
		so[h].cs = sf[i].cs;
		so[h].seq = sf[i].seq;
		so[h].pend_val = 1;
	}
	trc("sweet_drm_csf: import syncfile fd %d -> so %u grp %u seq %llu\n", s, h, so[h].grp, (unsigned long long)so[h].seq);
	pthread_mutex_unlock(&lk);
	return 0;
}

/* ---- prime export: stand-in dma-buf fds with an implicit fence per BO ---- */
#define MAX_PRIME	64
static struct { int fd; ino_t ino; uint32_t h; } pf[MAX_PRIME];
static unsigned pf_next;

int drmPrimeHandleToFD(int fd, uint32_t h, uint32_t f, int *p)
{
	int nfd;
	ino_t ino;
	unsigned i;

	(void)fd;
	(void)f;
	if (!p || h == 0 || h > MAX_BO)
		return fail(EINVAL);
	if (standin_fd(&nfd, &ino) != 0)
		return -1;
	pthread_mutex_lock(&lk);
	if (!bo[h].size) {
		pthread_mutex_unlock(&lk);
		close(nfd);
		return fail(ENOENT);
	}
	i = pf_next++ % MAX_PRIME;
	pf[i].fd = nfd;
	pf[i].ino = ino;
	pf[i].h = h;
	pthread_mutex_unlock(&lk);
	*p = nfd;
	return 0;
}

/* lk held: BO handle behind a stand-in dma-buf fd, or 0 */
static uint32_t pf_bo(int fd)
{
	struct stat st;

	if (fd < 0 || fstat(fd, &st) != 0)
		return 0;
	for (unsigned k = 1; k <= MAX_PRIME; k++) {	/* newest first, see sf_find */
		int i = (int)((pf_next - k) % MAX_PRIME);

		if (pf[i].ino != 0 && pf[i].fd == fd && pf[i].ino == st.st_ino)
			return bo[pf[i].h].size ? pf[i].h : 0;
	}
	return 0;
}

/* DMA_BUF_IOCTL_EXPORT_SYNC_FILE / IMPORT_SYNC_FILE on a stand-in dma-buf fd */
static int dmabuf_ioctl(int fd, unsigned long request, void *arg)
{
	uint32_t h;
	int nfd, i;
	ino_t ino;

	if (request == DMA_BUF_IOCTL_EXPORT_SYNC_FILE && standin_fd(&nfd, &ino) != 0)
		return -1;
	pthread_mutex_lock(&lk);
	h = pf_bo(fd);
	if (!h) {
		pthread_mutex_unlock(&lk);
		if (request == DMA_BUF_IOCTL_EXPORT_SYNC_FILE)
			close(nfd);
		dbg("sweet_drm_csf: dma-buf ioctl %#lx on fd %d: not a prime fd of ours\n", request, fd);
		return fail(EBADF);
	}
	if (request == DMA_BUF_IOCTL_EXPORT_SYNC_FILE) {
		sf_record(nfd, ino, bo[h].fgrp, bo[h].fcs, bo[h].fseq);
		((struct dma_buf_export_sync_file *)arg)->fd = nfd;
		trc("sweet_drm_csf: dma-buf export bo %u -> syncfile fd %d grp %u seq %llu\n", h, nfd, bo[h].fgrp, (unsigned long long)bo[h].fseq);
		pthread_mutex_unlock(&lk);
		return 0;
	}
	i = sf_find(((struct dma_buf_import_sync_file *)arg)->fd);
	if (i < 0) {
		pthread_mutex_unlock(&lk);
		return fail(EINVAL);
	}
	if (((struct dma_buf_import_sync_file *)arg)->flags & DMA_BUF_SYNC_WRITE)
		bo[h].wmark++;	/* panel twins (eagl_mesa pt_refresh): a submitted GPU write to this surface */
	if (!sf[i].signaled) {
		/* one fence per BO: a pending fence of another group is waited for on the CPU before it is replaced (stays correct, rare) */
		if (bo[h].fgrp && (bo[h].fgrp != sf[i].grp || bo[h].fcs != sf[i].cs)) {
			uint64_t in[4] = { bo[h].fgrp, bo[h].fseq, 10000000, bo[h].fcs };

			(void)call8_block("BO fence replaced", in);
		}
		if (bo[h].fgrp != sf[i].grp || bo[h].fcs != sf[i].cs || sf[i].seq > bo[h].fseq) {
			bo[h].fgrp = sf[i].grp;
			bo[h].fcs = sf[i].cs;
			bo[h].fseq = sf[i].seq;
		}
	}
	trc("sweet_drm_csf: dma-buf import syncfile -> bo %u grp %u seq %llu\n", h, bo[h].fgrp, (unsigned long long)bo[h].fseq);
	pthread_mutex_unlock(&lk);
	return 0;
}

/* ---- IOSurface import (selector 11) ---- */
int sweet_drm_csf_register_surface(int fd, uint32_t id, uint64_t size)
{
	int slot = -1;

	if (fd <= 0 || id == 0 || size == 0 || (uint64_t)lseek(fd, 0, SEEK_END) != size)
		return -EINVAL;		/* lseek(SEEK_END) is the size Mesa will see */
	pthread_mutex_lock(&lk);
	for (int i = 0; i < MAX_SFD; i++) {
		if (sfd[i].fd == fd) {
			slot = i;	/* re-registration of the same fd (a pooled stand-in) */
			break;
		}
		if (slot < 0 && sfd[i].fd == 0)
			slot = i;
	}
	if (slot >= 0) {
		sfd[slot].fd = fd;
		sfd[slot].id = id;
		sfd[slot].size = size;
	}
	pthread_mutex_unlock(&lk);
	return slot >= 0 ? 0 : -ENOSPC;
}

void sweet_drm_csf_unregister_surface(int fd)
{
	pthread_mutex_lock(&lk);
	for (int i = 0; i < MAX_SFD; i++)
		if (sfd[i].fd == fd)
			sfd[i].fd = 0;
	pthread_mutex_unlock(&lk);
}

/* lk held: handle of the live import of surface `id`, or 0 */
static uint32_t surf_bo(uint32_t id)
{
	for (uint32_t h = 1; id && h <= MAX_BO; h++)
		if (bo[h].size && bo[h].surf == id)
			return h;
	return 0;
}

int drmPrimeFDToHandle(int fd, int p, uint32_t *h)
{
	uint64_t in, out[6];
	uint32_t id = 0, nh;
	uint64_t size = 0;
	kern_return_t kr;

	(void)fd;
	if (!h)
		return fail(EINVAL);
	if (!conn && open_client() != 0)
		return -1;
	pthread_mutex_lock(&lk);
	for (int i = 0; i < MAX_SFD; i++)
		if (p > 0 && sfd[i].fd == p) {
			id = sfd[i].id;
			size = sfd[i].size;
		}
	if (!id) {
		pthread_mutex_unlock(&lk);
		dbg("sweet_drm_csf: PrimeFDToHandle: fd %d is not a registered surface\n", p);
		return fail(EINVAL);
	}
	nh = surf_bo(id);
	if (!nh) {
		in = id;
		kr = call(11, &in, 1, out, 6);
		if (kr || out[0] == 0 || out[0] > MAX_BO) {
			pthread_mutex_unlock(&lk);
			dbg("sweet_drm_csf: importSurface %u -> %#x\n", id, kr);
			return fail(kr ? kr_errno(kr) : ENOSPC);
		}
		nh = (uint32_t)out[0];
		bo[nh].size = out[1];
		bo[nh].cpu = NULL;
		bo[nh].surf = id;
		dbg("sweet_drm_csf: importSurface %u -> bo %u len %#llx bpr %llu %llux%llu fmt %#llx\n", id, nh, (unsigned long long)out[1],
		    (unsigned long long)out[2], (unsigned long long)out[3], (unsigned long long)out[4], (unsigned long long)out[5]);
	}
	if (size > bo[nh].size) {
		pthread_mutex_unlock(&lk);
		return fail(EINVAL);	/* Mesa would size the buffer from lseek() beyond what the kernel mapped */
	}
	*h = nh;
	pthread_mutex_unlock(&lk);
	return 0;
}

/* diagnostics (run d7): for every live group, is its last submitted job done right now? "g1 seq 41 done, ..." into buf */
int sweet_drm_csf_idle_report(char *buf, size_t n)
{
	size_t o = 0;

	if (n)
		buf[0] = 0;
	pthread_mutex_lock(&lk);
	for (uint32_t g = 1; g <= MAX_GRP && o + 64 < n; g++) {
		if (!grp[g].used)
			continue;
		for (uint32_t cs = 0; cs < MAX_QUEUE && o + 64 < n; cs++) {
			uint64_t in[4] = { g, grp[g].last_seq[cs], 0, cs };
			kern_return_t kr;

			if (!grp[g].last_seq[cs])
				continue;
			kr = call(8, in, 4, NULL, 0);
			o += (size_t)snprintf(buf + o, n - o, "%sg%u q%u seq %llu %s", o ? ", " : "", g, cs,
			    (unsigned long long)grp[g].last_seq[cs], kr == 0 ? "done" : "PENDING");
		}
	}
	pthread_mutex_unlock(&lk);
	return 0;
}

/* number of GPU writes submitted to imported surface `id` so far (0 if not imported); for the panel twins (run e6: a frame whose batch was
 * submitted before CA's glFlush was missed by the writer-table probe and the panel jumped back one frame) */
uint64_t sweet_drm_csf_surface_wmark(uint32_t id)
{
	uint64_t m;

	pthread_mutex_lock(&lk);
	m = bo[surf_bo(id)].wmark;
	pthread_mutex_unlock(&lk);
	return m;
}

/* CPU clean+invalidate of an imported surface (selector 9): before the CPU reads what the GPU wrote, after it wrote what the GPU reads */
int sweet_drm_csf_surface_sync(uint32_t id)
{
	uint64_t in;
	int r;

	pthread_mutex_lock(&lk);
	in = surf_bo(id);
	r = in ? kr_errno(call(9, &in, 1, NULL, 0)) : ENOENT;
	pthread_mutex_unlock(&lk);
	return -r;
}

int drmGetCap(int fd, uint64_t cap, uint64_t *value)
{
	(void)fd;
	*value = (cap == DRM_CAP_SYNCOBJ || cap == DRM_CAP_SYNCOBJ_TIMELINE) ? 1 : 0;
	return 0;
}

drmVersionPtr drmGetVersion(int fd)
{
	drmVersionPtr v = calloc(1, sizeof(*v));

	(void)fd;
	if (!v)
		return NULL;
	v->version_major = 1;
	v->version_minor = 0;
	v->name = strdup("panthor");
	v->name_len = 7;
	v->date = strdup("20261121");
	v->date_len = 8;
	v->desc = strdup("PixOS SweetMaliCSF");
	v->desc_len = (int)strlen(v->desc);
	return v;
}

void drmFreeVersion(drmVersionPtr v)
{
	if (!v)
		return;
	free(v->name);
	free(v->date);
	free(v->desc);
	free(v);
}

int drmCloseBufferHandle(int fd, uint32_t h)
{
	uint64_t in = h;

	(void)fd;
	if (h == 0 || h > MAX_BO)
		return fail(EINVAL);
	pthread_mutex_lock(&lk);
	{
		static unsigned nclose;

		if (nclose++ < 2000)
			dbg("sweet_drm_csf: close bo %u addr %p mapsz %#llx need %#llx\n", h, bo[h].cpu,
			    (unsigned long long)bo[h].mapsz, (unsigned long long)bo[h].size);
	}
	/*
	 * Do NOT unmap here (M5 experiment): unmapping a fixed-address mapping left the kernel's deallocate
	 * over a hole (EXC_GUARD at 0x601600000 on CA's 16 KB buffers), even without address reuse and with
	 * a size guard. Keeping the mapping until the user client closes cannot create a hole; the cost is
	 * arena growth per ever-mapped BO.
	 */
	if (bo[h].cpu && bo[h].size != 0) {
		static unsigned nkeep;

		if (nkeep++ < 32)
			dbg("sweet_drm_csf: close bo %u: mapping %p size %#llx kept\n", h, bo[h].cpu,
			    (unsigned long long)(bo[h].mapsz ? bo[h].mapsz : bo[h].size));
		bo[h].cpu = NULL;
	}
	int r = kr_errno(call(2, &in, 1, NULL, 0));
	bo[h].size = 0;
	bo[h].mapsz = 0;
	bo[h].surf = 0;
	bo[h].fgrp = 0;
	bo[h].fcs = 0;
	pthread_mutex_unlock(&lk);
	return r ? fail(r) : 0;
}

/* ---- BO CPU mappings (darwin_drm.h) ---- */
static void *bo_map_locked(uint32_t h)	/* caller holds lk */
{
	uint64_t addr = 0, sz = 0;

	if (!bo[h].cpu) {
		kern_return_t kr = 1;	/* nonzero = not mapped yet */
		void *hint = NULL;

		trc("sweet_drm_csf: map bo %u enter\n", h);
		/*
		 * IOKit's kIOMapAnywhere handed a second live BO the address of the first (M4o/M4p: the 0x40000
		 * readback at the 0x44000 image's base 0x107770000, both live) - the user VA allocator does not see
		 * the IOKit submap. Pick the address ourselves: take a free range from mmap, give it back, and map
		 * the BO exactly there (no kIOMapAnywhere => IOKit maps at *inaddr).
		 */
		if (bo[h].size >= 0x1000) {
			uint64_t need = (bo[h].size + 0xFFFFull) & ~0xFFFFull;
			uint64_t reused = 0;	/* bo_free_take(need) disabled: reuse made CA's close unmap an address twice */

			if (reused != 0) {
				addr = reused;
				sz = 0;
				kr = pIOConnectMapMemory64(conn, h, mach_task_self_, &addr, &sz, MAP_OPTS_FIXED);
				if (kr != 0 || addr != reused) {
					if (kr == 0) {
						pIOConnectUnmapMemory64(conn, h, mach_task_self_, addr, sz);
					}
					dbg("sweet_drm_csf: bo %u reuse of %#llx refused (kr %#x, got %#llx)\n", h,
					    (unsigned long long)reused, (unsigned)kr, (unsigned long long)addr);
					kr = 1;
				}
			}
			for (unsigned tries = 0; tries < 16 && kr != 0; tries++) {
				uint64_t want = bo_va_next;
				void *probe = mmap((void *)(uintptr_t)want, (size_t)need, PROT_NONE,
				    MAP_ANON | MAP_PRIVATE, -1, 0);

				bo_va_next = want + need + 0x10000ull;
				if (probe == MAP_FAILED) {
					continue;
				}
				if ((uint64_t)(uintptr_t)probe != want) {	/* the range is taken: move on */
					munmap(probe, (size_t)need);
					continue;
				}
				munmap(probe, (size_t)need);		/* free it, map the BO exactly there */
				addr = want;
				sz = 0;
				kr = pIOConnectMapMemory64(conn, h, mach_task_self_, &addr, &sz, MAP_OPTS_FIXED);
				if (kr != 0 || addr != want) {
					if (kr == 0) {
						pIOConnectUnmapMemory64(conn, h, mach_task_self_, addr, sz);
					}
					dbg("sweet_drm_csf: bo %u at %#llx refused (kr %#x, got %#llx size %#llx)\n", h,
					    (unsigned long long)want, (unsigned)kr, (unsigned long long)addr, (unsigned long long)sz);
					kr = 1;
				}
			}
		}
		if (kr != 0) {	/* fixed mapping refused: the old anywhere mapping */
			addr = 0;
			sz = 0;
			kr = pIOConnectMapMemory64(conn, h, mach_task_self_, &addr, &sz, MAP_OPTS);
		}
		{
			static unsigned nmaps;

			if (nmaps++ < 2000)
				dbg("sweet_drm_csf: map bo %u need %#llx -> addr %#llx size %#llx kr %#x\n", h,
				    (unsigned long long)bo[h].size, (unsigned long long)addr, (unsigned long long)sz, (unsigned)kr);
		}
		trc("sweet_drm_csf: map bo %u -> %#x addr %#llx size %#llx\n", h, kr, (unsigned long long)addr, (unsigned long long)sz);
		{
			static unsigned nmaps;

			if (nmaps++ < 60)
				dbg("sweet_drm_csf: bo %u map -> kr %#x addr %#llx size %#llx (bo %#llx)\n", h, (unsigned)kr,
				    (unsigned long long)addr, (unsigned long long)sz, (unsigned long long)bo[h].size);
		}
		if (kr)
			return (errno = ENOMEM, MAP_FAILED);
		bo[h].cpu = (void *)(uintptr_t)addr;
		bo[h].mapsz = sz;	/* IOConnectUnmapMemory64 wants the mapped length, not the BO length (0x42000 -> 0x44000) */
		for (uint32_t o = 1; o <= MAX_BO; o++) {
			if (o != h && bo[o].cpu == bo[h].cpu) {
				dbg("sweet_drm_csf: map bo %u at %p OVERLAPS bo %u (sizes %#llx/%#llx): unmap will hit a gap\n", h,
				    bo[h].cpu, o, (unsigned long long)bo[h].mapsz, (unsigned long long)bo[o].mapsz);
			}
		}
	}
	return bo[h].cpu;
}

void *darwin_drm_bo_map(int fd, size_t size, int prot, int flags, uint64_t offset)
{
	uint32_t h;

	(void)fd;
	(void)prot;
	(void)flags;
	if (offset == DRM_PANTHOR_USER_FLUSH_ID_MMIO_OFFSET) {
		/* LATEST_FLUSH_ID: a zero page; flush id 0 makes every FLUSH_CACHE2 unconditional (correct, a little slower) */
		void *p = mmap(NULL, size, PROT_READ, MAP_ANON | MAP_PRIVATE, -1, 0);
		return p;
	}
	h = (uint32_t)(offset >> 20);
	if (h == 0 || h > MAX_BO || !bo[h].size)
		return (errno = EINVAL, MAP_FAILED);
	pthread_mutex_lock(&lk);
	void *p = bo_map_locked(h);
	pthread_mutex_unlock(&lk);
	return p;
}

int darwin_drm_bo_unmap(void *addr, size_t size)
{
	/*
	 * cheetah 2026-11-28 (stutter profile, kernel repo xnu patch 0446 header): Mesa unmaps a BO before it goes back into its BO cache and maps
	 * it again on reuse; every round trip was an IOConnectUnmapMemory64 + IOConnectMapMemory64 and then page faults on first touch (~14% of
	 * backboardd's kernel samples in vm_fault, plus is_io_connect_unmap_memory_from_task). The mapping is kept until the BO is closed (the GEM
	 * close above unmaps it), as the gs101 path's bocut does; bo_map_locked hands the same address out again. SWEETGL_KEEPMAP=0 = old behaviour.
	 */
	static int keep = -1;
	if (keep < 0) { const char *e = getenv("SWEETGL_KEEPMAP"); keep = !(e && e[0] == '0'); }
	if (keep)
		return 0;
	(void)size;
	pthread_mutex_lock(&lk);
	for (uint32_t h = 1; h <= MAX_BO; h++)
		if (bo[h].cpu == addr) {
			uint64_t sz = bo[h].mapsz ? bo[h].mapsz : size;

			pIOConnectUnmapMemory64(conn, h, mach_task_self_, (uint64_t)(uintptr_t)addr, sz);
			bo[h].cpu = NULL;
			bo_free_put((uint64_t)(uintptr_t)addr, sz);
			break;
		}
	pthread_mutex_unlock(&lk);
	return 0;	/* the zero page of the flush id is just left */
}

/* ---- ioctls ---- */
static int dev_query(struct drm_panthor_dev_query *q)
{
	union { struct drm_panthor_gpu_info g; struct drm_panthor_csif_info c; } u;
	uint32_t sz;

	memset(&u, 0, sizeof(u));
	if (q->type == DRM_PANTHOR_DEV_QUERY_GPU_INFO) {
		static int gpu_logged;

		if (!gpu_logged) {
			gpu_logged = 1;
			dbg("sweet_drm_csf: gpu id %#x tiler_features %#x thread_features %#x mem_features %#x mmu_features %#x core_features %#x shader_present %#llx "
			    "tiler_present %#llx thread_max %u\n", info.gpu_id, info.tiler_features, info.thread_features, info.mem_features,
			    info.mmu_features, info.core_features, (unsigned long long)info.shader_present, (unsigned long long)info.tiler_present,
			    info.thread_max_threads);
		}
		sz = sizeof(u.g);
		u.g.gpu_id = info.gpu_id;
		u.g.csf_id = info.csf_id;
		u.g.l2_features = info.l2_features;
		u.g.tiler_features = info.tiler_features;
		u.g.mem_features = info.mem_features;
		u.g.mmu_features = info.mmu_features;
		u.g.thread_features = info.thread_features;
		u.g.max_threads = info.thread_max_threads;
		u.g.thread_max_workgroup_size = info.thread_max_workgroup;
		u.g.thread_max_barrier_size = info.thread_max_barrier;
		u.g.coherency_features = info.coherency_features;
		memcpy(u.g.texture_features, info.texture_features, sizeof(u.g.texture_features));
		u.g.as_present = info.as_present;
		u.g.selected_coherency = 31;	/* GPU_COHERENCY_NONE: the kernel programs NONE */
		u.g.shader_present = info.shader_present;
		u.g.l2_present = info.l2_present;
		u.g.tiler_present = info.tiler_present;
		u.g.core_features = info.core_features;
		u.g.gpu_features = info.gpu_features;
	} else if (q->type == DRM_PANTHOR_DEV_QUERY_CSIF_INFO) {
		sz = sizeof(u.c);
		u.c.csg_slot_count = info.group_num;
		u.c.cs_slot_count = info.cs_per_group;
		u.c.cs_reg_count = info.cs_regs;
		u.c.scoreboard_slot_count = info.cs_scoreboards;
		u.c.unpreserved_cs_reg_count = 4;	/* CSF_UNPRESERVED_REG_COUNT, panthor_fw.c:217 */
	} else {
		return fail(EINVAL);
	}
	if (!q->pointer) {
		q->size = sz;
		return 0;
	}
	memcpy((void *)(uintptr_t)q->pointer, &u, q->size < sz ? q->size : sz);
	return 0;
}

/*
 * cheetah 2026-11-28 (stutter, kernel repo xnu 0447 header / runs uxF-uxG2): a GROUP_SUBMIT's wait sync ops were waited on the CPU before the
 * stream went to the GPU. Mesa makes each job wait for the previous job's syncobj, so the CPU blocked in csf_wait before every submit and CPU
 * and GPU never overlapped (~60% of backboardd's kernel samples in csf_wait, also with the non-blocking glFlush). A point that a job on the SAME
 * group will signal needs no CPU wait: one queue runs its streams in order (queue 0 only here), so the dependency holds on the GPU. Other
 * groups' points and anything not yet submitted still wait. waitg = the submitting group (0 = always wait). Opt-in only (SWEETGL_SAMEQ=1), see sameq_on.
 */
static int sameq_on(void)
{
	static int on = -1;
	/* default OFF: run uxG3 (cycle-20261128T224*): with the skip the GPU queue went fatal (CS fatal 0x40 in a loop) and the UI froze. Opt-in
	 * SWEETGL_SAMEQ=1 for experiments only. */
	if (on < 0) { const char *e = getenv("SWEETGL_SAMEQ"); on = e && e[0] == '1'; }
	return on;
}

static int run_syncs_w(const struct drm_panthor_obj_array *a, int wait, uint32_t g, uint32_t cs, uint64_t seq, uint32_t waitg);
static int run_syncs(const struct drm_panthor_obj_array *a, int wait, uint32_t g, uint64_t seq)
{
	return run_syncs_w(a, wait, g, 0, seq, 0);
}

static int run_syncs_w(const struct drm_panthor_obj_array *a, int wait, uint32_t g, uint32_t cs, uint64_t seq, uint32_t waitg)
{
	for (uint32_t i = 0; i < a->count; i++) {
		const struct drm_panthor_sync_op *op = (const void *)(uintptr_t)(a->array + (uint64_t)i * a->stride);
		int is_signal = (op->flags & DRM_PANTHOR_SYNC_OP_SIGNAL) != 0;
		uint64_t point = (op->flags & DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_MASK) == DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ ?
		    op->timeline_value : 1;

		if (op->handle == 0 || op->handle > MAX_SYNC)
			return fail(EINVAL);
		if (wait && !is_signal) {
			if (waitg && sameq_on() && so[op->handle].grp == waitg && so[op->handle].pend_val >= point) {
				static unsigned skipped;
				if (skipped++ < 4)
					dbg("sweet_drm_csf: same-queue wait so %u point %llu left to the GPU (group %u, in order)\n", op->handle, (unsigned long long)point, waitg);
				continue;
			}
			if (so_wait_point(op->handle, point, now_ns() + 10000000000ull) != 0)
				return -1;
		} else if (!wait && is_signal) {
			trc("sweet_drm_csf: signal so %u point %llu (grp %u cs %u seq %llu; was val %llu pending seq %llu -> %llu)\n", op->handle,
			    (unsigned long long)point, g, cs, (unsigned long long)seq, (unsigned long long)so[op->handle].val,
			    (unsigned long long)so[op->handle].seq, (unsigned long long)so[op->handle].pend_val);
			if (g && seq) {
				if (so[op->handle].grp && (so[op->handle].grp != g || so[op->handle].cs != cs))
					so_xpush(op->handle, so[op->handle].grp, so[op->handle].cs, so[op->handle].seq);
				so[op->handle].grp = g;
				so[op->handle].cs = cs;
				so[op->handle].seq = seq;
				so[op->handle].pend_val = point;
			} else if (point > so[op->handle].val) {
				so[op->handle].val = point;
			}
		}
	}
	return 0;
}

/*
 * GPU VA -> BO bindings, kept only to print submitted command streams of multi-queue (PanVK) groups: the FitnessWidget
 * hang (kernel repo log rings5-20261217T075353Z) left group 1 cs 2 at seq 10 with extract on the CALL into the user
 * stream; what that stream waits for is in the stream itself.
 */
#define MAX_VMB 1024
static struct { uint64_t va, size, off; uint32_t bo; } vmb[MAX_VMB];

static void vmb_note(uint32_t type, uint32_t h, uint64_t off, uint64_t va, uint64_t size)
{
	for (unsigned i = 0; i < MAX_VMB; i++) {
		if (type == (uint32_t)DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP && vmb[i].size && vmb[i].va >= va && vmb[i].va < va + size)
			vmb[i].size = 0;
	}
	if (type != (uint32_t)DRM_PANTHOR_VM_BIND_OP_TYPE_MAP)
		return;
	for (unsigned i = 0; i < MAX_VMB; i++)
		if (!vmb[i].size) {
			vmb[i].va = va; vmb[i].size = size; vmb[i].off = off; vmb[i].bo = h;
			return;
		}
}

static const uint64_t *vmb_cpu(uint64_t va, uint64_t bytes)
{
	for (unsigned i = 0; i < MAX_VMB; i++) {
		uint32_t h = vmb[i].bo;

		if (vmb[i].size && va >= vmb[i].va && va + bytes <= vmb[i].va + vmb[i].size && h && h <= MAX_BO && bo[h].cpu)
			return (const uint64_t *)((const uint8_t *)bo[h].cpu + vmb[i].off + (va - vmb[i].va));
	}
	return NULL;
}

static uint64_t mq_ctx[MAX_GRP + 1][MAX_QUEUE];	/* PanVK subqueue context VA (r5a of the queue's first stream) */

/* PanVK's per-subqueue syncobjs (panvk_cs_sync64 {seqno, error}) through the subqueue context's first word */
static void mq_sync_dump(const char *why)
{
	static unsigned n;

	if (n++ >= 6)
		return;
	for (uint32_t g = 1; g <= MAX_GRP; g++) {
		const uint64_t *ctx, *so64;

		if (!grp[g].used || grp[g].nq < 2 || !mq_ctx[g][0])
			continue;
		for (uint32_t c = 0; c < MAX_QUEUE; c++) {
			uint64_t in[4] = { g, grp[g].last_seq[c], 0, c };

			if (grp[g].last_seq[c])
				dbg("sweet_drm_csf: mq %s: group %u cs %u last seq %llu %s\n", why, g, c,
				    (unsigned long long)grp[g].last_seq[c], call(8, in, 4, NULL, 0) == 0 ? "done" : "PENDING");
		}
		ctx = vmb_cpu(mq_ctx[g][0], 8);
		so64 = ctx ? vmb_cpu(ctx[0], 0x30) : NULL;
		dbg("sweet_drm_csf: mq %s: group %u kernel seq %llu/%llu/%llu, syncobjs %#llx: %s seqno %llu/%llu/%llu error %#llx/%#llx/%#llx\n",
		    why, g, (unsigned long long)grp[g].last_seq[0], (unsigned long long)grp[g].last_seq[1],
		    (unsigned long long)grp[g].last_seq[2], ctx ? (unsigned long long)ctx[0] : 0ull, so64 ? "" : "(not CPU-visible)",
		    so64 ? (unsigned long long)so64[0] : 0ull, so64 ? (unsigned long long)so64[2] : 0ull, so64 ? (unsigned long long)so64[4] : 0ull,
		    so64 ? (unsigned long long)(uint32_t)so64[1] : 0ull, so64 ? (unsigned long long)(uint32_t)so64[3] : 0ull,
		    so64 ? (unsigned long long)(uint32_t)so64[5] : 0ull);
	}
}

/* the per-submit trace slows submission enough to hide timing bugs (it hid the syncobj one): only with SWEET_MQ_TRACE=1 */
static int mq_trace_on(void)
{
	static int on = -1;

	if (on < 0) {
		const char *e = getenv("SWEET_MQ_TRACE");

		on = e && e[0] == '1';
	}
	return on;
}

static void stream_dump(uint32_t g, uint32_t cs, uint64_t seq, uint64_t va, uint32_t size)
{
	static unsigned nsub, ndump;
	const uint64_t *w;
	uint32_t n = size / 8;

	if (seq == 1 && size >= 8 && (w = vmb_cpu(va, 8)) != NULL && (w[0] >> 56) == 0x01 && ((w[0] >> 48) & 0xFF) == 0x5A)
		mq_ctx[g][cs] = w[0] & 0xFFFFFFFFFFFFull;	/* MOVE48 r90 (cs_subqueue_ctx_reg) */
	if (!mq_trace_on())
		return;

	if (nsub++ < 200)
		dbg("sweet_drm_csf: mq submit group %u cs %u seq %llu stream %#llx size %u\n", g, cs, (unsigned long long)seq,
		    (unsigned long long)va, size);
	if (cs == 0 || seq > 10 || ndump >= 30)
		return;
	ndump++;
	w = vmb_cpu(va, size);
	if (w == NULL) {
		dbg("sweet_drm_csf: mq stream %#llx not CPU-visible\n", (unsigned long long)va);
		return;
	}
	if (n > 180)
		n = 180;
	for (uint32_t i = 0; i < n; i += 6) {
		char b[200];
		int o = 0;

		for (uint32_t k = i; k < n && k < i + 6; k++)
			o += snprintf(b + o, sizeof(b) - (size_t)o, " %016llx", (unsigned long long)w[k]);
		dbg("sweet_drm_csf: mq cs %u seq %llu +%#x:%s\n", cs, (unsigned long long)seq, i * 8, b);
	}
}

static int vm_bind(struct drm_panthor_vm_bind *b)
{
	for (uint32_t i = 0; i < b->ops.count; i++) {
		struct drm_panthor_vm_bind_op *op = (void *)(uintptr_t)(b->ops.array + (uint64_t)i * b->ops.stride);
		uint32_t type = (uint32_t)op->flags & (uint32_t)DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;
		uint64_t in[5];
		kern_return_t kr = 0;

		if (run_syncs(&op->syncs, 1, 0, 0))
			return -1;
		if (type == (uint32_t)DRM_PANTHOR_VM_BIND_OP_TYPE_MAP) {
			in[0] = op->bo_handle;
			in[1] = op->bo_offset;
			in[2] = op->va;
			in[3] = op->size;
			in[4] = 1u | ((op->flags & DRM_PANTHOR_VM_BIND_OP_MAP_READONLY) ? 0 : 2u) | ((op->flags & DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC) ? 0 : 4u);
			/*
			 * MAP_UNCACHED -> SWEET_CSF_MAP_UC (8, kernel patch 0520): PanVK keeps sync objects and queue contexts out of the GPU L2;
			 * kernels before 0520 refuse the bit (kIOReturnBadArgument) and map everything uncached anyway, so retry without it.
			 */
			if (op->flags & DRM_PANTHOR_VM_BIND_OP_MAP_UNCACHED) {
				in[4] |= 8u;
				kr = call(3, in, 5, NULL, 0);
				if (kr == kIOReturnBadArgument) {
					in[4] &= ~8u;
					kr = call(3, in, 5, NULL, 0);
				}
			} else {
				kr = call(3, in, 5, NULL, 0);
			}
		} else if (type == (uint32_t)DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP) {
			in[0] = op->va;
			in[1] = op->size;
			kr = call(4, in, 2, NULL, 0);
		}
		if (!kr)
			vmb_note(type, op->bo_handle, op->bo_offset, op->va, op->size);
		if (kr) {
			dbg("sweet_drm_csf: VM_BIND op %u type %#x va %#llx size %#llx -> %#x\n", i, type, (unsigned long long)op->va,
			    (unsigned long long)op->size, kr);
			return fail(kr_errno(kr));
		}
		if (run_syncs(&op->syncs, 0, 0, 0))
			return -1;
	}
	return 0;
}

static int group_submit(struct drm_panthor_group_submit *s)
{
	uint32_t g = s->group_handle;

	if (!g || g > MAX_GRP || !grp[g].used)
		return fail(EINVAL);
	if (grp[g].nq > 1 && mq_ctx[g][0]) {	/* PanVK's syncobjs as the CPU sees them before each group submit (first 40) */
		static unsigned n;
		const uint64_t *ctx = vmb_cpu(mq_ctx[g][0], 8), *so64 = ctx ? vmb_cpu(ctx[0], 0x30) : NULL;

		if (so64 && mq_trace_on() && n++ < 40)
			dbg("sweet_drm_csf: mq before submit %u: kernel seq %llu/%llu/%llu syncobj seqno %llu/%llu/%llu (%u queue submits)\n", n,
			    (unsigned long long)grp[g].last_seq[0], (unsigned long long)grp[g].last_seq[1], (unsigned long long)grp[g].last_seq[2],
			    (unsigned long long)so64[0], (unsigned long long)so64[2], (unsigned long long)so64[4], s->queue_submits.count);
	}
	for (uint32_t i = 0; i < s->queue_submits.count; i++) {
		struct drm_panthor_queue_submit *q = (void *)(uintptr_t)(s->queue_submits.array + (uint64_t)i * s->queue_submits.stride);
		uint32_t cs = q->queue_index;
		uint64_t seq;

		/* PanVK gives each group three subqueues (vertex/tiler, fragment, compute) and submits to any
		 * of them; each has its own kernel CS slot (kernel 0458), its own ring in that VM and its own
		 * seqno stream. A sync object signalled here waits on that (group, queue) seqno. */
		if (cs >= MAX_QUEUE)
			return fail(EINVAL);
		seq = grp[g].last_seq[cs];
		if (run_syncs_w(&q->syncs, 1, 0, 0, 0, g))
			return -1;
		if (q->stream_size) {
			uint64_t in[4] = { g, q->stream_addr, q->stream_size, cs }, out = 0;
			kern_return_t kr = call(7, in, 4, &out, 1);

			if (kr) {
				dbg("sweet_drm_csf: GROUP_SUBMIT queue %u stream %#llx size %u -> %#x\n", cs, (unsigned long long)q->stream_addr, q->stream_size, kr);
				return fail(kr_errno(kr));
			}
			seq = grp[g].last_seq[cs] = out;
			if (grp[g].nq > 1)
				stream_dump(g, cs, seq, q->stream_addr, q->stream_size);
			trc("sweet_drm_csf: submit group %u queue %u stream %#llx size %u -> seq %llu\n", g, cs, (unsigned long long)q->stream_addr,
			    q->stream_size, (unsigned long long)seq);
		}
		if (run_syncs_w(&q->syncs, 0, seq ? g : 0, cs, seq, 0))
			return -1;
	}
	return 0;
}

/*
 * Set by a client before its first TILER_HEAP_CREATE (SweetMetal does, libsweetgl does not): cap the initial chunks at
 * 2. The whole heap stays CPU-mapped (bo_map_locked; unmapping it raised EXC_GUARD at the heap address, log
 * rings2-20261217T060159Z, like the close path's comment), and PanVK's 5 x 2 MiB counted 10 MiB of iokit_mapped
 * against the process: FitnessWidget (30 MiB jetsam limit) was killed with 21776 KB iokit_mapped right after its first
 * Metal frame (log rings-20261217T054943Z). There is no growth path, so a client whose binning outgrows 4 MiB would
 * fault; small Metal clients (widgets) bin a few hundred pixels square.
 */
int sweet_drm_csf_heap_small;
/*
 * Set by a client before its first TILER_HEAP_CREATE (SweetMetal does for backboardd, 2026-12-27): at least this many initial
 * chunks when heap_small is off. There is still no growth path, and a tiler that outgrows its heap waits for chunks forever: with
 * merged render passes (one pass carries many CA draws) backboardd's 2 x 2 MiB heap hung the GPU (run cycle-20261227T042713Z: cs 0
 * blocked with req_resource 0xc000c, the fragment and compute subqueues waiting on it).
 */
int sweet_drm_csf_heap_min;

static int heap_create(struct drm_panthor_tiler_heap_create *h)
{
	uint32_t id = 0;
	uint64_t total, in[5], out[2], va;
	kern_return_t kr;
	uint8_t *cpu;

	for (uint32_t i = 1; i <= MAX_HEAP; i++)
		if (!heap[i].used) {
			id = i;
			break;
		}
	if (!id || !h->chunk_size || (h->chunk_size & 0xFFF) || !h->initial_chunk_count)
		return fail(EINVAL);
	unsigned chunks = h->initial_chunk_count;
	if (sweet_drm_csf_heap_small && chunks > 2)
		chunks = 2;	/* 32-chunk experiment (M4v) did not change the partial render */
	else if (!sweet_drm_csf_heap_small && sweet_drm_csf_heap_min > 0 && chunks < (unsigned)sweet_drm_csf_heap_min)
		chunks = (unsigned)sweet_drm_csf_heap_min;

	total = 0x4000 + (uint64_t)h->chunk_size * chunks;	/* context page (16 KiB kernel page) + chunks */
	trc("sweet_drm_csf: heap %u: chunk %#x x %u (asked %u, max %u, target %u) = %#llx bytes\n", id, h->chunk_size, chunks,
	    h->initial_chunk_count, h->max_chunks, h->target_in_flight, (unsigned long long)total);
	in[0] = total;
	if (call(1, in, 1, out, 2)) {
		dbg("sweet_drm_csf: heap %u: boNew failed\n", id);
		return fail(ENOMEM);
	}
	trc("sweet_drm_csf: heap %u: bo %llu len %#llx\n", id, (unsigned long long)out[0], (unsigned long long)out[1]);
	va = HEAP_VA + (uint64_t)id * HEAP_STRIDE;
	/* RD|WR, NX, uncached (SWEET_CSF_MAP_UC): the tiler reads back what the shader cores write to the heap, so it stays out of
	 * the GPU L2 as in the iTensor Pixel 9 Pro port (tiler heaps uncached); kernels before patch 0520 refuse the bit, retry without */
	in[0] = out[0]; in[1] = 0; in[2] = va; in[3] = out[1]; in[4] = 3 | 8;
	kr = call(3, in, 5, NULL, 0);
	if (kr == kIOReturnBadArgument) {
		in[4] = 3;
		kr = call(3, in, 5, NULL, 0);
	}
	if (kr) {
		uint64_t c = out[0];

		call(2, &c, 1, NULL, 0);
		return fail(ENOMEM);
	}
	trc("sweet_drm_csf: heap %u: bound at %#llx\n", id, (unsigned long long)va);
	bo[out[0]].size = out[1];
	cpu = bo_map_locked((uint32_t)out[0]);
	if (cpu == MAP_FAILED) {
		dbg("sweet_drm_csf: heap %u: CPU map failed\n", id);
		return fail(ENOMEM);
	}
	trc("sweet_drm_csf: heap %u: CPU map %p\n", id, (void *)cpu);
	memset(cpu, 0, 0x4000);	/* heap context (HEAP_CONTEXT_SIZE 32, stride = L2 line), zero */
	for (uint32_t c = 0; c < chunks; c++) {	/* chunk c links to chunk c-1 (panthor_alloc_heap_chunk: newest chunk is the list head) */
		uint64_t *hdr = (uint64_t *)(cpu + 0x4000 + (uint64_t)c * h->chunk_size);

		memset(hdr, 0, 64);
		if (c)
			hdr[0] = ((va + 0x4000 + (uint64_t)(c - 1) * h->chunk_size) & ~0xFFFull) | (h->chunk_size >> 12);
	}
	trc("sweet_drm_csf: heap %u: chunks linked, done\n", id);
	heap[id].used = 1;
	heap[id].bo = (uint32_t)out[0];
	heap[id].va = va;
	heap[id].size = out[1];
	h->handle = id;
	h->tiler_heap_ctx_gpu_va = va;
	h->first_heap_chunk_gpu_va = va + 0x4000 + (uint64_t)(chunks - 1) * h->chunk_size;
	return 0;
}

static int heap_destroy(uint32_t id)
{
	uint64_t in[2];

	if (!id || id > MAX_HEAP || !heap[id].used)
		return fail(EINVAL);
	in[0] = heap[id].va;
	in[1] = heap[id].size;
	call(4, in, 2, NULL, 0);
	heap[id].used = 0;
	return drmCloseBufferHandle(-1, heap[id].bo);
}

static unsigned trace_n;
int drmIoctl(int fd, unsigned long request, void *arg)
{
	if (trace_n++ < 400)
		trc("sweet_drm_csf: ioctl %u nr %#lx\n", trace_n, request & 0xFFul);
	int r = 0;

	if (request == DMA_BUF_IOCTL_EXPORT_SYNC_FILE || request == DMA_BUF_IOCTL_IMPORT_SYNC_FILE)
		return dmabuf_ioctl(fd, request, arg);
	if (!conn && open_client() != 0)
		return -1;
	pthread_mutex_lock(&lk);
	switch (request) {
	case DRM_IOCTL_PANTHOR_DEV_QUERY:
		r = dev_query(arg);
		break;
	case DRM_IOCTL_PANTHOR_VM_CREATE:
		((struct drm_panthor_vm_create *)arg)->id = 1;
		break;
	case DRM_IOCTL_PANTHOR_VM_DESTROY:
		break;
	case DRM_IOCTL_PANTHOR_VM_BIND:
		r = vm_bind(arg);
		break;
	case DRM_IOCTL_PANTHOR_VM_GET_STATE:
		((struct drm_panthor_vm_get_state *)arg)->state = 0;	/* DRM_PANTHOR_VM_STATE_USABLE */
		break;
	case DRM_IOCTL_PANTHOR_BO_CREATE: {
		struct drm_panthor_bo_create *c = arg;
		uint64_t in = c->size, out[2];
		kern_return_t kr = call(1, &in, 1, out, 2);

		if (kr || out[0] > MAX_BO) {
			r = fail(kr ? kr_errno(kr) : ENOSPC);
			break;
		}
		c->handle = (uint32_t)out[0];
		c->size = out[1];
		bo[out[0]].size = out[1];
		bo[out[0]].cpu = NULL;
		break;
	}
	case DRM_IOCTL_PANTHOR_BO_MMAP_OFFSET: {
		struct drm_panthor_bo_mmap_offset *m = arg;

		if (!m->handle || m->handle > MAX_BO || !bo[m->handle].size)
			r = fail(EINVAL);
		else
			m->offset = (uint64_t)m->handle << 20;
		break;
	}
	case DRM_IOCTL_PANTHOR_BO_SYNC: {
		struct drm_panthor_bo_sync *s = arg;

		for (uint32_t i = 0; i < s->ops.count; i++) {
			const struct drm_panthor_bo_sync_op *op = (const void *)(uintptr_t)(s->ops.array + (uint64_t)i * s->ops.stride);
			uint64_t in = op->handle;

			call(9, &in, 1, NULL, 0);
		}
		break;
	}
	case DRM_IOCTL_PANTHOR_BO_SET_LABEL:
	case DRM_IOCTL_PANTHOR_SET_USER_MMIO_OFFSET:
		break;
	case DRM_IOCTL_PANTHOR_BO_QUERY_INFO:
		((struct drm_panthor_bo_query_info *)arg)->extra_flags = 0;
		((struct drm_panthor_bo_query_info *)arg)->create_flags = 0;
		break;
	case DRM_IOCTL_PANTHOR_GROUP_CREATE: {
		struct drm_panthor_group_create *c = arg;
		uint64_t out = 0;
		kern_return_t kr;

		/* PanVK creates a CSF group with three queues (vertex/tiler, fragment, compute); the kernel
		 * programs one CS slot per queue (kernel 0458), so pass the count along. */
		trc("sweet_drm_csf: GROUP_CREATE queues %u prio %u vm %u\n", c->queues.count, c->priority, c->vm_id);
		if (c->queues.count < 1 || c->queues.count > MAX_QUEUE) {
			r = fail(EINVAL);
			break;
		}
		{
			uint64_t qn = c->queues.count;

			kr = call(5, &qn, 1, &out, 1);
		}
		if (kr || out == 0 || out > MAX_GRP) {
			trc("sweet_drm_csf: GROUP_CREATE call kr %d out %llu\n", (int)kr, (unsigned long long)out);
			r = fail(kr ? kr_errno(kr) : ENOSPC);
			break;
		}
		trc("sweet_drm_csf: GROUP_CREATE group %llu\n", (unsigned long long)out);
		grp[out].used = 1;
		memset(grp[out].last_seq, 0, sizeof(grp[out].last_seq));
		grp[out].nq = c->queues.count;
		c->group_handle = (uint32_t)out;
		break;
	}
	case DRM_IOCTL_PANTHOR_GROUP_DESTROY: {
		uint64_t in = ((struct drm_panthor_group_destroy *)arg)->group_handle;

		if (in && in <= MAX_GRP)
			grp[in].used = 0;
		r = kr_errno(call(6, &in, 1, NULL, 0)) ? fail(EINVAL) : 0;
		break;
	}
	case DRM_IOCTL_PANTHOR_GROUP_SUBMIT:
		r = group_submit(arg);
		break;
	case DRM_IOCTL_PANTHOR_GROUP_GET_STATE:
		((struct drm_panthor_group_get_state *)arg)->state = 0;
		((struct drm_panthor_group_get_state *)arg)->fatal_queues = 0;
		break;
	case DRM_IOCTL_PANTHOR_TILER_HEAP_CREATE:
		r = heap_create(arg);
		break;
	case DRM_IOCTL_PANTHOR_TILER_HEAP_DESTROY:
		pthread_mutex_unlock(&lk);
		return heap_destroy(((struct drm_panthor_tiler_heap_destroy *)arg)->handle);
	default:
		dbg("sweet_drm_csf: unsupported ioctl %#lx\n", request);
		r = fail(ENOTTY);
		break;
	}
	pthread_mutex_unlock(&lk);
	return r;
}
