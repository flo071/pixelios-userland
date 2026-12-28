/*
 * pixhang: main-thread hang witness (diagnostic). Injected like pixhome through the sweetenv boot-arg (xnu 0110), e.g.
 * sweetenv=...;SpringBoard:DYLD_INSERT_LIBRARIES=/usr/local/lib/pixhome.dylib:/usr/local/lib/pixhang.dylib
 *
 * Why: on cheetah the user still feels hangs (unlock, page switch, App Library, widgets, app open/close) after
 * backboardd's worst frame fell to ~30-60 ms (kernel repo 1dfec76, run cycle-20261221T204813Z). Is SpringBoard's main
 * thread the one that stops?
 *
 * A watcher thread queues a ping on the main queue every 16 ms. When a ping waits more than PIXHANG_MS (default 100 ms)
 * the main thread is sampled every 20 ms until it answers: suspend, read pc/lr/fp, walk the frame-pointer chain with
 * vm_read_overwrite, resume. Nothing that takes a lock (malloc, dladdr, logging) runs while the thread is suspended.
 * After the hang: one line with its length and the share of samples per leaf frame, then the most frequent stack
 * (image+offset and the nearest exported symbol from dladdr; local symbols are stripped from the shared cache, so the
 * name can be a neighbour). At most 80 hangs are logged in detail; every 10 s with a hang a summary line.
 */
#import <Foundation/Foundation.h>

#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define FRAMES 24
#define SAMPLES 256
#define VA_MASK 0x0000000fffffffffull

static void
hlog(const char *fmt, ...)
{
	char msg[900], line[960];
	va_list ap;
	int n;

	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	n = snprintf(line, sizeof(line), "PIXHANG: [%d %s] %s\n", (int)getpid(), getprogname(), msg);
	if (n > 0) {
		int fd;

		n = n < (int)sizeof(line) ? n : (int)sizeof(line) - 1;
		(void)write(STDERR_FILENO, line, (size_t)n);
		fd = open("/dev/console", O_WRONLY | O_NOCTTY);	/* reaches the USB log, as pixhome's lines do */
		if (fd >= 0) {
			(void)write(fd, line, (size_t)n);
			(void)close(fd);
		}
	}
}

static uint64_t
now_ns(void)
{
	return clock_gettime_nsec_np(CLOCK_MONOTONIC);
}

static thread_t main_th;
static volatile uint64_t done_seq;

static void
ping(void *ctx)
{
	done_seq = (uint64_t)(uintptr_t)ctx;
}

static uint64_t samples[SAMPLES][FRAMES];
static int depth[SAMPLES];
static int run_state[SAMPLES];	/* TH_STATE_* of the suspended thread (thread_info): RUNNING = on CPU or runnable */

/* main thread CPU time (user, system) in microseconds */
static void
cpu_us(uint64_t *user, uint64_t *sys)
{
	thread_basic_info_data_t bi;
	mach_msg_type_number_t cnt = THREAD_BASIC_INFO_COUNT;

	*user = *sys = 0;
	if (thread_info(main_th, THREAD_BASIC_INFO, (thread_info_t)&bi, &cnt) == KERN_SUCCESS) {
		*user = (uint64_t)bi.user_time.seconds * 1000000ull + (uint64_t)bi.user_time.microseconds;
		*sys = (uint64_t)bi.system_time.seconds * 1000000ull + (uint64_t)bi.system_time.microseconds;
	}
}

/* one sample of the main thread's stack into samples[s]; 0 on failure */
static int
sample(int s)
{
	arm_thread_state64_t st;
	mach_msg_type_number_t cnt = ARM_THREAD_STATE64_COUNT;
	int k = 0;

	if (thread_suspend(main_th) != KERN_SUCCESS) {
		return 0;
	}
	{
		thread_basic_info_data_t bi;
		mach_msg_type_number_t bc = THREAD_BASIC_INFO_COUNT;

		/* XNU retrieve_thread_basic_info: blocked in the kernel (mach_msg, page-in, lock) stays WAITING or UNINTERRUPTIBLE;
		 * a thread taken out of user code reads STOPPED, or RUNNING while the suspend has not landed yet */
		run_state[s] = thread_info(main_th, THREAD_BASIC_INFO, (thread_info_t)&bi, &bc) == KERN_SUCCESS ? bi.run_state : 0;
	}
	if (thread_get_state(main_th, ARM_THREAD_STATE64, (thread_state_t)&st, &cnt) == KERN_SUCCESS) {
		uint64_t fp = __darwin_arm_thread_state64_get_fp(st);

		samples[s][k++] = __darwin_arm_thread_state64_get_pc(st) & VA_MASK;
		samples[s][k++] = __darwin_arm_thread_state64_get_lr(st) & VA_MASK;
		while (k < FRAMES && fp != 0 && (fp & 7) == 0) {
			uint64_t pair[2];
			vm_size_t got = 0;

			if (vm_read_overwrite(mach_task_self(), (vm_address_t)fp, sizeof(pair), (vm_address_t)pair, &got) !=
			    KERN_SUCCESS || got != sizeof(pair) || pair[0] <= fp) {
				break;
			}
			samples[s][k++] = pair[1] & VA_MASK;
			fp = pair[0];
		}
	}
	(void)thread_resume(main_th);
	depth[s] = k;
	return k > 0;
}

static int
frame_str(uint64_t pc, char *out, size_t len)
{
	Dl_info di;

	if (dladdr((void *)(uintptr_t)pc, &di) != 0 && di.dli_fname != NULL) {
		const char *nm = strrchr(di.dli_fname, '/') != NULL ? strrchr(di.dli_fname, '/') + 1 : di.dli_fname;

		if (di.dli_sname != NULL && di.dli_saddr != NULL) {
			return snprintf(out, len, "%s+0x%lx(%s+0x%lx)", nm, (unsigned long)(pc - (uintptr_t)di.dli_fbase), di.dli_sname,
			    (unsigned long)(pc - (uintptr_t)di.dli_saddr));
		}
		return snprintf(out, len, "%s+0x%lx", nm, (unsigned long)(pc - (uintptr_t)di.dli_fbase));
	}
	return snprintf(out, len, "0x%llx", (unsigned long long)pc);
}

static unsigned hangs, hangs_logged;

static void
report(int n, uint64_t ms, uint64_t du, uint64_t ds, int ongoing)
{
	/* leaf share: frame 0 (pc), or frame 1 when frame 0 is a trap stub, counted by exact address */
	uint64_t leaf[SAMPLES];
	int leaf_n[SAMPLES], nl = 0, best = -1, best_n = 0;
	char line[900];
	int o;

	for (int s = 0; s < n; s++) {
		uint64_t pc = depth[s] ? samples[s][0] : 0;
		int j;

		for (j = 0; j < nl && leaf[j] != pc; j++) {
		}
		if (j == nl) {
			leaf[nl] = pc;
			leaf_n[nl++] = 0;
		}
		leaf_n[j]++;
	}
	{
		int st[6] = { 0 };

		for (int s = 0; s < n; s++) {
			st[run_state[s] >= 1 && run_state[s] <= 5 ? run_state[s] : 0]++;
		}
		/* cpu: the main thread's own user/system time during the hang (busy vs. blocked); states: per sample */
		o = snprintf(line, sizeof(line), "hang %u%s: %llu ms, cpu user %llu sys %llu ms, states run %d stop %d wait %d unint %d halt %d other %d, %d samples; leaves:",
		    hangs + (ongoing ? 1 : 0), ongoing ? " (still hung)" : "", (unsigned long long)ms, (unsigned long long)(du / 1000), (unsigned long long)(ds / 1000), st[1], st[2], st[3], st[4], st[5], st[0], n);
	}
	for (int r = 0; r < 4 && o > 0 && o < (int)sizeof(line) - 120; r++) {
		int m = -1;

		for (int j = 0; j < nl; j++) {
			if (leaf_n[j] > 0 && (m < 0 || leaf_n[j] > leaf_n[m])) {
				m = j;
			}
		}
		if (m < 0) {
			break;
		}
		o += snprintf(line + o, sizeof(line) - o, " %d%% ", 100 * leaf_n[m] / n);
		o += frame_str(leaf[m], line + o, sizeof(line) - o);
		leaf_n[m] = -leaf_n[m];
	}
	hlog("%s", line);
	/* the most frequent stack (top 14 frames equal) */
	for (int s = 0; s < n; s++) {
		int c = 0;

		for (int t = 0; t < n; t++) {
			if (depth[t] == depth[s] && memcmp(samples[t], samples[s], sizeof(uint64_t) * (depth[s] < 14 ? depth[s] : 14)) == 0) {
				c++;
			}
		}
		if (c > best_n) {
			best_n = c;
			best = s;
		}
	}
	if (best >= 0) {
		o = snprintf(line, sizeof(line), "hang %u%s stack (%d of %d samples):", hangs + (ongoing ? 1 : 0), ongoing ? " (still hung)" : "",
		    best_n, n);
		for (int k = 0; k < depth[best] && o > 0 && o < (int)sizeof(line) - 120; k++) {
			line[o++] = ' ';
			o += frame_str(samples[best][k], line + o, sizeof(line) - o);
		}
		hlog("%s", line);
	}
}

static void *
watch(void *arg)
{
	unsigned limit_ms = 100, bucket[5] = { 0 };	/* 100-200, 200-500, 500-1000, 1000-3000, 3000+ */
	uint64_t seq = 0, t_sum = 0, hung_ms = 0;
	const char *e = getenv("PIXHANG_MS");

	(void)arg;
	if (e != NULL && atoi(e) >= 30) {
		limit_ms = (unsigned)atoi(e);
	}
	for (;;) {
		uint64_t t0, waited;

		seq++;
		t0 = now_ns();
		dispatch_async_f(dispatch_get_main_queue(), (void *)(uintptr_t)seq, ping);
		usleep(16000);
		while (done_seq < seq && now_ns() - t0 < (uint64_t)limit_ms * 1000000ull) {
			usleep(4000);
		}
		if (done_seq < seq) {
			int n = 0;
			uint64_t u0, s0, u1, s1;

			cpu_us(&u0, &s0);

			{
				/* a hang that lasts is reported while it lasts (ca162: SpringBoard stopped for good at unlock, nothing logged) */
				static const uint64_t at_ms[3] = { 3000, 10000, 30000 };
				int step = 0;

				while (done_seq < seq) {
					if (sample(n % SAMPLES)) {	/* ring: a long hang keeps its last SAMPLES samples */
						n++;
					}
					usleep(20000);
					if (step < 3 && n > 0 && (now_ns() - t0) / 1000000ull >= at_ms[step] && done_seq < seq) {
						cpu_us(&u1, &s1);
						report(n < SAMPLES ? n : SAMPLES, (now_ns() - t0) / 1000000ull, u1 - u0, s1 - s0, 1);
						step++;
					}
				}
			}
			waited = (now_ns() - t0) / 1000000ull;
			cpu_us(&u1, &s1);
			hangs++;
			hung_ms += waited;
			bucket[waited < 200 ? 0 : waited < 500 ? 1 : waited < 1000 ? 2 : waited < 3000 ? 3 : 4]++;
			if (hangs_logged < 80 && n > 0) {
				hangs_logged++;
				report(n < SAMPLES ? n : SAMPLES, waited, u1 - u0, s1 - s0, 0);
			}
		}
		if (t_sum == 0) {
			t_sum = t0;
		}
		if (now_ns() - t_sum >= 10000000000ull) {
			if (bucket[0] + bucket[1] + bucket[2] + bucket[3] + bucket[4]) {
				hlog("summary 10 s: main thread hung %llu ms; hangs 100-200 ms %u, 200-500 %u, 500-1000 %u, 1-3 s %u, 3 s+ %u",
				    (unsigned long long)hung_ms, bucket[0], bucket[1], bucket[2], bucket[3], bucket[4]);
			}
			memset(bucket, 0, sizeof(bucket));
			hung_ms = 0;
			t_sum = now_ns();
		}
	}
	return NULL;
}

__attribute__((constructor)) static void
pixhang_init(void)
{
	pthread_t t;

	if (!pthread_main_np()) {
		hlog("not loaded on the main thread; off");
		return;
	}
	main_th = mach_thread_self();
	if (pthread_create(&t, NULL, watch, NULL) == 0) {
		pthread_detach(t);
		hlog("watching the main thread (ping every 16 ms, hang past %s ms)", getenv("PIXHANG_MS") ? getenv("PIXHANG_MS") : "100");
	}
}
