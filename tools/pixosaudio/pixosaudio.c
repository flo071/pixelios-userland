/*
 * PixOSAudio: an AudioServerPlugIn for the PixOS cheetah (Pixel 7 Pro) port. One device, "Speaker" (built-in transport, one stereo
 * 48 kHz float32 output stream, a master volume), whose IO is discarded for now. Why: the oslog stream (run ulog1, 2026-12-01)
 * shows mediaserverd's default virtual audio device without any active port ("Could not get active ports for audioDeviceID 0x41",
 * "Error -1 getting output port ID"): there is no built-in output, so playback starts IO into nothing and the volume keys act on
 * nothing. This device is the built-in output; it is the first step towards the real speaker (the AoC path) as well.
 * The device UID is exactly "Speaker": VirtualAudio's device factory (VirtualAudio.plugin, iOS 16.7.16 iPhone10,3, fn 0x21ebc8)
 * classifies built-in devices by an exact UID compare ("Codec", "Speaker", ...; "Speaker" -> Device_Speaker -> port 'pspk') and
 * has no case for transport 'bltn', so "PixOSSpeaker_UID" was skipped ("PhysicalDevice to add could not be created", INFO level)
 * and no route existed (run pa3: "Route change failed: nort."). Static RE 2026-12-03, not yet confirmed on the phone.
 * Second device, UID "Hawking" (silent stereo input): the factory maps that UID to Device_Hawking, whose port 'phki' is the only
 * source of the alternate VAD 'vhaw' ("VirtualAudioDevice_Hawking"). VirtualAudio marks vhaw Mandatory and its only abstract route
 * is [ phki / pap ], so every playback route, Bluetooth A2DP included, failed its alternate-route recursion and fell back to
 * Null_Device (run bt7, 2026-12-15, RoutingManager.cpp:4383/4425/4446; factory compare at 0x220be4 against CFSTR("Hawking")).
 * Speaker IO (2026-12-16): the "Speaker" device's mix goes to the kernel service SweetAoCAudio (xnu patch 0514, boot-arg
 * sweetaocaudio=1), which writes it as s16 stereo 48 kHz into the AoC's audio_playback1 ring; the AoC drives the CS35L41 amps.
 * StartIO opens the user client and starts the speaker, WriteMix converts float32 * volume to s16 and hands it over in chunks of
 * at most 1024 frames, the last StopIO stops it. Without the service (older kernel, AoC not up) the IO is discarded as before.
 * Written from the public AudioServerPlugIn.h API (macOS SDK); no Apple sample code. Logs with CFLog ("PixOSAudio: ...") into mediaserverd's unified log.
 */
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <unistd.h>
#include <stdarg.h>
#include <stdio.h>
#include <pthread.h>
#include <stdatomic.h>
#include <string.h>

#define PA_FACTORY  "6A0D8F3E-2C4B-4F71-9A1E-3B5C7D9E1F20"
enum { kObjPlugIn = kAudioObjectPlugInObject, kObjDevice = 2, kObjStream = 3, kObjVolume = 4, kObjHawk = 5, kObjHawkIn = 6 };
#define PA_IS_DEV(o)    ((o) == kObjDevice || (o) == kObjHawk)
#define PA_IS_STREAM(o) ((o) == kObjStream || (o) == kObjHawkIn)
#define PA_RATE     48000.0
#define PA_CH       2
#define PA_ZTS      16384u          /* frames per zero-time-stamp period (a ring of this size in the IO model) */

#define PA_UID "Speaker"
#define PA_UID_HAWK "Hawking"

/* CFLog (CoreFoundation, writes to the unified log of the hosting mediaserverd, which tools/sweetoslog streams): os_log itself
 * resolves to the deprecated _os_log_internal with this SDK/target pair */
extern void CFLog(int32_t level, CFStringRef format, ...);
static void
pa_log(const char *fmt, ...)
{
	char b[300];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	CFLog(4, CFSTR("PixOSAudio: %s"), b);
}
static AudioServerPlugInHostRef pa_host;
static pthread_mutex_t pa_lock = PTHREAD_MUTEX_INITIALIZER;
static _Atomic uint32_t pa_refs = 1;
static uint32_t pa_io_clients;
static uint64_t pa_anchor, pa_period_ticks, pa_ts_count, pa_ts_host;
/*
 * Clock servo. The HAL clock (zero time stamps) ran on mach time at exactly 48 kHz, the speaker plays at the AoC's rate; runs aud3
 * measured the AoC about -300 ppm against mach time (feeder-timed read position, 10-26 s windows, about +-150 ppm). Any difference
 * fills or drains the FIFO. The feeder averages the frames buffered on our side (FIFO + AoC ring) over windows of ~0.34 s; after two
 * windows that level is the session's reference, and a PI controller stretches (positive) or shrinks the zero-time-stamp period so
 * the level stays there. The integral term (the learned rate offset) is kept across IO sessions. Units: parts per billion.
 */
static _Atomic int64_t pa_corr_ppb;
/* start value 0: the AoC's rate against mach time differs between boots (witness: -363 ppm over 242 s in run aud4, -375/-192 ppm
 * in aud5, -44/+36 ppm in aud6; cause unknown), so a fixed learned value was wrong in aud6 and the level sank ~10 frames/s */
static int64_t pa_corr_i;
static double pa_lvl_sum, pa_lvl_ref;
static uint32_t pa_lvl_n, pa_lvl_windows;
/*
 * Gentle gains (run aud5): with Kp 1000 ppb/frame the correction jumped by up to +-100 ppm per window, and every jump made the
 * client side resync (a slip of ~30 samples, heard as a click: 18 slips in 60 s with the servo, 3 without). Now the correction moves
 * by at most PA_STEP_PPB per window; the level is smoothed (EWMA) before it is used.
 */
#define PA_KP_PPB   300       /* per frame of level error (aud6: 100 was underdamped and slow) */
#define PA_KI_PPB   1         /* per frame of level error, per window */
#define PA_STEP_PPB 2000      /* largest change of the correction per window (2 ppm) */
#define PA_PREFILL  2048      /* frames of silence queued at start: the AoC takes 1024-frame periods, keep two in reserve */
#define PA_CORR_MAX 3000000   /* +-3000 ppm */
/* session count; pa_servo_on was an A/B switch in run aud5 (odd sessions without servo), now always 1 */
static uint32_t pa_spk_sessions;
static int pa_servo_on;
/* HAL continuity witness: output sample time of the previous WriteMix + its frame count; jumps are counted and the first logged */
static Float64 pa_next_st;
static uint32_t pa_st_jumps, pa_st_logged, pa_io_n_last;
static Float32 pa_volume = 0.7f;
static uint64_t pa_frames_written;

/* ---- speaker: kernel service SweetAoCAudio (xnu patch 0514) ---- */
static io_connect_t pa_spk_conn;
static int pa_spk_on;           /* speaker started for the current IO session */
static uint32_t pa_spk_clients;  /* IO clients of the Speaker device only (Hawking has its own) */
static uint32_t pa_spk_fail_log, pa_spk_short_log;
static uint64_t pa_spk_taken, pa_spk_dropped, pa_spk_played, pa_spk_queued;
/* timing witness: (host time, AoC read position) at start and at every change of the read position */
static uint64_t pa_spk_h0, pa_spk_p0, pa_spk_hlast, pa_spk_plast;
static uint32_t pa_spk_steps_logged;
#define PA_FIFO_FR  48000u
static int16_t pa_fifo[PA_FIFO_FR * PA_CH];
static pthread_mutex_t pa_feed_lock;
static _Atomic uint64_t pa_fifo_w, pa_fifo_r;
static uint64_t pa_fifo_drop, pa_fifo_max, pa_feed_low, pa_feed_loops;
static pthread_t pa_feed_thread;
static int pa_feed_started;
static void *pa_feeder(void *arg);

static void
pa_spk_start(void)
{
	if (pa_spk_conn == 0) {
		io_service_t sv = IOServiceGetMatchingService(MACH_PORT_NULL, IOServiceMatching("SweetAoCAudio"));
		if (sv == 0) {
			if (pa_spk_fail_log++ < 5) {
				pa_log("speaker: no SweetAoCAudio service (kernel without patch 0514 or sweetaocaudio=0): IO is discarded");
			}
			return;
		}
		kern_return_t kr = IOServiceOpen(sv, mach_task_self(), 0, &pa_spk_conn);
		IOObjectRelease(sv);
		if (kr != KERN_SUCCESS) {
			pa_spk_conn = 0;
			if (pa_spk_fail_log++ < 5) {
				pa_log("speaker: IOServiceOpen failed 0x%x", kr);
			}
			return;
		}
	}
	uint64_t out[1] = { 0 };
	uint32_t cnt = 1;
	kern_return_t kr = IOConnectCallScalarMethod(pa_spk_conn, 0, NULL, 0, out, &cnt);
	pthread_mutex_lock(&pa_feed_lock);
	{
		uint64_t w0 = atomic_load(&pa_fifo_w);
		for (uint32_t f = 0; f < PA_PREFILL; f++) {
			uint32_t at = (uint32_t)((w0 + f) % PA_FIFO_FR);
			pa_fifo[at * PA_CH] = pa_fifo[at * PA_CH + 1] = 0;
		}
		atomic_store(&pa_fifo_r, w0);
		atomic_store(&pa_fifo_w, w0 + PA_PREFILL);
	}
	pa_fifo_drop = pa_fifo_max = pa_feed_low = pa_feed_loops = 0;
	pa_lvl_sum = 0;
	pa_lvl_n = pa_lvl_windows = 0;
	pa_spk_sessions++;
	pa_servo_on = 1;
	atomic_store(&pa_corr_ppb, pa_servo_on ? pa_corr_i : 0);      /* new session: keep the learned rate, drop the level term */
	pa_next_st = -1;
	pa_st_jumps = pa_st_logged = 0;
	pa_spk_h0 = 0;
	pa_spk_steps_logged = 0;
	pa_spk_on = kr == KERN_SUCCESS;
	pthread_mutex_unlock(&pa_feed_lock);
	if (pa_spk_on && !pa_feed_started) {
		pa_feed_started = pthread_create(&pa_feed_thread, NULL, pa_feeder, NULL) == 0;
		if (!pa_feed_started) {
			pa_log("speaker: feeder thread not created");
		}
	}
	pa_log("speaker: start %s (0x%x), ring %llu bytes", pa_spk_on ? "ok" : "FAILED", kr, (unsigned long long)out[0]);
}

static void
pa_spk_stop(void)
{
	pthread_mutex_lock(&pa_feed_lock);     /* the feeder is outside the kernel from here on */
	int was_on = pa_spk_on;
	pa_spk_on = 0;
	pthread_mutex_unlock(&pa_feed_lock);
	if (pa_spk_conn != 0 && was_on) {
		uint32_t cnt = 0;
		pa_log("speaker: session %u servo %s: %u HAL output-time jumps, IO cycle %u frames", pa_spk_sessions, pa_servo_on ? "on" : "off",
		    pa_st_jumps, pa_io_n_last);
		pa_log("speaker: fifo: max fill %llu frames, %llu frames dropped, %llu of %llu feeder passes found the AoC ring low",
		    (unsigned long long)pa_fifo_max, (unsigned long long)pa_fifo_drop, (unsigned long long)pa_feed_low,
		    (unsigned long long)pa_feed_loops);
		IOConnectCallScalarMethod(pa_spk_conn, 2, NULL, 0, NULL, &cnt);
		pa_log("speaker: stop (taken %llu bytes, dropped %llu, AoC played %llu, queued %llu)", (unsigned long long)pa_spk_taken,
		    (unsigned long long)pa_spk_dropped, (unsigned long long)pa_spk_played, (unsigned long long)pa_spk_queued);
		if (pa_spk_h0 != 0 && pa_spk_hlast > pa_spk_h0) {
			mach_timebase_info_data_t tb;
			mach_timebase_info(&tb);
			double ns = (double)(pa_spk_hlast - pa_spk_h0) * tb.numer / tb.denom;
			double fr = (double)(pa_spk_plast - pa_spk_p0) / 4.0;     /* s16 stereo: 4 bytes per frame */
			pa_log("speaker: timing: %.0f frames in %.3f s between first and last read-position change = %.2f Hz (%+.0f ppm vs 48000)",
			    fr, ns / 1e9, fr / (ns / 1e9), (fr / (ns / 1e9) / PA_RATE - 1.0) * 1e6);
		}
	}
	pa_spk_on = 0;
}

/*
 * Software FIFO between the HAL and the AoC ring. Media playback (Safari) renders IO cycles of up to 4096 frames (16 KiB), more
 * than the AoC ring takes (16 KiB ring, writes limited to 3/4 of it): writing a cycle straight into the ring dropped up to a
 * quarter of every cycle (listening run aud2: "ring full", 2.6 MB of 17 MB dropped, heard as stutter). The IO thread now only
 * converts into this FIFO (1 s); a feeder thread tops the AoC ring up every PA_FEED_US.
 * Single producer (HAL IO thread), single consumer (feeder); positions are monotonic frame counts.
 */
#define PA_FEED_US  4000u
static int16_t pa_fifo[PA_FIFO_FR * PA_CH];
static pthread_mutex_t pa_feed_lock = PTHREAD_MUTEX_INITIALIZER;   /* held by the feeder while it talks to the kernel */

/* one kernel write of n frames from p; returns frames taken, -1 on a failed call */
static int
pa_spk_push(const int16_t *p, uint32_t n)
{
	uint64_t out[3] = { 0 };
	uint32_t cnt = 3;
	size_t bytes = (size_t)n * PA_CH * sizeof(int16_t);
	kern_return_t kr = IOConnectCallMethod(pa_spk_conn, 1, NULL, 0, p, bytes, out, &cnt, NULL, NULL);
	if (kr != KERN_SUCCESS) {
		if (pa_spk_fail_log++ < 5) {
			pa_log("speaker: write failed 0x%x, IO discarded from now on", kr);
		}
		return -1;
	}
	pa_spk_taken += out[0];
	if (out[1] != pa_spk_played || pa_spk_h0 == 0) {
		uint64_t h = mach_absolute_time();
		if (pa_spk_h0 == 0) {
			pa_spk_h0 = h;
			pa_spk_p0 = out[1];
		} else if (pa_spk_steps_logged < 12) {
			pa_spk_steps_logged++;
			pa_log("speaker: step +%llu bytes after %llu ticks (queued %llu)", (unsigned long long)(out[1] - pa_spk_played),
			    (unsigned long long)(h - pa_spk_hlast), (unsigned long long)out[2]);
		}
		pa_spk_hlast = h;
		pa_spk_plast = out[1];
	}
	pa_spk_played = out[1];
	pa_spk_queued = out[2];
	return (int)(out[0] / (PA_CH * sizeof(int16_t)));
}

/* feeder thread, every pass: lvl = frames buffered on our side */
static void
pa_servo(double lvl)
{
	pa_lvl_sum += lvl;
	if (++pa_lvl_n < 85) {          /* 85 passes of 4 ms: one window covers several 4096-frame IO cycles */
		return;
	}
	double avg = pa_lvl_sum / pa_lvl_n;
	pa_lvl_sum = 0;
	pa_lvl_n = 0;
	pa_lvl_windows++;
	static double ew;
	ew = pa_lvl_windows <= 1 ? avg : ew + 0.2 * (avg - ew);
	avg = ew;
	if (!pa_servo_on) {
		if (pa_lvl_windows % 30 == 3) {
			pa_log("speaker: clock (servo off this session): level %.0f frames", avg);
		}
		return;
	}
	if (pa_lvl_windows <= 2) {
		pa_lvl_ref = avg;       /* the level after the session settled is the reference */
		return;
	}
	double err = avg - pa_lvl_ref;  /* > 0: the HAL delivers faster than the AoC plays: stretch the period */
	pa_corr_i += (int64_t)(PA_KI_PPB * err);
	pa_corr_i = pa_corr_i > PA_CORR_MAX ? PA_CORR_MAX : pa_corr_i < -PA_CORR_MAX ? -PA_CORR_MAX : pa_corr_i;
	int64_t c = pa_corr_i + (int64_t)(PA_KP_PPB * err);
	int64_t prev = atomic_load(&pa_corr_ppb);
	c = c > prev + PA_STEP_PPB ? prev + PA_STEP_PPB : c < prev - PA_STEP_PPB ? prev - PA_STEP_PPB : c;
	c = c > PA_CORR_MAX ? PA_CORR_MAX : c < -PA_CORR_MAX ? -PA_CORR_MAX : c;
	atomic_store(&pa_corr_ppb, c);
	if (pa_lvl_windows % 30 == 3) {
		pa_log("speaker: clock: level %.0f frames (ref %.0f), correction %+.1f ppm (integral %+.1f ppm)", avg, pa_lvl_ref,
		    (double)c / 1000.0, (double)pa_corr_i / 1000.0);
	}
}

static void *
pa_feeder(void *arg)
{
	(void)arg;
	/* time-constraint scheduling like a HAL IO thread: 4 ms period, 0.5 ms computation */
	mach_timebase_info_data_t tb;
	mach_timebase_info(&tb);
	struct thread_time_constraint_policy pol;
	pol.period = (uint32_t)((uint64_t)PA_FEED_US * 1000 * tb.denom / tb.numer);
	pol.computation = pol.period / 8;
	pol.constraint = pol.period / 2;
	pol.preemptible = 1;
	kern_return_t kr = thread_policy_set(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
	    (thread_policy_t)&pol, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
	pa_log("speaker: feeder up (time constraint 0x%x)", kr);
	for (;;) {
		pthread_mutex_lock(&pa_feed_lock);
		if (pa_spk_on) {
			pa_feed_loops++;
			int low = 1;
			for (;;) {
				uint64_t r = atomic_load(&pa_fifo_r), w = atomic_load(&pa_fifo_w);
				if (w == r) {
					break;
				}
				uint32_t at = (uint32_t)(r % PA_FIFO_FR), k = (uint32_t)(w - r);
				k = k > 1024 ? 1024 : k;
				k = k > PA_FIFO_FR - at ? PA_FIFO_FR - at : k;
				int t = pa_spk_push(&pa_fifo[at * PA_CH], k);
				if (t < 0) {
					pa_spk_on = 0;
					break;
				}
				atomic_store(&pa_fifo_r, r + (uint64_t)t);
				if ((uint32_t)t < k) {
					low = 0;        /* ring full: topped up */
					break;
				}
			}
			if (low && pa_spk_on && pa_spk_queued < 2048) {
				pa_feed_low++;          /* fifo ran dry with less than 512 frames (10.7 ms) left in the AoC ring */
			}
			if (pa_spk_on) {
				pa_servo((double)(atomic_load(&pa_fifo_w) - atomic_load(&pa_fifo_r)) + (double)pa_spk_queued / 4.0);
			}
		}
		pthread_mutex_unlock(&pa_feed_lock);
		usleep(PA_FEED_US);
	}
	return NULL;
}

/* HAL IO thread: n frames of float32 stereo -> s16 stereo into the FIFO, scaled by the master volume (linear: the control
 * reports 20*log10(scalar) dB) */
static void
pa_spk_write(const Float32 *src, UInt32 n)
{
	Float32 g = pa_volume;

	if (!pa_spk_on) {
		return;
	}
	uint64_t w = atomic_load(&pa_fifo_w), r = atomic_load(&pa_fifo_r);
	uint64_t room = PA_FIFO_FR - (w - r);
	if (n > room) {
		pa_fifo_drop += n - room;
		pa_spk_dropped += (uint64_t)(n - room) * PA_CH * sizeof(int16_t);
		if (pa_spk_short_log++ < 10) {
			pa_log("speaker: fifo full, %llu of %u frames dropped", (unsigned long long)(n - room), n);
		}
		n = (UInt32)room;
	}
	for (UInt32 f = 0; f < n; f++) {
		uint32_t at = (uint32_t)((w + f) % PA_FIFO_FR);
		for (UInt32 c = 0; c < PA_CH; c++) {
			Float32 v = src[f * PA_CH + c] * g;
			v = v > 1.0f ? 1.0f : v < -1.0f ? -1.0f : v;
			pa_fifo[at * PA_CH + c] = (int16_t)(v * 32767.0f);
		}
	}
	atomic_store(&pa_fifo_w, w + n);
	if (w + n - r > pa_fifo_max) {
		pa_fifo_max = w + n - r;
	}
}

static AudioStreamBasicDescription
pa_format(void)
{
	AudioStreamBasicDescription f = { 0 };

	f.mSampleRate = PA_RATE;
	f.mFormatID = kAudioFormatLinearPCM;
	f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
	f.mBytesPerPacket = 4 * PA_CH;
	f.mFramesPerPacket = 1;
	f.mBytesPerFrame = 4 * PA_CH;
	f.mChannelsPerFrame = PA_CH;
	f.mBitsPerChannel = 32;
	return f;
}

/* ---- COM plumbing ---- */
static HRESULT pa_QueryInterface(void *self, REFIID iid, LPVOID *out);
static ULONG pa_AddRef(void *self);
static ULONG pa_Release(void *self);
static OSStatus pa_Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host);
static OSStatus pa_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *ci, AudioObjectID *out);
static OSStatus pa_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID dev);
static OSStatus pa_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID dev, const AudioServerPlugInClientInfo *ci);
static OSStatus pa_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID dev, const AudioServerPlugInClientInfo *ci);
static OSStatus pa_PerformConfigChange(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt64 act, void *info);
static OSStatus pa_AbortConfigChange(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt64 act, void *info);
static Boolean pa_HasProperty(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a);
static OSStatus pa_IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out);
static OSStatus pa_GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *out);
static OSStatus pa_GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 in, UInt32 *out, void *data);
static OSStatus pa_SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 in, const void *data);
static OSStatus pa_StartIO(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client);
static OSStatus pa_StopIO(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client);
static OSStatus pa_GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, Float64 *st, UInt64 *ht, UInt64 *seed);
static OSStatus pa_WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, Boolean *will, Boolean *inplace);
static OSStatus pa_BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci);
static OSStatus pa_DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, AudioObjectID st, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci, void *main, void *sec);
static OSStatus pa_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci);

static AudioServerPlugInDriverInterface pa_vtbl = {
	NULL, pa_QueryInterface, pa_AddRef, pa_Release, pa_Initialize, pa_CreateDevice, pa_DestroyDevice, pa_AddDeviceClient,
	pa_RemoveDeviceClient, pa_PerformConfigChange, pa_AbortConfigChange, pa_HasProperty, pa_IsPropertySettable,
	pa_GetPropertyDataSize, pa_GetPropertyData, pa_SetPropertyData, pa_StartIO, pa_StopIO, pa_GetZeroTimeStamp,
	pa_WillDoIOOperation, pa_BeginIOOperation, pa_DoIOOperation, pa_EndIOOperation
};
static AudioServerPlugInDriverInterface *pa_vtbl_ptr = &pa_vtbl;
static AudioServerPlugInDriverRef pa_driver = &pa_vtbl_ptr;

void *PixOSAudio_Create(CFAllocatorRef alloc, CFUUIDRef type);

void *
PixOSAudio_Create(CFAllocatorRef alloc, CFUUIDRef type)
{
	(void)alloc;
	pa_log("factory called");
	return CFEqual(type, kAudioServerPlugInTypeUUID) ? pa_driver : NULL;
}

static HRESULT
pa_QueryInterface(void *self, REFIID iid, LPVOID *out)
{
	(void)self;
	CFUUIDRef req = CFUUIDCreateFromUUIDBytes(NULL, iid);
	HRESULT r = E_NOINTERFACE;

	if (CFEqual(req, IUnknownUUID) || CFEqual(req, kAudioServerPlugInDriverInterfaceUUID)) {
		atomic_fetch_add(&pa_refs, 1);
		*out = pa_driver;
		r = S_OK;
	} else {
		*out = NULL;
	}
	CFRelease(req);
	return r;
}

static ULONG pa_AddRef(void *self) { (void)self; return atomic_fetch_add(&pa_refs, 1) + 1; }
static ULONG pa_Release(void *self) { (void)self; return atomic_fetch_sub(&pa_refs, 1) - 1; }

static OSStatus
pa_Initialize(AudioServerPlugInDriverRef d, AudioServerPlugInHostRef host)
{
	(void)d;
	pa_host = host;
	mach_timebase_info_data_t tb;

	mach_timebase_info(&tb);
	pa_period_ticks = (uint64_t)((double)PA_ZTS / PA_RATE * 1e9 * tb.denom / tb.numer);
	pa_log("Initialize (host %p, zts period %llu ticks)", host, pa_period_ticks);
	return kAudioHardwareNoError;
}

static OSStatus pa_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc, const AudioServerPlugInClientInfo *ci, AudioObjectID *out) { (void)d; (void)desc; (void)ci; (void)out; return kAudioHardwareUnsupportedOperationError; }
static OSStatus pa_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID dev) { (void)d; (void)dev; return kAudioHardwareUnsupportedOperationError; }
static OSStatus pa_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID dev, const AudioServerPlugInClientInfo *ci) { (void)d; pa_log("AddDeviceClient dev %u pid %d", dev, ci ? ci->mProcessID : -1); return 0; }
static OSStatus pa_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID dev, const AudioServerPlugInClientInfo *ci) { (void)d; (void)dev; (void)ci; return 0; }
static OSStatus pa_PerformConfigChange(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt64 act, void *info) { (void)d; (void)dev; (void)act; (void)info; return 0; }
static OSStatus pa_AbortConfigChange(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt64 act, void *info) { (void)d; (void)dev; (void)act; (void)info; return 0; }

/* ---- properties ---- */
#define PA_RET(type, val) do { if (in < sizeof(type)) return kAudioHardwareBadPropertySizeError; *(type *)data = (val); *out = sizeof(type); return 0; } while (0)
#define PA_SIZE(sz) do { *out = (UInt32)(sz); return 0; } while (0)

static UInt32
pa_size(AudioObjectID obj, const AudioObjectPropertyAddress *a)
{
	switch (a->mSelector) {
	case kAudioObjectPropertyBaseClass: case kAudioObjectPropertyClass: return sizeof(AudioClassID);
	case kAudioObjectPropertyOwner: return sizeof(AudioObjectID);
	case kAudioObjectPropertyName: case kAudioObjectPropertyManufacturer: case kAudioDevicePropertyDeviceUID: case kAudioDevicePropertyModelUID:
	case kAudioPlugInPropertyResourceBundle: return sizeof(CFStringRef);
	case kAudioObjectPropertyOwnedObjects:
		return obj == kObjPlugIn ? 2 * sizeof(AudioObjectID) : obj == kObjDevice ? 2 * sizeof(AudioObjectID) : obj == kObjHawk ? sizeof(AudioObjectID) : 0;
	case kAudioPlugInPropertyDeviceList: return 2 * sizeof(AudioObjectID);
	case kAudioPlugInPropertyTranslateUIDToDevice: return sizeof(AudioObjectID);
	case kAudioDevicePropertyStreams: return (a->mScope == kAudioObjectPropertyScopeInput) == (obj == kObjHawk) ? sizeof(AudioObjectID) : 0;
	case kAudioObjectPropertyControlList: return obj == kObjHawk ? 0 : sizeof(AudioObjectID);
	case kAudioDevicePropertyRelatedDevices: return sizeof(AudioObjectID);
	case kAudioDevicePropertyNominalSampleRate: return sizeof(Float64);
	case kAudioDevicePropertyAvailableNominalSampleRates: return sizeof(AudioValueRange);
	case kAudioDevicePropertyPreferredChannelsForStereo: return 2 * sizeof(UInt32);
	case kAudioStreamPropertyVirtualFormat: case kAudioStreamPropertyPhysicalFormat: return sizeof(AudioStreamBasicDescription);
	case kAudioStreamPropertyAvailableVirtualFormats: case kAudioStreamPropertyAvailablePhysicalFormats: return sizeof(AudioStreamRangedDescription);
	case kAudioLevelControlPropertyDecibelRange: return sizeof(AudioValueRange);
	case kAudioLevelControlPropertyScalarValue: case kAudioLevelControlPropertyDecibelValue: return sizeof(Float32);
	default: return sizeof(UInt32);
	}
}

static Boolean
pa_HasProperty(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a)
{
	(void)d; (void)pid;
	switch (obj) {
	case kObjPlugIn:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: case kAudioObjectPropertyClass: case kAudioObjectPropertyOwner: case kAudioObjectPropertyManufacturer:
		case kAudioObjectPropertyOwnedObjects: case kAudioPlugInPropertyDeviceList: case kAudioPlugInPropertyTranslateUIDToDevice:
		case kAudioPlugInPropertyResourceBundle: return true;
		}
		break;
	case kObjDevice: case kObjHawk:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: case kAudioObjectPropertyClass: case kAudioObjectPropertyOwner: case kAudioObjectPropertyName:
		case kAudioObjectPropertyManufacturer: case kAudioObjectPropertyOwnedObjects: case kAudioDevicePropertyDeviceUID:
		case kAudioDevicePropertyModelUID: case kAudioDevicePropertyTransportType: case kAudioDevicePropertyRelatedDevices:
		case kAudioDevicePropertyClockDomain: case kAudioDevicePropertyDeviceIsAlive: case kAudioDevicePropertyDeviceIsRunning:
		case kAudioDevicePropertyDeviceCanBeDefaultDevice: case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
		case kAudioDevicePropertyLatency: case kAudioDevicePropertyStreams: case kAudioObjectPropertyControlList:
		case kAudioDevicePropertySafetyOffset: case kAudioDevicePropertyNominalSampleRate: case kAudioDevicePropertyAvailableNominalSampleRates:
		case kAudioDevicePropertyIsHidden: case kAudioDevicePropertyZeroTimeStampPeriod: case kAudioDevicePropertyPreferredChannelsForStereo:
			return true;
		}
		break;
	case kObjStream: case kObjHawkIn:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: case kAudioObjectPropertyClass: case kAudioObjectPropertyOwner: case kAudioStreamPropertyIsActive:
		case kAudioStreamPropertyDirection: case kAudioStreamPropertyTerminalType: case kAudioStreamPropertyStartingChannel:
		case kAudioStreamPropertyLatency: case kAudioStreamPropertyVirtualFormat: case kAudioStreamPropertyPhysicalFormat:
		case kAudioStreamPropertyAvailableVirtualFormats: case kAudioStreamPropertyAvailablePhysicalFormats: return true;
		}
		break;
	case kObjVolume:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: case kAudioObjectPropertyClass: case kAudioObjectPropertyOwner: case kAudioControlPropertyScope:
		case kAudioControlPropertyElement: case kAudioLevelControlPropertyScalarValue: case kAudioLevelControlPropertyDecibelValue:
		case kAudioLevelControlPropertyDecibelRange: return true;
		}
		break;
	}
	return false;
}

static OSStatus
pa_IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, Boolean *out)
{
	if (!pa_HasProperty(d, obj, pid, a)) {
		return kAudioHardwareUnknownPropertyError;
	}
	*out = (obj == kObjVolume && (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue)) ||
	    (PA_IS_DEV(obj) && a->mSelector == kAudioDevicePropertyNominalSampleRate) ||
	    (PA_IS_STREAM(obj) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat));
	return 0;
}

static OSStatus
pa_GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 *out)
{
	(void)qs; (void)q;
	if (!pa_HasProperty(d, obj, pid, a)) {
		return kAudioHardwareUnknownPropertyError;
	}
	PA_SIZE(pa_size(obj, a));
}

static Float32 pa_db(Float32 s) { return s <= 0.0001f ? -96.0f : 20.0f * __builtin_log10f(s); }

static OSStatus
pa_GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 in, UInt32 *out, void *data)
{
	if (!pa_HasProperty(d, obj, pid, a)) {
		return kAudioHardwareUnknownPropertyError;
	}
	UInt32 sel = a->mSelector;

	if (obj == kObjPlugIn) {
		switch (sel) {
		case kAudioObjectPropertyBaseClass: PA_RET(AudioClassID, kAudioObjectClassID);
		case kAudioObjectPropertyClass: PA_RET(AudioClassID, kAudioPlugInClassID);
		case kAudioObjectPropertyOwner: PA_RET(AudioObjectID, kAudioObjectUnknown);
		case kAudioObjectPropertyManufacturer: PA_RET(CFStringRef, CFSTR("PixOS"));
		case kAudioObjectPropertyOwnedObjects: case kAudioPlugInPropertyDeviceList:
			if (in < 2 * sizeof(AudioObjectID)) {
				return kAudioHardwareBadPropertySizeError;
			}
			((AudioObjectID *)data)[0] = kObjDevice;
			((AudioObjectID *)data)[1] = kObjHawk;
			*out = 2 * sizeof(AudioObjectID);
			return 0;
		case kAudioPlugInPropertyTranslateUIDToDevice: {
			AudioObjectID r = kAudioObjectUnknown;

			if (qs == sizeof(CFStringRef) && CFEqual(*(const CFStringRef *)q, CFSTR(PA_UID))) {
				r = kObjDevice;
			} else if (qs == sizeof(CFStringRef) && CFEqual(*(const CFStringRef *)q, CFSTR(PA_UID_HAWK))) {
				r = kObjHawk;
			}
			PA_RET(AudioObjectID, r);
		}
		case kAudioPlugInPropertyResourceBundle: PA_RET(CFStringRef, CFSTR(""));
		}
	} else if (PA_IS_DEV(obj)) {
		Boolean hawk = obj == kObjHawk;

		switch (sel) {
		case kAudioObjectPropertyBaseClass: PA_RET(AudioClassID, kAudioObjectClassID);
		case kAudioObjectPropertyClass: PA_RET(AudioClassID, kAudioDeviceClassID);
		case kAudioObjectPropertyOwner: PA_RET(AudioObjectID, kObjPlugIn);
		case kAudioObjectPropertyName: PA_RET(CFStringRef, hawk ? CFSTR("Hawking") : CFSTR("Speaker"));
		case kAudioObjectPropertyManufacturer: PA_RET(CFStringRef, CFSTR("PixOS"));
		case kAudioDevicePropertyDeviceUID: PA_RET(CFStringRef, hawk ? CFSTR(PA_UID_HAWK) : CFSTR(PA_UID));
		case kAudioDevicePropertyModelUID: PA_RET(CFStringRef, hawk ? CFSTR("PixOSHawking_Model") : CFSTR("PixOSSpeaker_Model"));
		case kAudioObjectPropertyOwnedObjects:
			if (hawk) {
				PA_RET(AudioObjectID, kObjHawkIn);
			}
			if (in < 2 * sizeof(AudioObjectID)) {
				return kAudioHardwareBadPropertySizeError;
			}
			((AudioObjectID *)data)[0] = kObjStream;
			((AudioObjectID *)data)[1] = kObjVolume;
			*out = 2 * sizeof(AudioObjectID);
			return 0;
		case kAudioDevicePropertyTransportType: PA_RET(UInt32, kAudioDeviceTransportTypeBuiltIn);
		case kAudioDevicePropertyRelatedDevices: PA_RET(AudioObjectID, obj);
		case kAudioDevicePropertyClockDomain: PA_RET(UInt32, 0);
		case kAudioDevicePropertyDeviceIsAlive: PA_RET(UInt32, 1);
		case kAudioDevicePropertyDeviceIsRunning: PA_RET(UInt32, pa_io_clients > 0);
		case kAudioDevicePropertyDeviceCanBeDefaultDevice: case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
			PA_RET(UInt32, !hawk && a->mScope != kAudioObjectPropertyScopeInput);
		case kAudioDevicePropertyLatency: case kAudioDevicePropertySafetyOffset: PA_RET(UInt32, 0);
		case kAudioDevicePropertyStreams:
			if ((a->mScope == kAudioObjectPropertyScopeInput) != hawk) {
				*out = 0;
				return 0;
			}
			PA_RET(AudioObjectID, hawk ? kObjHawkIn : kObjStream);
		case kAudioObjectPropertyControlList:
			if (hawk) {
				*out = 0;
				return 0;
			}
			PA_RET(AudioObjectID, kObjVolume);
		case kAudioDevicePropertyNominalSampleRate: PA_RET(Float64, PA_RATE);
		case kAudioDevicePropertyAvailableNominalSampleRates: { AudioValueRange r = { PA_RATE, PA_RATE }; PA_RET(AudioValueRange, r); }
		case kAudioDevicePropertyIsHidden: PA_RET(UInt32, 0);
		case kAudioDevicePropertyZeroTimeStampPeriod: PA_RET(UInt32, PA_ZTS);
		case kAudioDevicePropertyPreferredChannelsForStereo:
			if (in < 2 * sizeof(UInt32)) {
				return kAudioHardwareBadPropertySizeError;
			}
			((UInt32 *)data)[0] = 1;
			((UInt32 *)data)[1] = 2;
			*out = 2 * sizeof(UInt32);
			return 0;
		}
	} else if (PA_IS_STREAM(obj)) {
		Boolean in_stream = obj == kObjHawkIn;

		switch (sel) {
		case kAudioObjectPropertyBaseClass: PA_RET(AudioClassID, kAudioObjectClassID);
		case kAudioObjectPropertyClass: PA_RET(AudioClassID, kAudioStreamClassID);
		case kAudioObjectPropertyOwner: PA_RET(AudioObjectID, in_stream ? kObjHawk : kObjDevice);
		case kAudioStreamPropertyIsActive: PA_RET(UInt32, 1);
		case kAudioStreamPropertyDirection: PA_RET(UInt32, in_stream ? 1 : 0);
		case kAudioStreamPropertyTerminalType: PA_RET(UInt32, in_stream ? kAudioStreamTerminalTypeMicrophone : kAudioStreamTerminalTypeSpeaker);
		case kAudioStreamPropertyStartingChannel: PA_RET(UInt32, 1);
		case kAudioStreamPropertyLatency: PA_RET(UInt32, 0);
		case kAudioStreamPropertyVirtualFormat: case kAudioStreamPropertyPhysicalFormat: PA_RET(AudioStreamBasicDescription, pa_format());
		case kAudioStreamPropertyAvailableVirtualFormats: case kAudioStreamPropertyAvailablePhysicalFormats: {
			AudioStreamRangedDescription r = { pa_format(), { PA_RATE, PA_RATE } };
			PA_RET(AudioStreamRangedDescription, r);
		}
		}
	} else if (obj == kObjVolume) {
		switch (sel) {
		case kAudioObjectPropertyBaseClass: PA_RET(AudioClassID, kAudioLevelControlClassID);
		case kAudioObjectPropertyClass: PA_RET(AudioClassID, kAudioVolumeControlClassID);
		case kAudioObjectPropertyOwner: PA_RET(AudioObjectID, kObjDevice);
		case kAudioControlPropertyScope: PA_RET(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput);
		case kAudioControlPropertyElement: PA_RET(AudioObjectPropertyElement, kAudioObjectPropertyElementMain);
		case kAudioLevelControlPropertyScalarValue: PA_RET(Float32, pa_volume);
		case kAudioLevelControlPropertyDecibelValue: PA_RET(Float32, pa_db(pa_volume));
		case kAudioLevelControlPropertyDecibelRange: { AudioValueRange r = { -96.0, 0.0 }; PA_RET(AudioValueRange, r); }
		}
	}
	return kAudioHardwareUnknownPropertyError;
}

static OSStatus
pa_SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID obj, pid_t pid, const AudioObjectPropertyAddress *a, UInt32 qs, const void *q, UInt32 in, const void *data)
{
	(void)d; (void)qs; (void)q;
	if (obj == kObjVolume && (a->mSelector == kAudioLevelControlPropertyScalarValue || a->mSelector == kAudioLevelControlPropertyDecibelValue) && in >= sizeof(Float32)) {
		Float32 v = *(const Float32 *)data;

		if (a->mSelector == kAudioLevelControlPropertyDecibelValue) {
			v = v <= -96.0f ? 0.0f : __builtin_powf(10.0f, v / 20.0f);
		}
		pa_volume = v < 0 ? 0 : v > 1 ? 1 : v;
		pa_log("volume set to %.3f by pid %d", (double)pa_volume, pid);
		AudioObjectPropertyAddress ch[2] = { { kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain },
		                                     { kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain } };
		if (pa_host != NULL) {
			pa_host->PropertiesChanged(pa_host, kObjVolume, 2, ch);
		}
		return 0;
	}
	if ((PA_IS_DEV(obj) && a->mSelector == kAudioDevicePropertyNominalSampleRate) ||
	    (PA_IS_STREAM(obj) && (a->mSelector == kAudioStreamPropertyVirtualFormat || a->mSelector == kAudioStreamPropertyPhysicalFormat))) {
		return 0;       /* one fixed format: accepted as is */
	}
	pa_log("SetPropertyData obj %u sel '%.4s' refused", obj, (const char *)&a->mSelector);
	return kAudioHardwareUnknownPropertyError;
}

/* ---- IO ---- */
static OSStatus
pa_StartIO(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client)
{
	(void)d; (void)dev;
	pthread_mutex_lock(&pa_lock);
	if (pa_io_clients++ == 0) {
		pa_anchor = mach_absolute_time();
		pa_ts_host = pa_anchor;
		pa_ts_count = 0;
	}
	int first = dev == kObjDevice && pa_spk_clients++ == 0;
	pthread_mutex_unlock(&pa_lock);
	if (first) {
		pa_spk_start();
	}
	pa_log("StartIO client %u (running %u)", client, pa_io_clients);
	return 0;
}

static OSStatus
pa_StopIO(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client)
{
	(void)d; (void)dev;
	pthread_mutex_lock(&pa_lock);
	int last = 0;
	if (pa_io_clients > 0) {
		pa_io_clients--;
	}
	if (dev == kObjDevice && pa_spk_clients > 0) {
		last = --pa_spk_clients == 0;
	}
	pthread_mutex_unlock(&pa_lock);
	if (last) {
		pa_spk_stop();
	}
	pa_log("StopIO client %u (running %u, frames written so far %llu)", client, pa_io_clients, pa_frames_written);
	return 0;
}

static OSStatus
pa_GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, Float64 *st, UInt64 *ht, UInt64 *seed)
{
	(void)d; (void)dev; (void)client;
	uint64_t now = mach_absolute_time();

	pthread_mutex_lock(&pa_lock);
	int64_t c = atomic_load(&pa_corr_ppb);
	uint64_t per = (uint64_t)((double)pa_period_ticks * (1.0 + (double)c * 1e-9));
	while (pa_ts_host + per <= now) {
		pa_ts_host += per;
		pa_ts_count++;
	}
	*st = (Float64)(pa_ts_count * PA_ZTS);
	*ht = pa_ts_host;
	*seed = 1;
	pthread_mutex_unlock(&pa_lock);
	return 0;
}

static OSStatus
pa_WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, Boolean *will, Boolean *inplace)
{
	(void)d; (void)client;
	*will = op == (dev == kObjHawk ? kAudioServerPlugInIOOperationReadInput : kAudioServerPlugInIOOperationWriteMix);
	*inplace = true;
	return 0;
}

static OSStatus pa_BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci) { (void)d; (void)dev; (void)client; (void)op; (void)n; (void)ci; return 0; }

static OSStatus
pa_DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, AudioObjectID st, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci, void *main, void *sec)
{
	(void)d; (void)dev; (void)st; (void)client; (void)ci; (void)sec;
	if (op == kAudioServerPlugInIOOperationReadInput && main != NULL) {
		memset(main, 0, (size_t)n * 4 * PA_CH);      /* Hawking input: silence */
		return 0;
	}
	if (op == kAudioServerPlugInIOOperationWriteMix) {
		if (pa_frames_written == 0) {
			pa_log("first WriteMix (%u frames): audio reaches the device (speaker %s)", n, pa_spk_on ? "on" : "off, discarded");
		}
		pa_frames_written += n;
		if (dev == kObjDevice && main != NULL) {
			if (ci != NULL && pa_spk_on) {
				Float64 ost = ci->mOutputTime.mSampleTime;
				if (pa_next_st >= 0 && (ost != pa_next_st || n != pa_io_n_last)) {
					pa_st_jumps++;
					if (pa_st_logged++ < 20) {
						pa_log("speaker: HAL output time %.0f, expected %.0f (%+.0f frames), cycle %u frames (last %u), servo %s",
						    ost, pa_next_st, ost - pa_next_st, n, pa_io_n_last, pa_servo_on ? "on" : "off");
					}
				}
				pa_next_st = ost + n;
				pa_io_n_last = n;
			}
			pa_spk_write((const Float32 *)main, n);
		}
	}
	return 0;
}

static OSStatus pa_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci) { (void)d; (void)dev; (void)client; (void)op; (void)n; (void)ci; return 0; }
