/*
 * pixtone: a test tone for the PixOS cheetah audio bring-up. Sets the AVAudioSession category to Playback (MediaPlayback, 'csav':
 * the category whose route list puts the Bluetooth A2DP port ahead of the built-in speaker) and plays a 440 Hz sine through an
 * AudioQueue for DUR seconds every PERIOD seconds, after an initial DELAY. Why: the ringtone preview in Settings ('crnp') is culled
 * while iOS believes the ringer switch is off (run pa6: "Culling route connection because ringer switch is off"), and the phone
 * has no media to play without Wi-Fi, so the A2DP path (AVDTP START) was never exercised with a media session.
 *
 * Each cycle prints one line through kern.sweetulog (kernel patch 0452): the AudioQueue status codes, the session calls' results
 * and the current route's first output port type and UID. Frameworks are opened with dlopen/dlsym (linking the macOS SDK
 * framework stubs put Versions/A install names into the binary, which dyld cannot find on iOS; run pa4).
 *
 * Ringer: VirtualAudio reads the ringer switch from the notify state "com.apple.springboard.ringerstate" (strings in
 * VirtualAudio.plugin, SystemSettingsManager_Aspen::UpdateRingerSwitchState); the phone has no switch and run pa7 showed
 * "Culling route connection because ringer switch is off ... 'pspk'". With RING=1 (default) pixtone sets the state to 1 (ringer on)
 * and posts the notification at start and before every cycle, logging the state it found.
 *
 * Trace (TRACE=1, default 0): VirtualAudio's routing decisions ("Attempting to build concrete route(s)", "Searching AbstractRoute")
 * are gated by per-logger levels from CFPreferences domain com.apple.coreaudio (keys traceroutingmanager, traceroutingutilities,
 * tracerouting; level >= 6 needed, string "minutiae" = 6), not by the os_log level (static RE of VirtualAudio.plugin 2026-12-03,
 * loggers built by fn 0x1fb218, prefs read at 0x3f1924; mediaserverd re-syncs prefs on SIGHUP, handler 0x3f1890). With TRACE=1
 * pixtone sets those keys for user mobile (mediaserverd's user) and sends SIGHUP to mediaserverd. The keys stay on userdata;
 * TRACE=2 removes them again.
 *
 * A2DP auto-route (A2DP=1, default 1): VirtualAudio creates the Bluetooth A2DP headphones port "non-routable" (run pa9:
 * "creating a bluetooth A2DP headphones port ... non-routable", every [pap/phpB] route then failed) unless the integer default
 * AutoRouteToBluetoothA2DP in domain com.apple.audio.virtualaudio is non-zero, or the device reports in-ear detection with the
 * buds in (static RE of iOS 16.7.x 20H392 VirtualAudio.plugin: BluetoothProfiles_Aspen.cpp:314 at 0x30dfb0 logs w23; w23 = the
 * default, read once through RunTimeDefaults with CFPreferencesGetAppIntegerValue at 0xa672c, or property 'iede' == 1 and
 * [device+0x1b8] == 1). pixtone sets the default for user mobile (mediaserverd's user) at start; it is read once per
 * mediaserverd, at the first A2DP port, and stays on userdata. A2DP=2 removes it.
 * Usage: pixtone [DELAY [PERIOD [DUR [RING [TRACE [A2DP]]]]]]   (defaults 90 30 5 1 0 1)
 */
#include <dlfcn.h>
#include <notify.h>
#include <libproc.h>
#include <signal.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include <AudioToolbox/AudioQueue.h>

typedef void *id;
typedef void *SEL;

static void
out(const char *fmt, ...)
{
	char line[400];
	va_list ap;

	int n = snprintf(line, sizeof(line), "pixtone: ");
	va_start(ap, fmt);
	vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	va_end(ap);
	if (sysctlbyname("kern.sweetulog", NULL, NULL, line, strlen(line) + 1) != 0) {
		fprintf(stderr, "%s\n", line);
	}
}

static id (*p_getClass)(const char *);
static SEL (*p_sel)(const char *);
static void *p_msg;     /* objc_msgSend, cast per call */

#define MSG0(r, o, s)           (((r (*)(id, SEL))p_msg)((o), p_sel(s)))
#define MSG1(r, o, s, a)        (((r (*)(id, SEL, __typeof__(a)))p_msg)((o), p_sel(s), (a)))
#define MSG2(r, o, s, a, b)     (((r (*)(id, SEL, __typeof__(a), __typeof__(b)))p_msg)((o), p_sel(s), (a), (b)))

static const char *
cstr(id nsstring)
{
	const char *s = nsstring != NULL ? MSG0(const char *, nsstring, "UTF8String") : NULL;
	return s != NULL ? s : "(nil)";
}

static long
errcode(id err)
{
	return err != NULL ? MSG0(long, err, "code") : 0;
}

/* first output of [AVAudioSession currentRoute] as "portType/UID", or "(none)" */
static void
route(id session, char *buf, size_t len)
{
	id r = MSG0(id, session, "currentRoute");
	id outs = r != NULL ? MSG0(id, r, "outputs") : NULL;
	unsigned long n = outs != NULL ? MSG0(unsigned long, outs, "count") : 0;

	if (n == 0) {
		snprintf(buf, len, "(none)");
		return;
	}
	id o = MSG1(id, outs, "objectAtIndex:", 0UL);
	snprintf(buf, len, "%s/%s (+%lu)", cstr(MSG0(id, o, "portType")), cstr(MSG0(id, o, "UID")), n - 1);
}

#define RINGER "com.apple.springboard.ringerstate"

/* returns the state found; sets 1 and posts when set != 0 and the state is not 1 */
static uint64_t
ringer(int set)
{
	static int tok = -1;
	uint64_t st = 99;

	if (tok < 0 && notify_register_check(RINGER, &tok) != NOTIFY_STATUS_OK) {
		tok = -1;
		return 98;
	}
	(void)notify_get_state(tok, &st);
	if (set && st != 1) {
		uint32_t a = notify_set_state(tok, 1), b = notify_post(RINGER);
		uint64_t now = 99;

		(void)notify_get_state(tok, &now);
		out("ringer state %llu -> set 1 (set %u post %u), now %llu", (unsigned long long)st, a, b, (unsigned long long)now);
	}
	return st;
}

/* set (on=1) or remove (on=0) the routing trace keys in com.apple.coreaudio for user mobile, then SIGHUP mediaserverd */
static void
trace(int on)
{
	void *cf = dlopen("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation", RTLD_NOW);
	CFStringRef (*mk)(CFAllocatorRef, const char *, CFStringEncoding) = dlsym(cf ? cf : RTLD_DEFAULT, "CFStringCreateWithCString");
	void (*setv)(CFStringRef, CFPropertyListRef, CFStringRef, CFStringRef, CFStringRef) = dlsym(cf ? cf : RTLD_DEFAULT, "CFPreferencesSetValue");
	Boolean (*sync)(CFStringRef, CFStringRef, CFStringRef) = dlsym(cf ? cf : RTLD_DEFAULT, "CFPreferencesSynchronize");
	CFStringRef *anyhost = dlsym(cf ? cf : RTLD_DEFAULT, "kCFPreferencesAnyHost");
	/* run pa9: all three at minutiae made mediaserverd log ~450000 lines in 5 min (database dumps), the USB log kept ~2% and lost
	 * the activation lines; only traceroutingmanager is set now, the other two are removed */
	static const char *keys[] = { "traceroutingmanager", "traceroutingutilities", "tracerouting" };

	if (mk == NULL || setv == NULL || sync == NULL || anyhost == NULL) {
		out("trace GAP: CoreFoundation %p", cf);
		return;
	}
	CFStringRef app = mk(NULL, "com.apple.coreaudio", kCFStringEncodingUTF8), user = mk(NULL, "mobile", kCFStringEncodingUTF8);
	CFStringRef val = mk(NULL, "minutiae", kCFStringEncodingUTF8);

	for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
		setv(mk(NULL, keys[i], kCFStringEncodingUTF8), on && i == 0 ? val : NULL, app, user, *anyhost);
	}
	int ok = sync(app, user, *anyhost);
	pid_t pids[2048];
	int n = proc_listallpids(pids, sizeof(pids)), hup = 0;

	for (int i = 0; i < n; i++) {
		char name[64] = "";

		if (proc_name(pids[i], name, sizeof(name)) > 0 && strcmp(name, "mediaserverd") == 0) {
			hup = kill(pids[i], SIGHUP) == 0 ? pids[i] : -pids[i];
		}
	}
	out("trace %s: com.apple.coreaudio (mobile) sync %d, SIGHUP mediaserverd %d", on ? "on" : "off", ok, hup);
}

/* set (on=1) or remove (on=0) com.apple.audio.virtualaudio AutoRouteToBluetoothA2DP for user mobile */
static void
autoroute(int on)
{
	void *cf = dlopen("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation", RTLD_NOW);
	CFStringRef (*mk)(CFAllocatorRef, const char *, CFStringEncoding) = dlsym(cf ? cf : RTLD_DEFAULT, "CFStringCreateWithCString");
	CFNumberRef (*num)(CFAllocatorRef, CFNumberType, const void *) = dlsym(cf ? cf : RTLD_DEFAULT, "CFNumberCreate");
	void (*setv)(CFStringRef, CFPropertyListRef, CFStringRef, CFStringRef, CFStringRef) = dlsym(cf ? cf : RTLD_DEFAULT, "CFPreferencesSetValue");
	Boolean (*sync)(CFStringRef, CFStringRef, CFStringRef) = dlsym(cf ? cf : RTLD_DEFAULT, "CFPreferencesSynchronize");
	CFPropertyListRef (*copyv)(CFStringRef, CFStringRef, CFStringRef, CFStringRef) = dlsym(cf ? cf : RTLD_DEFAULT, "CFPreferencesCopyValue");
	CFStringRef *anyhost = dlsym(cf ? cf : RTLD_DEFAULT, "kCFPreferencesAnyHost");

	if (mk == NULL || num == NULL || setv == NULL || sync == NULL || copyv == NULL || anyhost == NULL) {
		out("a2dp GAP: CoreFoundation %p", cf);
		return;
	}
	CFStringRef app = mk(NULL, "com.apple.audio.virtualaudio", kCFStringEncodingUTF8), user = mk(NULL, "mobile", kCFStringEncodingUTF8);
	CFStringRef key = mk(NULL, "AutoRouteToBluetoothA2DP", kCFStringEncodingUTF8);
	int one = 1;
	CFPropertyListRef before = copyv(key, app, user, *anyhost);

	setv(key, on ? (CFPropertyListRef)num(NULL, kCFNumberIntType, &one) : NULL, app, user, *anyhost);
	int ok = sync(app, user, *anyhost);
	CFPropertyListRef after = copyv(key, app, user, *anyhost);

	out("a2dp %s: com.apple.audio.virtualaudio AutoRouteToBluetoothA2DP (mobile) was %s, sync %d, now %s", on ? "on" : "off",
	    before ? "set" : "unset", ok, after ? "set" : "unset");
}

#define RATE 44100.0
static double s_phase;

static void
fill(void *user, AudioQueueRef q, AudioQueueBufferRef b)
{
	(void)user;
	float *f = b->mAudioData;
	UInt32 frames = b->mAudioDataBytesCapacity / 8;

	for (UInt32 i = 0; i < frames; i++) {
		float v = (float)(0.2 * sin(s_phase));
		f[2 * i] = v;
		f[2 * i + 1] = v;
		s_phase += 2.0 * M_PI * 440.0 / RATE;
		if (s_phase > 2.0 * M_PI) {
			s_phase -= 2.0 * M_PI;
		}
	}
	b->mAudioDataByteSize = frames * 8;
	extern OSStatus (*p_enqueue)(AudioQueueRef, AudioQueueBufferRef, UInt32, const AudioStreamPacketDescription *);
	p_enqueue(q, b, 0, NULL);
}

OSStatus (*p_enqueue)(AudioQueueRef, AudioQueueBufferRef, UInt32, const AudioStreamPacketDescription *);

int
main(int argc, char **argv)
{
	int delay = argc > 1 ? atoi(argv[1]) : 90, period = argc > 2 ? atoi(argv[2]) : 30, dur = argc > 3 ? atoi(argv[3]) : 5;
	int ring = argc > 4 ? atoi(argv[4]) : 1, tr = argc > 5 ? atoi(argv[5]) : 0, a2dp = argc > 6 ? atoi(argv[6]) : 1;
	void *objc = dlopen("/usr/lib/libobjc.A.dylib", RTLD_NOW);
	void *avf = dlopen("/System/Library/Frameworks/AVFAudio.framework/AVFAudio", RTLD_NOW);
	void *atb = dlopen("/System/Library/Frameworks/AudioToolbox.framework/AudioToolbox", RTLD_NOW);

	p_getClass = dlsym(objc ? objc : RTLD_DEFAULT, "objc_getClass");
	p_sel = dlsym(objc ? objc : RTLD_DEFAULT, "sel_registerName");
	p_msg = dlsym(objc ? objc : RTLD_DEFAULT, "objc_msgSend");
	OSStatus (*p_new)(const AudioStreamBasicDescription *, AudioQueueOutputCallback, void *, CFRunLoopRef, CFStringRef, UInt32,
	    AudioQueueRef *) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueNewOutput");
	OSStatus (*p_alloc)(AudioQueueRef, UInt32, AudioQueueBufferRef *) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueAllocateBuffer");
	OSStatus (*p_start)(AudioQueueRef, const AudioTimeStamp *) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueStart");
	OSStatus (*p_stop)(AudioQueueRef, Boolean) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueStop");
	OSStatus (*p_dispose)(AudioQueueRef, Boolean) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueDispose");
	OSStatus (*p_getprop)(AudioQueueRef, AudioQueuePropertyID, void *, UInt32 *) = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueGetProperty");
	p_enqueue = dlsym(atb ? atb : RTLD_DEFAULT, "AudioQueueEnqueueBuffer");
	id *cat = dlsym(avf ? avf : RTLD_DEFAULT, "AVAudioSessionCategoryPlayback");

	out("up: delay %d period %d dur %d; objc %p avf %p atb %p; msgSend %p new %p cat %p", delay, period, dur, objc, avf, atb, p_msg,
	    (void *)p_new, (void *)cat);
	if (p_getClass == NULL || p_sel == NULL || p_msg == NULL || p_new == NULL || p_alloc == NULL || p_start == NULL || p_stop == NULL ||
	    p_dispose == NULL || p_enqueue == NULL || cat == NULL) {
		out("GAP: missing symbol (%s)", dlerror());
		return 1;
	}
	out("ringer state at start %llu", (unsigned long long)ringer(ring));
	if (tr == 1 || tr == 2) {
		trace(tr == 1);
	}
	if (a2dp == 1 || a2dp == 2) {
		autoroute(a2dp == 1);
	}
	sleep((unsigned)delay);
	id session = MSG0(id, p_getClass("AVAudioSession"), "sharedInstance");
	id err = NULL;
	int ok = MSG2(signed char, session, "setCategory:error:", *cat, &err);

	out("session %p setCategory Playback -> %d (err %ld)", session, ok, errcode(err));

	AudioStreamBasicDescription f = { .mSampleRate = RATE, .mFormatID = kAudioFormatLinearPCM,
		.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked, .mBytesPerPacket = 8, .mFramesPerPacket = 1,
		.mBytesPerFrame = 8, .mChannelsPerFrame = 2, .mBitsPerChannel = 32 };
	for (int cycle = 1;; cycle++) {
		char rbuf[200];

		uint64_t rs = ringer(ring);

		err = NULL;
		ok = MSG2(signed char, session, "setActive:error:", (signed char)1, &err);
		route(session, rbuf, sizeof(rbuf));
		out("cycle %d: ringer %llu, setActive YES -> %d (err %ld), route %s", cycle, (unsigned long long)rs, ok, errcode(err), rbuf);

		AudioQueueRef q = NULL;
		OSStatus st = p_new(&f, fill, NULL, NULL, NULL, 0, &q);
		OSStatus sa = -1, ss = -1;

		if (st == 0) {
			for (int i = 0; i < 3; i++) {
				AudioQueueBufferRef b = NULL;

				if (p_alloc(q, 8 * 2048, &b) == 0) {
					fill(NULL, q, b);
				}
			}
			ss = p_start(q, NULL);
			sleep(1);
			/* does the queue really run, and which HAL device does it play to (expected VirtualAudioDevice_Default) */
			UInt32 running = 99, rsz = sizeof(running);
			CFStringRef dev = NULL;
			UInt32 dsz = sizeof(dev);
			OSStatus pr = p_getprop ? p_getprop(q, kAudioQueueProperty_IsRunning, &running, &rsz) : -2;
			OSStatus pd = p_getprop ? p_getprop(q, kAudioQueueProperty_CurrentDevice, &dev, &dsz) : -2;

			out("cycle %d: queue running %u (st %d), device %s (st %d)", cycle, running, (int)pr, dev ? cstr((id)dev) : "(null)", (int)pd);
			sleep((unsigned)(dur > 1 ? dur - 1 : 1));
			route(session, rbuf, sizeof(rbuf));
			sa = p_stop(q, 1);
			p_dispose(q, 1);
		}
		out("cycle %d: AudioQueueNewOutput %d Start %d Stop %d, route while playing %s", cycle, (int)st, (int)ss, (int)sa, rbuf);
		err = NULL;
		ok = MSG2(signed char, session, "setActive:error:", (signed char)0, &err);
		out("cycle %d: setActive NO -> %d (err %ld)", cycle, ok, errcode(err));
		sleep((unsigned)(period > dur ? period - dur : 1));
	}
}
