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
#include <mach/mach_time.h>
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
static uint64_t pa_anchor, pa_period_ticks, pa_ts_count;
static Float32 pa_volume = 0.7f;
static uint64_t pa_frames_written;

/* ---- speaker: kernel service SweetAoCAudio (xnu patch 0514) ---- */
static io_connect_t pa_spk_conn;
static int pa_spk_on;           /* speaker started for the current IO session */
static uint32_t pa_spk_clients;  /* IO clients of the Speaker device only (Hawking has its own) */
static uint32_t pa_spk_fail_log, pa_spk_short_log;
static uint64_t pa_spk_taken, pa_spk_dropped, pa_spk_played, pa_spk_queued;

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
	pa_spk_on = kr == KERN_SUCCESS;
	pa_log("speaker: start %s (0x%x), ring %llu bytes", pa_spk_on ? "ok" : "FAILED", kr, (unsigned long long)out[0]);
}

static void
pa_spk_stop(void)
{
	if (pa_spk_conn != 0 && pa_spk_on) {
		uint32_t cnt = 0;
		IOConnectCallScalarMethod(pa_spk_conn, 2, NULL, 0, NULL, &cnt);
		pa_log("speaker: stop (taken %llu bytes, dropped %llu, AoC played %llu, queued %llu)", (unsigned long long)pa_spk_taken,
		    (unsigned long long)pa_spk_dropped, (unsigned long long)pa_spk_played, (unsigned long long)pa_spk_queued);
	}
	pa_spk_on = 0;
}

/* n frames of float32 stereo -> s16 stereo, scaled by the master volume (linear: the control reports 20*log10(scalar) dB) */
static void
pa_spk_write(const Float32 *src, UInt32 n)
{
	int16_t buf[1024 * PA_CH];
	Float32 g = pa_volume;

	while (n > 0 && pa_spk_on) {
		UInt32 k = n > 1024 ? 1024 : n;
		for (UInt32 i = 0; i < k * PA_CH; i++) {
			Float32 v = src[i] * g;
			v = v > 1.0f ? 1.0f : v < -1.0f ? -1.0f : v;
			buf[i] = (int16_t)(v * 32767.0f);
		}
		uint64_t out[3] = { 0 };
		uint32_t cnt = 3;
		size_t bytes = (size_t)k * PA_CH * sizeof(int16_t);
		kern_return_t kr = IOConnectCallMethod(pa_spk_conn, 1, NULL, 0, buf, bytes, out, &cnt, NULL, NULL);
		if (kr != KERN_SUCCESS) {
			if (pa_spk_fail_log++ < 5) {
				pa_log("speaker: write failed 0x%x, IO discarded from now on", kr);
			}
			pa_spk_on = 0;
			return;
		}
		pa_spk_taken += out[0];
		pa_spk_dropped += bytes - out[0];
		pa_spk_played = out[1];
		pa_spk_queued = out[2];
		if (out[0] < bytes && pa_spk_short_log++ < 10) {
			pa_log("speaker: ring full, %llu of %zu bytes taken (queued %llu)", (unsigned long long)out[0], bytes, (unsigned long long)out[2]);
		}
		src += k * PA_CH;
		n -= k;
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
	while (pa_anchor + (pa_ts_count + 1) * pa_period_ticks <= now) {
		pa_ts_count++;
	}
	*st = (Float64)(pa_ts_count * PA_ZTS);
	*ht = pa_anchor + pa_ts_count * pa_period_ticks;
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
			pa_spk_write((const Float32 *)main, n);
		}
	}
	return 0;
}

static OSStatus pa_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID dev, UInt32 client, UInt32 op, UInt32 n, const AudioServerPlugInIOCycleInfo *ci) { (void)d; (void)dev; (void)client; (void)op; (void)n; (void)ci; return 0; }
