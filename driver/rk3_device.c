/*
 * The Core Audio server plug-in for the Rig Kontrol 3. While the pedal is
 * plugged in it publishes one device with a stereo Float32 input stream, a
 * stereo output stream, and a software volume and mute control. The engine in
 * rk3_host.m owns the USB device, holds the audio rings and supplies the clock.
 */

#include "rk3_host.h"

#include <CoreAudio/AudioServerPlugIn.h>
#include <dispatch/dispatch.h>
#include <mach/mach_time.h>
#include <pthread.h>
#include <stdatomic.h>
#include <os/lock.h>
#include <os/log.h>
#include <math.h>
#include <string.h>
#include <unistd.h>

/* ---- logging --------------------------------------------------------- */

static os_log_t dev_log(void)
{
	static os_log_t l;
	static dispatch_once_t once;
	dispatch_once(&once, ^{ l = os_log_create("dev.cuza.rk3", "driver"); });
	return l;
}
#define DLOG(fmt, ...) os_log(dev_log(), "[rk3drv] " fmt, ##__VA_ARGS__)

/* ---- object IDs ------------------------------------------------------ */

enum {
	kObjID_PlugIn        = kAudioObjectPlugInObject,
	kObjID_Device        = 2,
	kObjID_Stream_Input  = 3,
	kObjID_Stream_Output = 4,
	kObjID_Volume_Output = 5,
	kObjID_Mute_Output   = 6,
};

#define kDevice_UID          "RigKontrol3:17cc:1940"
#define kDevice_ModelUID     "RigKontrol3:Model"
#define kDefaultSampleRate   48000.0
/* The device also runs at 88200 Hz. That rate is not published. */
static const Float64 kSupportedRates[] = { 44100.0, 48000.0, 96000.0, 192000.0 };
#define kNumSupportedRates ((UInt32)(sizeof(kSupportedRates)/sizeof(kSupportedRates[0])))
#define kRingFrames          RK3H_RING  /* zero timestamp period, in frames */

/*
 * Latency budget. The rings are indexed by sample time, so the two safety
 * offsets and the IO buffer are the whole monitoring path.
 *
 *   kOutRequests   1 ms playback requests kept in flight: how long the engine's
 *                  USB queue can stall before the device runs out of audio. It
 *                  adds no latency, because the engine rewrites queued requests
 *                  when Core Audio writes.
 *   kSafetyOutMs   Core Audio writes this far ahead of the clock. It covers the
 *                  IO thread only: at 0 the write still landed 0.7 ms before
 *                  the wire in a test harness.
 *   kSafetyInMs    Core Audio reads this far behind the clock. Capture lags
 *                  the clock by about 1.2 ms (one request and the device's
 *                  packet bursts); the rest allows for a completion handler
 *                  running 5 ms late, the worst measured on the engine's queue.
 *
 * Lower them only with the engine's "audio glitch" log line in view: late
 * output frames mean kSafetyOutMs is too small, early input frames mean
 * kSafetyInMs is too small, dropped or held frames mean kOutRequests is.
 */
#define kOutRequests   16
#define kSafetyOutMs   1.5
#define kSafetyInMs    6.5
/*
 * Device latency per direction, in frames: the figures NI's own macOS driver
 * (NIUSBAudioDriver 2.8.0) reported to Core Audio, with
 * n = rate / 8000 + 11: input 4n, output 8n. That is 68 and 136 frames at
 * 48 kHz. The formula is shared by all of NI's caiaq devices, so treat it as
 * NI's estimate. A loopback measurement would replace it.
 */
#define DEVICE_LATENCY_FRAMES(rate, input) \
	((UInt32)(((int)(rate) / 8000 + 11) * ((input) ? 4 : 8)))

/* ---- driver state ---------------------------------------------------- */

static AudioServerPlugInDriverInterface gInterface;
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;
static AudioServerPlugInDriverRef gDriverRef = &gInterfacePtr;
static UInt32 gRefCount = 0;
static AudioServerPlugInHostRef gHost = NULL;

static pthread_mutex_t gStateMutex = PTHREAD_MUTEX_INITIALIZER;
static UInt32 gIOCount = 0;             /* StartIO calls not yet matched by StopIO */

/* Changes only in Drv_PerformDeviceConfigChange, which Core Audio calls with IO
 * stopped. The IO and property threads read it without a lock. */
static Float64 gSampleRate = kDefaultSampleRate;

static Boolean rate_is_supported(Float64 r)
{
	for (UInt32 i = 0; i < kNumSupportedRates; i++)
		if (kSupportedRates[i] == r) return true;
	return false;
}

/*
 * Output volume. The device has no level control of its own, and without a
 * volume control object macOS greys out the volume keys and the menu bar
 * slider. Drv_DoIOOperation applies the gain to the mix.
 *
 * The control value runs from 0 to 1 and maps linearly in decibels from
 * kMinVolumeDB to 0. gVolumeGain is the linear multiplier the IO thread reads.
 */
#define kMinVolumeDB (-64.0f)
#define kMaxVolumeDB (0.0f)
static Float32          gVolumeScalar = 1.0f;
static _Atomic Float32  gVolumeGain   = 1.0f;

static Float32 vol_scalar_to_db(Float32 s)
{
	if (s <= 0.0f) return kMinVolumeDB;
	if (s >= 1.0f) return kMaxVolumeDB;
	return kMinVolumeDB + (kMaxVolumeDB - kMinVolumeDB) * s;
}
static Float32 vol_db_to_scalar(Float32 db)
{
	Float32 s = (db - kMinVolumeDB) / (kMaxVolumeDB - kMinVolumeDB);
	if (s < 0.0f) s = 0.0f;
	if (s > 1.0f) s = 1.0f;
	return s;
}
static Float32 vol_scalar_to_gain(Float32 s)
{
	if (s <= 0.0f) return 0.0f;            /* silence at the bottom, not -64 dB */
	if (s >= 1.0f) return 1.0f;
	return powf(10.0f, vol_scalar_to_db(s) / 20.0f);
}
static void vol_set_scalar(Float32 s)
{
	if (s < 0.0f) s = 0.0f;
	if (s > 1.0f) s = 1.0f;
	gVolumeScalar = s;
	atomic_store_explicit(&gVolumeGain, vol_scalar_to_gain(s), memory_order_relaxed);
}

/* Output mute, so the mute key works. gMuteValue is the value the control
 * reports. gMuted is the copy the IO thread reads. */
static UInt32          gMuteValue = 0;
static _Atomic UInt32  gMuted     = 0;

static void mute_set(UInt32 v)
{
	v = v ? 1 : 0;
	gMuteValue = v;
	atomic_store_explicit(&gMuted, v, memory_order_relaxed);
}

/*
 * The engine claims the device when the plug-in loads, not when audio starts,
 * so the foot controls send MIDI with no audio running. A supervisor thread
 * opens the engine, retries while the device is absent or claimed, and reopens
 * it after an unplug. StartIO and StopIO only start and stop audio on top of
 * that. gStateMutex guards the engine calls, gEngineOpen, gSupervisorUp and
 * gIOCount, so the device is never opened twice.
 */
static int       gEngineOpen = 0;
static pthread_t gSupervisor;
static dispatch_semaphore_t gWake;      /* the engine signals it when the supervisor should look */
static int       gSupervisorUp = 0;

/*
 * The audio device is in the plug-in's device list only while the engine holds
 * the pedal, so it leaves Core Audio when the pedal is unplugged. The supervisor
 * sets this after each change to gEngineOpen and tells the host. Property calls
 * read it without gStateMutex.
 */
static _Atomic int gPublished = 0;

/*
 * Zero timestamps come from the engine's clock, which follows the device. Each
 * one is computed once and then only moves forward by whole periods; recomputing
 * it on every call from the moving clock model looks like jitter to the HAL.
 * A negative gZeroSample means it has no anchor yet. StartIO sets that.
 */
static os_unfair_lock gZeroLock = OS_UNFAIR_LOCK_INIT;
static Float64 gZeroSample = -1.0;
static UInt64  gZeroHost   = 0;

static const AudioStreamBasicDescription kFormat = {
	.mSampleRate       = kDefaultSampleRate,
	.mFormatID         = kAudioFormatLinearPCM,
	.mFormatFlags      = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked,
	.mBytesPerPacket   = 8,
	.mFramesPerPacket  = 1,
	.mBytesPerFrame    = 8,
	.mChannelsPerFrame = 2,
	.mBitsPerChannel   = 32,
};

static AudioStreamBasicDescription format_at_rate(Float64 rate)
{
	AudioStreamBasicDescription f = kFormat;
	f.mSampleRate = rate;
	return f;
}

/* ---- engine supervisor ------------------------------------------------ */

/* Call with gStateMutex held and gEngineOpen at 0. rk3h_open returns at once
 * when the device is absent, so holding the lock across it costs little.
 * Returns 1 on success. */
static int engine_open_locked(void)
{
	rk3h_tune(8, 16, kOutRequests);        /* 1 ms requests, 16 capture requests in flight */
	if (!rk3h_open((int)gSampleRate))
		return 0;
	gEngineOpen = 1;
	DLOG("engine open: USB claimed (MIDI relay live; audio idle)");
	return 1;
}

/* Tells Core Audio to read the plug-in's device list again. Call without
 * gStateMutex: the host reads properties back, and some of those take it. */
static void announce_device_list(void)
{
	static const AudioObjectPropertyAddress changed[2] = {
		{ kAudioPlugInPropertyDeviceList, kAudioObjectPropertyScopeGlobal,
		  kAudioObjectPropertyElementMain },
		{ kAudioObjectPropertyOwnedObjects, kAudioObjectPropertyScopeGlobal,
		  kAudioObjectPropertyElementMain },
	};
	if (gHost && gHost->PropertiesChanged)
		gHost->PropertiesChanged(gHost, kObjID_PlugIn, 2, changed);
}

/*
 * Claims the device as soon as the plug-in loads and keeps it. It retries while
 * the device is absent or claimed, and closes the engine when the device is
 * unplugged. It publishes the audio device when the engine is open and withdraws
 * it when not. It sleeps until the engine reports that the pedal arrived, left
 * or stopped answering. While the pedal is on the bus and the engine cannot open
 * it, it tries again every half second, because nothing announces another
 * process letting go of the pedal.
 */
static void supervisor_wake(void) { dispatch_semaphore_signal(gWake); }

static void *engine_supervisor(void *arg)
{
	(void)arg;
	for (;;) {
		pthread_mutex_lock(&gStateMutex);
		if (gEngineOpen && rk3h_dead()) {
			DLOG("supervisor: the device is gone, closing the engine until it returns");
			rk3h_close();                  /* safe during IO: reads and writes find no stream */
			gEngineOpen = 0;
		}
		if (!gEngineOpen && engine_open_locked() && gIOCount > 0) {
			/* The engine keeps its clock across a close, so sample time continues. */
			DLOG("supervisor: device back during IO; audio %{public}s",
			     rk3h_audio_start() ? "resumed" : "did not start");
		}
		if (!gEngineOpen)
			gIOCount = 0;                  /* the audio device is withdrawn, and its IO with it */
		int publish = gEngineOpen;
		pthread_mutex_unlock(&gStateMutex);

		if (atomic_exchange(&gPublished, publish) != publish) {
			DLOG("supervisor: audio device %{public}s", publish ? "published" : "withdrawn");
			announce_device_list();
		}
		dispatch_semaphore_wait(gWake, (publish || !rk3h_present()) ? DISPATCH_TIME_FOREVER
			: dispatch_time(DISPATCH_TIME_NOW, 500 * NSEC_PER_MSEC));
	}
	return NULL;
}

/* ---- IUnknown ---------------------------------------------------------- */

static HRESULT Drv_QueryInterface(void *inDriver, REFIID inUUID, LPVOID *outIf)
{
	(void)inDriver;
	CFUUIDRef req  = CFUUIDCreateFromUUIDBytes(NULL, inUUID);
	CFUUIDRef base = CFUUIDCreateFromString(NULL,
			CFSTR("00000000-0000-0000-C000-000000000046"));
	CFUUIDRef drv  = CFUUIDCreateFromString(NULL,
			CFSTR("EEA5773D-CC43-49F1-8E00-8F96E7D23B17"));
	HRESULT r = E_NOINTERFACE;
	if (req && (CFEqual(req, base) || CFEqual(req, drv))) {
		gRefCount++;
		*outIf = gDriverRef;
		r = S_OK;
	}
	if (req)  CFRelease(req);
	if (base) CFRelease(base);
	if (drv)  CFRelease(drv);
	return r;
}
static ULONG Drv_AddRef(void *d)  { (void)d; return ++gRefCount; }
static ULONG Drv_Release(void *d) { (void)d; return gRefCount ? --gRefCount : 0; }

static OSStatus Drv_Initialize(AudioServerPlugInDriverRef inDriver,
			       AudioServerPlugInHostRef inHost)
{
	(void)inDriver;
	gHost = inHost;
	DLOG("Initialize: rate=%.0f", gSampleRate);

	pthread_mutex_lock(&gStateMutex);
	if (!gSupervisorUp) {
		gWake = dispatch_semaphore_create(0);
		rk3h_watch(supervisor_wake);
		if (pthread_create(&gSupervisor, NULL, engine_supervisor, NULL) == 0)
			gSupervisorUp = 1;
		else
			DLOG("Initialize: supervisor thread create failed (MIDI needs audio)");
	}
	pthread_mutex_unlock(&gStateMutex);
	return 0;
}

/* The plug-in's one device follows the pedal, so the host creates and destroys none. */
static OSStatus Drv_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc,
		const AudioServerPlugInClientInfo *c, AudioObjectID *out)
{ (void)d;(void)desc;(void)c;(void)out; return kAudioHardwareUnsupportedOperationError; }
static OSStatus Drv_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID o)
{ (void)d;(void)o; return kAudioHardwareUnsupportedOperationError; }
static OSStatus Drv_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o,
		const AudioServerPlugInClientInfo *c)
{ (void)d;(void)o;(void)c; return 0; }
static OSStatus Drv_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID o,
		const AudioServerPlugInClientInfo *c)
{ (void)d;(void)o;(void)c; return 0; }
/*
 * Applies a sample rate change. Core Audio calls this with IO stopped, after
 * Drv_SetPropertyData asked for a configuration change. The change action
 * argument carries the new rate in Hz. The engine uses the rate at the next
 * StartIO. Core Audio reads the formats again afterwards and tells its clients.
 */
static OSStatus Drv_PerformDeviceConfigChange(AudioServerPlugInDriverRef d,
		AudioObjectID o, UInt64 a, void *i)
{
	(void)d;(void)i;
	if (o != kObjID_Device)
		return 0;
	Float64 newRate = (Float64)a;
	if (!rate_is_supported(newRate)) {
		DLOG("PerformConfigChange: ignoring unsupported rate %llu", (unsigned long long)a);
		return kAudioHardwareIllegalOperationError;
	}
	pthread_mutex_lock(&gStateMutex);
	gSampleRate = newRate;
	if (gEngineOpen) {
		if (!rk3h_set_rate((int)gSampleRate))
			DLOG("PerformConfigChange: engine set_rate(%.0f) failed", gSampleRate);
	}
	pthread_mutex_unlock(&gStateMutex);
	DLOG("PerformConfigChange: rate now %.0f Hz", gSampleRate);
	return 0;
}
static OSStatus Drv_AbortDeviceConfigChange(AudioServerPlugInDriverRef d,
		AudioObjectID o, UInt64 a, void *i)
{ (void)d;(void)o;(void)a;(void)i; return 0; }

/* ---- properties -------------------------------------------------------- */

#define SET_CFSTRING(out, sz, str) do {                       \
	if (out) *(CFStringRef *)(out) = CFStringCreateCopy(NULL, (str)); \
	*(sz) = sizeof(CFStringRef);                           \
} while (0)

static Boolean obj_is_stream(AudioObjectID o)
{ return o == kObjID_Stream_Input || o == kObjID_Stream_Output; }

static Boolean Drv_HasProperty(AudioServerPlugInDriverRef d, AudioObjectID o,
		pid_t c, const AudioObjectPropertyAddress *a)
{
	(void)d;(void)c;
	switch (o) {
	case kObjID_PlugIn:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass:
		case kAudioObjectPropertyClass:
		case kAudioObjectPropertyOwner:
		case kAudioObjectPropertyManufacturer:
		case kAudioObjectPropertyOwnedObjects:
		case kAudioPlugInPropertyDeviceList:
		case kAudioPlugInPropertyTranslateUIDToDevice:
		case kAudioPlugInPropertyResourceBundle:
			return true;
		}
		return false;
	case kObjID_Device:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass:
		case kAudioObjectPropertyClass:
		case kAudioObjectPropertyOwner:
		case kAudioObjectPropertyName:
		case kAudioObjectPropertyManufacturer:
		case kAudioObjectPropertyOwnedObjects:
		case kAudioDevicePropertyDeviceUID:
		case kAudioDevicePropertyModelUID:
		case kAudioDevicePropertyTransportType:
		case kAudioDevicePropertyRelatedDevices:
		case kAudioDevicePropertyClockDomain:
		case kAudioDevicePropertyDeviceIsAlive:
		case kAudioDevicePropertyDeviceIsRunning:
		case kAudioDevicePropertyDeviceCanBeDefaultDevice:
		case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
		case kAudioDevicePropertyLatency:
		case kAudioDevicePropertyStreams:
		case kAudioObjectPropertyControlList:
		case kAudioDevicePropertySafetyOffset:
		case kAudioDevicePropertyNominalSampleRate:
		case kAudioDevicePropertyAvailableNominalSampleRates:
		case kAudioDevicePropertyIsHidden:
		case kAudioDevicePropertyZeroTimeStampPeriod:
		case kAudioDevicePropertyPreferredChannelsForStereo:
		case kAudioDevicePropertyIcon:
			return true;
		}
		return false;
	case kObjID_Volume_Output:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass:
		case kAudioObjectPropertyClass:
		case kAudioObjectPropertyOwner:
		case kAudioObjectPropertyOwnedObjects:
		case kAudioControlPropertyScope:
		case kAudioControlPropertyElement:
		case kAudioLevelControlPropertyScalarValue:
		case kAudioLevelControlPropertyDecibelValue:
		case kAudioLevelControlPropertyDecibelRange:
		case kAudioLevelControlPropertyConvertScalarToDecibels:
		case kAudioLevelControlPropertyConvertDecibelsToScalar:
			return true;
		}
		return false;
	case kObjID_Mute_Output:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass:
		case kAudioObjectPropertyClass:
		case kAudioObjectPropertyOwner:
		case kAudioObjectPropertyOwnedObjects:
		case kAudioControlPropertyScope:
		case kAudioControlPropertyElement:
		case kAudioBooleanControlPropertyValue:
			return true;
		}
		return false;
	default:
		if (obj_is_stream(o)) {
			switch (a->mSelector) {
			case kAudioObjectPropertyBaseClass:
			case kAudioObjectPropertyClass:
			case kAudioObjectPropertyOwner:
			case kAudioStreamPropertyIsActive:
			case kAudioStreamPropertyDirection:
			case kAudioStreamPropertyTerminalType:
			case kAudioStreamPropertyStartingChannel:
			case kAudioStreamPropertyLatency:
			case kAudioStreamPropertyVirtualFormat:
			case kAudioStreamPropertyPhysicalFormat:
			case kAudioStreamPropertyAvailableVirtualFormats:
			case kAudioStreamPropertyAvailablePhysicalFormats:
				return true;
			}
		}
		return false;
	}
}

static OSStatus Drv_IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID o,
		pid_t c, const AudioObjectPropertyAddress *a, Boolean *out)
{
	(void)d;(void)o;(void)c;
	switch (a->mSelector) {
	case kAudioStreamPropertyIsActive:
	case kAudioDevicePropertyNominalSampleRate:
	case kAudioLevelControlPropertyScalarValue:
	case kAudioLevelControlPropertyDecibelValue:
	case kAudioBooleanControlPropertyValue:
		*out = true; break;
	default:
		*out = false; break;
	}
	return 0;
}

static OSStatus Drv_GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID o,
		pid_t c, const AudioObjectPropertyAddress *a,
		UInt32 qs, const void *q, UInt32 *outSize)
{
	(void)d;(void)c;(void)qs;(void)q;
	switch (a->mSelector) {
	case kAudioObjectPropertyBaseClass:
	case kAudioObjectPropertyClass:
		*outSize = sizeof(AudioClassID); return 0;
	case kAudioObjectPropertyOwner:
		*outSize = sizeof(AudioObjectID); return 0;
	case kAudioObjectPropertyName:
	case kAudioObjectPropertyManufacturer:
	case kAudioDevicePropertyDeviceUID:
	case kAudioDevicePropertyModelUID:
		*outSize = sizeof(CFStringRef); return 0;
	case kAudioObjectPropertyOwnedObjects:
		if (o == kObjID_PlugIn) { *outSize = atomic_load(&gPublished) ? sizeof(AudioObjectID) : 0; return 0; }
		if (o == kObjID_Device) { *outSize = 4 * sizeof(AudioObjectID); return 0; }
		*outSize = 0; return 0;
	case kAudioPlugInPropertyDeviceList:
		*outSize = atomic_load(&gPublished) ? sizeof(AudioObjectID) : 0; return 0;
	case kAudioPlugInPropertyTranslateUIDToDevice:
		*outSize = sizeof(AudioObjectID); return 0;
	case kAudioPlugInPropertyResourceBundle:
		*outSize = sizeof(CFStringRef); return 0;
	case kAudioDevicePropertyTransportType:
	case kAudioDevicePropertyClockDomain:
	case kAudioDevicePropertyDeviceIsAlive:
	case kAudioDevicePropertyDeviceIsRunning:
	case kAudioDevicePropertyDeviceCanBeDefaultDevice:
	case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
	case kAudioDevicePropertyLatency:
	case kAudioDevicePropertySafetyOffset:
	case kAudioDevicePropertyZeroTimeStampPeriod:
	case kAudioDevicePropertyIsHidden:
	case kAudioStreamPropertyIsActive:
	case kAudioStreamPropertyDirection:
	case kAudioStreamPropertyTerminalType:
	case kAudioStreamPropertyStartingChannel:
		*outSize = sizeof(UInt32); return 0;
	case kAudioDevicePropertyNominalSampleRate:
		*outSize = sizeof(Float64); return 0;
	case kAudioDevicePropertyAvailableNominalSampleRates:
		*outSize = kNumSupportedRates * sizeof(AudioValueRange); return 0;
	case kAudioDevicePropertyPreferredChannelsForStereo:
		*outSize = 2 * sizeof(UInt32); return 0;
	case kAudioDevicePropertyStreams:
		if (a->mScope == kAudioObjectPropertyScopeInput ||
		    a->mScope == kAudioObjectPropertyScopeOutput)
			*outSize = sizeof(AudioObjectID);
		else
			*outSize = 2 * sizeof(AudioObjectID);
		return 0;
	case kAudioObjectPropertyControlList:
		if (o == kObjID_Device) { *outSize = 2 * sizeof(AudioObjectID); return 0; }
		*outSize = 0; return 0;
	case kAudioDevicePropertyRelatedDevices:
		*outSize = 0; return 0;
	case kAudioDevicePropertyIcon:
		*outSize = sizeof(CFURLRef); return 0;
	case kAudioStreamPropertyVirtualFormat:
	case kAudioStreamPropertyPhysicalFormat:
		*outSize = sizeof(AudioStreamBasicDescription); return 0;
	case kAudioStreamPropertyAvailableVirtualFormats:
	case kAudioStreamPropertyAvailablePhysicalFormats:
		*outSize = kNumSupportedRates * sizeof(AudioStreamRangedDescription);
		return 0;

	/* ---- volume control ---- */
	case kAudioControlPropertyScope:
	case kAudioControlPropertyElement:
		*outSize = sizeof(UInt32); return 0;
	case kAudioLevelControlPropertyScalarValue:
	case kAudioLevelControlPropertyDecibelValue:
	case kAudioLevelControlPropertyConvertScalarToDecibels:
	case kAudioLevelControlPropertyConvertDecibelsToScalar:
		*outSize = sizeof(Float32); return 0;
	case kAudioLevelControlPropertyDecibelRange:
		*outSize = sizeof(AudioValueRange); return 0;
	case kAudioBooleanControlPropertyValue:
		*outSize = sizeof(UInt32); return 0;
	}
	return kAudioHardwareUnknownPropertyError;
}

static OSStatus Drv_GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o,
		pid_t c, const AudioObjectPropertyAddress *a,
		UInt32 qs, const void *q, UInt32 inSize, UInt32 *outSize, void *out)
{
	(void)d;(void)c;(void)inSize;(void)qs;
	switch (a->mSelector) {

	case kAudioObjectPropertyBaseClass:
		*outSize = sizeof(AudioClassID);
		*(AudioClassID *)out =
			(o == kObjID_Volume_Output) ? kAudioLevelControlClassID :
			(o == kObjID_Mute_Output)   ? kAudioBooleanControlClassID :
			kAudioObjectClassID;
		return 0;
	case kAudioObjectPropertyClass:
		*outSize = sizeof(AudioClassID);
		*(AudioClassID *)out =
			(o == kObjID_PlugIn) ? kAudioPlugInClassID :
			(o == kObjID_Device) ? kAudioDeviceClassID :
			(o == kObjID_Volume_Output) ? kAudioVolumeControlClassID :
			(o == kObjID_Mute_Output)   ? kAudioMuteControlClassID :
			kAudioStreamClassID;
		return 0;
	case kAudioObjectPropertyOwner:
		*outSize = sizeof(AudioObjectID);
		*(AudioObjectID *)out =
			(o == kObjID_PlugIn) ? kAudioObjectUnknown : kObjID_Device;
		return 0;
	case kAudioObjectPropertyManufacturer:
		SET_CFSTRING(out, outSize,
			CFSTR("Native Instruments"));
		return 0;

	/* ---- plugin ---- */
	case kAudioObjectPropertyOwnedObjects:
		if (o == kObjID_PlugIn) {
			/* The same list as kAudioPlugInPropertyDeviceList below. */
			*outSize = (atomic_load(&gPublished) && inSize >= sizeof(AudioObjectID))
				 ? sizeof(AudioObjectID) : 0;
			if (out && *outSize) *(AudioObjectID *)out = kObjID_Device;
		} else if (o == kObjID_Device) {
			UInt32 n = inSize / sizeof(AudioObjectID);
			AudioObjectID ids[4] = { kObjID_Stream_Input, kObjID_Stream_Output,
						 kObjID_Volume_Output, kObjID_Mute_Output };
			if (n > 4) n = 4;
			*outSize = n * sizeof(AudioObjectID);
			if (out) memcpy(out, ids, *outSize);
		} else {
			*outSize = 0;
		}
		return 0;
	case kAudioPlugInPropertyDeviceList:
		/* Empty while the pedal is unplugged. */
		*outSize = (atomic_load(&gPublished) && inSize >= sizeof(AudioObjectID))
			 ? sizeof(AudioObjectID) : 0;
		if (out && *outSize) *(AudioObjectID *)out = kObjID_Device;
		return 0;
	case kAudioPlugInPropertyTranslateUIDToDevice: {
		CFStringRef uid = q ? *(CFStringRef *)q : NULL;
		*outSize = sizeof(AudioObjectID);
		*(AudioObjectID *)out =
			(atomic_load(&gPublished) && uid &&
			 CFStringCompare(uid, CFSTR(kDevice_UID), 0) ==
				kCFCompareEqualTo) ? kObjID_Device : kAudioObjectUnknown;
		return 0;
	}
	case kAudioPlugInPropertyResourceBundle:
		SET_CFSTRING(out, outSize, CFSTR(""));
		return 0;

	/* ---- device ---- */
	case kAudioObjectPropertyName:
		SET_CFSTRING(out, outSize, CFSTR("RigKontrol 3"));
		return 0;
	case kAudioDevicePropertyDeviceUID:
		SET_CFSTRING(out, outSize, CFSTR(kDevice_UID));
		return 0;
	case kAudioDevicePropertyModelUID:
		SET_CFSTRING(out, outSize, CFSTR(kDevice_ModelUID));
		return 0;
	case kAudioDevicePropertyTransportType:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = kAudioDeviceTransportTypeUSB;
		return 0;
	case kAudioDevicePropertyClockDomain:
		*outSize = sizeof(UInt32); *(UInt32 *)out = 0; return 0;
	case kAudioDevicePropertyDeviceIsAlive:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = atomic_load(&gPublished) ? 1 : 0;
		return 0;
	case kAudioDevicePropertyDeviceIsRunning:
		pthread_mutex_lock(&gStateMutex);
		*(UInt32 *)out = (gIOCount > 0) ? 1 : 0;
		pthread_mutex_unlock(&gStateMutex);
		*outSize = sizeof(UInt32);
		return 0;
	case kAudioDevicePropertyDeviceCanBeDefaultDevice:
	case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
		*outSize = sizeof(UInt32); *(UInt32 *)out = 1; return 0;
	case kAudioDevicePropertyLatency:
		/* Reported on the device only; streams return 0 so hosts do not count it twice. */
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = (o == kObjID_Device)
			? DEVICE_LATENCY_FRAMES(gSampleRate, a->mScope == kAudioObjectPropertyScopeInput) : 0;
		return 0;
	case kAudioDevicePropertySafetyOffset: {
		Float64 ms = (a->mScope == kAudioObjectPropertyScopeInput) ? kSafetyInMs : kSafetyOutMs;
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = (UInt32)(ms * gSampleRate / 1000.0 + 0.5);
		return 0;
	}
	case kAudioDevicePropertyZeroTimeStampPeriod:
		*outSize = sizeof(UInt32); *(UInt32 *)out = kRingFrames; return 0;
	case kAudioDevicePropertyIsHidden:
		*outSize = sizeof(UInt32); *(UInt32 *)out = 0; return 0;
	case kAudioDevicePropertyIcon: {
		/* Contents/Resources/DeviceIcon.png, shown by Audio MIDI Setup. The caller releases the URL. */
		CFBundleRef b = CFBundleGetBundleWithIdentifier(CFSTR("dev.cuza.rk3.driver"));
		CFURLRef u = b ? CFBundleCopyResourceURL(b, CFSTR("DeviceIcon"), CFSTR("png"), NULL) : NULL;
		if (!u) return kAudioHardwareUnknownPropertyError;
		*outSize = sizeof(CFURLRef); *(CFURLRef *)out = u; return 0;
	}
	case kAudioDevicePropertyNominalSampleRate:
		*outSize = sizeof(Float64); *(Float64 *)out = gSampleRate; return 0;
	case kAudioDevicePropertyAvailableNominalSampleRates: {
		AudioValueRange *rng = out;
		UInt32 avail = inSize / sizeof(AudioValueRange);
		UInt32 n = kNumSupportedRates;
		if (out && n > avail) n = avail;
		for (UInt32 k = 0; out && k < n; k++) {
			rng[k].mMinimum = kSupportedRates[k];
			rng[k].mMaximum = kSupportedRates[k];
		}
		*outSize = (out ? n : kNumSupportedRates) * sizeof(AudioValueRange);
		return 0;
	}
	case kAudioDevicePropertyPreferredChannelsForStereo: {
		*outSize = 2 * sizeof(UInt32);
		UInt32 *ch = out; ch[0] = 1; ch[1] = 2; return 0;
	}
	case kAudioDevicePropertyStreams: {
		AudioObjectID ids[2]; UInt32 n = 0;
		if (a->mScope == kAudioObjectPropertyScopeInput ||
		    a->mScope == kAudioObjectPropertyScopeGlobal)
			ids[n++] = kObjID_Stream_Input;
		if (a->mScope == kAudioObjectPropertyScopeOutput ||
		    a->mScope == kAudioObjectPropertyScopeGlobal)
			ids[n++] = kObjID_Stream_Output;
		UInt32 avail = inSize / sizeof(AudioObjectID);
		if (n > avail) n = avail;
		*outSize = n * sizeof(AudioObjectID);
		if (out) memcpy(out, ids, *outSize);
		return 0;
	}
	case kAudioObjectPropertyControlList:
		if (o == kObjID_Device) {
			AudioObjectID ids[2] = { kObjID_Volume_Output, kObjID_Mute_Output };
			UInt32 avail = inSize / sizeof(AudioObjectID);
			UInt32 n = 2;
			if (out && n > avail) n = avail;
			*outSize = n * sizeof(AudioObjectID);
			if (out) memcpy(out, ids, *outSize);
		} else {
			*outSize = 0;
		}
		return 0;
	case kAudioDevicePropertyRelatedDevices:
		*outSize = 0; return 0;

	/* ---- volume control ---- */
	case kAudioControlPropertyScope:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = kAudioObjectPropertyScopeOutput; return 0;
	case kAudioControlPropertyElement:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = kAudioObjectPropertyElementMain; return 0;
	case kAudioLevelControlPropertyScalarValue:
		*outSize = sizeof(Float32); *(Float32 *)out = gVolumeScalar; return 0;
	case kAudioLevelControlPropertyDecibelValue:
		*outSize = sizeof(Float32);
		*(Float32 *)out = vol_scalar_to_db(gVolumeScalar); return 0;
	case kAudioLevelControlPropertyDecibelRange: {
		*outSize = sizeof(AudioValueRange);
		AudioValueRange *r = out;
		r->mMinimum = kMinVolumeDB; r->mMaximum = kMaxVolumeDB; return 0;
	}
	case kAudioLevelControlPropertyConvertScalarToDecibels:
		/* The caller passes the scalar in *out and gets decibels back in it. */
		*outSize = sizeof(Float32);
		*(Float32 *)out = vol_scalar_to_db(*(Float32 *)out); return 0;
	case kAudioLevelControlPropertyConvertDecibelsToScalar:
		*outSize = sizeof(Float32);
		*(Float32 *)out = vol_db_to_scalar(*(Float32 *)out); return 0;

	/* ---- mute control ---- */
	case kAudioBooleanControlPropertyValue:
		*outSize = sizeof(UInt32); *(UInt32 *)out = gMuteValue; return 0;

	/* ---- stream ---- */
	case kAudioStreamPropertyIsActive:
		*outSize = sizeof(UInt32); *(UInt32 *)out = 1; return 0;
	case kAudioStreamPropertyDirection:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = (o == kObjID_Stream_Input) ? 1 : 0;  /* 1 is input */
		return 0;
	case kAudioStreamPropertyTerminalType:
		*outSize = sizeof(UInt32);
		*(UInt32 *)out = (o == kObjID_Stream_Input)
			? kAudioStreamTerminalTypeMicrophone
			: kAudioStreamTerminalTypeSpeaker;
		return 0;
	case kAudioStreamPropertyStartingChannel:
		*outSize = sizeof(UInt32); *(UInt32 *)out = 1; return 0;
	case kAudioStreamPropertyVirtualFormat:
	case kAudioStreamPropertyPhysicalFormat:
		*outSize = sizeof(AudioStreamBasicDescription);
		*(AudioStreamBasicDescription *)out = format_at_rate(gSampleRate);
		return 0;
	case kAudioStreamPropertyAvailableVirtualFormats:
	case kAudioStreamPropertyAvailablePhysicalFormats: {
		AudioStreamRangedDescription *rd = out;
		UInt32 avail = inSize / sizeof(AudioStreamRangedDescription);
		UInt32 n = kNumSupportedRates;
		if (out && n > avail) n = avail;
		for (UInt32 k = 0; out && k < n; k++) {
			rd[k].mFormat = format_at_rate(kSupportedRates[k]);
			rd[k].mSampleRateRange.mMinimum = kSupportedRates[k];
			rd[k].mSampleRateRange.mMaximum = kSupportedRates[k];
		}
		*outSize = (out ? n : kNumSupportedRates)
			 * sizeof(AudioStreamRangedDescription);
		return 0;
	}
	}
	return kAudioHardwareUnknownPropertyError;
}

static OSStatus Drv_SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID o,
		pid_t c, const AudioObjectPropertyAddress *a,
		UInt32 qs, const void *q, UInt32 inSize, const void *in)
{
	(void)d;(void)o;(void)c;(void)qs;(void)q;
	switch (a->mSelector) {
	case kAudioDevicePropertyNominalSampleRate: {
		if (inSize < sizeof(Float64))
			return kAudioHardwareBadPropertySizeError;
		Float64 req = *(const Float64 *)in;
		if (!rate_is_supported(req))
			return kAudioHardwareIllegalOperationError;
		if (req == gSampleRate)
			return 0;
		/* Core Audio stops IO and then calls Drv_PerformDeviceConfigChange,
		 * which applies the rate. The change action argument carries it. */
		if (gHost && gHost->RequestDeviceConfigurationChange)
			gHost->RequestDeviceConfigurationChange(gHost, kObjID_Device,
					(UInt64)req, NULL);
		return 0;
	}
	case kAudioLevelControlPropertyScalarValue:
	case kAudioLevelControlPropertyDecibelValue: {
		if (inSize < sizeof(Float32))
			return kAudioHardwareBadPropertySizeError;
		Float32 v = *(const Float32 *)in;
		vol_set_scalar(a->mSelector == kAudioLevelControlPropertyDecibelValue
			       ? vol_db_to_scalar(v) : v);
		/* Setting either value changes the other, so both are announced. */
		if (gHost && gHost->PropertiesChanged) {
			const AudioObjectPropertyAddress changed[2] = {
				{ kAudioLevelControlPropertyScalarValue,
				  kAudioObjectPropertyScopeOutput,
				  kAudioObjectPropertyElementMain },
				{ kAudioLevelControlPropertyDecibelValue,
				  kAudioObjectPropertyScopeOutput,
				  kAudioObjectPropertyElementMain },
			};
			gHost->PropertiesChanged(gHost, kObjID_Volume_Output, 2, changed);
		}
		return 0;
	}
	case kAudioBooleanControlPropertyValue: {
		if (inSize < sizeof(UInt32))
			return kAudioHardwareBadPropertySizeError;
		mute_set(*(const UInt32 *)in);
		if (gHost && gHost->PropertiesChanged) {
			const AudioObjectPropertyAddress changed[1] = {
				{ kAudioBooleanControlPropertyValue,
				  kAudioObjectPropertyScopeOutput,
				  kAudioObjectPropertyElementMain },
			};
			gHost->PropertiesChanged(gHost, kObjID_Mute_Output, 1, changed);
		}
		return 0;
	}
	case kAudioStreamPropertyIsActive:
		return 0;   /* the streams are always active */
	}
	return kAudioHardwareUnsupportedOperationError;
}

/* ---- IO ---------------------------------------------------------------- */

static OSStatus Drv_StartIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 c)
{
	(void)d;(void)o;(void)c;
	OSStatus rc = 0;
	pthread_mutex_lock(&gStateMutex);
	if (gIOCount == 0) {
		/* The audio device is published only with the engine open, so this
		 * fails only in the moment before the supervisor withdraws it. */
		if (!gEngineOpen) {
			DLOG("StartIO: engine not open (the pedal was just unplugged)");
			rc = kAudioHardwareNotRunningError;
		} else if (!rk3h_audio_start()) {
			DLOG("StartIO: audio_start FAILED");
			rc = kAudioHardwareNotRunningError;
		} else {
			os_unfair_lock_lock(&gZeroLock);
			gZeroSample = -1.0;            /* Drv_GetZeroTimeStamp anchors to the engine clock on its next call */
			os_unfair_lock_unlock(&gZeroLock);
			gIOCount = 1;
			DLOG("StartIO: audio running");
		}
	} else {
		gIOCount++;
	}
	pthread_mutex_unlock(&gStateMutex);
	return rc;
}

static OSStatus Drv_StopIO(AudioServerPlugInDriverRef d, AudioObjectID o, UInt32 c)
{
	(void)d;(void)o;(void)c;
	pthread_mutex_lock(&gStateMutex);
	if (gIOCount == 0)
		DLOG("StopIO: nothing running (the device was withdrawn)");
	if (gIOCount > 0 && --gIOCount == 0) {
		/* The engine keeps the device and the foot controls. It also streams
		 * silence for a few seconds, in case IO starts again. */
		rk3h_audio_stop();
		DLOG("StopIO: audio stopped (engine + MIDI stay up)");
	}
	pthread_mutex_unlock(&gStateMutex);
	return 0;
}

static OSStatus Drv_GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID o,
		UInt32 c, Float64 *outSampleTime, UInt64 *outHostTime, UInt64 *outSeed)
{
	(void)d;(void)o;(void)c;
	rk3h_clock_t k = rk3h_clock();
	double now = (double)mach_absolute_time();
	os_unfair_lock_lock(&gZeroLock);
	if (gZeroSample < 0 && k.ticks_per_frame > 0) {
		gZeroSample = floor((k.anchor_sample + (now - k.anchor_host) / k.ticks_per_frame)
				    / kRingFrames) * kRingFrames;
		if (gZeroSample < 0) gZeroSample = 0;
		gZeroHost = (UInt64)(k.anchor_host + (gZeroSample - k.anchor_sample) * k.ticks_per_frame);
	}
	for (double next; k.ticks_per_frame > 0 &&
	     (next = k.anchor_host + (gZeroSample + kRingFrames - k.anchor_sample)
				     * k.ticks_per_frame) <= now; ) {
		gZeroSample += kRingFrames;
		gZeroHost = (UInt64)next;
	}
	*outSampleTime = gZeroSample < 0 ? 0 : gZeroSample;
	*outHostTime   = gZeroHost;
	*outSeed       = 1;
	os_unfair_lock_unlock(&gZeroLock);
	return 0;
}

static OSStatus Drv_WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o,
		UInt32 c, UInt32 op, Boolean *outWill, Boolean *outInPlace)
{
	(void)d;(void)o;(void)c;
	Boolean will = (op == kAudioServerPlugInIOOperationReadInput ||
			op == kAudioServerPlugInIOOperationWriteMix);
	if (outWill)    *outWill = will;
	if (outInPlace) *outInPlace = true;
	return 0;
}

static OSStatus Drv_BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o,
		UInt32 c, UInt32 op, UInt32 nf, const AudioServerPlugInIOCycleInfo *i)
{ (void)d;(void)o;(void)c;(void)op;(void)nf;(void)i; return 0; }

static OSStatus Drv_DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o,
		AudioObjectID s, UInt32 c, UInt32 op, UInt32 nf,
		const AudioServerPlugInIOCycleInfo *i, void *mainBuf, void *secBuf)
{
	(void)d;(void)o;(void)s;(void)c;(void)secBuf;
	if (op == kAudioServerPlugInIOOperationReadInput) {
		rk3h_read_input(i->mInputTime.mSampleTime, (float *)mainBuf, (int)nf);
	} else if (op == kAudioServerPlugInIOOperationWriteMix) {
		/* Drv_WillDoIOOperation declares WriteMix in place, so the gain is
		 * applied to the buffer Core Audio handed over. */
		Float32 gain = atomic_load_explicit(&gVolumeGain, memory_order_relaxed);
		if (atomic_load_explicit(&gMuted, memory_order_relaxed))
			gain = 0.0f;
		if (gain != 1.0f) {
			float *m = (float *)mainBuf;
			UInt32 n = nf * 2;            /* interleaved stereo */
			for (UInt32 k = 0; k < n; k++) m[k] *= gain;
		}
		rk3h_write_output(i->mOutputTime.mSampleTime, (const float *)mainBuf, (int)nf);
	}
	return 0;
}

static OSStatus Drv_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID o,
		UInt32 c, UInt32 op, UInt32 nf, const AudioServerPlugInIOCycleInfo *i)
{ (void)d;(void)o;(void)c;(void)op;(void)nf;(void)i; return 0; }

/* ---- factory ----------------------------------------------------------- */

void *RK3DeviceFactory(CFAllocatorRef allocator, CFUUIDRef typeID);
void *RK3DeviceFactory(CFAllocatorRef allocator, CFUUIDRef typeID)
{
	(void)allocator; (void)typeID;
	gInterface = (AudioServerPlugInDriverInterface){
		._reserved = NULL,
		.QueryInterface = Drv_QueryInterface,
		.AddRef = Drv_AddRef,
		.Release = Drv_Release,
		.Initialize = Drv_Initialize,
		.CreateDevice = Drv_CreateDevice,
		.DestroyDevice = Drv_DestroyDevice,
		.AddDeviceClient = Drv_AddDeviceClient,
		.RemoveDeviceClient = Drv_RemoveDeviceClient,
		.PerformDeviceConfigurationChange = Drv_PerformDeviceConfigChange,
		.AbortDeviceConfigurationChange = Drv_AbortDeviceConfigChange,
		.HasProperty = Drv_HasProperty,
		.IsPropertySettable = Drv_IsPropertySettable,
		.GetPropertyDataSize = Drv_GetPropertyDataSize,
		.GetPropertyData = Drv_GetPropertyData,
		.SetPropertyData = Drv_SetPropertyData,
		.StartIO = Drv_StartIO,
		.StopIO = Drv_StopIO,
		.GetZeroTimeStamp = Drv_GetZeroTimeStamp,
		.WillDoIOOperation = Drv_WillDoIOOperation,
		.BeginIOOperation = Drv_BeginIOOperation,
		.DoIOOperation = Drv_DoIOOperation,
		.EndIOOperation = Drv_EndIOOperation,
	};
	gRefCount = 1;
	DLOG("RK3DeviceFactory: instantiated");
	return gDriverRef;
}
