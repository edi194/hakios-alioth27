/*
 * libhakios-capture.dylib: inside cameracaptured, iOS 27's camera daemon, the flashlight.
 *
 * iOS 27 has no mediaserverd: the capture stack (CMCapture) runs in cameracaptured, and so does the
 * flashlight's server (com.apple.coremedia.flashlight). Control Center's button and AVFlashlight reach
 * it through FigFlashlightRemote; the server makes a FigFlashlightLocal for each client, which asks
 * the capture stack's device vendor (+[BWFigCaptureDeviceVendor sharedCaptureDeviceVendor]) for the
 * back camera's device and stream and sets the stream's "TorchLevel" (0 to 1). There is no camera of
 * Apple's here: no vendor, no device, and the flashlight is never available.
 *
 * Where the kernel has a flashlight (boot-arg torch=3, bsd/dev/board/torch.c: /dev/hakios-torch takes a
 * level of 0 to 1000), each FigFlashlightLocal is given a device and a stream of ours
 * (-_createDeviceAndStream), whose "TorchLevel" goes to the kernel; it says it is available
 * (-isAvailable, and in the "FlashlightAvailable" notification a client is sent as it connects),
 * and the capture stack's thermal monitor does not take the level down
 * (-[FigCaptureThermalMonitor maxTorchLevel] 1, -[FigFlashlightLocal isOverheated] NO): the kernel's
 * driver guards the light itself -- Android's current at most, a time limit, the module's fault and
 * temperature flags, the PMIC's and the battery's temperature. Everything else of FigFlashlightLocal is
 * Apple's: the levels, the notifications its clients get, the power-off.
 *
 * Methods are found by name and checked by their type encoding; a build where they differ is left
 * alone and says so. Where there is no /dev/hakios-torch nothing is changed. Messages the capture stack
 * sends our device or stream that they do not have are answered with 0 and named once in the log.
 *
 * The camera (only where the kernel has one: cam=5, /dev/hakios-camera): the capture stack's device vendor
 * is made with the create function of our capture device (components/camera/src/camera_device.c, its formats N104's
 * with HAKIOS_IOS27) in place of the one iOS looks for among the iPhones' ISP drivers in IOKit
 * (FigCaptureGetCaptureDeviceCreateFunction, which finds none here and fails after 8 s): the factory
 * +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:] is given it when it
 * is given none. What the capture graph asks of hardware this phone has none of is refused or passed by,
 * as on 16.5 (see each below): video stabilization, the microphone of a capture session, the photograph's
 * SIS bracket and noise reduction -- and on iOS 27 its unified bracketing (NRF), its HDR and its packed 10-bit
 * buffers, which leave the photograph the pipeline 16.5 had; and the software HEVC encoder is registered for HEIC
 * photographs.
 *
 * (iOS 16.5 did all this in mediaserverd, by the addresses of the code it replaced:
 * userland/userland/src/inject_media.c.)
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <dispatch/dispatch.h>
#include <CoreVideo/CoreVideo.h>
#include <dlfcn.h>
#include <errno.h>
#include <execinfo.h>
#include <fcntl.h>
#include <libkern/OSCacheControl.h>
#include <mach-o/dyld.h>
#include <mach/mach.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <ptrauth.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <sys/sysctl.h>
#include <unistd.h>

static int torch = -1;                  /* /dev/hakios-torch */
static Class device_class, stream_class;
static Ivar device_ivar, stream_ivar;
static unsigned level_said;

static void
say(const char *format, ...) __printflike(1, 2);
static const char *
object_text(id object);
static const char *
error_text(id error);
static void say_class_methods(Class cls, const char *label);
static void say_ivars(id object, const char *label);
static bool is_class_named(id object, const char *wanted);
static void wire_preview_sink_now(id pipeline, id graph, id source_preview, id sink, id configuration);
static void *raw_pointer(id object, const char *name);
static id attribute_of(id object, const char *name);
static uintptr_t cache_slide(void);
static void (*original_set_image_queue_sent)(id, SEL, BOOL);
static long long raw_integer(id object, const char *name, int size);
static unsigned (*original_sink_slot)(id, SEL);
static id wired_preview_pipeline;
static bool wired_remote_preview;      /* the client's preview is remote: the payload has no ImageQueue */
static void try_timeout_hooks(id graph);
static uint64_t now_ms(void);
static void dump_graph_groups(id graph, const char *where);
static id wired_capture_session;       /* the FigCaptureSession under the BWFigCaptureSession */

/* a CMCapture string by name (its data symbol holds the CFString) */
static CFStringRef
cache_string(const char *name)
{
	char underscored[160];
	void *symbol = dlsym(RTLD_DEFAULT, name);

	if (symbol == NULL) {
		snprintf(underscored, sizeof(underscored), "_%s", name);
		symbol = dlsym(RTLD_DEFAULT, underscored);
	}
	return symbol != NULL ? *(CFStringRef *)symbol : NULL;
}

/*
 * The image queue's payload, stashed where -_captureSession_commitInflightConfiguration
 * sends it from: the six keys the normal payload has, with SectionID from the sink ID.
 * The slot getter is called first: it makes the CAImageQueue (of the sink's dimensions).
 */
static void
stash_image_queue_payload(id pipeline, id sink)
{
	CFStringRef section_key = cache_string("kFigCaptureSessionNotificationPayloadKey_SectionID");
	CFStringRef queue_key = cache_string("kFigCaptureSessionImageQueueUpdatedNotificationPayloadKey_ImageQueue");
	CFStringRef slot_key = cache_string("kFigCaptureSessionImageQueueUpdatedNotificationPayloadKey_ImageQueueSlot");
	CFStringRef width_key = cache_string("kFigCaptureSessionImageQueueUpdatedNotificationPayloadKey_ImageQueueWidth");
	CFStringRef height_key = cache_string("kFigCaptureSessionImageQueueUpdatedNotificationPayloadKey_ImageQueueHeight");
	CFStringRef rotation_key = cache_string("kFigCaptureSessionImageQueueUpdatedNotificationPayloadKey_RotationDegrees");
	long long slot = original_sink_slot != NULL ? (long long)original_sink_slot(sink, sel_registerName("imageQueueSlot")) : -1;
	void *queue = raw_pointer(sink, "_imageQueue");
	long long width = raw_integer(sink, "_imageQueueWidth", 4);
	long long height = raw_integer(sink, "_imageQueueHeight", 4);
	long long rotation = raw_integer(pipeline, "_previewRotationDegrees", 4);
	id sink_id = attribute_of(pipeline, "sinkID");
	Ivar ivar = class_getInstanceVariable(object_getClass(pipeline),
	    "_imageQueueUpdatedPayloadToBeSentAfterCommitConfiguration");
	CFNumberRef slot_number = NULL, width_number = NULL, height_number = NULL, rotation_number = NULL;
	CFDictionaryRef payload = NULL;

	if (section_key == NULL || queue_key == NULL || slot_key == NULL || width_key == NULL || height_key == NULL ||
	    rotation_key == NULL) {
		say("hakios: cameracaptured: the payload's keys are not all found (%d %d %d %d %d %d)\n", section_key != NULL,
		    queue_key != NULL, slot_key != NULL, width_key != NULL, height_key != NULL, rotation_key != NULL);
		return;
	}
	if (ivar == NULL || queue == NULL || sink_id == NULL) {
		say("hakios: cameracaptured: no payload stashed: ivar %s, image queue %p, sink ID %s\n",
		    ivar != NULL ? "found" : "absent", queue, object_text(sink_id));
		return;
	}
	slot_number = CFNumberCreate(NULL, kCFNumberSInt64Type, &slot);
	width_number = CFNumberCreate(NULL, kCFNumberSInt64Type, &width);
	height_number = CFNumberCreate(NULL, kCFNumberSInt64Type, &height);
	rotation_number = CFNumberCreate(NULL, kCFNumberSInt64Type, &rotation);
	if (slot_number != NULL && width_number != NULL && height_number != NULL && rotation_number != NULL) {
		const void *keys[] = { section_key, queue_key, slot_key, width_key, height_key, rotation_key };
		const void *values[] = { sink_id, queue, slot_number, width_number, height_number, rotation_number };

		if (wired_remote_preview) {
			/* (the remote client is given the queue otherwise -- the remote queue receiver -- so it is left out) */
			const void *remote_keys[] = { section_key, slot_key, width_key, height_key, rotation_key };
			const void *remote_values[] = { sink_id, slot_number, width_number, height_number, rotation_number };

			payload = CFDictionaryCreate(NULL, remote_keys, remote_values, 5, &kCFTypeDictionaryKeyCallBacks,
			    &kCFTypeDictionaryValueCallBacks);
		} else {
			payload = CFDictionaryCreate(NULL, keys, values, 6, &kCFTypeDictionaryKeyCallBacks,
			    &kCFTypeDictionaryValueCallBacks);
		}
	}
	CFRelease(slot_number); CFRelease(width_number); CFRelease(height_number); CFRelease(rotation_number);
	if (payload != NULL) {
		object_setIvar(pipeline, ivar, (id)payload);
		say("hakios: cameracaptured: the payload stashed: %s\n", object_text(payload));
	} else {
		say("hakios: cameracaptured: the payload could not be made\n");
	}
}
static void (*original_set_preview_running)(id, SEL, BOOL);
static BOOL state_getter(id self, const char *name);
static id preview_sink_id;     /* the preview sink pipeline's sink ID, from its init */
static void preview_path(void);
static uintptr_t cache_slide(void);

static void
say(const char *format, ...)
{
	char line[1024];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	if (n > 0) {
		write(2, line, (size_t)n);
	}
}

/* a method's type encoding without the offsets ("B16@0:8" -> "B@:") */
static bool
types_are(Method m, const char *want)
{
	const char *t = m ? method_getTypeEncoding(m) : NULL;
	char out[48];
	size_t n = 0;

	if (t == NULL) {
		return false;
	}
	for (; *t != '\0' && n + 2 < sizeof(out); t++) {
		if (*t == '{') {                /* a structure by its braces only: "^{opaqueCMSampleBuffer=}" -> "^{}" */
			int depth = 1;

			out[n++] = '{';
			while (depth > 0 && t[1] != '\0') {
				t++;
				depth += *t == '{' ? 1 : *t == '}' ? -1 : 0;
			}
			out[n++] = '}';
		} else if (*t < '0' || *t > '9') {
			out[n++] = *t;
		}
	}
	out[n] = '\0';
	return strcmp(out, want) == 0;
}

static void
torch_set(uint32_t level)
{
	ssize_t written = write(torch, &level, sizeof(level));

	if (written != (ssize_t)sizeof(level) || level_said < 40) {
		level_said++;
		say("hakios: cameracaptured: the flashlight at %u of 1000%s\n", level,
		    written == (ssize_t)sizeof(level) ? "" : " (NOT TAKEN by /dev/hakios-torch)");
	}
}

/* ---- our device and stream ------------------------------------------------------------------------ */

/* the stream's -supportedProperties: none of the optional ones FigFlashlightLocal sets up */
static id
stream_properties(__unused id self, __unused SEL selector)
{
	static CFDictionaryRef none;

	if (none == NULL) {
		none = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	}
	return (id)none;
}

/* the stream's -setProperty:value: -- "TorchLevel", 0 to 1, as thousandths to the kernel */
static int
stream_set(__unused id self, __unused SEL selector, id key, id value)
{
	float level = 0;

	if (key != NULL && CFGetTypeID((CFTypeRef)key) == CFStringGetTypeID() && CFEqual((CFTypeRef)key, CFSTR("TorchLevel"))) {
		if (value != NULL && CFGetTypeID((CFTypeRef)value) == CFNumberGetTypeID()) {
			CFNumberGetValue((CFNumberRef)value, kCFNumberFloatType, &level);
		}
		level = level < 0 ? 0 : level > 1 ? 1 : level;
		torch_set((uint32_t)(level * 1000 + 0.5f));
	}
	return 0;
}

/* anything else asked of our device or stream: 0, and its name once */
static long
answer_zero(id self, SEL selector)
{
	static char said[16][96];
	static unsigned count;
	static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
	const char *name = sel_getName(selector);
	bool known = false;

	pthread_mutex_lock(&lock);
	for (unsigned i = 0; i < count && !known; i++) {
		known = strncmp(said[i], name, sizeof(said[i]) - 1) == 0;
	}
	if (!known && count < 16) {
		strlcpy(said[count++], name, sizeof(said[0]));
		say("hakios: cameracaptured: the flashlight's %s was asked -%s: answered 0\n", class_getName(object_getClass(self)), name);
	}
	pthread_mutex_unlock(&lock);
	return 0;
}

/* +resolveInstanceMethod: of our classes: every selector they lack answers 0 (answer_zero) */
static BOOL
resolve(Class cls, __unused SEL cmd, SEL selector)
{
	return class_addMethod(cls, selector, (IMP)answer_zero, "q@:");
}

static Class
make_class(const char *name, bool stream)
{
	Class made = objc_allocateClassPair(objc_getClass("NSObject"), name, 0);

	if (made == NULL) {
		return objc_getClass(name);
	}
	if (stream) {
		class_addMethod(made, sel_registerName("supportedProperties"), (IMP)stream_properties, "@@:");
		class_addMethod(made, sel_registerName("setProperty:value:"), (IMP)stream_set, "i@:@@");
	}
	class_addMethod(object_getClass((id)made), sel_registerName("resolveInstanceMethod:"), (IMP)resolve, "B@::");
	objc_registerClassPair(made);
	return made;
}

/* ---- FigFlashlightLocal --------------------------------------------------------------------------- */

typedef int (*int_fn)(id, SEL);
static int_fn original_create;

/* -[FigFlashlightLocal _createDeviceAndStream]: ours, set where Apple's would be */
static int
create_device_and_stream(id self, SEL selector)
{
	id device, stream;

	if (torch < 0) {
		return original_create(self, selector);
	}
	device = class_createInstance(device_class, 0);
	stream = class_createInstance(stream_class, 0);
	/*
	 * Retained there as Apple's own would be: object_setIvar() stores without retaining where the runtime
	 * does not know the ivar to be strong -- it did not here -- and the release below then freed our stream
	 * under FigFlashlightLocal: cameracaptured died in objc_msgSend at its first message to it (far 0x10, the
	 * freed object's class zeroed).
	 */
	object_setIvarWithStrongDefault(self, device_ivar, device);
	object_setIvarWithStrongDefault(self, stream_ivar, stream);
	((void (*)(id, SEL))objc_msgSend)(device, sel_registerName("release"));
	((void (*)(id, SEL))objc_msgSend)(stream, sel_registerName("release"));
	say("hakios: cameracaptured: a flashlight client gets the kernel's flashlight\n");
	return 0;
}

static BOOL
is_available(__unused id self, __unused SEL selector)
{
	return YES;
}

/*
 * What a client is told of the flashlight's availability, as it connects (-[FigFlashlightLocal notifyForCurrentState])
 * and as the capture devices come and go (-_handleDeviceAvailabilityChangedNotification:): not -isAvailable, which
 * answers a client that asks, but -[BWFigCaptureDeviceVendor isActiveDefaultDeviceAvailableToFlashlight:] of the
 * camera's device vendor -- none without the camera (cam=5), and a message to nil is NO. SpringBoard, which takes the
 * flashlight's state from what it is told, was told "not available", and the lock screen's flashlight button stayed
 * off (29.11: "FlashlightAvailable = 0" to SpringBoard while -isAvailable said yes). The flashlight is the kernel's: in
 * that notification it is available, as -isAvailable says; the others go as Apple's code posts them.
 */
typedef void (*post_fn)(id, SEL, CFStringRef, id);
static post_fn original_post;

static void
post_notification(id self, SEL selector, CFStringRef name, id value)
{
	if (name != NULL && CFStringCompare(name, CFSTR("FlashlightAvailable"), 0) == kCFCompareEqualTo) {
		value = (id)kCFBooleanTrue;
	}
	original_post(self, selector, name, value);
}

static BOOL
is_overheated(__unused id self, __unused SEL selector)
{
	return NO;
}

static float
max_torch_level(__unused id self, __unused SEL selector)
{
	return 1.0f;
}

static bool
replace(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getInstanceMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no -[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	if (original != NULL) {
		*original = method_getImplementation(m);
	}
	method_setImplementation(m, with);
	return true;
}

/*
 * The original kept before the replacement is set: a method called from every thread
 * (stringByAppendingPathComponent:) is entered as soon as it is replaced, and its hook
 * would call a NULL original in between.
 */
static bool
replace_now(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getInstanceMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no -[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	*original = method_getImplementation(m);
	method_setImplementation(m, with);
	return true;
}

static bool
replace_class_now(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getClassMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no +[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	*original = method_getImplementation(m);
	method_setImplementation(m, with);
	return true;
}

/* a method hooked whatever its type says (the ABI is known from the disassembly) */
static bool
replace_any(const char *class_name, const char *selector, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(selector)) : NULL;

	if (m == NULL) {
		say("hakios: cameracaptured: no -[%s %s] to hook\n", class_name, selector);
		return false;
	}
	if (original != NULL) {
		*original = method_getImplementation(m);
	}
	method_setImplementation(m, with);
	say("hakios: cameracaptured: -[%s %s] hooked, type %s\n", class_name, selector, method_getTypeEncoding(m));
	return true;
}

static void
flashlight_init(void)
{
	Class local = objc_getClass("FigFlashlightLocal");
	IMP was;

	device_ivar = local ? class_getInstanceVariable(local, "_device") : NULL;
	stream_ivar = local ? class_getInstanceVariable(local, "_stream") : NULL;
	if (device_ivar == NULL || stream_ivar == NULL) {
		say("hakios: cameracaptured: FigFlashlightLocal has no _device and _stream: the flashlight is left alone\n");
		return;
	}
	device_class = make_class("HakiosFlashlightDevice", false);
	stream_class = make_class("HakiosFlashlightStream", true);
	if (!replace("FigFlashlightLocal", "_createDeviceAndStream", "i@:", (IMP)create_device_and_stream, &was)) {
		return;
	}
	original_create = (int_fn)was;
	replace("FigFlashlightLocal", "isAvailable", "B@:", (IMP)is_available, NULL);
	{
		IMP was = NULL;

		if (replace("FigFlashlightLocal", "_postNotification:withValue:", "v@:^{}@", (IMP)post_notification, &was)) {
			original_post = (post_fn)was;
		}
	}
	replace("FigFlashlightLocal", "isOverheated", "B@:", (IMP)is_overheated, NULL);
	replace("FigCaptureThermalMonitor", "maxTorchLevel", "f@:", (IMP)max_torch_level, NULL);
	say("hakios: cameracaptured: the flashlight is the kernel's (/dev/hakios-torch)\n");
}

/* ---- the camera ----------------------------------------------------------------------------------- */

static bool camera;                     /* /dev/hakios-camera is there */
extern OSStatus hakios_camera_device_create(CFAllocatorRef allocator, CFDictionaryRef options, void **out);

typedef id (*factory_fn)(Class, SEL, void *);
static factory_fn original_factory;

/* +[BWFigCaptureDeviceVendor sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:]: ours where none is given */
static id
vendor_factory(Class self, SEL selector, void *create)
{
	static bool said;

	if (create == NULL && camera) {
		create = (void *)hakios_camera_device_create;
		if (!said) {
			said = true;
			say("hakios: cameracaptured: the camera's device vendor is made with our capture device (camera_device.c)\n");
		}
	}
	return original_factory(self, selector, create);
}

/*
 * Video stabilization, of which this hardware has none: the capture graph's VIS pipeline needs the ISP's
 * processing session, and without it the graph is torn down -- the preview too. 0 is "none", in the
 * method the stack computes it by and in the type the application's configuration brings.
 */
static int
no_stabilization(__unused id self, __unused SEL selector)
{
	return 0;
}

/*
 * The microphone, which the capture stack has none of here: a session's audio source node's start comes
 * back with 'nope' (the HAL's "no such thing"), and the graph took that for the whole session's error.
 * That one error is swallowed: the node gives no sound and the rest -- the preview, the photograph -- runs.
 */
#define ERROR_NO_SUCH_THING     1852797029      /* 'nope' */

typedef BOOL (*start_fn)(id, SEL, id *);
static start_fn original_audio_start;

static BOOL
audio_source_start(id self, SEL selector, id *error)
{
	BOOL started = original_audio_start(self, selector, error);
	id made = error != NULL ? *error : NULL;
	static bool said;

	if (started || made == NULL || ((long (*)(id, SEL))objc_msgSend)(made, sel_registerName("code")) != ERROR_NO_SUCH_THING) {
		return started;
	}
	*error = NULL;
	if (!said) {
		said = true;
		say("hakios: cameracaptured: no capture audio on this phone: the session's audio source gives nothing\n");
	}
	return YES;
}

/* A photograph's quality prioritization, "speed" at the most: one frame, no SIS bracket nothing here fuses */
typedef int (*int_getter)(id, SEL);
static int_getter original_quality;

static int
quality_prioritization(id self, SEL selector)
{
	int asked = original_quality(self, selector);

	return asked > 1 ? 1 : asked;
}

/*
 * A photograph's noise reduction and fusion scheme, 2 at the most: N104's plist says 4 (unified bracketing), and
 * the graph had FigCaptureStillImageUnifiedBracketingSinkPipeline make its BWUBNode, whose processor coordinator
 * is NRF's: NRF's DenoiseFusePipeline needs kernels with imageblock inputs (adjustEvmPyramidColor), which a GPU
 * without tile shaders has no way to run, so the coordinator failed when the graph went live, and every
 * photograph with it (-16808, "Processor coordinator setup previously failed"; logs/235342-run.log in
 * hakios-sm7325). Scheme 2 is what iOS 16.5 had for this phone (D22's plist): FigCaptureStillImageSinkPipeline,
 * whose noise reduction is BWGNRNode -- passed by below, as it was there.
 */
static int_getter original_scheme;

static int
fusion_scheme(id self, SEL selector)
{
	int asked = original_scheme(self, selector);
	static bool said;

	if (asked > 2 && !said) {
		said = true;
		say("hakios: cameracaptured: a photograph's noise reduction and fusion scheme %d taken as 2 (GNR, as on 16.5)\n",
		    asked);
	}
	return asked > 2 ? 2 : asked;
}

/*
 * N104's formats give their photographs as packed 10-bit buffers ('pf20', "UsesPacked10BitFirmwareStillImage
 * OutputPixelFormat"), which the camera's ISP here does not write (camera_device.c: 420f, 420v, BGRA): the
 * photograph's buffer stayed empty ("StillImage: 4224x2376 pf20 buffers are not for this ISP"). 8-bit stills.
 */
static BOOL
no_packed_stills(__unused id self, __unused SEL selector)
{
	static bool said;

	if (!said) {
		said = true;
		say("hakios: cameracaptured: a photograph's buffers are 8-bit, not packed 10-bit\n");
	}
	return NO;
}

/*
 * No HDR photographs: with scheme 2 the still image pipeline put a BWHDRNode before the noise reduction wherever
 * the format says HDR (N104's do), and the node's sample buffer processor is the iPhone's, which is not here:
 * -[BWHDRNode _setupSampleBufferProcessor] read through NULL when the graph went live, and cameracaptured died of
 * it at every start of the camera (SIGSEGV, far 8; logs/092322-run.log in hakios-sm7325). A bracket of exposures
 * has nothing to fuse it here anyway. (The pipeline's configuration takes it with a direct setter, -setHdrSupported:,
 * which the runtime does not see: the format's answer is where it comes from.)
 */
static BOOL
no_hdr(__unused id self, __unused SEL selector)
{
	static bool said;

	if (!said) {
		said = true;
		say("hakios: cameracaptured: no HDR photographs (no HDR processor here)\n");
	}
	return NO;
}

/* A photograph's noise reduction (BWGNRNode) is the iPhone's and never hands the picture back: passed by */
static void
gnr_render(id self, __unused SEL selector, void *sample_buffer, __unused id input)
{
	id output = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("output"));

	if (output != nil) {
		((void (*)(id, SEL, void *))objc_msgSend)(output, sel_registerName("emitSampleBuffer:"), sample_buffer);
	}
}

/* the picture a four character code is */
static const char *
fourcc(unsigned code)
{
	static char buffers[4][8];
	static unsigned n;
	char *buffer = buffers[n++ % 4];

	buffer[0] = (char)(code >> 24); buffer[1] = (char)(code >> 16); buffer[2] = (char)(code >> 8);
	buffer[3] = (char)code; buffer[4] = 0;
	return buffer;
}

/* No sample buffer at all (the silent audio source's) is not passed on: nodes take it into arrays and abort */
/* the preview's way out: the image queue sink takes the buffers the window server shows */
/* the photograph's last node: the sink is given the still image buffers */
typedef void (*still_render_fn)(id, SEL, void *, id);
static still_render_fn original_still_render;

static void
still_render(id self, SEL sel, void *sample_buffer, id input)
{
	static unsigned told;

	if (sample_buffer != NULL && told < 5) {
		id image = (id)CMSampleBufferGetImageBuffer((CMSampleBufferRef)sample_buffer);

		told++;
		say("hakios: cameracaptured: the still image sink is given %zux%zu %s, input %s\n",
		    image != NULL ? CVPixelBufferGetWidth((CVPixelBufferRef)image) : 0,
		    image != NULL ? CVPixelBufferGetHeight((CVPixelBufferRef)image) : 0,
		    image != NULL ? fourcc(CVPixelBufferGetPixelFormatType((CVPixelBufferRef)image)) : "no image",
		    object_text(input));
	}
	original_still_render(self, sel, sample_buffer, input);
}

/* and the session hears of the enqueue and of the first frame shown */
typedef void (*enqueue_fn)(id, SEL, id, void *, BOOL);
static enqueue_fn original_enqueue_attempt;

static void
enqueue_attempt(id self, SEL sel, id sink, void *sample, BOOL success)
{
	static unsigned told;

	static unsigned successes, failures;

	if (success) {
		successes++;
	} else {
		failures++;
	}
	if (told++ < 10) {
		say("hakios: cameracaptured: the image queue enqueue: success %d (%u yes, %u no)\n", (int)success, successes,
		    failures);
	}
	original_enqueue_attempt(self, sel, sink, sample, success);
}

typedef void (*first_frame_fn)(id, SEL, id, long long);
typedef void (*first_frame_config_fn)(id, SEL, id, long long, long long);
static first_frame_fn original_first_frame;
static first_frame_config_fn original_first_frame_config;

static void
first_frame(id self, SEL sel, id sink, long long host_time)
{
	say("hakios: cameracaptured: the image queue's first frame displayed at %lld\n", host_time);
	original_first_frame(self, sel, sink, host_time);
}

static void
first_frame_config(id self, SEL sel, id sink, long long host_time, long long started)
{
	say("hakios: cameracaptured: the image queue's first frame for the configuration displayed at %lld (started %lld)\n",
	    host_time, started);
	original_first_frame_config(self, sel, sink, host_time, started);
}

typedef void (*first_frame_timeout_fn)(id, SEL, id, BOOL);
static first_frame_timeout_fn original_first_frame_timeout;

static void
first_frame_timeout(id self, SEL sel, id sink, BOOL timed_out)
{
	say("hakios: cameracaptured: the image queue's first frame: timed out %d\n", (int)timed_out);
	original_first_frame_timeout(self, sel, sink, timed_out);
}

static void (*original_sink_prepare)(id, SEL);
static void (*original_sink_make_live)(id, SEL);
static void (*original_sink_frame_sender)(id, SEL);
static void *(*original_sink_image_queue)(id, SEL);
static unsigned (*original_sink_slot)(id, SEL);

/* an ivar's value read where it is (not through the runtime's object path) */
static void *
raw_pointer(id object, const char *name)
{
	for (Class c = object_getClass(object); c != Nil; c = class_getSuperclass(c)) {
		Ivar ivar = class_getInstanceVariable(c, name);

		if (ivar != NULL) {
			return *(void **)((char *)object + ivar_getOffset(ivar));
		}
	}
	return NULL;
}

static long long
raw_integer(id object, const char *name, int size)
{
	for (Class c = object_getClass(object); c != Nil; c = class_getSuperclass(c)) {
		Ivar ivar = class_getInstanceVariable(c, name);

		if (ivar != NULL) {
			char *at = (char *)object + ivar_getOffset(ivar);

			return size == 1 ? *(signed char *)at : size == 4 ? *(int *)at : *(long long *)at;
		}
	}
	return -1;
}

typedef void (*sink_config_fn)(id, SEL, long long, id, id);
static sink_config_fn original_sink_config;

static void
sink_configuration(id self, SEL sel, long long configuration, id format, id input)
{
	say("hakios: cameracaptured: the image queue sink's configuration %lld became live for %s, format %s\n",
	    configuration, object_text(input), object_text(format));
	original_sink_config(self, sel, configuration, format, input);
	/*
	 * The image queue exists by now (it is what makes the configuration live), and the
	 * commit that made it sends the stashed payload just after this: stashed here, it goes.
	 */
	if (wired_preview_pipeline != NULL) {
		say("hakios: cameracaptured:   the payload ivar after the live configuration: %s (sent %d)\n",
		    object_text(attribute_of(wired_preview_pipeline, "imageQueueUpdatedPayloadToBeSentAfterCommitConfiguration")),
		    (int)state_getter(wired_preview_pipeline, "imageQueueUpdatedNotificationSent"));
		/*
		 * The commit sent it before the application had attached its layer (v90: sent set 1,
		 * and no ImageQueueUpdated in the application), so it is sent again now, with the
		 * session's own post function (0x1b0ad30dc in the cache).
		 */
		if (wired_capture_session != NULL) {
			CFStringRef notification = cache_string("kFigCaptureSessionVideoPreviewSinkNotification_ImageQueueUpdated");
			id payload = attribute_of(wired_preview_pipeline, "imageQueueUpdatedPayloadToBeSentAfterCommitConfiguration");

			say("hakios: cameracaptured:   the notification %s, the payload %s\n", object_text((id)notification),
			    object_text(payload));
			if (notification != NULL && payload != NULL) {
				uintptr_t slide = cache_slide();
				void (*post)(id, id, id) = (void (*)(id, id, id))(0x1b0ad30dc + slide);

				if (original_set_image_queue_sent != NULL) {
					original_set_image_queue_sent(wired_preview_pipeline,
					    sel_registerName("setImageQueueUpdatedNotificationSent:"), NO);
				}
				say("hakios: cameracaptured:   posting %p with session %s\n", post, object_text(wired_capture_session));
				post(wired_capture_session, (id)notification, payload);
				say("hakios: cameracaptured:   posted\n");
				if (original_set_image_queue_sent != NULL) {
					original_set_image_queue_sent(wired_preview_pipeline,
					    sel_registerName("setImageQueueUpdatedNotificationSent:"), YES);
				}
			}
		}
	}
}

static void
sink_prepare(id self, SEL sel)
{
	say("hakios: cameracaptured: the image queue sink prepares its configuration\n");
	original_sink_prepare(self, sel);
}

static void
sink_make_live(id self, SEL sel)
{
	say("hakios: cameracaptured: the image queue sink makes its configuration live\n");
	original_sink_make_live(self, sel);
}

static void
sink_frame_sender(id self, SEL sel)
{
	say("hakios: cameracaptured: the image queue sink makes its frame sender\n");
	original_sink_frame_sender(self, sel);
}

static void *
sink_image_queue(id self, SEL sel)
{
	void *queue = original_sink_image_queue(self, sel);
	static unsigned told;

	if (told++ < 8) {
		say("hakios: cameracaptured: the image queue sink's image queue: %p\n", queue);
	}
	return queue;
}

static unsigned
sink_slot(id self, SEL sel)
{
	unsigned slot = original_sink_slot(self, sel);
	static unsigned told;

	if (told++ < 8) {
		say("hakios: cameracaptured: the image queue sink's slot: %u\n", slot);
	}
	return slot;
}

typedef void (*image_queue_render_fn)(id, SEL, void *, id);
static image_queue_render_fn original_image_queue_render;

static void
image_queue_render(id self, SEL selector, void *sample_buffer, id input)
{
	static unsigned told;

	if (sample_buffer != NULL && told < 20) {
		CMSampleBufferRef sample = (CMSampleBufferRef)sample_buffer;
		id image = (id)CMSampleBufferGetImageBuffer(sample);
		size_t width = image != NULL ? CVPixelBufferGetWidth((CVPixelBufferRef)image) : 0;
		size_t height = image != NULL ? CVPixelBufferGetHeight((CVPixelBufferRef)image) : 0;

		told++;
		say("hakios: cameracaptured: the image queue sink is given %zux%zu (image %s), input %s\n", width, height,
		    image != NULL ? "yes" : "no", object_text(input));
		if (told == 5) {
			/* (the pointers where they are: the object path did not read them) */
			say("hakios: cameracaptured:   its ivars now: imageQueue %p, frameSender %p, imageQueueContext %p, "
			    "captureDevice %p, renderDelegate %p, previewTapDelegate %p, slot %lld, live configuration %lld, "
			    "frames received %lld\n", raw_pointer(self, "_imageQueue"), raw_pointer(self, "_frameSender"),
			    raw_pointer(self, "_imageQueueContext"), raw_pointer(self, "_captureDevice"),
			    raw_pointer(self, "_renderDelegate"), raw_pointer(self, "_previewTapDelegate"),
			    raw_integer(self, "_imageQueueSlot", 4), raw_integer(self, "_liveConfigurationID", 8),
			    raw_integer(self, "_numFramesReceivedForCurrentConfiguration", 4));
			if (original_sink_slot != NULL) {
				say("hakios: cameracaptured:   its imageQueueSlot getter: %u\n", original_sink_slot(self, sel_registerName("imageQueueSlot")));
			}
			/* the session running: the post again, once (the one at became live was not seen by the application) */
			{
				static bool posted_again;
				id payload = wired_preview_pipeline != NULL ?
				    attribute_of(wired_preview_pipeline, "imageQueueUpdatedPayloadToBeSentAfterCommitConfiguration") : NULL;

				if (!posted_again && payload != NULL && wired_capture_session != NULL) {
					CFStringRef notification = cache_string("kFigCaptureSessionVideoPreviewSinkNotification_ImageQueueUpdated");

					posted_again = true;
					if (notification != NULL) {
						uintptr_t slide = cache_slide();
						void (*post)(id, id, id) = (void (*)(id, id, id))(0x1b0ad30dc + slide);

						if (original_set_image_queue_sent != NULL) {
							original_set_image_queue_sent(wired_preview_pipeline,
							    sel_registerName("setImageQueueUpdatedNotificationSent:"), NO);
						}
						say("hakios: cameracaptured:   posting again with the frames running: %p, %s, %s\n", post,
						    object_text(wired_capture_session), object_text((id)notification));
						post(wired_capture_session, (id)notification, payload);
						say("hakios: cameracaptured:   posted again\n");
						if (original_set_image_queue_sent != NULL) {
							original_set_image_queue_sent(wired_preview_pipeline,
							    sel_registerName("setImageQueueUpdatedNotificationSent:"), YES);
						}
					}
				}
			}
		}
	}
	original_image_queue_render(self, selector, sample_buffer, input);
}

typedef void (*ensure_image_queue_fn)(id, SEL);
static ensure_image_queue_fn original_ensure_image_queue;

static void
ensure_image_queue(id self, SEL selector)
{
	static unsigned told;

	if (told++ < 10) {
		say("hakios: cameracaptured: the image queue sink makes its queue (slot %ld)\n",
		    (long)((long (*)(id, SEL))objc_msgSend)(self, sel_registerName("imageQueueSlot")));
	}
	original_ensure_image_queue(self, selector);
}

typedef void (*emit_fn)(id, SEL, void *);
static emit_fn original_emit;

static void
emit_sample_buffer(id self, SEL selector, void *sample_buffer)
{
	static unsigned told, luma_told;

	if (sample_buffer != NULL) {
		if (told < 60) {
			CMSampleBufferRef sample = (CMSampleBufferRef)sample_buffer;
			id image = (id)CMSampleBufferGetImageBuffer(sample);
			size_t width = image != NULL ? CVPixelBufferGetWidth((CVPixelBufferRef)image) : 0;
			size_t height = image != NULL ? CVPixelBufferGetHeight((CVPixelBufferRef)image) : 0;
			unsigned format = image != NULL ? CVPixelBufferGetPixelFormatType((CVPixelBufferRef)image) : 0;

			{
				id name = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("name"));
				id node = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("node"));
				const char *text = name != NULL ? ((const char *(*)(id, SEL))objc_msgSend)(name, sel_registerName("UTF8String")) : NULL;

				told++;
				say("hakios: cameracaptured: emitted from %s %s (%s): %zux%zu %s (image %s)\n", node != NULL ?
				    object_getClassName(node) : "?", text != NULL ? text : "?", object_getClassName(self), width, height,
				    fourcc(format), image != NULL ? "yes" : "no");
				/* the preview's picture, read: is it black (the stream) or is it not shown (the layer)? */
				if (image != NULL && text != NULL && strstr(text, "Preview") != NULL && luma_told < 6 &&
				    CVPixelBufferLockBaseAddress((CVPixelBufferRef)image, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess) {
					size_t plane_width = CVPixelBufferGetWidthOfPlane((CVPixelBufferRef)image, 0);
					size_t plane_height = CVPixelBufferGetHeightOfPlane((CVPixelBufferRef)image, 0);
					size_t stride = CVPixelBufferGetBytesPerRowOfPlane((CVPixelBufferRef)image, 0);
					const uint8_t *base = CVPixelBufferGetBaseAddressOfPlane((CVPixelBufferRef)image, 0);

					if (base != NULL && stride != 0) {
						unsigned long long sum = 0;
						unsigned minimum = 255, maximum = 0, samples = 0;

						for (size_t y = 0; y < plane_height; y += 8) {
							for (size_t x = 0; x < plane_width; x += 8) {
								unsigned value = base[y * stride + x];

								sum += value;
								samples++;
								minimum = value < minimum ? value : minimum;
								maximum = value > maximum ? value : maximum;
							}
						}
						luma_told++;
						say("hakios: cameracaptured:   its luma: average %.1f, minimum %u, maximum %u, %u samples\n",
						    samples != 0 ? (double)sum / samples : 0.0, minimum, maximum, samples);
					}
					CVPixelBufferUnlockBaseAddress((CVPixelBufferRef)image, kCVPixelBufferLock_ReadOnly);
				}
			}
		}
		original_emit(self, selector, sample_buffer);
	}
}

/* The portrait filters' prewarming: nobody takes a portrait here */
static void
no_prewarm(__unused id self, __unused SEL selector, __unused unsigned version, __unused BOOL styles)
{
}

/*
 * The photograph's encoder: HEIC is HEVC, and VideoToolbox here has only the iPhone's hardware HEVC encoders.
 * Apple's software codec (VCPHEVC.videocodec) has an encoder its own registration leaves out; it is
 * registered here, as the codec registers its decoder.
 */
static void
register_hevc_encoder(void)
{
	void *codec = dlopen("/System/Library/VideoCodecs/VCPHEVC.videocodec", RTLD_NOW | RTLD_LOCAL);
	void *vt = dlopen("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox", RTLD_NOW | RTLD_GLOBAL);
	void *create = codec != NULL ? dlsym(codec, "HEVCVideoEncoder_CreateInstance") : NULL;
	int (*register_encoder)(uint32_t, CFDictionaryRef, void *) = vt != NULL ? dlsym(vt, "VTRegisterVideoEncoderWithInfo") : NULL;
	CFStringRef *id_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_EncoderID") : NULL;
	CFStringRef *name_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_EncoderName") : NULL;
	CFStringRef *hardware_key = vt != NULL ? dlsym(vt, "kVTVideoEncoderList_IsHardwareAccelerated") : NULL;

	if (create == NULL || register_encoder == NULL || id_key == NULL || name_key == NULL || hardware_key == NULL) {
		say("hakios: cameracaptured: no software HEVC encoder to register\n");
		return;
	}
	const void *keys[] = { *id_key, *name_key, *hardware_key };
	const void *values[] = { CFSTR("com.apple.videotoolbox.videoencoder.hevc.vcp"), CFSTR("HEVC (VCPHEVC, software)"),
		kCFBooleanFalse };
	CFDictionaryRef info = CFDictionaryCreate(NULL, keys, values, 3, &kCFTypeDictionaryKeyCallBacks,
	    &kCFTypeDictionaryValueCallBacks);
	int status = register_encoder('hvc1', info, create);

	CFRelease(info);
	say("hakios: cameracaptured: the software HEVC encoder registered for 'hvc1' (%d)\n", status);
}

static bool
replace_class_method(const char *class_name, const char *selector, const char *types, IMP with, IMP *original)
{
	Class cls = objc_getClass(class_name);
	Method m = cls ? class_getClassMethod(cls, sel_registerName(selector)) : NULL;

	if (!types_are(m, types)) {
		say("hakios: cameracaptured: no +[%s %s] of type %s: left alone\n", class_name, selector, types);
		return false;
	}
	if (original != NULL) {
		*original = method_getImplementation(m);
	}
	method_setImplementation(m, with);
	return true;
}

/*
 * The source's attributes, as they are: deviceType, position and sourceType are int16 fields of the
 * FigCaptureSourceAttributes object (i16@0:8), and AVCaptureFigVideoDevice makes its devices of them.
 * Logged, not changed (yet): what cameracaptured gives a back and a front source is what the next step
 * is decided from -- the device list Camera sees is empty.
 */
typedef int (*attribute_getter)(id, SEL);
static attribute_getter original_device_type, original_position, original_source_type;

static const char *
object_text(id object)
{
	static char buffers[24][512];
	static unsigned n;
	char *buffer = buffers[n++ % 8];
	const char *text = NULL;

	if (object != NULL) {
		SEL responds = sel_registerName("respondsToSelector:"), utf8 = sel_registerName("UTF8String");

		if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, responds, utf8)) {
			text = ((const char *(*)(id, SEL))objc_msgSend)(object, utf8);
		} else if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, responds, sel_registerName("description"))) {
		id described = ((id (*)(id, SEL))objc_msgSend)(object, sel_registerName("description"));

			if (described != NULL) {
				text = ((const char *(*)(id, SEL))objc_msgSend)(described, utf8);
			}
		}
	}
	if (text == NULL) {
		return "?";
	}
	strlcpy(buffer, text, sizeof(buffers[0]));
	return buffer;
}

static id
attribute_of(id object, const char *name)
{
	SEL selector = sel_registerName(name);

	return ((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, sel_registerName("respondsToSelector:"), selector) ?
	    ((id (*)(id, SEL))objc_msgSend)(object, selector) : NULL;
}

static void
show_attribute(id self, const char *what, int value)
{
	say("hakios: cameracaptured: source attribute %s = %d (port %s, uniqueID %s)\n", what, value, object_text(attribute_of(self, "portType")),
	    object_text(attribute_of(self, "uniqueID")));
}

static int
device_type(id self, SEL selector)
{
	int value = original_device_type(self, selector);

	show_attribute(self, "deviceType", value);
	return value;
}

static int
position(id self, SEL selector)
{
	int value = original_position(self, selector);

	show_attribute(self, "position", value);
	return value;
}

static int
source_type(id self, SEL selector)
{
	int value = original_source_type(self, selector);

	show_attribute(self, "sourceType", value);
	return value;
}

/*
 * Where a source would enter: FigCaptureSourceManager and FigCaptureSourceServer (the names the shared cache
 * has) with addSource: or registerSource:. Logged, with the source's fields, so it is seen whether our
 * device is made into a source at all.
 */
typedef void (*source_fn)(id, SEL, id);
static source_fn original_source_add;

static void
source_added(id self, SEL selector, id source)
{
	say("hakios: cameracaptured: %s -%s %s (port %s, uniqueID %s)\n", object_getClassName(self), sel_getName(selector),
	    object_text(source), object_text(attribute_of(source, "portType")), object_text(attribute_of(source, "uniqueID")));
	original_source_add(self, selector, source);
}

static void
hook_source_registration(void)
{
	static const struct { const char *class_name, *selector; } hooks[] = {
		{ "FigCaptureSourceManager", "addSource:" }, { "FigCaptureSourceServer", "addSource:" },
		{ "FigCaptureSourceManager", "registerSource:" }, { "FigCaptureSourceServer", "registerSource:" },
	};

	for (unsigned i = 0; i < sizeof(hooks) / sizeof(hooks[0]); i++) {
		Class cls = objc_getClass(hooks[i].class_name);
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(hooks[i].selector)) : NULL;

		if (m == NULL) {
			continue;
		}
		const char *types = method_getTypeEncoding(m);

		say("hakios: cameracaptured: -[%s %s], type %s\n", hooks[i].class_name, hooks[i].selector, types);
		if (strcmp(types, "v@:@") == 0) {
			original_source_add = (source_fn)method_setImplementation(m, (IMP)source_added);
		}
	}
}

/*
 * The source backings provider, where the sources of the capture stack are made: its input
 * (source info dictionaries) and what it holds, said as they come. FigCaptureSourceBackingsProvider
 * initWithSourceInfoDictionaries:commonSettings:
 */
typedef id (*object_init2)(id, SEL, id, id);
typedef id (*object_get)(id, SEL);
static object_init2 original_source_backings_init;
static object_get original_source_backings;

static id
source_backings_init(id self, SEL selector, id dictionaries, id settings)
{
	long count = dictionaries != NULL && CFGetTypeID(dictionaries) == CFArrayGetTypeID() ? CFArrayGetCount(dictionaries) : -1;

	say("hakios: cameracaptured: the source backings provider made from %ld dictionary/dictionaries\n", count);
	if (count > 0) {
		CFDictionaryRef first = CFArrayGetValueAtIndex(dictionaries, 0);
		const void *keys[32], *values[32];
		CFIndex n = CFDictionaryGetCount(first);

		CFDictionaryGetKeysAndValues(first, keys, values);
		for (CFIndex i = 0; i < n && i < 32; i++) {
			say("hakios: cameracaptured:   source info key %s\n", object_text((id)keys[i]));
		}
	}
	return original_source_backings_init(self, selector, dictionaries, settings);
}

static id
source_backings_get(id self, SEL selector)
{
	id backings = original_source_backings(self, selector);
	long count = backings != NULL ? ((long (*)(id, SEL))objc_msgSend)(backings, sel_registerName("count")) : 0;

	say("hakios: cameracaptured: the backings provider has %ld source backing(s)\n", count);
	return backings;
}

/* the source manager and the provider of its backings: made where, with what */
static id (*original_shared_provider)(id, SEL);
static id (*original_shared_manager)(id, SEL);
static id (*original_manager_backings)(id, SEL, id);
static id (*original_copy_sources)(id, SEL, int);

static id
shared_provider(id self, SEL selector)
{
	id provider = original_shared_provider(self, selector);
	id backings = provider != NULL ? ((id (*)(id, SEL))objc_msgSend)(provider, sel_registerName("sourceBackings")) : NULL;
	long count = backings != NULL ? ((long (*)(id, SEL))objc_msgSend)(backings, sel_registerName("count")) : -1;

	say("hakios: cameracaptured: the shared source backings provider is asked: %s, %ld backing(s)\n",
	    provider != NULL ? object_getClassName(provider) : "nil", count);
	return provider;
}

static id
shared_manager(id self, SEL selector)
{
	id manager = original_shared_manager(self, selector);

	say("hakios: cameracaptured: the shared source manager is asked: %s, copy sources %s\n",
	    manager != NULL ? object_getClassName(manager) : "nil",
	    manager != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(manager, sel_registerName("respondsToSelector:"),
	    sel_registerName("copySourcesWithType:")) ? "yes" : "no");
	return manager;
}

static id
manager_with_backings(id self, SEL selector, id backings)
{
	long count = backings != NULL ? ((long (*)(id, SEL))objc_msgSend)(backings, sel_registerName("count")) : 0;

	say("hakios: cameracaptured: the source manager is made with %ld backing(s)\n", count);
	return original_manager_backings(self, selector, backings);
}

static id
copy_sources(id self, SEL selector, int type)
{
	id sources = original_copy_sources(self, selector, type);
	long count = sources != NULL ? ((long (*)(id, SEL))objc_msgSend)(sources, sel_registerName("count")) : 0;

	say("hakios: cameracaptured: %ld source(s) of type %d are copied out\n", count, type);
	return sources;
}

static void
hook_source_manager(void)
{
	IMP was;
	bool init = false, getter = false, shared = false, manager = false, with_backings = false, copied = false;

	if (replace("FigCaptureSourceBackingsProvider", "initWithSourceInfoDictionaries:commonSettings:", "@@:@@",
	    (IMP)source_backings_init, &was)) {
		original_source_backings_init = (object_init2)was;
		init = true;
	}
	if (replace("FigCaptureSourceBackingsProvider", "sourceBackings", "@@:", (IMP)source_backings_get, &was)) {
		original_source_backings = (object_get)was;
		getter = true;
	}
	if (replace_class_method("FigCaptureSourceBackingsProvider", "sharedCaptureSourceBackingsProvider", "@@:",
	    (IMP)shared_provider, &was)) {
		original_shared_provider = (id (*)(id, SEL))was;
		shared = true;
	}
	if (replace_class_method("FigCaptureSourceManager", "sharedCaptureSourceManager", "@@:", (IMP)shared_manager, &was)) {
		original_shared_manager = (id (*)(id, SEL))was;
		manager = true;
	}
	if (replace_class_method("FigCaptureSourceManager", "captureSourceManagerWithBackings:", "@@:@",
	    (IMP)manager_with_backings, &was)) {
		original_manager_backings = (id (*)(id, SEL, id))was;
		with_backings = true;
	}
	if (replace("FigCaptureSourceManager", "copySourcesWithType:", "@@:i", (IMP)copy_sources, &was)) {
		original_copy_sources = (id (*)(id, SEL, int))was;
		copied = true;
	}
	say("hakios: cameracaptured: the source hooks: provider init %d, backings %d, shared provider %d, shared manager %d, "
	    "manager with backings %d, copy sources %d\n", init, getter, shared, manager, with_backings, copied);
}

/*
 * The model-specific camera plists. CMCapture makes the source info dictionaries from
 * AVCaptureSession.plist of the phone's model (FigCaptureGetModelSpecificName, then NSBundle's
 * URLForResource:withExtension: and flatPlistWithContentsOfURL:): the image has
 * iOS/AVCaptureSession.plist (no AVCaptureDevices) and N104/AVCaptureSession.plist (with them), and
 * no directory for this phone. Our copy in the small image is given instead, and every lookup said.
 */
#define CAMERA_PLIST_DIR        "/hakios/fw/camera"

static CFURLRef
camera_plist_url_named(const char *name)
{
	char path[128];
	CFStringRef file;
	CFURLRef url;

	if (name == NULL || (strcmp(name, "AVCaptureSession") != 0 && strcmp(name, "CameraSetup") != 0)) {
		return NULL;
	}
	snprintf(path, sizeof(path), "%s/%s.plist", CAMERA_PLIST_DIR, name);
	file = CFStringCreateWithCString(NULL, path, kCFStringEncodingUTF8);
	url = file != NULL ? CFURLCreateWithFileSystemPath(NULL, file, kCFURLPOSIXPathStyle, false) : NULL;
	if (file != NULL) {
		CFRelease(file);
	}
	say("hakios: cameracaptured: the camera plist given from %s\n", path);
	return url;
}

static CFURLRef
camera_plist_url(CFStringRef name, CFStringRef type)
{
	char n[64] = "", t[32] = "";

	if (name != NULL) {
		CFStringGetCString(name, n, sizeof(n), kCFStringEncodingUTF8);
	}
	if (type != NULL) {
		CFStringGetCString(type, t, sizeof(t), kCFStringEncodingUTF8);
	}
	return strcmp(t, "plist") == 0 ? camera_plist_url_named(n) : NULL;
}

/* for a URL that is read: ours when it names one of the camera plists */
static CFURLRef
camera_plist_url_of(id url)
{
	id path = url != NULL ? ((id (*)(id, SEL))objc_msgSend)(url, sel_registerName("path")) : NULL;
	const char *text = path != NULL ? ((const char *(*)(id, SEL))objc_msgSend)(path, sel_registerName("UTF8String")) : NULL;
	char name[64] = "";
	const char *base;

	if (text == NULL) {
		return NULL;
	}
	base = strrchr(text, '/');
	base = base != NULL ? base + 1 : text;
	strncpy(name, base, sizeof(name) - 1);
	char *dot = strrchr(name, '.');

	if (dot != NULL) {
		*dot = 0;
	}
	return camera_plist_url_named(name);
}

/*
 * The model-specific camera directory. CMCapture asks NSBundle for its resources and then appends
 * <model>/AVCaptureSession.plist; the image has no directory for this phone, so CMCapture's bundle
 * is given a resource path of ours instead (/private/var/tmp/hakios-camera), with every likely
 * model's directory in it, the plists in each linked to the small image's (/hakios/fw/camera).
 */
static const char *
string_text(id object)
{
    const char *text = object != NULL ? ((const char *(*)(id, SEL))objc_msgSend)(object, sel_registerName("UTF8String")) : NULL;

    return text != NULL ? text : "";
}

static id (*original_bundle_with_identifier)(id, SEL, id);

static void
camera_directory(const char *model)
{
    static const char *const plists[] = { "AVCaptureSession.plist", "CameraSetup.plist" };
    char dir[160];

    snprintf(dir, sizeof(dir), "/private/var/tmp/hakios-camera/%s", model);
    mkdir(dir, 0755);
    for (unsigned i = 0; i < sizeof(plists) / sizeof(plists[0]); i++) {
        char file[192], from[192];

        snprintf(file, sizeof(file), "%s/%s", dir, plists[i]);
        snprintf(from, sizeof(from), "/hakios/fw/camera/%s", plists[i]);
        if (symlink(from, file) != 0 && errno != EEXIST) {
            say("hakios: cameracaptured: no link %s to %s (%s)\n", file, from, strerror(errno));
        }
    }
}

static id
bundle_with_identifier(id self, SEL selector, id identifier)
{
    static const char *const models[] = { "N104", "D22", "D52p", "D53g", "D53p", "D54p", "D63", "D64", "D73", "D74", "D79", "D93", "D94" };
    static __thread bool inside;
    char hardware[64] = "";
    size_t size = sizeof(hardware) - 1;
    const char *text = string_text(identifier);
    id bundle = original_bundle_with_identifier(self, selector, identifier), ours;

    if (inside || strcmp(text, "com.apple.CMCapture") != 0) {
        return bundle;
    }
    inside = true;
    mkdir("/private/var/tmp/hakios-camera", 0755);
    if (sysctlbyname("hw.model", hardware, &size, NULL, 0) == 0) {
        char *ap = strstr(hardware, "AP");

        if (ap != NULL) {
            *ap = 0;
        }
    } else {
        hardware[0] = 0;
    }
    if (hardware[0] != 0) {
        camera_directory(hardware);
    }
    for (unsigned i = 0; i < sizeof(models) / sizeof(models[0]); i++) {
        camera_directory(models[i]);
    }
    ours = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSBundle"), sel_registerName("bundleWithPath:"),
        (id)CFSTR("/private/var/tmp/hakios-camera"));
    if (ours == NULL) {
        say("hakios: cameracaptured: no bundle at /private/var/tmp/hakios-camera: CMCapture keeps its own\n");
    } else {
        say("hakios: cameracaptured: CMCapture's bundle given as /private/var/tmp/hakios-camera (hw.model %s)\n",
            hardware[0] != 0 ? hardware : "?");
        bundle = ours;
    }
    inside = false;
    return bundle;
}

typedef id (*bundle_url2_fn)(id, SEL, id, id);
typedef id (*bundle_url3_fn)(id, SEL, id, id, id);
typedef id (*url_read_fn)(id, SEL, id);
static bundle_url2_fn original_bundle_url2;
static bundle_url3_fn original_bundle_url3;
static url_read_fn original_flat_plist, original_dictionary_url;

static id
bundle_url2(id self, SEL selector, id name, id type)
{
	CFURLRef mine = camera_plist_url((CFStringRef)name, (CFStringRef)type);

	return mine != NULL ? (id)mine : original_bundle_url2(self, selector, name, type);
}

static id
bundle_url3(id self, SEL selector, id name, id type, id subdir)
{
	CFURLRef mine = camera_plist_url((CFStringRef)name, (CFStringRef)type);

	return mine != NULL ? (id)mine : original_bundle_url3(self, selector, name, type, subdir);
}

static id
flat_plist(id self, SEL selector, id url)
{
	CFURLRef mine = camera_plist_url_of(url);

	return original_flat_plist(self, selector, mine != NULL ? (id)mine : url);
}

static id
dictionary_url(id self, SEL selector, id url)
{
	CFURLRef mine = camera_plist_url_of(url);

	return original_dictionary_url(self, selector, mine != NULL ? (id)mine : url);
}

/*
 * The preview sink pipeline's video thumbnail output: nil where the graph
 * builds a thumbnail pipeline from it, which then asserts "Output can't be
 * nil". Said, with the other outputs the pipeline has, to see what is there.
 */
static id (*original_thumbnail_output)(id, SEL);

/*
 * What the preview init was given, kept for the thumbnail output: the still image outputs
 * by port type and the port the video thumbnail connection is for. The graph zeroed the
 * stills, so the init's loop that maps them to the thumbnail output found nothing and the
 * output stayed nil; if the stills have the thumbnail's port, that output is given here.
 * Without it, the preview output, so the thumbnail pipeline's graph gets an output at all.
 */
static id saved_stills;
static id saved_thumbnail_port;
static id saved_preview_output;

static id
thumbnail_output(id self, SEL selector)
{
	id output = original_thumbnail_output(self, selector);
	static const char *const others[] = { "videoOutput", "previewOutput", "stillImageOutput", "metadataOutput" };

	say("hakios: cameracaptured: preview pipeline videoThumbnailSinkOutput %s %s\n", output != NULL ? "set" : "nil",
	    object_text(output));
	if (output == NULL) {
		id candidate = NULL;

		if (saved_stills != NULL && saved_thumbnail_port != NULL &&
		    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(saved_stills, sel_registerName("respondsToSelector:"),
		    sel_registerName("objectForKey:"))) {
			candidate = ((id (*)(id, SEL, id))objc_msgSend)(saved_stills, sel_registerName("objectForKey:"),
			    saved_thumbnail_port);
			say("hakios: cameracaptured:   the stills' output for port %s: %s\n", object_text(saved_thumbnail_port),
			    candidate != NULL ? object_text(candidate) : "nil");
		}
		if (candidate == NULL) {
			candidate = saved_preview_output;
			say("hakios: cameracaptured:   the preview output %s given instead\n", candidate != NULL ? "is" : "is nil too");
		}
		if (candidate != NULL) {
			output = candidate;
		}
		for (unsigned i = 0; i < sizeof(others) / sizeof(others[0]); i++) {
			SEL other = sel_registerName(others[i]);

			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(self, sel_registerName("respondsToSelector:"), other)) {
				id value = ((id (*)(id, SEL))objc_msgSend)(self, other);

				say("hakios: cameracaptured:   %s %s\n", others[i], value != NULL ? "set" : "nil");
			}
		}
	}
	return output;
}

/*
 * The preview sink pipeline's init, with every source output it is given:
 * initWithConfiguration:sourcePreviewOutput:sourceSensorRawPreviewOutput:sourceHueMapPreviewOutput:
 * imageQueueSinkNode:graph:name:inferenceScheduler:captureDevice:previewTapDelegate:zoomPIPOverlayDelegate:
 * personalPhotographerCaptureDelegate:sourceStillImageOutputsByPortType: -- logged before it runs, so the
 * output the video thumbnail is made from is seen (it is nil now and the thumbnail pipeline asserts).
 */
typedef id (*preview_init_fn)(id, SEL, id, id, id, id, id, id, id, id, id, id, id, id, id);
static preview_init_fn original_preview_init;

static id
preview_init(id self, SEL selector, id configuration, id preview, id raw_preview, id hue_preview, id image_queue, id graph,
    id name, id scheduler, id device, id tap, id zoom, id personal, id stills)
{
    static const char *const connections[] = {
        "_videoPreviewSinkConnectionConfiguration", "_secondaryVideoPreviewSinkConnectionConfigurations",
        "_videoThumbnailConnectionConfiguration", "_depthDataConnectionConfiguration",
        "_previewTimeMachineConnectionConfiguration", "_sceneClassifierConnectionConfiguration",
        "_sensitiveContentAnalyzerConnectionConfiguration", "_metadataObjectConnectionConfiguration",
        "_stillImageConnectionConfiguration", "_previewSmartStyleCoefficientsTimeMachineConnectionConfiguration",
    };

    say("hakios: cameracaptured: preview init: source preview %s, raw preview %s, hue map %s, still image outputs %s\n",
        object_text(preview), object_text(raw_preview), object_text(hue_preview), object_text(stills));
    saved_preview_output = preview;
    if (saved_stills != stills) {
        if (saved_stills != NULL) {
            CFRelease(saved_stills);
        }
        saved_stills = stills != NULL ? (id)CFRetain(stills) : NULL;
    }
    if (configuration != NULL) {
        for (unsigned i = 0; i < sizeof(connections) / sizeof(connections[0]); i++) {
            Ivar ivar = class_getInstanceVariable(object_getClass(configuration), connections[i]);
            id connection = ivar != NULL ? object_getIvar(configuration, ivar) : NULL;
            id port = connection != NULL ? attribute_of(connection, "portType") : NULL;

            say("hakios: cameracaptured:   configuration %s: %s port %s\n", connections[i],
                connection != NULL ? object_getClassName(connection) : "nil", object_text(port));
            if (strcmp(connections[i], "_videoThumbnailConnectionConfiguration") == 0) {
                saved_thumbnail_port = port;
            }
        }
    }
    if (stills != NULL) {
        say("hakios: cameracaptured:   stills %s\n", object_text(stills));
        if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(stills, sel_registerName("respondsToSelector:"), sel_registerName("allKeys"))) {
            id keys = ((id (*)(id, SEL))objc_msgSend)(stills, sel_registerName("allKeys"));
            long count = ((long (*)(id, SEL))objc_msgSend)(keys, sel_registerName("count"));

            for (long k = 0; k < count && k < 12; k++) {
                id key = ((id (*)(id, SEL, long))objc_msgSend)(keys, sel_registerName("objectAtIndex:"), k);

                say("hakios: cameracaptured:     stills key %s\n", object_text(key));
            }
        }
    }
    /*
     * The still image outputs came as nil (the graph zeroes them), and the
     * thumbnail pipeline then asserts on the nil output it makes from them.
     * Given the preview output under the back camera's port instead: if the
     * init maps it to the video thumbnail output, that output is no longer
     * nil. An experiment: the log says what it is given.
     */
    CFDictionaryRef made = NULL;

    if (stills == NULL && preview != NULL) {
        const void *keys[] = { CFSTR("PortTypeBack") };
        const void *values[] = { preview };

        made = CFDictionaryCreate(NULL, keys, values, 1, &kCFTypeDictionaryKeyCallBacks,
            &kCFTypeDictionaryValueCallBacks);
        stills = (id)made;
        say("hakios: cameracaptured: still image outputs were nil: { PortTypeBack: preview } given instead\n");
    }
    id result = original_preview_init(self, selector, configuration, preview, raw_preview, hue_preview, image_queue, graph, name,
        scheduler, device, tap, zoom, personal, stills);

    if (made != NULL) {
        CFRelease(made);
    }
    return result;
}

/*
 * The graph's connect: the output and the input it is given, and where it was called from
 * when either is nil -- BWGraph throws NSInvalidArgumentException "Output can't be nil" (or
 * the input's) from here, and the caller is what names the output that is missing.
 */
/*
 * The AVFoundation session's start, stop and configuration, said: whether Camera
 * asks for a running session at all, and where it stops. Forwarded untouched.
 */
typedef void (*session_fn)(id, SEL);
static session_fn original_start_running, original_stop_running, original_begin_configuration, original_commit_configuration;

static void
start_running(id self, SEL selector)
{
	say("hakios: cameracaptured: the session -startRunning\n");
	original_start_running(self, selector);
}

static void
stop_running(id self, SEL selector)
{
	say("hakios: cameracaptured: the session -stopRunning\n");
	original_stop_running(self, selector);
}

static void
begin_configuration(id self, SEL selector)
{
	say("hakios: cameracaptured: the session -beginConfiguration\n");
	original_begin_configuration(self, selector);
}

static void
commit_configuration(id self, SEL selector)
{
	say("hakios: cameracaptured: the session -commitConfiguration\n");
	original_commit_configuration(self, selector);
}

/* the daemon's own session object, if AVCaptureSession is only the application's */
static session_fn original_fcs_start;

static void
fcs_start(id self, SEL selector)
{
	say("hakios: cameracaptured: FigCaptureSession -startRunning\n");
	original_fcs_start(self, selector);
}

/*
 * The session state manager's runtime error, said as it is given: the interruption error and the runtime error
 * are the codes the configuration's commit ended with, and the one the application is told (-16401 there).
 */
/*
 * The state manager's own methods (their names are listed by state_manager_probe): the interruption
 * error and the runtime error of a session that stops, and the one a graph that fails to start has.
 */
typedef void (*two_errors_fn)(id, SEL, int, int);
static two_errors_fn original_will_stop, original_did_stop, original_running_status;

static void
session_will_stop(id self, SEL selector, int interruption, int runtime)
{
	say("hakios: cameracaptured: the session will stop: interruption error %d, runtime error %d\n", interruption, runtime);
	original_will_stop(self, selector, interruption, runtime);
}

static void
session_did_stop(id self, SEL selector, int interruption, int runtime)
{
	say("hakios: cameracaptured: the session did stop running: interruption error %d, runtime error %d\n", interruption, runtime);
	original_did_stop(self, selector, interruption, runtime);
}

static void
session_running_status(id self, SEL selector, int status, int error)
{
	say("hakios: cameracaptured: the session running status %d, error %d\n", status, error);
	original_running_status(self, selector, status, error);
}

/* is the image queue sink node made at all: an alloc override is added to its metaclass */
static id (*original_alloc)(id, SEL);

static id
alloc_instead(id self, SEL selector)
{
	say("hakios: cameracaptured: %s alloc\n", class_getName((Class)self));
	return original_alloc(self, selector);
}

/* the preview sink pipeline's init: the image queue sink node it is given (nil is the question) */
typedef id (*preview_full_fn)(id, SEL, id, id, id, id, id, id, id, id, id, id, id, id, id);
static preview_full_fn original_preview_full;
static const char *preview_full_encoding;

static id
preview_full(id self, SEL sel, id configuration, id source_preview, id sensor_raw, id hue_map, id image_queue_sink,
    id graph, id name, id scheduler, id device, id tap, id zoom, id personal, id stills)
{
	/* who calls it, once or twice: the addresses without the cache's slide (to be matched on the host) */
	{
		static unsigned told;

		if (told++ < 2) {
			void *frames[24];
			int count = backtrace(frames, 24);
			uintptr_t slide = cache_slide();

			say("hakios: cameracaptured: the preview pipeline init's backtrace (%d frame(s), slide %#lx):\n", count,
			    (unsigned long)slide);
			for (int i = 0; i < count; i++) {
				say("hakios: cameracaptured:   #%d %#lx\n", i,
				    (unsigned long)((((uintptr_t)frames[i]) & 0x0000ffffffffffffULL) - slide));
			}
		}
	}
	/*
	 * The preview connection's output geometry: the movie pipeline's 1440x1080 came into
	 * the resolution because the preview connection said nothing (Scion's note). The
	 * source preview output's own format is written into it where it is 0.
	 */
	{
		id connection = attribute_of(configuration, "videoPreviewSinkConnectionConfiguration");

		if (connection == NULL) {
			for (Class c = object_getClass(configuration); c != Nil; c = class_getSuperclass(c)) {
				Ivar ivar = class_getInstanceVariable(c, "_videoPreviewSinkConnectionConfiguration");

				if (ivar != NULL) {
					connection = object_getIvar(configuration, ivar);
					break;
				}
			}
		}
		if (connection != NULL) {
			id source_format = attribute_of(source_preview, "format");
			long width = 0, height = 0;
			unsigned pixel = 0;
			long was_width = 0, was_height = 0;
			unsigned was_pixel = 0;
			SEL width_sel = sel_registerName("outputWidth"), height_sel = sel_registerName("outputHeight");
			SEL pixel_sel = sel_registerName("outputFormat");

			if (source_format != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(source_format,
			    sel_registerName("respondsToSelector:"), sel_registerName("width"))) {
				width = (long)((long (*)(id, SEL))objc_msgSend)(source_format, sel_registerName("width"));
				height = (long)((long (*)(id, SEL))objc_msgSend)(source_format, sel_registerName("height"));
				pixel = (unsigned)((unsigned (*)(id, SEL))objc_msgSend)(source_format, sel_registerName("pixelFormat"));
			}
			was_width = (long)((long (*)(id, SEL))objc_msgSend)(connection, width_sel);
			was_height = (long)((long (*)(id, SEL))objc_msgSend)(connection, height_sel);
			was_pixel = (unsigned)((unsigned (*)(id, SEL))objc_msgSend)(connection, pixel_sel);
			say("hakios: cameracaptured: the preview connection: output %ldx%ld %s; the source preview's format %s\n",
			    was_width, was_height, fourcc(was_pixel), object_text(source_format));
			if (source_format != NULL && (was_width == 0 || was_height == 0 || was_pixel == 0)) {
				((void (*)(id, SEL, long))objc_msgSend)(connection, sel_registerName("setOutputWidth:"), width);
				((void (*)(id, SEL, long))objc_msgSend)(connection, sel_registerName("setOutputHeight:"), height);
				((void (*)(id, SEL, unsigned))objc_msgSend)(connection, sel_registerName("setOutputFormat:"), pixel);
				say("hakios: cameracaptured:   set to %ldx%ld %s\n", (long)((long (*)(id, SEL))objc_msgSend)(connection, width_sel),
				    (long)((long (*)(id, SEL))objc_msgSend)(connection, height_sel),
				    fourcc((unsigned)((unsigned (*)(id, SEL))objc_msgSend)(connection, pixel_sel)));
			}
		} else {
			say("hakios: cameracaptured: no video preview connection configuration in %s\n", object_text(configuration));
		}
	}
	if (image_queue_sink == nil) {
		/*
		 * None is given (v76: the fifth object is nil, from one field of the session object).
		 * The configuration is said whole, and one is made here: the sink ID from it or from
		 * the preview pipeline's own init, the audit token from it (or zeroes), the rest off.
		 */
		Class cls = objc_getClass("BWImageQueueSinkNode");
		id sink_id = NULL;
		void *token = NULL;
		static unsigned char zero_token[32];

		say_ivars(configuration, "the configuration");
		/* (the ivars themselves: no getter answers for either) */
		for (Class c = object_getClass(configuration); c != Nil; c = class_getSuperclass(c)) {
			Ivar ivar = class_getInstanceVariable(c, "_sinkID");

			if (ivar != NULL && sink_id == NULL) {
				sink_id = object_getIvar(configuration, ivar);
			}
			ivar = class_getInstanceVariable(c, "_clientAuditToken");
			if (ivar != NULL && token == NULL) {
				token = (void *)((uint8_t *)configuration + ivar_getOffset(ivar));
			}
		}
		if (sink_id == NULL) {
			sink_id = preview_sink_id;
		}
		if (token == NULL) {
			token = zero_token;
		}
		say("hakios: cameracaptured: sink ID %s, audit token %p\n", object_text(sink_id), token);
		if (token != NULL) {
			const unsigned *words = (const unsigned *)token;

			say("hakios: cameracaptured:   audit token %08x %08x %08x %08x %08x %08x %08x %08x\n",
			    words[0], words[1], words[2], words[3], words[4], words[5], words[6], words[7]);
		}
		say("hakios: cameracaptured: node class %s\n", cls != NULL ? class_getName(cls) : "none");
		if (cls != NULL && sink_id != NULL) {
			id node = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc"));

			node = node != NULL ? ((id (*)(id, SEL, BOOL, BOOL, void *, id, BOOL, BOOL))objc_msgSend)(node,
			    sel_registerName("initWithHFRSupport:ispJitterCompensationEnabled:clientAuditToken:sinkID:"
			    "frameRateEnforcementEnabled:sharesBuffersWithPrimaryImageQueue:"), NO, NO, token, sink_id, NO, NO) : NULL;
			say("hakios: cameracaptured: made image queue sink node %s\n", object_text(node));
			if (device != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(node, sel_registerName("respondsToSelector:"),
			    sel_registerName("setCaptureDevice:")) && raw_pointer(node, "_captureDevice") == NULL) {
				((void (*)(id, SEL, id))objc_msgSend)(node, sel_registerName("setCaptureDevice:"), device);
				say("hakios: cameracaptured:   its capture device set: %s\n", object_text(device));
			}
			say_ivars(node, "the image queue sink node");
			if (node != NULL) {
				image_queue_sink = node;
			}
		}
	}
	say("hakios: cameracaptured: preview pipeline init, %s: %s [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s] [%s]\n",
	    preview_full_encoding != NULL ? preview_full_encoding : "(no encoding)",
	    object_getClassName(configuration), object_getClassName(source_preview), object_getClassName(sensor_raw),
	    object_getClassName(hue_map), object_getClassName(image_queue_sink), object_getClassName(graph),
	    object_getClassName(name), object_getClassName(scheduler), object_getClassName(device),
	    object_getClassName(tap), object_getClassName(zoom), object_getClassName(personal),
	    object_getClassName(stills));
	id made = original_preview_full(self, sel, configuration, source_preview, sensor_raw, hue_map, image_queue_sink,
	    graph, name, scheduler, device, tap, zoom, personal, stills);

	if (wired_capture_session == NULL) {
		id candidates[] = { tap, zoom, personal };

		for (unsigned i = 0; i < sizeof(candidates) / sizeof(candidates[0]) && wired_capture_session == NULL; i++) {
			if (candidates[i] == nil) {
				continue;
			}
			for (Class c = object_getClass(candidates[i]); c != Nil; c = class_getSuperclass(c)) {
				Ivar ivar = class_getInstanceVariable(c, "_captureSession");

				if (ivar != NULL) {
					wired_capture_session = object_getIvar(candidates[i], ivar);
					break;
				}
			}
		}
		say("hakios: cameracaptured: the capture session under the arguments: %s\n", object_text(wired_capture_session));
	}
	say("hakios: cameracaptured:   made %s, its image queue sink node %s\n", object_text(made),
	    object_text(attribute_of(made, "imageQueueSinkNode")));
	wire_preview_sink_now(self, graph, source_preview, image_queue_sink, configuration);
	return made;
}

/* the pipeline init chain the thumbnail pipeline is made by: which of them comes back nil */
typedef id (*pipeline_init_fn)(id, SEL, id, id, id);
typedef id (*pipeline_init2_fn)(id, SEL, id, id);
static pipeline_init_fn original_sink_pipeline_init;
static pipeline_init2_fn original_base_pipeline_init;

static id
sink_pipeline_init(id self, SEL selector, id graph, id name, id sink)
{
	id made = original_sink_pipeline_init(self, selector, graph, name, sink);

	if (is_class_named(self, "FigCaptureSessionPreviewSinkPipeline")) {
		preview_sink_id = sink;
	}

	say("hakios: cameracaptured: -[FigCaptureSinkPipeline initWithGraph:%s name:%s sinkID:%s] = %s\n", object_text(graph),
	    object_text(name), object_text(sink), object_text(made));
	return made;
}

static id
base_pipeline_init(id self, SEL selector, id graph, id name)
{
	id made = original_base_pipeline_init(self, selector, graph, name);

	say("hakios: cameracaptured: -[FigCapturePipeline initWithGraph:%s name:%s] = %s\n", object_text(graph),
	    object_text(name), object_text(made));
	return made;
}

/* (the methods whose class was not there at the first look: tried again as the camera's graph is built) */
static void late_hooks(void);

/* every node the graph is given: the preview sink node is one of them, or it is not */
typedef BOOL (*add_node_fn)(id, SEL, id, id *);
static add_node_fn original_add_node;

static BOOL
add_node(id self, SEL selector, id node, id *error)
{
	late_hooks();
	BOOL added = original_add_node(self, selector, node, error);
	static unsigned told;

	if (told++ < 200) {
		say("hakios: cameracaptured: graph addNode %s: %d%s%s\n", object_getClassName(node), (int)added,
		    error != NULL && *error != NULL ? " error " : "",
		    error != NULL && *error != NULL ? error_text(*error) : "");
	}
	return added;
}

/* the preview sink pipeline's state: whether it is enabled, running and told of its queue */
static void (*original_set_preview_sink_enabled)(id, SEL, BOOL);
static void (*original_set_preview_running)(id, SEL, BOOL);
static void (*original_set_image_queue_sent)(id, SEL, BOOL);
static void (*original_set_upstream)(id, SEL, id);

static BOOL
state_getter(id self, const char *name)
{
	SEL sel;

	if (self == NULL) {
		return NO;
	}
	sel = sel_registerName(name);
	return ((BOOL (*)(id, SEL, SEL))objc_msgSend)(self, sel_registerName("respondsToSelector:"), sel) ?
	    ((BOOL (*)(id, SEL))objc_msgSend)(self, sel) : NO;
}

static void
set_preview_sink_enabled(id self, SEL sel, BOOL value)
{
	static bool told;

	say("hakios: cameracaptured: preview sink enabled set %d\n", (int)value);
	if (!told) {
		told = true;
		say_class_methods(object_getClass(self), "the preview sink pipeline:");
		say_ivars(self, "its");
	}
	original_set_preview_sink_enabled(self, sel, value);
	say("hakios: cameracaptured:   now enabled %d, running %d, notified %d\n", (int)state_getter(self, "previewSinkEnabled"),
	    (int)state_getter(self, "previewRunning"), (int)state_getter(self, "imageQueueUpdatedNotificationSent"));
}

static void
set_preview_running(id self, SEL sel, BOOL value)
{
	say("hakios: cameracaptured: preview running set %d\n", (int)value);
	original_set_preview_running(self, sel, value);
}

static void
set_image_queue_sent(id self, SEL sel, BOOL value)
{
	say("hakios: cameracaptured: image queue notification sent set %d\n", (int)value);
	original_set_image_queue_sent(self, sel, value);
}

/* every node of the graph and what feeds each of its inputs */
static void
dump_graph(id graph)
{
	id nodes = attribute_of(graph, "nodes");

	if (nodes == NULL) {
		Ivar ivar = class_getInstanceVariable(object_getClass(graph), "_nodes");

		nodes = ivar != NULL ? object_getIvar(graph, ivar) : NULL;
	}
	long count = nodes != NULL ? ((long (*)(id, SEL))objc_msgSend)(nodes, sel_registerName("count")) : -1;

	say("hakios: cameracaptured: the graph %s has %ld node(s):\n", object_text(graph), count);
	for (long i = 0; i < count && i < 40; i++) {
		id node = ((id (*)(id, SEL, long))objc_msgSend)(nodes, sel_registerName("objectAtIndex:"), i);
		id inputs = attribute_of(node, "inputs");
		long n = inputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(inputs, sel_registerName("count")) : 0;

		say("hakios: cameracaptured:   %s %s, %ld input(s)\n", object_getClassName(node),
		    object_text(attribute_of(node, "name")), n);
		for (long j = 0; j < n && j < 6; j++) {
			id in = ((id (*)(id, SEL, long))objc_msgSend)(inputs, sel_registerName("objectAtIndex:"), j);
			id connection = attribute_of(in, "connection");
			id upstream = connection != NULL ? attribute_of(connection, "output") : NULL;
			id upstream_node = upstream != NULL ? attribute_of(upstream, "node") : NULL;

			say("hakios: cameracaptured:     input %ld %s: connection %s, from %s %s\n", j,
			    object_text(in), object_text(connection),
			    upstream_node != NULL ? object_getClassName(upstream_node) : "-",
			    upstream != NULL ? object_text(attribute_of(upstream, "name")) : "-");
		}
	}
}

/* the methods of an object's class whose names say something of interest */
static void
say_methods(id object)
{
	Class cls = object != NULL ? object_getClass(object) : Nil;
	unsigned count = 0;
	Method *methods;

	if (cls == Nil) {
		return;
	}
	methods = class_copyMethodList(cls, &count);
	say("hakios: cameracaptured: %s, %u method(s); the ones of a queue, a sink, a node, a graph or a start:\n",
	    class_getName(cls), count);
	for (unsigned i = 0; i < count; i++) {
		const char *name = sel_getName(method_getName(methods[i]));

		if (strstr(name, "ueue") != NULL || strstr(name, "ink") != NULL || strstr(name, "ode") != NULL ||
		    strstr(name, "raph") != NULL || strstr(name, "tart") != NULL || strstr(name, "prev") != NULL ||
		    strstr(name, "Prev") != NULL) {
			say("hakios: cameracaptured:   -%s type %s\n", name, method_getTypeEncoding(methods[i]));
		}
	}
	free(methods);
}

/* every method of a class and its superclasses, and the ivars of an object with their values */
static void
say_class_methods(Class cls, const char *label)
{
	for (Class c = cls; c != Nil; c = class_getSuperclass(c)) {
		unsigned count = 0;
		Method *methods = class_copyMethodList(c, &count);

		say("hakios: cameracaptured: %s %s, %u method(s):\n", label, class_getName(c), count);
		for (unsigned i = 0; i < count; i++) {
			say("hakios: cameracaptured:   -%s type %s\n", sel_getName(method_getName(methods[i])),
			    method_getTypeEncoding(methods[i]));
		}
		free(methods);
	}
}

static void
say_ivars(id object, const char *label)
{
	for (Class c = object_getClass(object); c != Nil && c != class_getSuperclass(objc_getClass("NSObject"));
	    c = class_getSuperclass(c)) {
		unsigned count = 0;
		Ivar *ivars = class_copyIvarList(c, &count);

		say("hakios: cameracaptured: %s %s, %u ivar(s):\n", label, class_getName(c), count);
		for (unsigned i = 0; i < count; i++) {
			const char *name = ivar_getName(ivars[i]);
			const char *type = ivar_getTypeEncoding(ivars[i]);
			ptrdiff_t offset = ivar_getOffset(ivars[i]);

			if (type[0] == '@') {
				say("hakios: cameracaptured:   %s %s: %s\n", name, type, object_text(object_getIvar(object, ivars[i])));
			} else if (type[0] == 'i' || type[0] == 'I') {
				say("hakios: cameracaptured:   %s %s: %d\n", name, type,
				    (int)*(int *)((char *)object + offset));
			} else if (type[0] == 'B' || type[0] == 'c') {
				say("hakios: cameracaptured:   %s %s: %d\n", name, type,
				    (int)*(char *)((char *)object + offset));
			} else if (type[0] == 'q' || type[0] == 'Q') {
				say("hakios: cameracaptured:   %s %s: %lld\n", name, type,
				    (long long)*(long long *)((char *)object + offset));
			} else {
				say("hakios: cameracaptured:   %s %s: (not read)\n", name, type);
			}
		}
		free(ivars);
	}
}

static void (*original_set_consumer)(id, SEL, id);

static void
set_consumer(id self, SEL sel, id consumer)
{
	static unsigned told;

	if (told++ < 60) {
		say("hakios: cameracaptured: output %s %s gets consumer %s %s\n", object_getClassName(self),
		    object_text(attribute_of(self, "name")), consumer != NULL ? object_getClassName(consumer) : "nil",
		    object_text(consumer));
	}
	original_set_consumer(self, sel, consumer);
}

static void
set_upstream(id self, SEL sel, id output)
{
	static unsigned told;

	say("hakios: cameracaptured: preview pipeline upstream output %s\n", object_text(output));
	if (told++ < 2) {
		say_methods(self);
		dump_graph(attribute_of(self, "graph"));
	}
	original_set_upstream(self, sel, output);
}

/*
 * The classes that have these selectors of their own, in one walk of the runtime class list: the
 * methods wanted may be in an image loaded after this library's first look (CMCaptureCore and others).
 * found[i] is the class of names[i] (Nil when nothing has it); the number found is returned.
 */
static unsigned
classes_with_selectors(const char *const *names, Class *found, unsigned count)
{
	int total = objc_getClassList(NULL, 0);
	unsigned got = 0;
	bool *seen = calloc(count, sizeof(bool));

	if (total <= 0 || seen == NULL) {
		free(seen);
		return 0;
	}
	Class *classes = malloc(sizeof(Class) * (unsigned)total);

	if (classes != NULL) {
		total = objc_getClassList(classes, total);
		for (int i = 0; i < total && got < count; i++) {
			unsigned methods_count = 0;
			Method *methods = class_copyMethodList(classes[i], &methods_count);

			for (unsigned j = 0; j < methods_count; j++) {
				const char *name = sel_getName(method_getName(methods[j]));

				for (unsigned k = 0; k < count; k++) {
					if (!seen[k] && strcmp(name, names[k]) == 0) {
						found[k] = classes[i];
						seen[k] = true;
						got++;
					}
				}
			}
			free(methods);
		}
		free(classes);
	}
	free(seen);
	return got;
}

/* the still image request's steps: where it stops is the question (the sink is given nothing) */
struct still_step { const char *name; IMP original; };
static struct still_step still_steps[8];
static unsigned still_step_count;

static void
still_step_hook(id self, SEL sel, id argument)
{
	const char *name = sel_getName(sel);

	say("hakios: cameracaptured: still image: -%s(%s)\n", name, object_text(argument));
	for (unsigned i = 0; i < still_step_count; i++) {
		if (strcmp(still_steps[i].name, name) == 0) {
			/* (one argument, given back: the original's x2 must not be what say() left there) */
			((void (*)(id, SEL, id))still_steps[i].original)(self, sel, argument);
			return;
		}
	}
}

/* the same for the request's methods that return a status */
struct int_step { const char *name; IMP original; };
static struct int_step int_steps[8];
static unsigned int_step_count;

static int
int_step_hook(id self, SEL sel, id arg)
{
	const char *name = sel_getName(sel);
	int made = 0;

	for (unsigned i = 0; i < int_step_count; i++) {
		if (strcmp(int_steps[i].name, name) == 0) {
			made = ((int (*)(id, SEL, id))int_steps[i].original)(self, sel, arg);
			break;
		}
	}
	say("hakios: cameracaptured: still image: -%s(%s) -> %d\n", name, object_text(arg), made);
	return made;
}

/* the device's prepare (the block it is given), and the capture that starts */
typedef void (*prepare_still_fn)(id, SEL, id, id);
static prepare_still_fn original_prepare_still;
static void
prepare_still_hook(id self, SEL sel, id settings, id handler)
{
	say("hakios: cameracaptured: still image: -prepareToCaptureStillImageNowWithSettings: (settings %s, handler %s)\n",
	    object_text(settings), object_text(handler));
	original_prepare_still(self, sel, settings, handler);
}

typedef int (*capture3_fn)(id, SEL, id, id, id);
static capture3_fn original_capture3;
static int
capture3_hook(id self, SEL sel, id settings, id capture_settings, id bundle)
{
	int made = original_capture3(self, sel, settings, capture_settings, bundle);

	say("hakios: cameracaptured: still image: -captureStillImageNowWithSettings:captureSettings:assetBundle: -> %d (settings %s)\n",
	    made, object_text(settings));
	return made;
}

/* the operation a graph waited too long for: it traps with this, and the names are in its arguments */
typedef void (*timeout_fn)(id, SEL, id, id, id);
static timeout_fn original_timeout;

static void
graph_timeout(id self, SEL selector, id description, id brief_reason, id offending_nodes)
{
	say("hakios: cameracaptured: the graph timed out: %s, %s, offending %s\n", object_text(description),
	    object_text(brief_reason), object_text(offending_nodes));
	original_timeout(self, selector, description, brief_reason, offending_nodes);
}

typedef BOOL (*graph_failed_fn)(id, SEL, int);
static graph_failed_fn original_graph_failed;

static BOOL
session_graph_failed(id self, SEL selector, int error)
{
	say("hakios: cameracaptured: the session graph failed to start: error %d\n", error);
	return original_graph_failed(self, selector, error);
}

/* the graph's error status: what BWGraph ended a start or a commit with, before the session makes it a code */
typedef void (*status_fn)(id, SEL, int);
static status_fn original_set_error_status;

static void
set_error_status(id self, SEL selector, int status)
{
	static unsigned told;

	if (status != 0 && told < 80) {
		told++;
		say("hakios: cameracaptured: BWGraph error status %d\n", status);
	}
	original_set_error_status(self, selector, status);
}

/* an NSError as a line: its domain, code, description and user info */
static const char *
error_text(id error)
{
	static char buffers[2][600];
	static unsigned n;
	char *buffer = buffers[n++ % 2];
	id domain = nil, description = nil, info = nil;
	long long code = 0;

	if (error == NULL) {
		return "nil";
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(error, sel_registerName("respondsToSelector:"), sel_registerName("domain"))) {
		domain = ((id (*)(id, SEL))objc_msgSend)(error, sel_registerName("domain"));
		code = ((long long (*)(id, SEL))objc_msgSend)(error, sel_registerName("code"));
		description = ((id (*)(id, SEL))objc_msgSend)(error, sel_registerName("localizedDescription"));
		info = ((id (*)(id, SEL))objc_msgSend)(error, sel_registerName("userInfo"));
	}
	snprintf(buffer, sizeof(buffers[0]), "%s %lld (%s) %.400s", object_text(domain), code, object_text(description),
	    object_text(info));
	return buffer;
}

/* the graph's format resolution, the step that ends in the error the session reports */
typedef BOOL (*resolve_formats_fn)(id, SEL, id *);
static resolve_formats_fn original_resolve_formats;

static BOOL
resolve_formats(id self, SEL selector, id *error)
{
	id local = nil;
	BOOL resolved;

	say("hakios: cameracaptured: BWGraph -_resolveFormats:error: begins (the caller's error pointer %s)\n",
	    error != NULL ? "given" : "none");
	resolved = original_resolve_formats(self, selector, &local);
	say("hakios: cameracaptured: BWGraph -_resolveFormats:error: %d, error %s\n", (int)resolved,
	    local != NULL ? error_text(local) : "none");
	if (error != NULL) {
		*error = local;
	}
	return resolved;
}

/* the commit that turns format resolution's failure into the session's error status */
typedef BOOL (*commit_fn)(id, SEL, long long, id *);
static commit_fn original_commit;

static BOOL
graph_commit_configuration(id self, SEL selector, long long configuration, id *error)
{
	BOOL committed;

	try_timeout_hooks(self);
	say("hakios: cameracaptured: BWGraph -commitConfigurationWithID:%lld error:, before\n", configuration);
	committed = original_commit(self, selector, configuration, error);
	say("hakios: cameracaptured: BWGraph -commitConfigurationWithID:%lld error: %d, error %s\n", configuration,
	    (int)committed, error != NULL && *error != NULL ? error_text(*error) : "none");
	return committed;
}

/* a connection's format resolution: which one has none */
/* the one call every media key's resolution ends in: the requirements of both sides, and what comes of them */
typedef id (*resolve_format_fn)(Class, SEL, id, BOOL);
static resolve_format_fn original_format_by_resolving;

/* the output's format, while its connection resolves: for requirements with no dimensions at all */
static id resolving_output_format;

/* the pixel formats a format can be forced with (a lossless or private one upsets CMCapture: "Unknown pixel
 * format (l64r)") */
static bool
safe_pixel_format(unsigned format)
{
	switch (format) {
	case 0x34323066: case 0x34323076:     /* 420f, 420v */
	case 0x78343230: case 0x78663230:     /* x420, xf20 */
	case 0x78343232: case 0x70343232:     /* x422, p422 */
	case 0x42475241:                     /* BGRA */
	case 0x4c303130: case 0x4c303136:     /* L010, L016 */
	case 0x70343230: case 0x70663230:     /* p420, pf20 */
	case 0x79757666: case 0x79757673:     /* yuvf, yuvs */
		return true;
	default:
		return false;
	}
}

/* a class in the object's chain */
static bool
is_class_named(id object, const char *wanted)
{
	for (Class c = object_getClass(object); c != Nil; c = class_getSuperclass(c)) {
		const char *name = class_getName(c);

		if (name != NULL && strcmp(name, wanted) == 0) {
			return true;
		}
	}
	return false;
}
static unsigned resolve_format_told;

static id
format_by_resolving(Class self, SEL selector, id requirements, BOOL print_errors)
{
	id format = original_format_by_resolving(self, selector, requirements, print_errors);

	if (format == NULL) {
		/*
		 * Which of the requirements the others cannot meet: the array is resolved again with
		 * one element's width and height changed to the other's (the element is put back
		 * after). 1654x1240 (the preview) and 1440x1080 (the movie pipeline's plist format)
		 * are the pair v55 found; either way round is tried.
		 */
		static const struct { long from_w, from_h, to_w, to_h; } swaps[] = {
			{ 1440, 1080, 1654, 1240 },
			{ 1654, 1240, 1440, 1080 },
		};
		id resolved = NULL;

		say("hakios: cameracaptured: BWVideoFormat formatByResolvingRequirements: NIL for %s (print errors %d)\n",
		    object_text(requirements), (int)print_errors);
		if (requirements != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(requirements,
		    sel_registerName("respondsToSelector:"), sel_registerName("objectAtIndex:"))) {
			long count = ((long (*)(id, SEL))objc_msgSend)(requirements, sel_registerName("count"));

			for (unsigned k = 0; k < sizeof(swaps) / sizeof(swaps[0]) && resolved == NULL; k++) {
				for (long i = 0; i < count && i < 8; i++) {
					id one = ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), i);
					long width, height;

					if (!((BOOL (*)(id, SEL, SEL))objc_msgSend)(one, sel_registerName("respondsToSelector:"),
					    sel_registerName("setWidth:"))) {
						continue;
					}
					width = (long)((long (*)(id, SEL))objc_msgSend)(one, sel_registerName("width"));
					height = (long)((long (*)(id, SEL))objc_msgSend)(one, sel_registerName("height"));
					if (width != swaps[k].from_w || height != swaps[k].from_h) {
						continue;
					}
					((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setWidth:"), swaps[k].to_w);
					((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setHeight:"), swaps[k].to_h);
					resolved = original_format_by_resolving(self, selector, requirements, NO);
					((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setWidth:"), width);
					((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setHeight:"), height);
					say("hakios: cameracaptured:   requirement %ld at %p resized %ldx%ld -> %ldx%ld: %s\n", i, one,
					    swaps[k].from_w, swaps[k].from_h, swaps[k].to_w, swaps[k].to_h, object_text(resolved));
					break;
				}
			}
		}
		if (resolved == NULL && requirements != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(requirements,
		    sel_registerName("respondsToSelector:"), sel_registerName("objectAtIndex:"))) {
			/*
			 * Every requirement [any] in width and height: there is no dimension for a video format.
			 * The output's own format's dimensions are given to one requirement (the preview's,
			 * 1654x1240, when there are none), and the array resolved again.
			 */
			long count = ((long (*)(id, SEL))objc_msgSend)(requirements, sel_registerName("count"));
			long width = 1654, height = 1240;
			bool all_any = true;

			if (resolving_output_format != NULL) {
				if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(resolving_output_format, sel_registerName("respondsToSelector:"),
				    sel_registerName("width")) && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(resolving_output_format,
				    sel_registerName("respondsToSelector:"), sel_registerName("height"))) {
					width = (long)((long (*)(id, SEL))objc_msgSend)(resolving_output_format, sel_registerName("width"));
					height = (long)((long (*)(id, SEL))objc_msgSend)(resolving_output_format, sel_registerName("height"));
				}
			}
			for (long i = 0; i < count && i < 8; i++) {
				id one = ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), i);

				if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(one, sel_registerName("respondsToSelector:"), sel_registerName("width")) &&
				    (long)((long (*)(id, SEL))objc_msgSend)(one, sel_registerName("width")) != 0) {
					all_any = false;
				}
			}
			/*
			 * A requirement replaced by the output's own format requirements (the whole
			 * object, dimensions and pixel formats), the array resolved, and the old
			 * requirement put back: the array is the caller's, and is left as it was.
			 */
			if (all_any && resolving_output_format != NULL &&
			    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(resolving_output_format, sel_registerName("respondsToSelector:"),
			    sel_registerName("formatRequirements")) &&
			    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(requirements, sel_registerName("respondsToSelector:"),
			    sel_registerName("replaceObjectAtIndex:withObject:"))) {
				id replacement = attribute_of(resolving_output_format, "formatRequirements");
				id old_requirement = ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), 0);

				if (replacement != NULL && old_requirement != NULL) {
					((id (*)(id, SEL))objc_msgSend)(old_requirement, sel_registerName("retain"));
					((void (*)(id, SEL, long, id))objc_msgSend)(requirements,
					    sel_registerName("replaceObjectAtIndex:withObject:"), 0, replacement);
					resolved = original_format_by_resolving(self, selector, requirements, NO);
					((void (*)(id, SEL, long, id))objc_msgSend)(requirements,
					    sel_registerName("replaceObjectAtIndex:withObject:"), 0, old_requirement);
					((void (*)(id, SEL))objc_msgSend)(old_requirement, sel_registerName("release"));
					say("hakios: cameracaptured:   requirement 0 at %p replaced by the output's format requirements %s: %s\n",
					    old_requirement, object_text(replacement), object_text(resolved));
				}
			}
			for (long i = 0; i < count && i < 8 && all_any; i++) {
				id one = ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), i);

				if (!((BOOL (*)(id, SEL, SEL))objc_msgSend)(one, sel_registerName("respondsToSelector:"), sel_registerName("setWidth:"))) {
					continue;
				}
				((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setWidth:"), width);
				((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setHeight:"), height);
				resolved = original_format_by_resolving(self, selector, requirements, NO);
				((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setWidth:"), 0);
				((void (*)(id, SEL, long))objc_msgSend)(one, sel_registerName("setHeight:"), 0);
				say("hakios: cameracaptured:   requirement %ld at %p given %ldx%ld (all [any]): %s\n", i, one, width, height,
				    object_text(resolved));
				break;
			}
		}
		if (resolved != NULL) {
			return resolved;        /* (the requirements are as they were; the format is the resolved one) */
		}
		if (requirements != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(requirements,
		    sel_registerName("respondsToSelector:"), sel_registerName("objectAtIndex:"))) {
			long count = ((long (*)(id, SEL))objc_msgSend)(requirements, sel_registerName("count"));

			for (long i = 0; i < count && i < 8; i++) {
				id one = ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), i);
				id subset = ((id (*)(Class, SEL))objc_msgSend)(objc_getClass("NSMutableArray"), sel_registerName("array"));

				for (long j = 0; j < count; j++) {
					if (j != i) {
						((void (*)(id, SEL, id))objc_msgSend)(subset, sel_registerName("addObject:"),
						    ((id (*)(id, SEL, long))objc_msgSend)(requirements, sel_registerName("objectAtIndex:"), j));
					}
				}
				id without = original_format_by_resolving(self, selector, subset, NO);

				say("hakios: cameracaptured:   requirement %ld at %p: %s; without it %s\n", i, one, object_text(one),
				    object_text(without));
			}
		}
	} else if (resolve_format_told < 30) {
		resolve_format_told++;
		say("hakios: cameracaptured: BWVideoFormat formatByResolvingRequirements: %s -> %s\n", object_text(requirements),
		    object_text(format));
	}
	return format;
}

typedef BOOL (*connection_format_fn)(id, SEL);
static connection_format_fn original_resolve_connection;

/* what one side of a connection has for a media key: its configuration and requirements */
static void
dump_media_configuration(const char *side, id object, id key, bool full)
{
	SEL configuration_sel = sel_registerName("mediaConfigurationForAttachedMediaKey:");
	SEL properties_sel = sel_registerName("mediaPropertiesForAttachedMediaKey:");
	id configuration = NULL, requirements = NULL, properties = NULL;

	if (object == NULL) {
		return;
	}
	int passthrough = -1, driving = -1;
	id driving_key = NULL, format = NULL, video_format = NULL, live_format = NULL;

	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, sel_registerName("respondsToSelector:"), configuration_sel)) {
		configuration = ((id (*)(id, SEL, id))objc_msgSend)(object, configuration_sel, key);
		requirements = configuration != NULL ? attribute_of(configuration, "formatRequirements") : NULL;
		if (configuration != NULL) {
			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(configuration, sel_registerName("respondsToSelector:"),
			    sel_registerName("passthroughMode"))) {
				passthrough = (int)(long)((long (*)(id, SEL))objc_msgSend)(configuration, sel_registerName("passthroughMode"));
			}
			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(configuration, sel_registerName("respondsToSelector:"),
			    sel_registerName("indexOfInputWhichDrivesThisOutput"))) {
				driving = (int)(long)((long (*)(id, SEL))objc_msgSend)(configuration,
				    sel_registerName("indexOfInputWhichDrivesThisOutput"));
			}
			driving_key = attribute_of(configuration, "attachedMediaKeyOfInputWhichDrivesThisOutput");
		}
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, sel_registerName("respondsToSelector:"), properties_sel)) {
		properties = ((id (*)(id, SEL, id))objc_msgSend)(object, properties_sel, key);
		if (!full) {
		/* (the input side's objects are described by class only: their -description crashed, v59) */
		say("hakios: cameracaptured:     %s, key %s: configuration %s (%p), requirements %s (%p), properties %s (%p)\n", side,
		    object_text(key), object_getClassName(configuration), configuration, object_getClassName(requirements),
		    requirements, object_getClassName(properties), properties);
		return;
	}
	if (properties != NULL) {
			format = attribute_of(properties, "resolvedFormat");
			video_format = attribute_of(properties, "resolvedVideoFormat");
			live_format = attribute_of(properties, "liveFormat");
		}
	}
	say("hakios: cameracaptured:     %s, key %s: configuration %s (%p), requirements %s (%p), properties %s (%p); "
	    "passthrough %d, driving input %d (%s), resolved format %s (%p), resolved video format %s (%p), live format %s (%p), "
	    "format %s (%p), video format %s (%p)\n", side, object_text(key), object_text(configuration), configuration,
	    object_text(requirements), requirements, object_getClassName(properties), properties, passthrough, driving,
	    object_text(driving_key), object_text(format), format, object_text(video_format), video_format,
	    object_text(live_format), live_format, object_text(attribute_of(object, "format")), attribute_of(object, "format"),
	    object_text(attribute_of(object, "videoFormat")), attribute_of(object, "videoFormat"));
}

static void
dump_connection(id connection)
{
	id output = attribute_of(connection, "output");
	id input = attribute_of(connection, "input");

	say("hakios: cameracaptured:   the connection that failed: %s\n", object_text(connection));
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(connection, sel_registerName("respondsToSelector:"),
	    sel_registerName("_connectionDescription"))) {
		id described = ((id (*)(id, SEL))objc_msgSend)(connection, sel_registerName("_connectionDescription"));

		say("hakios: cameracaptured:   its description: %s\n", object_text(described));
	}
	say("hakios: cameracaptured:   output %s\n", object_text(output));
	say("hakios: cameracaptured:   input %s\n", object_text(input));
	for (int side = 0; side < 2; side++) {
		id object = side == 0 ? output : input;
		id keys;

		if (object == NULL) {
			continue;
		}
		keys = attribute_of(object, "specifiedAttachedMediaKeys");
		say("hakios: cameracaptured:     %s specified media keys %s (%s)\n", side, object_text(keys),
		    keys != NULL ? object_getClassName(keys) : "-");
		if (keys != NULL) {
			long count = ((long (*)(id, SEL))objc_msgSend)(keys, sel_registerName("count"));

			for (long i = 0; i < count && i < 6; i++) {
				dump_media_configuration(side == 0 ? "output" : "input", object,
				    ((id (*)(id, SEL, long))objc_msgSend)(keys, sel_registerName("objectAtIndex:"), i), side == 0);
			}
		}
		dump_media_configuration(side == 0 ? "output" : "input", object, (id)CFSTR("PrimaryFormat"), side == 0);
	}
}

/* a boot argument (camstill=0 turns this library's still image interventions off, an experiment) */
static bool
boot_arg(const char *wanted)
{
	char args[1024];
	size_t size = sizeof(args) - 1;

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return false;
	}
	args[size] = '\0';
	return strstr(args, wanted) != NULL;
}

static bool
camstill(void)
{
	static int on = -1;

	if (on < 0) {
		on = boot_arg("camstill=0") ? 0 : 1;
		say("hakios: cameracaptured: the still image interventions are %s%s\n", on ? "on" : "off",
		    on ? "" : " (camstill=0)");
	}
	return on != 0;
}

/* is this connection one of the still image pipeline's (its output or input named so)? */
static bool
still_connection(id output, id input)
{
	const char *names[4] = { object_text(attribute_of(output, "name")), object_text(attribute_of(input, "name")),
		object_text(output), object_text(input) };

	for (unsigned i = 0; i < 4; i++) {
		if (names[i] != NULL && (strstr(names[i], "Still") != NULL || strstr(names[i], "still") != NULL)) {
			return true;
		}
	}
	return false;
}

/*
 * The output of the connection whose format will not resolve is a passthrough
 * output without a format (v56: passthrough 1, driving input 0, resolved format
 * nil), and a passthrough output is refused without the driving input's format.
 * The passthrough mode is taken away for the resolution, so that a format is
 * resolved from the requirements instead; it is put back if that fails, and kept
 * off if it succeeds (a passthrough without a format is no use to the graph).
 */
static BOOL
resolve_connection(id self, SEL selector)
{
	id output = attribute_of(self, "output");
	id input = attribute_of(self, "input");
	id configuration = attribute_of(output, "primaryMediaConfiguration");
	int passthrough = -1;
	BOOL resolved;

	if (!camstill()) {
		/* (the experiment: only the still image connections are left to the graph, nothing forced on them) */
		bool still = still_connection(output, input);
		static unsigned told;

		if (told++ < 20) {
			say("hakios: cameracaptured: camstill=0: %s -> %s: %s\n", object_text(output), object_text(input),
			    still ? "still image, the graph resolves it" : "not still image, forced as before");
		}
		if (still) {
			return original_resolve_connection(self, selector);
		}
	}

	if (configuration != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(configuration,
	    sel_registerName("respondsToSelector:"), sel_registerName("passthroughMode")) &&
	    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(configuration, sel_registerName("respondsToSelector:"),
	    sel_registerName("setPassthroughMode:"))) {
		passthrough = (int)(long)((long (*)(id, SEL))objc_msgSend)(configuration, sel_registerName("passthroughMode"));
		if (passthrough != 0) {
			((id (*)(id, SEL))objc_msgSend)(configuration, sel_registerName("retain"));
			((void (*)(id, SEL, int))objc_msgSend)(configuration, sel_registerName("setPassthroughMode:"), 0);
			say("hakios: cameracaptured: the passthrough of %s set 0 (was %d) for the resolution\n",
			    object_text(output), passthrough);
		}
	}
	/*
	 * The other side of it: an input in passthrough with no driving input and no format of its
	 * own cannot resolve one from [any] requirements (v57: Still Image Time Machine ->
	 * Still Image Coordinator). The output's resolved format is given to it first, and its
	 * passthrough taken away, as for the output above.
	 */
	{
		id format = attribute_of(output, "format");
		id input_format = attribute_of(input, "format");

		if (format != NULL && input_format == NULL) {
			int input_passthrough = -1;

			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(input, sel_registerName("respondsToSelector:"),
			    sel_registerName("passthroughMode"))) {
				input_passthrough = (int)(long)((long (*)(id, SEL))objc_msgSend)(input, sel_registerName("passthroughMode"));
			}
			if (input_passthrough != 0 && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(input,
			    sel_registerName("respondsToSelector:"), sel_registerName("setPassthroughMode:"))) {
				((void (*)(id, SEL, int))objc_msgSend)(input, sel_registerName("setPassthroughMode:"), 0);
			}
			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(input, sel_registerName("respondsToSelector:"),
			    sel_registerName("setFormat:"))) {
				((void (*)(id, SEL, id))objc_msgSend)(input, sel_registerName("setFormat:"), format);
				say("hakios: cameracaptured: the input of %s given the output's format %s (its passthrough %d)\n",
				    object_text(self), object_text(format), input_passthrough);
			}
		}
	}
	{
		id previous = resolving_output_format;

		resolving_output_format = attribute_of(output, "format");
		resolved = original_resolve_connection(self, selector);
		resolving_output_format = previous;
	}
	/*
	 * What the resolver cannot do is done here: an output format is taken (the output's
	 * own, resolved or from its primary properties) and given to the input, whose
	 * passthrough is taken away, and the connection is said to have resolved. The
	 * requirements it was given had no dimensions and no pixel format at all (v61),
	 * and no dimension given to one of them helped.
	 */
	if (!resolved) {
		id output_format = attribute_of(output, "format");

		if (output_format == NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(output, sel_registerName("respondsToSelector:"),
		    sel_registerName("mediaPropertiesForAttachedMediaKey:"))) {
			id properties = ((id (*)(id, SEL, id))objc_msgSend)(output,
			    sel_registerName("mediaPropertiesForAttachedMediaKey:"), (id)CFSTR("PrimaryFormat"));

			if (properties != NULL) {
				output_format = attribute_of(properties, "resolvedVideoFormat");
				if (output_format == NULL) {
					output_format = attribute_of(properties, "resolvedFormat");
				}
			}
		}
		if (output_format == NULL) {
			/*
			 * Nothing to take: a format is made here from one requirement of the
			 * preview's kind of picture (1654x1240, 420f/420v), and given to both.
			 */
			Class requirements_class = objc_getClass("BWVideoFormatRequirements");
			Class format_class = objc_getClass("BWVideoFormat");
			id requirement = requirements_class != NULL ?
			    ((id (*)(Class, SEL))objc_msgSend)(requirements_class, sel_registerName("formatRequirements")) : nil;

			if (requirement != NULL) {
				id formats = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSArray"),
				    sel_registerName("arrayWithObject:"),
				    ((id (*)(Class, SEL, unsigned))objc_msgSend)(objc_getClass("NSNumber"),
				    sel_registerName("numberWithUnsignedInt:"), 0x34323066u));     /* '420f' */

				((void (*)(id, SEL, long))objc_msgSend)(requirement, sel_registerName("setWidth:"), 1654);
				((void (*)(id, SEL, long))objc_msgSend)(requirement, sel_registerName("setHeight:"), 1240);
				if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(requirement, sel_registerName("respondsToSelector:"),
				    sel_registerName("setSupportedPixelFormats:"))) {
					((void (*)(id, SEL, id))objc_msgSend)(requirement, sel_registerName("setSupportedPixelFormats:"), formats);
				}
				if (format_class != NULL) {
					id array = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("NSArray"),
					    sel_registerName("arrayWithObject:"), requirement);

					output_format = ((id (*)(Class, SEL, id, BOOL))objc_msgSend)(format_class,
					    sel_registerName("formatByResolvingRequirements:printErrors:"), array, NO);
				}
				say("hakios: cameracaptured: no format to take: one made (1654x1240 420f): %s\n", object_text(output_format));
			}
		}
		if (output_format != NULL && !is_class_named(output_format, "BWVideoFormat")) {
			say("hakios: cameracaptured: nothing to force: %s is no video format\n", object_text(output_format));
			output_format = NULL;
		}
		if (output_format != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(output_format,
		    sel_registerName("respondsToSelector:"), sel_registerName("pixelFormat")) &&
		    !safe_pixel_format((unsigned)((unsigned (*)(id, SEL))objc_msgSend)(output_format, sel_registerName("pixelFormat")))) {
			say("hakios: cameracaptured: nothing to force: the format's pixel format %s is not one to give\n",
			    fourcc((unsigned)((unsigned (*)(id, SEL))objc_msgSend)(output_format, sel_registerName("pixelFormat"))));
			output_format = NULL;
		}
		if (output_format != NULL && input != NULL) {
			int input_passthrough = -1;

			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(input, sel_registerName("respondsToSelector:"),
			    sel_registerName("passthroughMode"))) {
				input_passthrough = (int)(long)((long (*)(id, SEL))objc_msgSend)(input, sel_registerName("passthroughMode"));
			}
			if (input_passthrough != 0 && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(input,
			    sel_registerName("respondsToSelector:"), sel_registerName("setPassthroughMode:"))) {
				((void (*)(id, SEL, int))objc_msgSend)(input, sel_registerName("setPassthroughMode:"), 0);
			}
			if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(input, sel_registerName("respondsToSelector:"),
			    sel_registerName("setFormat:"))) {
				id was = attribute_of(input, "format");

				((void (*)(id, SEL, id))objc_msgSend)(input, sel_registerName("setFormat:"), output_format);
				say("hakios: cameracaptured: the resolution forced: input's %s -> %s (the output's format), passthrough %d -> 0; YES\n",
				    object_text(was), object_text(attribute_of(input, "format")), input_passthrough);
				if (attribute_of(output, "format") == NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(output,
				    sel_registerName("respondsToSelector:"), sel_registerName("setFormat:"))) {
					((void (*)(id, SEL, id))objc_msgSend)(output, sel_registerName("setFormat:"), output_format);
					say("hakios: cameracaptured: the output's format set too: %s\n", object_text(attribute_of(output, "format")));
				}
				resolved = YES;
			}
		} else {
			say("hakios: cameracaptured: nothing to force: output format %s, input %s\n", object_text(output_format),
			    object_text(input));
		}
	}
	if (passthrough > 0) {
		/* (only on the same configuration: resolution may have replaced it, and then it has been freed) */
		if (attribute_of(output, "primaryMediaConfiguration") == configuration && !resolved) {
			((void (*)(id, SEL, int))objc_msgSend)(configuration, sel_registerName("setPassthroughMode:"), passthrough);
			say("hakios: cameracaptured: the passthrough %d put back\n", passthrough);
		} else {
			say("hakios: cameracaptured: the passthrough %d kept off (resolution %d)\n", passthrough, (int)resolved);
		}
		((void (*)(id, SEL))objc_msgSend)(configuration, sel_registerName("release"));
	}
	if (!resolved) {
		/* (the name is in the line; the dump of the connection is left out: it crashed in v59 and v60) */
		say("hakios: cameracaptured: connection %s: resolveCommonBufferFormat = 0\n", object_text(self));
	}
	return resolved;
}

typedef id (*connection_media_fn)(id, SEL, id);
static connection_media_fn original_resolve_connection_media;
static unsigned connection_media_told;

static id
resolve_connection_media(id self, SEL selector, id key)
{
	id format = original_resolve_connection_media(self, selector, key);

	if (connection_media_told < 60) {
		connection_media_told++;
		say("hakios: cameracaptured: connection %s, key %s: format %s\n", object_text(self), object_text(key),
		    object_text(format));
	}
	return format;
}

/* the session state manager: its methods said, and its runtime error hooked wherever it is */
static bool state_manager_done;

static void
state_manager_probe(void)
{
	Class cls = objc_getClass("FigCaptureSessionStateManager");
	unsigned count = 0;
	Method *methods;

	if (state_manager_done || cls == NULL) {
		return;
	}
	state_manager_done = true;
	methods = class_copyMethodList(cls, &count);
	say("hakios: cameracaptured: FigCaptureSessionStateManager, %u method(s); the ones of an error, a stop or an update:\n", count);
	for (unsigned i = 0; i < count; i++) {
		const char *name = sel_getName(method_getName(methods[i]));

		if (strstr(name, "Error") != NULL || strstr(name, "Runtime") != NULL || strstr(name, "Stolen") != NULL ||
		    strstr(name, "Stop") != NULL || strstr(name, "Updated") != NULL) {
			say("hakios: cameracaptured:   -%s type %s\n", name, method_getTypeEncoding(methods[i]));
		}
	}
	free(methods);
	{
		struct { const char *name; const char *types; IMP hook; IMP *original; } hooks[] = {
			{ "sessionWillStopWithInterruptionError:runtimeError:", "v@:ii", (IMP)session_will_stop, (IMP *)&original_will_stop },
			{ "sessionSentDidStopRunningWithInterruptionError:runtimeError:", "v@:ii", (IMP)session_did_stop, (IMP *)&original_did_stop },
			{ "sessionUpdatedRunningStatus:withError:", "v@:ii", (IMP)session_running_status, (IMP *)&original_running_status },
			{ "sessionGraphFailedToStartWithError:", "B@:i", (IMP)session_graph_failed, (IMP *)&original_graph_failed },
		};

		for (unsigned i = 0; i < sizeof(hooks) / sizeof(hooks[0]); i++) {
			Method m = class_getInstanceMethod(cls, sel_registerName(hooks[i].name));

			if (m != NULL && types_are(m, hooks[i].types)) {
				*hooks[i].original = method_setImplementation(m, hooks[i].hook);
				say("hakios: cameracaptured: -%s hooked\n", hooks[i].name);
			} else {
				say("hakios: cameracaptured: no -%s of type %s (%s)\n", hooks[i].name, hooks[i].types,
				    m != NULL ? method_getTypeEncoding(m) : "none");
			}
		}
	}
}

typedef id (*connect_fn)(id, SEL, id, id, int, BOOL);
static connect_fn original_connect;

/*
 * A free output of the node of the given output, for an input that would
 * otherwise be connected to an output already taken: a BWNodeOutput has one
 * consumer, and the preview output is the thumbnail downscaler's. The same
 * media type is preferred. If the node has none free, a new output is made
 * on it (BWNodeOutput initWithMediaType:node:, added with -addOutput:) when
 * it takes one.
 */
static id taken_outputs[16];
static unsigned taken_output_count;

static bool
output_used(id output)
{
	for (unsigned i = 0; i < taken_output_count; i++) {
		if (taken_outputs[i] == output) {
			return true;
		}
	}
	return false;
}

static void
output_taken(id output)
{
	if (output != NULL && taken_output_count < sizeof(taken_outputs) / sizeof(taken_outputs[0])) {
		taken_outputs[taken_output_count++] = output;
	}
}

static id
free_output_like(id output, id input)
{
	id node = attribute_of(output, "node");
	id outputs = attribute_of(node, "outputs");
	id wanted = attribute_of(input, "mediaType");
	long count = outputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(outputs, sel_registerName("count")) : 0;

	say("hakios: cameracaptured:   outputs %s, count %ld\n", object_text(outputs), count);
	for (long i = 0; i < count; i++) {
		say("hakios: cameracaptured:   objectAtIndex %ld of %ld\n", i, count);
		id candidate = ((id (*)(id, SEL, long))objc_msgSend)(outputs, sel_registerName("objectAtIndex:"), i);
		id media = attribute_of(candidate, "mediaType");

		if (i < 3) {
			SEL responds = sel_registerName("respondsToSelector:");
			say("hakios: cameracaptured:   output %ld %s: consumer %s, connection %s (has consumer %d, has connection %d)\n", i,
			    object_text(candidate), object_text(attribute_of(candidate, "consumer")),
			    object_text(attribute_of(candidate, "connection")),
			    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(candidate, responds, sel_registerName("consumer")),
			    ((BOOL (*)(id, SEL, SEL))objc_msgSend)(candidate, responds, sel_registerName("connection")));
		}

		/*
		 * -consumer was nil for an output the connect still refused ("already has a consumer"):
		 * the connection is the property it goes by, so both are asked.
		 */
		if (candidate == output || attribute_of(candidate, "consumer") != NULL ||
		    attribute_of(candidate, "connection") != NULL || output_used(candidate)) {
			continue;
		}
		if (wanted == NULL || media == NULL || CFEqual((CFTypeRef)wanted, (CFTypeRef)media)) {
			return candidate;
		}
	}
	return NULL;
}
/* (an existing output is never taken now: the connect's own consumer check is not the one we can see) */

/*
 * The new output's media configuration: one of its own. An existing one cannot be
 * given to it -- -setMediaConfiguration:forAttachedMediaKey: sets the key on the
 * configuration it is given, and one that has a key already aborts ("Associated
 * attached media key can only be set once", v49) -- so a fresh configuration is
 * made with the requirements the input asks for (or the source output's) and the
 * source's passthrough mode, and put where both lookups find it: the primary
 * ivar and the unspecified configuration.
 */
static void
give_media_configuration(id made, id source_output, id input)
{
	Class config_class = objc_getClass("BWNodeOutputMediaConfiguration");
	id source_configuration = attribute_of(source_output, "primaryMediaConfiguration");
	id requirements = attribute_of(input, "formatRequirements");
	int passthrough = 0;

	if (requirements == NULL) {
		requirements = attribute_of(source_configuration, "formatRequirements");
	}
	if (config_class == NULL || source_configuration == NULL) {
		say("hakios: cameracaptured:   no media configuration class or source configuration: left alone\n");
		return;
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(source_configuration, sel_registerName("respondsToSelector:"),
	    sel_registerName("passthroughMode"))) {
		passthrough = (int)(long)((long (*)(id, SEL))objc_msgSend)(source_configuration, sel_registerName("passthroughMode"));
	}
	for (int part = 0; part < 2; part++) {
		id fresh = ((id (*)(id, SEL))objc_msgSend)(
		    ((id (*)(id, SEL))objc_msgSend)((id)config_class, sel_registerName("alloc")), sel_registerName("init"));

		if (fresh == NULL) {
			continue;
		}
		if (requirements != NULL) {
			((void (*)(id, SEL, id))objc_msgSend)(fresh, sel_registerName("setFormatRequirements:"), requirements);
		}
		((void (*)(id, SEL, int))objc_msgSend)(fresh, sel_registerName("setPassthroughMode:"), passthrough);
		if (part == 0) {
			Ivar ivar = class_getInstanceVariable(object_getClass(made), "_primaryMediaConfiguration");

			if (ivar != NULL) {
				object_setIvar(made, ivar, fresh);     /* (kept: fresh is never released, and the ivar does not retain) */
			}
		} else if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(made, sel_registerName("respondsToSelector:"),
		    sel_registerName("setUnspecifiedAttachedMediaConfiguration:"))) {
			((void (*)(id, SEL, id))objc_msgSend)(made, sel_registerName("setUnspecifiedAttachedMediaConfiguration:"), fresh);
		}
	}
	say("hakios: cameracaptured:   the new output's media configurations made: requirements %s, passthrough %d; primary %s, unspecified %s\n",
	    object_text(requirements), passthrough, object_text(attribute_of(made, "primaryMediaConfiguration")),
	    object_text(attribute_of(made, "unspecifiedAttachedMediaConfiguration")));
}

static id
new_output_like(id output, id input)
{
	id node = attribute_of(output, "node");
	id media = attribute_of(input, "mediaType");
	Class cls = objc_getClass("BWNodeOutput");
	id made;

	if (node == NULL || media == NULL || cls == NULL) {
		return NULL;
	}
	made = ((id (*)(id, SEL, id, id))objc_msgSend)(
	    ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc")),
	    sel_registerName("initWithMediaType:node:"), media, node);
	/*
	 * Added to the node's outputs (the first time): an output outside the array was
	 * indexed by BWGraph as if it were in it. The same output serves every later
	 * connect, so the node's outputs grow by one, not by one per connect.
	 */
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(node, sel_registerName("respondsToSelector:"),
	    sel_registerName("addOutput:"))) {
		((void (*)(id, SEL, id))objc_msgSend)(node, sel_registerName("addOutput:"), made);
	}
	/*
	 * The new output must look like the node's others: its primary media configuration
	 * (passthrough mode 1, the format requirements) is copied from the first output,
	 * or passthrough mode 1 is set by the setters that answer.
	 */
	{
		id outputs = attribute_of(node, "outputs");
		long n = outputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(outputs, sel_registerName("count")) : 0;

		for (long i = 0; i < n && i < 2; i++) {
			id other = ((id (*)(id, SEL, long))objc_msgSend)(outputs, sel_registerName("objectAtIndex:"), i);
			Method configuration_method = other != made ?
			    class_getInstanceMethod(object_getClass(other), sel_registerName("primaryMediaConfiguration")) : NULL;
			const char *configuration_type = configuration_method != NULL ? method_getTypeEncoding(configuration_method) : NULL;
			id configuration = configuration_type != NULL && configuration_type[0] == '@' ?
			    attribute_of(other, "primaryMediaConfiguration") : NULL;

			say("hakios: cameracaptured:   output %ld %s: primaryMediaConfiguration type %s\n", i, object_text(other),
			    configuration_type != NULL ? configuration_type : "absent");

			if (configuration != NULL) {
				/* (see give_media_configuration: the source's configuration cannot be
				 * given to the new output, its attached media key is set already) */
				give_media_configuration(made, other, input);
				break;
			}
		}
		if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(made, sel_registerName("respondsToSelector:"),
		    sel_registerName("setPassthroughMode:"))) {
			((void (*)(id, SEL, int))objc_msgSend)(made, sel_registerName("setPassthroughMode:"), 1);
			say("hakios: cameracaptured:   the new output's passthrough mode set to 1\n");
		}
	}
	{
		id outputs = attribute_of(node, "outputs");
		long count = outputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(outputs, sel_registerName("count")) : -1;
		long where = outputs != NULL ? ((long (*)(id, SEL, id))objc_msgSend)(outputs, sel_registerName("indexOfObject:"), made) : -1;

		say("hakios: cameracaptured:   the new output %s is in the node's %ld output(s) at %ld\n",
		    object_text(made), count, where);
	}
	return made;
}

static id
connect_output(id self, SEL selector, id output, id input, int stage, BOOL deferred)
{
    bool made = false;
    /*
     * The thumbnail pipeline's video source output is nil (the preview pipeline's
     * videoThumbnailSinkOutput was nil when it was taken), and the connect throws
     * "Output can't be nil". The source preview output is given instead -- a video
     * output, as the downscaler's input is -- so the graph has an output to wire.
     * An experiment: it is said, and the graph may still refuse it.
     */
    if (output == NULL && input != NULL) {
        id candidate = NULL;

        (void)free_output_like(saved_preview_output, input);
        if (candidate != NULL) {
            say("hakios: cameracaptured: the output for the connect to %s was nil: a free output %s given\n",
                object_text(input), object_text(candidate));
            output_taken(candidate);
        } else {
            candidate = new_output_like(saved_preview_output, input);
            say("hakios: cameracaptured: the output for the connect to %s was nil: %s\n", object_text(input),
                candidate != NULL ? "a new output is made" : "nothing free to give (the assert will say)");
        }
        say("hakios: cameracaptured:   connected with what was made\n");
        output = candidate;
        made = true;
    }
    if (output == NULL || input == NULL) {
        void *frames[24];
        int count = backtrace(frames, 24);
        uintptr_t slide = cache_slide();

        say("hakios: cameracaptured: BWGraph connect output %s, input %s, stage %d, deferred %d\n",
            output != NULL ? object_text(output) : "nil", input != NULL ? object_text(input) : "nil", stage, deferred);
        for (int i = 0; i < count; i++) {
            say("hakios: cameracaptured:   #%d %#lx\n", i,
                (unsigned long)((((uintptr_t)frames[i]) & 0x0000ffffffffffffULL) - slide));
        }
    }
    if (output != NULL && input != NULL) {
        say("hakios: cameracaptured: the connect %s -> %s: input requirements %s\n", object_text(output),
            object_text(input), object_text(attribute_of(input, "formatRequirements")));
    }
    /*
     * safelyConnect... returns the graph's error code instead of throwing (BWGraph.h):
     * said, and the connection is left unmade when it refuses.
     */
    if (made) {
        SEL safe_selector = sel_registerName("safelyConnectOutput:toInput:pipelineStage:deferredAttach:");
        Method safe = class_getInstanceMethod(object_getClass(self), safe_selector);

        if (safe != NULL) {
            int (*safe_connect)(id, SEL, id, id, int, BOOL) =
                (int (*)(id, SEL, id, id, int, BOOL))method_getImplementation(safe);
            int result = safe_connect(self, safe_selector, output, input, stage, deferred);

            say("hakios: cameracaptured: safelyConnect of %s to %s: %d\n", object_text(output), object_text(input), result);
            return NULL;
        }
    }
    return original_connect(self, selector, output, input, stage, deferred);
}

/*
 * Every insertion of an output into a dictionary: which key gets which source
 * output, said. The movie file pipeline's video source outputs by connection ID
 * are kept this way, and an empty dictionary is what leaves the iris staging
 * node with no inputs at all.
 */
typedef void (*set_object_fn)(id, SEL, id, id);
static set_object_fn original_set_object;

static void
set_object(id self, SEL selector, id value, id key)
{
	static __thread bool inside;
	const char *class_name = value != NULL ? object_getClassName(value) : "nil";

	if (!inside && value != NULL && strstr(class_name, "Output") != NULL) {
		inside = true;
		say("hakios: cameracaptured: a dictionary takes %s -> %s %s\n", object_text(key), class_name, object_text(value));
		inside = false;
	}
	original_set_object(self, selector, value, key);
}

/*
 * The movie file pipeline's nodes assert "Need at least 1 input" when they are
 * given no video, auxiliary picture, audio or metadata inputs at all: the
 * source pipeline has no capture outputs for its connection IDs. One video
 * input is given instead -- the assert is a guard, and what the pipeline wires
 * into the input comes later. Trampolines: these inits take tens of arguments,
 * only the first count is changed, and every other register is the caller's,
 * untouched. The change is made in the saved copy of the arguments, before
 * they are restored.
 */
__attribute__((noinline, used)) static void
iris_said(long video, long audio, long metadata)
{
	say("hakios: cameracaptured: the iris staging node with %ld video, %ld audio, %ld metadata inputs: one video input given\n",
	    video, audio, metadata);
}

__attribute__((noinline, used)) static void
quicktime_said(long video, long aux, long audio, long metadata)
{
	say("hakios: cameracaptured: the movie file sink node with %ld video, %ld auxiliary, %ld audio, %ld metadata inputs: one video input given\n",
	    video, aux, audio, metadata);
}

__attribute__((noinline, used)) static void
coordinator_said(long video, long audio, long metadata)
{
	say("hakios: cameracaptured: the file coordinator node with %ld video, %ld audio, %ld metadata inputs: one video input given\n",
	    video, audio, metadata);
}

#define INPUT_TRAMPOLINE(NAME, SUM, SAID, SAID_ARGS) \
static void (*original_##NAME)(void); \
__attribute__((naked)) static void NAME(void) \
{ \
	__asm__ volatile( \
		"stp x0, x1, [sp, #-0x60]!\n\t" \
		"stp x2, x3, [sp, #0x10]\n\t" \
		"stp x4, x5, [sp, #0x20]\n\t" \
		"stp x6, x7, [sp, #0x30]\n\t" \
		"stp x29, x30, [sp, #0x40]\n\t" \
		SUM \
		"cbnz x8, 1f\n\t" \
		SAID_ARGS \
		"bl _" #SAID "\n\t" \
		"mov x9, #1\n\t" \
		"str x9, [sp, #0x10]\n\t" \
		"1:\n\t" \
		"ldp x29, x30, [sp, #0x40]\n\t" \
		"ldp x6, x7, [sp, #0x30]\n\t" \
		"ldp x4, x5, [sp, #0x20]\n\t" \
		"ldp x2, x3, [sp, #0x10]\n\t" \
		"ldp x0, x1, [sp], #0x60\n\t" \
		"adrp x9, _original_" #NAME "@PAGE\n\t" \
		"ldr x9, [x9, _original_" #NAME "@PAGEOFF]\n\t" \
		"br x9\n\t"); \
}

INPUT_TRAMPOLINE(iris_init_clamped,
	"add x8, x2, x3\n\t"
	"add x8, x8, x4\n\t",
	iris_said,
	"ldr x0, [sp, #0x10]\n\t"
	"ldr x1, [sp, #0x18]\n\t"
	"ldr x2, [sp, #0x20]\n\t")

INPUT_TRAMPOLINE(quicktime_init_clamped,
	"add x8, x2, x3\n\t"
	"add x8, x8, x4\n\t"
	"add x8, x8, x5\n\t",
	quicktime_said,
	"ldr x0, [sp, #0x10]\n\t"
	"ldr x1, [sp, #0x18]\n\t"
	"ldr x2, [sp, #0x20]\n\t"
	"ldr x3, [sp, #0x28]\n\t")

INPUT_TRAMPOLINE(coordinator_init_clamped,
	"add x8, x2, x3\n\t"
	"add x8, x8, x4\n\t",
	coordinator_said,
	"ldr x0, [sp, #0x10]\n\t"
	"ldr x1, [sp, #0x18]\n\t"
	"ldr x2, [sp, #0x20]\n\t")

/*
 * The exception with the reason this session's graph fails on, and where it was
 * made: "Need at least 1 input" is the movie file pipeline's assert, and the
 * frames name the node whose init it is.
 */
typedef id (*exception_fn)(Class, SEL, id, id, id);
static exception_fn original_exception;

static id
exception_made(Class self, SEL selector, id name, id reason, id user_info)
{
	if (reason != NULL) {
		const char *text = string_text(reason);

		if (strstr(text, "Need at least") != NULL || strstr(text, "Output can't") != NULL) {
			void *frames[28];
			int count = backtrace(frames, 28);
			uintptr_t slide = cache_slide();

			say("hakios: cameracaptured: the exception %s: %s\n", string_text(name), text);
			for (int i = 0; i < count; i++) {
				say("hakios: cameracaptured:   #%d %#lx\n", i,
				    (unsigned long)((((uintptr_t)frames[i]) & 0x0000ffffffffffffULL) - slide));
			}
		}
	}
	return original_exception(self, selector, name, reason, user_info);
}

/*
 * The streams container at its end: what it held -- streams by port type (the
 * key the source's outputs are looked up by), the primary stream, the device.
 * Dumped before dealloc, since its only method is dealloc.
 */
static void (*original_container_dealloc)(id, SEL);

static void
container_dealloc(id self, SEL selector)
{
    Class cls = object_getClass(self);
    static const char *const object_names[] = { "_streamsByPortType", "_streams", "_primaryStream", "_device" };

    say("hakios: cameracaptured: FigCaptureSourceStreamsContainer goes\n");
    for (unsigned i = 0; i < sizeof(object_names) / sizeof(object_names[0]); i++) {
        Ivar ivar = class_getInstanceVariable(cls, object_names[i]);
        id value = ivar != NULL ? object_getIvar(self, ivar) : NULL;
        long count = -1;

        if (value != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(value, sel_registerName("respondsToSelector:"),
            sel_registerName("count"))) {
            count = ((long (*)(id, SEL))objc_msgSend)(value, sel_registerName("count"));
        }
        say("hakios: cameracaptured:   %s: %s%s\n", object_names[i], value != NULL ? object_getClassName(value) : "nil",
            count >= 0 ? " with entries" : "");
        if (count >= 0) {
            say("hakios: cameracaptured:     %s\n", object_text(value));
            {
                SEL responds = sel_registerName("respondsToSelector:");

                if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(value, responds, sel_registerName("allKeys"))) {
                    id keys = ((id (*)(id, SEL))objc_msgSend)(value, sel_registerName("allKeys"));
                    long keys_n = ((long (*)(id, SEL))objc_msgSend)(keys, sel_registerName("count"));

                    for (long k = 0; k < keys_n && k < 12; k++) {
                        id key = ((id (*)(id, SEL, long))objc_msgSend)(keys, sel_registerName("objectAtIndex:"), k);
                        id item = ((id (*)(id, SEL, id))objc_msgSend)(value, sel_registerName("objectForKey:"), key);

                        say("hakios: cameracaptured:       %s -> %s %s\n", object_text(key),
                            item != NULL ? object_getClassName(item) : "nil", object_text(item));
                    }
                } else if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(value, responds, sel_registerName("objectAtIndex:"))) {
                    for (long k = 0; k < count && k < 12; k++) {
                        id item = ((id (*)(id, SEL, long))objc_msgSend)(value, sel_registerName("objectAtIndex:"), k);

                        say("hakios: cameracaptured:       [%ld] %s %s\n", k, item != NULL ? object_getClassName(item) : "nil",
                            object_text(item));
                    }
                }
            }
        }
    }
    if (original_container_dealloc != NULL) {
        original_container_dealloc(self, selector);
    }
}

/*
 * The camera source node's outputs, and the stream output IDs it maps them
 * from, before it becomes live: the four the preview pipeline takes (preview,
 * raw preview, hue map, still image by port type) are looked up from these.
 */
struct output_hook {
    SEL selector;
    IMP original;
};
static struct output_hook output_hooks[32];
static unsigned output_hook_count;
static bool node_outputs_dumped;

static void
dump_node_outputs(id self)
{
    for (Class cls = object_getClass(self); cls != Nil; cls = class_getSuperclass(cls)) {
        unsigned count = 0;
        Ivar *ivars = class_copyIvarList(cls, &count);

        for (unsigned i = 0; i < count; i++) {
            const char *name = ivar_getName(ivars[i]);

            if (name == NULL || (strstr(name, "Output") == NULL && strstr(name, "StreamOutputID") == NULL &&
                strstr(name, "PortType") == NULL)) {
                continue;
            }
            if (strcmp(ivar_getTypeEncoding(ivars[i]), "@") != 0) {
                continue;
            }
            id value = object_getIvar(self, ivars[i]);

            say("hakios: cameracaptured: source node %s = %s %s\n", name, value != NULL ? object_getClassName(value) : "nil",
                object_text(value));
        }
        free(ivars);
    }
}

static id
output_asked(id self, SEL selector)
{
    IMP original = NULL;
    id output;

    for (unsigned i = 0; i < output_hook_count; i++) {
        if (output_hooks[i].selector == selector) {
            original = output_hooks[i].original;
        }
    }
    output = original != NULL ? ((id (*)(id, SEL))original)(self, selector) : NULL;
    if (!node_outputs_dumped) {
        node_outputs_dumped = true;
        say("hakios: cameracaptured: the source node output %s is asked\n", sel_getName(selector));
        dump_node_outputs(self);
    } else {
        static unsigned said;

        if (said++ < 80) {
            say("hakios: cameracaptured: the source node output %s is asked: %s\n", sel_getName(selector),
                output != NULL ? "set" : "nil");
        }
    }
    return output;
}

/* every getter of the source node that takes nothing and returns an object */
static unsigned
hook_output_getters(void)
{
    Class cls = objc_getClass("BWMultiStreamCameraSourceNode");
    unsigned count = 0, hooked = 0;
    Method *methods = cls != NULL ? class_copyMethodList(cls, &count) : NULL;

    for (unsigned i = 0; i < count; i++) {
        const char *name = sel_getName(method_getName(methods[i]));

        if (strstr(name, "utput") == NULL || !types_are(methods[i], "@@:") ||
            output_hook_count >= sizeof(output_hooks) / sizeof(output_hooks[0])) {
            continue;
        }
        output_hooks[output_hook_count].selector = method_getName(methods[i]);
        output_hooks[output_hook_count].original = method_setImplementation(methods[i], (IMP)output_asked);
        output_hook_count++;
        hooked++;
    }
    free(methods);
    return hooked;
}

/*
 * The source's port type, which FigCaptureSourceAttributes does not have
 * (the log said "port ?"): the still image outputs are kept by port type,
 * and without it there is nothing to keep them under. Back or front from
 * the position (1 the back camera, 2 the front one).
 */
static id
attributes_port_type(id self, SEL selector)
{
    int position = original_position != NULL ? original_position(self, sel_registerName("position")) : 0;
    int device_type = original_device_type != NULL ? original_device_type(self, sel_registerName("deviceType")) : 0;
    id uid = attribute_of(self, "uniqueID");
    const char *text = uid != NULL ? object_text(uid) : NULL;
    /* 3 is Tele and 7 SuperWide in CMCapture's device types (BWStringFromCaptureDeviceType) */
    bool tele = device_type == 3;
    bool ultra = !tele && ((text != NULL && strstr(text, ":2") != NULL) || device_type == 7);
    CFStringRef type = position == 2 ? CFSTR("PortTypeFront") : tele ? CFSTR("PortTypeBackTelephoto") :
        ultra ? CFSTR("PortTypeBackSuperWide") : CFSTR("PortTypeBack");
    const char *name = position == 2 ? "PortTypeFront" : tele ? "PortTypeBackTelephoto" :
        ultra ? "PortTypeBackSuperWide" : "PortTypeBack";

    say("hakios: cameracaptured: source attribute portType asked: position %d, deviceType %d, uniqueID %s -> %s\n", position,
        device_type, text != NULL ? text : "?", name);
    return (id)type;
}

/*
 * The objects of the loop that decides still image outputs: the preview
 * pipeline's secondary preview output, and the source configurations of the
 * parsed sink configurations (their source IDs). Said as they are asked.
 */
struct getter_hook {
    SEL selector;
    IMP original;
};
static struct getter_hook getter_hooks[16];
static unsigned getter_hook_count;

/* the shared cache's slide in this process, from a symbol of CMCapture whose unslid address is known */
static uintptr_t
cache_slide(void)
{
    static uintptr_t slide;
    static bool found;

    if (!found) {
        void *symbol = dlsym(RTLD_DEFAULT, "FigCaptureGetModelSpecificName");

        if (symbol != NULL) {
            slide = (uintptr_t)symbol - 0x1b0a75cb4UL;
        }
        found = true;
    }
    return slide;
}

static id
getter_asked(id self, SEL selector)
{
    IMP original = NULL;
    id value;

    for (unsigned i = 0; i < getter_hook_count; i++) {
        if (getter_hooks[i].selector == selector) {
            original = getter_hooks[i].original;
        }
    }
    value = original != NULL ? ((id (*)(id, SEL))original)(self, selector) : NULL;
    say("hakios: cameracaptured: %s -%s = %s %s (from %#lx)\n", object_getClassName(self), sel_getName(selector),
        value != NULL ? object_getClassName(value) : "nil", object_text(value),
        (unsigned long)((uintptr_t)__builtin_return_address(0) - cache_slide()));
    return value;
}

static unsigned
hook_named_getters(void)
{
    static const struct { const char *class_name, *selector; } list[] = {
        { "FigCapturePreviewSinkPipeline", "secondaryPreviewSinkOutput" },
        { "FigCaptureSourceConfiguration", "sourceID" },
        { "FigCaptureSessionParsedVideoDataSinkConfiguration", "cameraConfiguration" },
    };
    unsigned hooked = 0;

    for (unsigned i = 0; i < sizeof(list) / sizeof(list[0]); i++) {
        Class cls = objc_getClass(list[i].class_name);
        Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(list[i].selector)) : NULL;

        if (!types_are(m, "@@:") || getter_hook_count >= sizeof(getter_hooks) / sizeof(getter_hooks[0])) {
            say("hakios: cameracaptured: no -[%s %s] to watch\n", list[i].class_name, list[i].selector);
            continue;
        }
        getter_hooks[getter_hook_count].selector = method_getName(m);
        getter_hooks[getter_hook_count].original = method_setImplementation(m, (IMP)getter_asked);
        getter_hook_count++;
        hooked++;
    }
    return hooked;
}

/* the first method of the class whose selector starts with prefix */
static Method
method_with_prefix(Class cls, const char *prefix)
{
	unsigned count = 0;
	Method *methods = cls != NULL ? class_copyMethodList(cls, &count) : NULL;
	Method found = NULL;
	size_t length = strlen(prefix);

	for (unsigned i = 0; i < count && found == NULL; i++) {
		if (strncmp(sel_getName(method_getName(methods[i])), prefix, length) == 0) {
			found = methods[i];
		}
	}
	free(methods);
	return found;
}

static void
camera_init(void)
{
	IMP was;

	if (!replace_class_method("BWFigCaptureDeviceVendor", "sharedCaptureDeviceVendorWithDefaultDeviceCreateFunction:",
	    "@@:^?", (IMP)vendor_factory, &was)) {
		say("hakios: cameracaptured: the camera is left alone\n");
		return;
	}
	original_factory = (factory_fn)was;
	replace("FigVideoCaptureConnectionConfiguration", "videoStabilizationMethod", "i@:", (IMP)no_stabilization, NULL);
	replace("FigVideoCaptureConnectionConfiguration", "videoStabilizationType", "i@:", (IMP)no_stabilization, NULL);
	if (replace("BWAudioSourceNode", "start:", "B@:^@", (IMP)audio_source_start, &was)) {
		original_audio_start = (start_fn)was;
	}
	if (replace("FigCaptureStillImageSettings", "qualityPrioritization", "i@:", (IMP)quality_prioritization, &was)) {
		original_quality = (int_getter)was;
	}
	if (replace("FigCaptureSourceAttributes", "stillImageNoiseReductionAndFusionScheme", "i@:", (IMP)fusion_scheme, &was)) {
		original_scheme = (int_getter)was;
	}
	replace("FigCaptureSourceVideoFormat", "usesPacked10BitFirmwareStillImageOutputPixelFormat", "B@:",
	    (IMP)no_packed_stills, NULL);
	replace("FigCaptureSourceVideoFormat", "isHDRSupported", "B@:", (IMP)no_hdr, NULL);
	replace("BWGNRNode", "renderSampleBuffer:forInput:", "v@:^{}@", (IMP)gnr_render, NULL);
	/*
	 * The preview stitcher joins the wide camera's preview with the ultra wide's (the frame's outside); there is
	 * one camera here, and its Core Image kernels (BWPreviewStitcherNodeCoreImageArchive's, compiled anew by
	 * our Metal compiler) gave pictures of zeros: the preview's frames were displayed (BWImageQueueSinkNode, about
	 * 8 a second) and every one of them was black, green where the zoom button's glass took its colour. The wide
	 * camera's buffer is passed on as it is; the Preview Scaler after it makes it the preview's size.
	 */
	replace("BWPreviewStitcherNode", "renderSampleBuffer:forInput:", "v@:^{}@", (IMP)gnr_render, NULL);
	if (replace("BWNodeOutput", "emitSampleBuffer:", "v@:^{}", (IMP)emit_sample_buffer, &was)) {
		original_emit = (emit_fn)was;
	}
	replace_class_method("BWCoreImageFilterRenderer", "prewarmPortraitFilterVersion:semanticStyleFilters:", "v@:IB",
	    (IMP)no_prewarm, NULL);
	preview_path();
	{
		Method m = class_getInstanceMethod(objc_getClass("BWGraph"),
		    sel_registerName("connectOutput:toInput:pipelineStage:deferredAttach:"));

		if (m != NULL) {
			original_connect = (connect_fn)method_setImplementation(m, (IMP)connect_output);
			say("hakios: cameracaptured: BWGraph connect hooked, type %s\n", method_getTypeEncoding(m));
		} else {
			say("hakios: cameracaptured: no -[BWGraph connectOutput:toInput:pipelineStage:deferredAttach:]\n");
		}
	}
	{
		IMP was;

		if (replace("__NSDictionaryM", "setObject:forKey:", "v@:@@", (IMP)set_object, &was)) {
			original_set_object = (set_object_fn)was;
			say("hakios: cameracaptured: the dictionary insertions are watched\n");
		} else {
			say("hakios: cameracaptured: no -[__NSDictionaryM setObject:forKey:] to watch\n");
		}
	}
	{
		static const struct { const char *class_name; const char *prefix; void (**original)(void); IMP hook; } inits[] = {
			{ "BWIrisStagingNode", "initWithNumberOfVideoInputs:", &original_iris_init_clamped, (IMP)iris_init_clamped },
			{ "BWQuickTimeMovieFileSinkNode", "initWithNumberOfVideoInputs:", &original_quicktime_init_clamped, (IMP)quicktime_init_clamped },
			{ "BWFileCoordinatorNode", "initWithNumberOfVideoInputs:", &original_coordinator_init_clamped, (IMP)coordinator_init_clamped },
		};

		for (unsigned i = 0; i < sizeof(inits) / sizeof(inits[0]); i++) {
			Method m = method_with_prefix(objc_getClass(inits[i].class_name), inits[i].prefix);

			if (m != NULL) {
				*inits[i].original = (void (*)(void))method_getImplementation(m);
				method_setImplementation(m, inits[i].hook);
				say("hakios: cameracaptured: %s init hooked, type %s\n", inits[i].class_name,
				    method_getTypeEncoding(m));
			} else {
				say("hakios: cameracaptured: no %s init to hook\n", inits[i].class_name);
			}
		}
	}
	{
		Class cls = objc_getClass("NSException");
		Method m = cls != NULL ? class_getClassMethod(cls, sel_registerName("exceptionWithName:reason:userInfo:")) : NULL;

		if (m != NULL) {
			original_exception = (exception_fn)method_setImplementation(m, (IMP)exception_made);
			say("hakios: cameracaptured: NSException's exceptionWithName:reason:userInfo: hooked, type %s\n",
			    method_getTypeEncoding(m));
		} else {
			say("hakios: cameracaptured: no +[NSException exceptionWithName:reason:userInfo:]\n");
		}
	}
	{
		Class cls = objc_getClass("AVCaptureSession");
		struct { const char *name; IMP hook; IMP *original; } methods[] = {
			{ "startRunning", (IMP)start_running, (IMP *)&original_start_running },
			{ "stopRunning", (IMP)stop_running, (IMP *)&original_stop_running },
			{ "beginConfiguration", (IMP)begin_configuration, (IMP *)&original_begin_configuration },
			{ "commitConfiguration", (IMP)commit_configuration, (IMP *)&original_commit_configuration },
		};

		for (unsigned i = 0; i < sizeof(methods) / sizeof(methods[0]); i++) {
			Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(methods[i].name)) : NULL;

			if (m != NULL) {
				*methods[i].original = (IMP)method_getImplementation(m);
				method_setImplementation(m, methods[i].hook);
				say("hakios: cameracaptured: AVCaptureSession -%s hooked, type %s\n", methods[i].name,
				    method_getTypeEncoding(m));
			}
		}
	}
	{
		Class cls = objc_getClass("FigCaptureSession");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("startRunning")) : NULL;

		if (m != NULL) {
			original_fcs_start = (session_fn)method_getImplementation(m);
			method_setImplementation(m, (IMP)fcs_start);
			say("hakios: cameracaptured: FigCaptureSession -startRunning hooked, type %s\n", method_getTypeEncoding(m));
		} else {
			say("hakios: cameracaptured: no FigCaptureSession -startRunning\n");
		}
	}
	state_manager_probe();
	{
		Class cls = objc_getClass("BWGraph");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("addNode:error:")) : NULL;

		if (m != NULL && types_are(m, "B@:@^@")) {
			original_add_node = (add_node_fn)method_setImplementation(m, (IMP)add_node);
			say("hakios: cameracaptured: BWGraph -addNode:error: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWGraph -addNode:error: of type B@:@^@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("BWNodeOutput");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("setConsumer:")) : NULL;

		if (m != NULL && types_are(m, "v@:@")) {
			original_set_consumer = (void (*)(id, SEL, id))method_setImplementation(m, (IMP)set_consumer);
			say("hakios: cameracaptured: BWNodeOutput -setConsumer: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWNodeOutput -setConsumer: of type v@:@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("FigCaptureSessionPreviewSinkPipeline");
		struct { const char *name; IMP hook; IMP *original; } setters[] = {
			{ "setPreviewSinkEnabled:", (IMP)set_preview_sink_enabled, (IMP *)&original_set_preview_sink_enabled },
			{ "setPreviewRunning:", (IMP)set_preview_running, (IMP *)&original_set_preview_running },
			{ "setImageQueueUpdatedNotificationSent:", (IMP)set_image_queue_sent, (IMP *)&original_set_image_queue_sent },
		};

		for (unsigned i = 0; i < sizeof(setters) / sizeof(setters[0]); i++) {
			Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(setters[i].name)) : NULL;

			if (m != NULL && (types_are(m, "v@:B") || types_are(m, "v@:c"))) {
				*setters[i].original = method_setImplementation(m, setters[i].hook);
				say("hakios: cameracaptured: FigCaptureSessionPreviewSinkPipeline -%s hooked\n", setters[i].name);
			} else {
				say("hakios: cameracaptured: no FigCaptureSessionPreviewSinkPipeline -%s of type v@:B (%s)\n",
				    setters[i].name, m != NULL ? method_getTypeEncoding(m) : "none");
			}
		}
	}
	{
		Class cls = objc_getClass("BWImageQueueSinkNode");

		if (cls != NULL) {
			Class meta = object_getClass(cls);
			Method inherited = class_getInstanceMethod(meta, sel_registerName("alloc"));

			if (inherited != NULL && class_addMethod(meta, sel_registerName("alloc"), (IMP)alloc_instead, "@@:")) {
				original_alloc = (id (*)(id, SEL))method_getImplementation(inherited);
				say("hakios: cameracaptured: BWImageQueueSinkNode +alloc watched\n");
			}
		}
	}
	{
		Class cls = objc_getClass("FigCapturePreviewSinkPipeline");
		Method m = cls != NULL ? class_getInstanceMethod(cls,
		    sel_registerName("initWithConfiguration:sourcePreviewOutput:sourceSensorRawPreviewOutput:sourceHueMapPreviewOutput:imageQueueSinkNode:graph:name:inferenceScheduler:captureDevice:previewTapDelegate:zoomPIPOverlayDelegate:personalPhotographerCaptureDelegate:sourceStillImageOutputsByPortType:")) : NULL;

		if (m != NULL && types_are(m, "@@:@@@@@@@@@@@@@")) {
			original_preview_full = (preview_full_fn)method_setImplementation(m, (IMP)preview_full);
			preview_full_encoding = method_getTypeEncoding(m);
			say("hakios: cameracaptured: FigCapturePreviewSinkPipeline init (with image queue sink node) hooked, type %s\n",
			    preview_full_encoding);
		} else {
			say("hakios: cameracaptured: no FigCapturePreviewSinkPipeline init of 13 objects (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("FigCaptureSinkPipeline");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("setUpstreamOutput:")) : NULL;

		if (m != NULL && types_are(m, "v@:@")) {
			original_set_upstream = (void (*)(id, SEL, id))method_setImplementation(m, (IMP)set_upstream);
			say("hakios: cameracaptured: FigCaptureSinkPipeline -setUpstreamOutput: hooked\n");
		}
	}
	{
		Class cls = objc_getClass("BWGraph");
		Method m = cls != NULL ? class_getInstanceMethod(cls,
		    sel_registerName("_timedOutWaitingForOperationToCompleteWithDescription:briefReason:offendingNodes:")) : NULL;

		if (m != NULL && types_are(m, "v@:@@@")) {
			original_timeout = (timeout_fn)method_setImplementation(m, (IMP)graph_timeout);
			say("hakios: cameracaptured: BWGraph -_timedOutWaitingForOperationToCompleteWithDescription:briefReason:offendingNodes: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWGraph -_timedOutWaitingForOperationToCompleteWithDescription:briefReason:offendingNodes: of type v@:@@@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("BWGraph");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("_resolveFormats:")) : NULL;

		if (m != NULL && (types_are(m, "B@:^@") || types_are(m, "c@:^@"))) {
			original_resolve_formats = (resolve_formats_fn)method_setImplementation(m, (IMP)resolve_formats);
			say("hakios: cameracaptured: BWGraph -_resolveFormats:error: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWGraph -_resolveFormats:error: of type B@:^@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("commitConfigurationWithID:error:")) : NULL;
		if (m != NULL && types_are(m, "B@:q^@")) {
			original_commit = (commit_fn)method_setImplementation(m, (IMP)graph_commit_configuration);
			say("hakios: cameracaptured: BWGraph -commitConfigurationWithID:error: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWGraph -commitConfigurationWithID:error: of type B@:q^@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("BWNodeConnection");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("resolveCommonBufferFormat")) : NULL;

		if (m != NULL && types_are(m, "B@:")) {
			original_resolve_connection = (connection_format_fn)method_setImplementation(m, (IMP)resolve_connection);
			say("hakios: cameracaptured: BWNodeConnection -resolveCommonBufferFormat hooked\n");
		} else {
			say("hakios: cameracaptured: no BWNodeConnection -resolveCommonBufferFormat of type B@: (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("_resolveCommonVideoBufferFormatForAttachedMediaKey:")) : NULL;
		if (m != NULL && types_are(m, "@@:@")) {
			original_resolve_connection_media = (connection_media_fn)method_setImplementation(m, (IMP)resolve_connection_media);
			say("hakios: cameracaptured: BWNodeConnection -_resolveCommonVideoBufferFormatForAttachedMediaKey: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWNodeConnection -_resolveCommonVideoBufferFormatForAttachedMediaKey: of type @@:@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("BWVideoFormat");
		Method m = cls != NULL ? class_getClassMethod(cls, sel_registerName("formatByResolvingRequirements:printErrors:")) : NULL;

		if (m != NULL && (types_are(m, "@@:@B") || types_are(m, "@@:@c"))) {
			original_format_by_resolving = (resolve_format_fn)method_setImplementation(m, (IMP)format_by_resolving);
			say("hakios: cameracaptured: BWVideoFormat +formatByResolvingRequirements:printErrors: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWVideoFormat +formatByResolvingRequirements:printErrors: of a known type (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		IMP was;

		if (replace_any("BWStillImageSampleBufferSinkNode", "renderSampleBuffer:forInput:", (IMP)still_render, &was)) {
			original_still_render = (still_render_fn)was;
		}
	}
	{
		IMP was;

		if (replace_any("BWFigCaptureSession", "imageQueueSinkNode:didAttemptToEnqueuePreviewSampleBuffer:withSuccess:",
		    (IMP)enqueue_attempt, &was)) {
			original_enqueue_attempt = (enqueue_fn)was;
		}
		if (replace("BWFigCaptureSession", "imageQueueSinkNodeDidDisplayFirstFrame:atHostTime:", "v@:@q",
		    (IMP)first_frame, &was)) {
			original_first_frame = (first_frame_fn)was;
			say("hakios: cameracaptured: BWFigCaptureSession -imageQueueSinkNodeDidDisplayFirstFrame:atHostTime: hooked\n");
		}
		if (replace("BWFigCaptureSession", "imageQueueSinkNodeDidDisplayFirstFrameForCurrentConfiguration:atHostTime:withPreviewStartedTime:",
		    "v@:@qq", (IMP)first_frame_config, &was)) {
			original_first_frame_config = (first_frame_config_fn)was;
			say("hakios: cameracaptured: BWFigCaptureSession -imageQueueSinkNodeDidDisplayFirstFrameForCurrentConfiguration:atHostTime:withPreviewStartedTime: hooked\n");
		}
		if (replace("BWFigCaptureSession", "imageQueueSinkNodeDidDisplayFirstFrame:timedOut:", "v@:@B",
		    (IMP)first_frame_timeout, &was)) {
			original_first_frame_timeout = (first_frame_timeout_fn)was;
			say("hakios: cameracaptured: BWFigCaptureSession -imageQueueSinkNodeDidDisplayFirstFrame:timedOut: hooked\n");
		}
	}
	{
		Class cls = objc_getClass("BWImageQueueSinkNode");
		IMP was;

		if (cls != NULL) {
			unsigned count = 0;
			Method *methods = class_copyMethodList(cls, &count);

			say("hakios: cameracaptured: BWImageQueueSinkNode, %u method(s):\n", count);
			for (unsigned i = 0; i < count; i++) {
				say("hakios: cameracaptured:   -%s type %s\n", sel_getName(method_getName(methods[i])),
				    method_getTypeEncoding(methods[i]));
			}
			free(methods);
		}
		if (replace("BWImageQueueSinkNode", "prepareForCurrentConfigurationToBecomeLive", "v@:", (IMP)sink_prepare, &was)) {
			original_sink_prepare = (void (*)(id, SEL))was;
		}
		if (replace("BWImageQueueSinkNode", "_makeCurrentConfigurationLive", "v@:", (IMP)sink_make_live, &was)) {
			original_sink_make_live = (void (*)(id, SEL))was;
		}
		if (replace("BWImageQueueSinkNode", "_createFrameSender", "v@:", (IMP)sink_frame_sender, &was)) {
			original_sink_frame_sender = (void (*)(id, SEL))was;
		}
		if (replace("BWImageQueueSinkNode", "imageQueue", "^v@:", (IMP)sink_image_queue, &was)) {
			original_sink_image_queue = (void *(*)(id, SEL))was;
		}
		if (replace("BWImageQueueSinkNode", "configurationWithID:updatedFormat:didBecomeLiveForInput:", "v@:q@@",
		    (IMP)sink_configuration, &was)) {
			original_sink_config = (sink_config_fn)was;
		}
		if (replace("BWImageQueueSinkNode", "imageQueueSlot", "I@:", (IMP)sink_slot, &was)) {
			original_sink_slot = (unsigned (*)(id, SEL))was;
		}
		if (replace("BWImageQueueSinkNode", "renderSampleBuffer:forInput:", "v@:^{}@", (IMP)image_queue_render, &was)) {
			original_image_queue_render = (image_queue_render_fn)was;
			say("hakios: cameracaptured: BWImageQueueSinkNode -renderSampleBuffer:forInput: hooked\n");
		}
		if (replace("BWImageQueueSinkNode", "_ensureImageQueue", "v@:", (IMP)ensure_image_queue, &was)) {
			original_ensure_image_queue = (ensure_image_queue_fn)was;
			say("hakios: cameracaptured: BWImageQueueSinkNode -_ensureImageQueue hooked\n");
		}
	}
	{
		Class cls = objc_getClass("FigCaptureSinkPipeline");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("initWithGraph:name:sinkID:")) : NULL;

		if (m != NULL && types_are(m, "@@:@@@")) {
			original_sink_pipeline_init = (pipeline_init_fn)method_setImplementation(m, (IMP)sink_pipeline_init);
			say("hakios: cameracaptured: FigCaptureSinkPipeline -initWithGraph:name:sinkID: hooked\n");
		} else {
			say("hakios: cameracaptured: no FigCaptureSinkPipeline -initWithGraph:name:sinkID: of type @@:@@@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		cls = objc_getClass("FigCapturePipeline");
		m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("initWithGraph:name:")) : NULL;
		if (m != NULL && types_are(m, "@@:@@")) {
			original_base_pipeline_init = (pipeline_init2_fn)method_setImplementation(m, (IMP)base_pipeline_init);
			say("hakios: cameracaptured: FigCapturePipeline -initWithGraph:name: hooked\n");
		} else {
			say("hakios: cameracaptured: no FigCapturePipeline -initWithGraph:name: of type @@:@@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class cls = objc_getClass("BWGraph");
		Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName("setErrorStatus:")) : NULL;

		if (m != NULL && types_are(m, "v@:i")) {
			original_set_error_status = (status_fn)method_setImplementation(m, (IMP)set_error_status);
			say("hakios: cameracaptured: BWGraph -setErrorStatus: hooked\n");
		} else {
			say("hakios: cameracaptured: no BWGraph -setErrorStatus: of type v@:i (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	register_hevc_encoder();
	{
		IMP was;

		if (replace("FigCaptureSourceAttributes", "deviceType", "i@:", (IMP)device_type, &was)) {
			original_device_type = (attribute_getter)was;
		}
		if (replace("FigCaptureSourceAttributes", "position", "i@:", (IMP)position, &was)) {
			original_position = (attribute_getter)was;
		}
		if (replace("FigCaptureSourceAttributes", "sourceType", "i@:", (IMP)source_type, &was)) {
			original_source_type = (attribute_getter)was;
		}
	}
	hook_source_registration();
	hook_source_manager();
    {
        Class attributes = objc_getClass("FigCaptureSourceAttributes");

        if (attributes != NULL && class_addMethod(attributes, sel_registerName("portType"), (IMP)attributes_port_type, "@@:")) {
            say("hakios: cameracaptured: FigCaptureSourceAttributes given -portType\n");
        }
    }
	{
		IMP was;

		if (replace("FigCapturePreviewSinkPipeline", "videoThumbnailSinkOutput", "@@:", (IMP)thumbnail_output, &was)) {
			original_thumbnail_output = (id (*)(id, SEL))was;
		}
		if (replace("FigCapturePreviewSinkPipeline",
		    "initWithConfiguration:sourcePreviewOutput:sourceSensorRawPreviewOutput:sourceHueMapPreviewOutput:imageQueueSinkNode:graph:name:inferenceScheduler:captureDevice:previewTapDelegate:zoomPIPOverlayDelegate:personalPhotographerCaptureDelegate:sourceStillImageOutputsByPortType:",
		    "@@:@@@@@@@@@@@@@", (IMP)preview_init, &was)) {
			original_preview_init = (preview_init_fn)was;
		}
	}
	{
		IMP was;
		bool b2 = replace("NSBundle", "URLForResource:withExtension:", "@@:@@", (IMP)bundle_url2, &was);

		if (b2) {
			original_bundle_url2 = (bundle_url2_fn)was;
		}
		bool b3 = replace("NSBundle", "URLForResource:withExtension:subdirectory:", "@@:@@@", (IMP)bundle_url3, &was);

		if (b3) {
			original_bundle_url3 = (bundle_url3_fn)was;
		}
		bool flat = replace_class_method("FigCaptureFlatPlist", "flatPlistWithContentsOfURL:", "@@:@", (IMP)flat_plist, &was);

		if (flat) {
			original_flat_plist = (url_read_fn)was;
		}
		bool dict = replace_class_method("NSDictionary", "dictionaryWithContentsOfURL:", "@@:@", (IMP)dictionary_url, &was);

		if (dict) {
			original_dictionary_url = (url_read_fn)was;
		}
		say("hakios: cameracaptured: the camera plist hooks: bundle %d %d, flat %d, dictionary %d\n", b2, b3, flat, dict);
	}
{
        IMP was;

        if (replace("FigCaptureSourceStreamsContainer", "dealloc", "v@:", (IMP)container_dealloc, &was)) {
            original_container_dealloc = (void (*)(id, SEL))was;
        }
        say("hakios: cameracaptured: the source node hooks %u\n", hook_output_getters());
        say("hakios: cameracaptured: the getter hooks %u\n", hook_named_getters());
        bool bid = replace_class_now("NSBundle", "bundleWithIdentifier:", "@@:@", (IMP)bundle_with_identifier,
            (IMP *)&original_bundle_with_identifier);
        char model[64] = "";
        size_t size = sizeof(model) - 1;

        (void)sysctlbyname("hw.model", model, &size, NULL, 0);
        say("hakios: cameracaptured: the camera bundle hook %d; hw.model %s\n", bid, model[0] != 0 ? model : "?");
    }
	/*
	 * Which methods the source's attributes have, for the device type and position AVCaptureFigVideoDevice
	 * makes of them: logged now (names and types), so the next hook knows what to replace.
	 */
	{
		static const char *const classes[] = { "FigCaptureSourceAttributes", "FigCaptureSource" };
		static const char *const names[] = { "deviceType", "position", "sourceType", "sensorID", "uniqueID", "portType" };

		for (unsigned i = 0; i < sizeof(classes) / sizeof(classes[0]); i++) {
			Class cls = objc_getClass(classes[i]);

			for (unsigned n = 0; n < sizeof(names) / sizeof(names[0]); n++) {
				Method m = cls != NULL ? class_getInstanceMethod(cls, sel_registerName(names[n])) : NULL;

				if (m != NULL) {
					say("hakios: cameracaptured: %s has -%s, type %s\n", classes[i], names[n], method_getTypeEncoding(m));
				}
			}
		}
	}
	say("hakios: cameracaptured: the camera is the kernel's (/dev/hakios-camera)\n");
}

/*
 * The Preview Scaler (a BWPixelTransferNode of the preview sink, crop mode 1) crops each buffer to the rect in its
 * metadata ("FinalCropRect"), which the preview stitcher wrote NaN (its camera information has no base zoom factor
 * here): the transfer from a NaN rect is -21774 and the preview stays dark. In crop mode 0 the node takes the whole
 * buffer: the preview is the camera's picture as it is, its overscan included, but a picture.
 */
typedef void (*crop_mode_fn)(id, SEL, int);
static crop_mode_fn original_set_crop_mode;

/*
 * The stitcher, passed by (below), also turned the camera's landscape buffer (4032x3024) into the preview's
 * portrait (828x1792), by the rotation the graph gives it (setRotationDegrees:). Passed by, the Preview Scaler
 * scaled the landscape buffer into the portrait one and wrote only bands of it: the rest of each frame stayed the
 * YCbCr black of an unwritten buffer (logs/054046-run.log, fb_yuv's profile). The rotation is handed to the
 * Preview Scaler instead.
 */
typedef void (*rotation_fn)(id, SEL, int);
static rotation_fn original_stitcher_rotation;
static int stitcher_rotation = -1;

static void
stitcher_set_rotation(id self, SEL sel, int degrees)
{
	stitcher_rotation = degrees;
	original_stitcher_rotation(self, sel, degrees);
}

static void
set_crop_mode(id self, SEL sel, int mode)
{
	static int told;

	if (mode == 1 && !told) {
		told = 1;
		say("hakios: cameracaptured: a pixel transfer's crop mode 1 (the buffer's FinalCropRect) taken as 0\n");
	}
	original_set_crop_mode(self, sel, mode == 1 ? 0 : mode);
	if (mode == 1) {
		SEL rotate = sel_registerName("setRotationDegrees:");
		int degrees = stitcher_rotation >= 0 ? stitcher_rotation : 90;

		if (class_respondsToSelector(object_getClass(self), rotate)) {
			((void (*)(id, SEL, int))objc_msgSend)(self, rotate, degrees);
			say("hakios: cameracaptured: the Preview Scaler turns the camera's buffer by %d degrees (the stitcher's, which is "
			    "passed by%s)\n", degrees, stitcher_rotation >= 0 ? "" : "; none given yet: 90");
		} else {
			say("hakios: cameracaptured: the Preview Scaler has no setRotationDegrees: the preview stays unturned\n");
		}
	}
}

static void
preview_path(void)
{
	IMP crop, rotation;

	if (replace("BWPreviewStitcherNode", "setRotationDegrees:", "v@:i", (IMP)stitcher_set_rotation, &rotation)) {
		original_stitcher_rotation = (rotation_fn)rotation;
	}

	if (replace("BWPixelTransferNode", "setCropMode:", "v@:i", (IMP)set_crop_mode, &crop)) {
		original_set_crop_mode = (crop_mode_fn)crop;
	}
}

/* the graph's timeout chain: the wait, the timeout, and the offending nodes it names */
typedef void (*attr_timeout_fn)(id, SEL, BOOL);
static attr_timeout_fn original_attr_timeout;
static void
attr_timeout_hook(id self, SEL sel, BOOL stopping)
{
	say("hakios: cameracaptured: the graph's attribute timeout begins (stopping %d)\n", (int)stopping);
	original_attr_timeout(self, sel, stopping);
	say("hakios: cameracaptured: the graph's attribute timeout ends\n");
}

typedef void (*graph_wait_fn)(id, SEL);
static graph_wait_fn original_graph_wait;
static void
graph_wait_hook(id self, SEL sel)
{
	say("hakios: cameracaptured: waiting for the graph's start or commit to complete\n");
	original_graph_wait(self, sel);
	say("hakios: cameracaptured: the graph's start or commit is complete\n");
}

static bool timeout_hooked, attr_hooked, wait_hooked;

/*
 * The start group is entered for every sink and left by the block
 * notifyWhenConfigurationID:becomesLive: keeps until the sink is live. The QuickTime
 * movie sink never becomes live (its chain stops above it), so for it the block is
 * called at once -- once per block, a dispatch_group_leave twice would crash -- and the
 * original is not called (it would keep the block for ever).
 */
struct block_layout { void *isa; int flags; int reserved; void (*invoke)(void *); };
extern void *_Block_copy(const void *);
extern void _Block_release(const void *);

struct block_call { void *block; const char *what; long long configuration; };
static void
block_call_run(void *context)
{
	struct block_call *call = context;
	void (*invoke)(void *) = ((struct block_layout *)call->block)->invoke;

	say("hakios: cameracaptured:   the copied block %p (invoke %p) is called now: %s, configuration %lld\n",
	    call->block, (void *)invoke, call->what, call->configuration);
	invoke(call->block);
	_Block_release(call->block);
	free(call);
}

/* a little later: the caller of the notify has returned, and the group is left off its stack */
static void
call_block_later(id block, const char *what, long long configuration)
{
	struct block_call *call = malloc(sizeof(*call));

	if (call == NULL) {
		return;
	}
	call->block = _Block_copy(block);
	call->what = what;
	call->configuration = configuration;
	if (call->block == NULL) {
		free(call);
		return;
	}
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 20 * NSEC_PER_MSEC), dispatch_get_global_queue(QOS_CLASS_DEFAULT, 0),
	    call, block_call_run);
}
static id blocks_done[16];
static unsigned blocks_done_count;

static bool
block_was_done(id block)
{
	for (unsigned i = 0; i < blocks_done_count; i++) {
		if (blocks_done[i] == block) {
			return true;
		}
	}
	return false;
}

typedef void (*notify_fn)(id, SEL, long long, id);
struct notify_owner { Class cls; SEL sel; IMP original; bool has_config; };
static struct notify_owner notify_owners[24];
static unsigned notify_owner_count;

static void
notify_hook(id self, SEL sel, long long configuration, id block)
{
	Class qt = objc_getClass("BWQuickTimeMovieFileSinkNode");
	BOOL is_qt = qt != NULL && ((BOOL (*)(id, SEL, Class))objc_msgSend)(self, sel_registerName("isKindOfClass:"), qt);

	Ivar live = class_getInstanceVariable(object_getClass(self), "_liveConfigurationID");
	long long live_id = -1;

	if (live != NULL) {
		memcpy(&live_id, (char *)self + ivar_getOffset(live), sizeof(live_id));
	}
	say("hakios: cameracaptured: notifyWhenConfigurationID:%lld becomesLive: %s, quicktime %d, live ID %lld, block %s\n",
	    configuration, object_getClassName(self), (int)is_qt, live_id, block != NULL ? "set" : "nil");
	if (is_qt) {
		if (block != NULL && !block_was_done(block) && blocks_done_count < 16) {
			blocks_done[blocks_done_count++] = block;
			call_block_later(block, "becomesLive", configuration);
		}
		return;
	}
	for (Class c = object_getClass(self); c != Nil; c = class_getSuperclass(c)) {
		for (unsigned i = 0; i < notify_owner_count; i++) {
			if (notify_owners[i].cls == c && notify_owners[i].sel == sel && notify_owners[i].has_config) {
				((notify_fn)notify_owners[i].original)(self, sel, configuration, block);
				return;
			}
		}
	}
	say("hakios: cameracaptured: notifyWhenConfigurationID: no original for %s\n", object_getClassName(self));
}

/* notifyWhenActive: / notifyWhenIdle: take only the block */
typedef void (*notify_state_fn)(id, SEL, id);
static void
notify_state_hook(id self, SEL sel, id block)
{
	Class qt = objc_getClass("BWQuickTimeMovieFileSinkNode");
	BOOL is_qt = qt != NULL && ((BOOL (*)(id, SEL, Class))objc_msgSend)(self, sel_registerName("isKindOfClass:"), qt);

	say("hakios: cameracaptured: -%s: %s, quicktime %d, block %s\n", sel_getName(sel), object_getClassName(self),
	    (int)is_qt, block != NULL ? "set" : "nil");
	if (is_qt) {
		const char *name = sel_getName(sel);

		if (strcmp(name, "notifyWhenIdle:") == 0) {
			/* (the idle block is the graph's guarantee that the pipeline queues are drained: only registered) */
			for (unsigned i = 0; i < notify_owner_count; i++) {
				if (notify_owners[i].sel == sel && !notify_owners[i].has_config) {
					((notify_state_fn)notify_owners[i].original)(self, sel, block);
					break;
				}
			}
			return;
		}
		if (block != NULL && !block_was_done(block) && blocks_done_count < 16) {
			blocks_done[blocks_done_count++] = block;
			call_block_later(block, name, 0);
		}
		return;
	}
	for (Class c = object_getClass(self); c != Nil; c = class_getSuperclass(c)) {
		for (unsigned i = 0; i < notify_owner_count; i++) {
			if (notify_owners[i].cls == c && notify_owners[i].sel == sel && !notify_owners[i].has_config) {
				((notify_state_fn)notify_owners[i].original)(self, sel, block);
				return;
			}
		}
	}
	say("hakios: cameracaptured: -%s: no original for %s\n", sel_getName(sel), object_getClassName(self));
}

typedef void (*mrc_render_fn)(id, SEL, void *, id);
static mrc_render_fn original_mrc_render;
static void
mrc_render(id self, SEL sel, void *sample, id input)
{
	Ivar ivar = class_getInstanceVariable(object_getClass(self), "_sampleBufferProcessor");
	id processor = ivar != NULL ? object_getIvar(self, ivar) : NULL;
	static unsigned told;

	if (ivar != NULL && processor == NULL) {
		if (told++ < 8) {
			say("hakios: cameracaptured: BWMRCNode has no sample buffer processor: the buffer is dropped\n");
		}
		return;
	}
	if (ivar == NULL && told++ < 1) {
		say("hakios: cameracaptured: BWMRCNode has no _sampleBufferProcessor ivar: the guard cannot hold\n");
	}
	original_mrc_render(self, sel, sample, input);
}

typedef int (*int_getter_fn)(id, SEL);
static int_getter_fn original_source_state;
static int
source_state(id self, SEL sel)
{
	int state = original_source_state(self, sel);
	static unsigned told;

	if (told++ < 8) {
		say("hakios: cameracaptured: %s -sourceStartState = %d\n", object_getClassName(self), state);
	}
	return state;
}

typedef void (*bool_setter_fn)(id, SEL, BOOL);
static bool_setter_fn original_transition_state;
static void
transition_state(id self, SEL sel, BOOL stopping)
{
	say("hakios: cameracaptured: %s -transitionStateForMakeOutputsLiveWithWillBeStoppedImmediately:%d\n",
	    object_getClassName(self), (int)stopping);
	original_transition_state(self, sel, stopping);
}

/* the movie sink's inputs, as they are: what it has connected and what it does not */
static void
dump_inputs(id node, const char *label)
{
	id inputs = attribute_of(node, "inputs");
	long count = inputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(inputs, sel_registerName("count")) : -1;

	say("hakios: cameracaptured: %s inputs: %ld\n", label, count);
	for (long j = 0; j < count && j < 12; j++) {
		id input = ((id (*)(id, SEL, long))objc_msgSend)(inputs, sel_registerName("objectAtIndex:"), j);

		say("hakios: cameracaptured:   %ld %s %s\n", j, object_getClassName(input), object_text(input));
	}
}

/* the movie sink says it has a non-live configuration for ever: say NO, the photograph does not need it */
typedef BOOL (*bool_method_fn)(id, SEL);
static bool_method_fn original_qt_has_nonlive;
static BOOL
qt_has_nonlive(id self, SEL sel)
{
	BOOL was = original_qt_has_nonlive(self, sel);
	static unsigned told;

	if (told++ < 8) {
		say("hakios: cameracaptured: BWQuickTimeMovieFileSinkNode -hasNonLiveConfigurationChanges = %d -> NO\n", (int)was);
		dump_inputs(self, "BWQuickTimeMovieFileSinkNode");
	}
	return NO;
}

typedef void (*live_method_fn)(id, SEL);
static live_method_fn original_qt_prepare, original_source_make_live, original_source_prepare;
static void
qt_prepare(id self, SEL sel)
{
	static unsigned told;

	if (told++ < 4) {
		say("hakios: cameracaptured: BWQuickTimeMovieFileSinkNode -prepareForCurrentConfigurationToBecomeLive: begins\n");
		dump_inputs(self, "BWQuickTimeMovieFileSinkNode");
	}
	original_qt_prepare(self, sel);
	if (told <= 4) {
		say("hakios: cameracaptured: BWQuickTimeMovieFileSinkNode -prepareForCurrentConfigurationToBecomeLive: ends\n");
	}
}

static void
source_make_live(id self, SEL sel)
{
	say("hakios: cameracaptured: %s -makeCurrentConfigurationLive: begins\n", object_getClassName(self));
	original_source_make_live(self, sel);
	say("hakios: cameracaptured: %s -makeCurrentConfigurationLive: ends\n", object_getClassName(self));
}

static void
source_prepare(id self, SEL sel)
{
	say("hakios: cameracaptured: %s -prepareForCurrentConfigurationToBecomeLive: begins\n", object_getClassName(self));
	original_source_prepare(self, sel);
	say("hakios: cameracaptured: %s -prepareForCurrentConfigurationToBecomeLive: ends\n", object_getClassName(self));
}

typedef void (*did_become_live_fn)(id, SEL, long long, id, id);
static did_become_live_fn original_qt_did_become_live;
static void
qt_did_become_live(id self, SEL sel, long long configuration, id format, id input)
{
	say("hakios: cameracaptured: BWQuickTimeMovieFileSinkNode -configurationWithID:%lld updatedFormat:%s didBecomeLiveForInput:%s\n",
	    configuration, object_text(format), object_text(input));
	original_qt_did_become_live(self, sel, configuration, format, input);
}

/* the session's still image coordinator preparing a photograph: the first step of the request */
typedef void (*will_prepare_fn)(id, SEL, id, id, BOOL);
static will_prepare_fn original_will_prepare;
static void
will_prepare_hook(id self, SEL sel, id coordinator, id settings, BOOL client_initiated)
{
	say("hakios: cameracaptured: still image: -stillImageCoordinator:willPrepareStillImageCaptureWithSettings: coordinator %s, settings %s, client initiated %d\n",
	    object_text(coordinator), object_text(settings), (int)client_initiated);
	original_will_prepare(self, sel, coordinator, settings, client_initiated);
}

/*
 * The timeout method is not in BWGraph's method list, so it is hooked where it is: its entry,
 * after the null-self guard, is three instructions (pacibsp, the frame, a pair saved). They are
 * replaced by a branch to timeout_entry (adrp/add/br, all within 4 GB), and the hook prints the
 * description, the brief reason and the offending nodes, then returns to the call site as if the
 * timeout had returned (the graph goes on instead of trapping).
 */
/* is there a readable page at this address (asked of the VM, never by reading it first)? */
static bool
readable(uintptr_t at)
{
	vm_address_t page = at & ~(uintptr_t)(vm_page_size - 1);
	vm_size_t size = 0;
	vm_region_basic_info_data_64_t info;
	mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
	mach_port_t object = MACH_PORT_NULL;

	if (vm_region_64(mach_task_self(), &page, &size, VM_REGION_BASIC_INFO_64, (vm_region_info_t)&info, &count,
	    &object) != KERN_SUCCESS) {
		return false;
	}
	return at >= page && at + sizeof(uintptr_t) <= page + size && (info.protection & VM_PROT_READ) != 0;
}

/*
 * A description only when the pointer is surely an object's: its page is readable, and so is
 * the page of the word its isa would be. Data pointers may be signed, so the pointer is tried
 * as it is and stripped with the data keys. Anything else is the address in hex -- the timeout's
 * arguments are not all objects (v112: one was 1, and description on it took far 1).
 */
static const char *
safe_object_text(void *pointer)
{
	static char buffers[4][64];
	static unsigned n;
	char *hex = buffers[n++ % 4];
	uintptr_t at = (uintptr_t)pointer;
	uintptr_t tries[3] = { at, (uintptr_t)ptrauth_strip(pointer, ptrauth_key_asda),
		(uintptr_t)ptrauth_strip(pointer, ptrauth_key_asia) };

	for (unsigned i = 0; i < 3; i++) {
		uintptr_t tried = tries[i];

		if (tried >= 0x100000000ULL && readable(tried) && readable(*(uintptr_t *)tried)) {
			return object_text((id)tried);
		}
	}
	snprintf(hex, 64, "%#lx (page %s, isa page %s)", (unsigned long)at, readable(at) ? "readable" : "not",
	    at >= 0x100000000ULL && readable(at) ? (readable(*(uintptr_t *)at) ? "readable" : "not") : "not asked");
	return hex;
}

/* the private wait, entered by an inline patch: it is void, and nothing after it is done here */
static void
wait_bypass_entry(id self, SEL sel)
{
	static unsigned told;
	dispatch_group_t group = self != NULL ? *(dispatch_group_t *)((char *)self + 0xb0) : NULL;
	const char *which = "_startGroup";

	if (group == NULL && self != NULL) {
		group = *(dispatch_group_t *)((char *)self + 0xb8);
		which = "_commitGroup";
	}
	if (told++ < 4) {
		say("hakios: cameracaptured: _waitForStartOrCommitToComplete bypassed (inline patch), %s %p\n", which, group);
	}
	if (group != NULL) {
		/* (not released: the blocks that would leave it may run after this; a leaked group is safer) */
		*(void **)((char *)self + (strcmp(which, "_startGroup") == 0 ? 0xb0 : 0xb8)) = NULL;
	}
}

static void
timeout_entry(id self, SEL sel, id description, id arg3, id arg4)
{
	uintptr_t from = (uintptr_t)__builtin_return_address(0);
	void *frames[16];
	int frame_count;

	/* the raw registers first: nothing is read through them before this line */
	say("hakios: cameracaptured: TIMEOUT ENTRY: self %lx sel %lx description %lx arg3 %lx arg4 %lx from %lx\n",
	    (unsigned long)self, (unsigned long)sel, (unsigned long)description, (unsigned long)arg3, (unsigned long)arg4,
	    (unsigned long)from);
	dump_graph_groups(self, "timeout entry");
	say("hakios: cameracaptured:   description %s\n", safe_object_text(description));
	say("hakios: cameracaptured:   arg3 %s\n", safe_object_text(arg3));
	if (readable((uintptr_t)arg3) && readable((uintptr_t)arg3 + 56)) {
		const uint64_t *words = (const uint64_t *)arg3;

		say("hakios: cameracaptured:   arg3's 64 bytes: %016llx %016llx %016llx %016llx %016llx %016llx %016llx %016llx\n",
		    (unsigned long long)words[0], (unsigned long long)words[1], (unsigned long long)words[2],
		    (unsigned long long)words[3], (unsigned long long)words[4], (unsigned long long)words[5],
		    (unsigned long long)words[6], (unsigned long long)words[7]);
	}
	{
		static bool tried;
		uintptr_t slide = cache_slide();

		if (!tried && slide != 0 && self != NULL) {
			typedef id (*collect_fn)(id, SEL, BOOL);
			collect_fn collect = (collect_fn)(slide + 0x1b109db98UL);
			id nodes = collect(self, sel_registerName("_collectOffendingNodesAfterGraphTimeoutWithStopping:"), YES);

			tried = true;
			say("hakios: cameracaptured:   collected %s\n", safe_object_text(nodes));
			if (nodes != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(nodes, sel_registerName("respondsToSelector:"),
			    sel_registerName("count"))) {
				long count = ((long (*)(id, SEL))objc_msgSend)(nodes, sel_registerName("count"));

				say("hakios: cameracaptured:   collected count %ld\n", count);
				for (long j = 0; j < count && j < 10; j++) {
					id node = ((id (*)(id, SEL, long))objc_msgSend)(nodes, sel_registerName("objectAtIndex:"), j);

					say("hakios: cameracaptured:     %ld %s %s\n", j, object_getClassName(node),
					    object_text(attribute_of(node, "name")));
				}
			}
		}
	}
	frame_count = backtrace(frames, 16);
	say("hakios: cameracaptured:   backtrace (%d):\n", frame_count);
	for (int i = 0; i < frame_count; i++) {
		say("hakios: cameracaptured:     %d %lx\n", i, (unsigned long)(uintptr_t)frames[i]);
	}
}

static uint32_t
arm64_adrp(unsigned rd, uintptr_t at, uintptr_t target)
{
	int64_t pages = ((int64_t)(target & ~(uintptr_t)0xfff) - (int64_t)(at & ~(uintptr_t)0xfff)) >> 12;
	uint32_t imm = (uint32_t)(pages & 0x1fffff);

	return 0x90000000u | ((imm & 3) << 29) | (((imm >> 2) & 0x7ffff) << 5) | rd;
}

static uint32_t
arm64_add_imm(unsigned rd, unsigned rn, unsigned imm12)
{
	return 0x91000000u | ((imm12 & 0xfff) << 10) | (rn << 5) | rd;
}

static void
patch_timeout_entry(void)
{
	static bool tried;
	uintptr_t slide = cache_slide(), at, target, page;
	uint32_t *words, patch[3];
	int64_t delta;
	kern_return_t kr;

	if (tried) {
		return;
	}
	tried = true;
	if (slide == 0) {
		say("hakios: cameracaptured: no slide: the timeout entry is left alone\n");
		return;
	}
	at = slide + 0x1b0efaad4UL;
	target = (uintptr_t)ptrauth_strip((void *)timeout_entry, ptrauth_key_function_pointer);
	words = (uint32_t *)at;
	if (words[0] != 0xd503237fu || words[1] != 0xd10243ffu || words[2] != 0xa90657f6u) {
		say("hakios: cameracaptured: the timeout entry is not the expected code (%08x %08x %08x): left alone\n",
		    words[0], words[1], words[2]);
		return;
	}
	delta = (int64_t)(target & ~(uintptr_t)0xfff) - (int64_t)(at & ~(uintptr_t)0xfff);
	if (delta > (int64_t)(0xfffffULL << 12) || delta < -(int64_t)(0x100000ULL << 12)) {
		say("hakios: cameracaptured: the timeout entry is out of reach (%p from %p): left alone\n", (void *)target,
		    (void *)at);
		return;
	}
	patch[0] = arm64_adrp(16, at, target);
	patch[1] = arm64_add_imm(16, 16, (unsigned)(target & 0xfff));
	patch[2] = 0xd61f0200u;                  /* br x16 */
	page = at & ~(uintptr_t)(vm_page_size - 1);
	kr = vm_protect(mach_task_self(), (vm_address_t)page, vm_page_size, 0,
	    VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
	if (kr != KERN_SUCCESS) {
		say("hakios: cameracaptured: the timeout entry's page cannot be written (%d): left alone\n", kr);
		return;
	}
	words[0] = patch[0];
	words[1] = patch[1];
	words[2] = patch[2];
	vm_protect(mach_task_self(), (vm_address_t)page, vm_page_size, 0, VM_PROT_READ | VM_PROT_EXECUTE);
	sys_icache_invalidate((void *)at, 12);
	say("hakios: cameracaptured: the timeout entry patched to %p (from %p)\n", (void *)target, (void *)at);
}

/* the same for _waitForStartOrCommitToComplete: its first three instructions go, a branch to the bypass comes */
static void
patch_wait_entry(void)
{
	static bool tried;
	uintptr_t slide = cache_slide(), at, target, page;
	uint32_t *words, patch[3];
	int64_t delta;
	kern_return_t kr;

	if (tried) {
		return;
	}
	tried = true;
	if (slide == 0) {
		say("hakios: cameracaptured: no slide: the wait entry is left alone\n");
		return;
	}
	at = slide + 0x1b0bfae50UL;
	target = (uintptr_t)ptrauth_strip((void *)wait_bypass_entry, ptrauth_key_function_pointer);
	words = (uint32_t *)at;
	if (words[0] != 0xd503237fu || words[1] != 0xd10483ffu || words[2] != 0xa90d67fau) {
		say("hakios: cameracaptured: the wait entry is not the expected code (%08x %08x %08x): left alone\n",
		    words[0], words[1], words[2]);
		return;
	}
	delta = (int64_t)(target & ~(uintptr_t)0xfff) - (int64_t)(at & ~(uintptr_t)0xfff);
	if (delta > (int64_t)(0xfffffULL << 12) || delta < -(int64_t)(0x100000ULL << 12)) {
		say("hakios: cameracaptured: the wait entry is out of reach (%p from %p): left alone\n", (void *)target,
		    (void *)at);
		return;
	}
	patch[0] = arm64_adrp(16, at, target);
	patch[1] = arm64_add_imm(16, 16, (unsigned)(target & 0xfff));
	patch[2] = 0xd61f0200u;
	page = at & ~(uintptr_t)(vm_page_size - 1);
	kr = vm_protect(mach_task_self(), (vm_address_t)page, vm_page_size, 0,
	    VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
	if (kr != KERN_SUCCESS) {
		say("hakios: cameracaptured: the wait entry's page cannot be written (%d): left alone\n", kr);
		return;
	}
	words[0] = patch[0];
	words[1] = patch[1];
	words[2] = patch[2];
	vm_protect(mach_task_self(), (vm_address_t)page, vm_page_size, 0, VM_PROT_READ | VM_PROT_EXECUTE);
	sys_icache_invalidate((void *)at, 12);
	say("hakios: cameracaptured: the wait entry patched to %p (from %p)\n", (void *)target, (void *)at);
}

/* the graph's public transitions, for the order of the stop at a photograph */
typedef BOOL (*graph_run_fn)(id, SEL, id *);
static graph_run_fn original_graph_start, original_graph_stop;
static BOOL
graph_start(id self, SEL sel, id *error)
{
	BOOL made = original_graph_start(self, sel, error);

	say("hakios: cameracaptured: BWGraph -start: %d, error %s\n", (int)made,
	    error != NULL && *error != NULL ? error_text(*error) : "none");
	return made;
}
static BOOL
graph_stop(id self, SEL sel, id *error)
{
	say("hakios: cameracaptured: BWGraph -stop: begins\n");
	BOOL made = original_graph_stop(self, sel, error);

	say("hakios: cameracaptured: BWGraph -stop: %d, error %s\n", (int)made,
	    error != NULL && *error != NULL ? error_text(*error) : "none");
	return made;
}

static bool
answers(id object, const char *name)
{
	return ((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, sel_registerName("respondsToSelector:"), sel_registerName(name));
}

/* the node's own ivars whose names tell a state, read by their type (objects by object_getIvar) */
static void
dump_node_ivars(id node, const char *label)
{
	Class cls = object_getClass(node);
	unsigned count = 0;
	Ivar *ivars = class_copyIvarList(cls, &count);
	unsigned said = 0;

	say("hakios: cameracaptured:   %s ivars (%u):\n", label, count);
	for (unsigned i = 0; i < count && said < 24; i++) {
		const char *name = ivar_getName(ivars[i]);
		const char *type = ivar_getTypeEncoding(ivars[i]);
		ptrdiff_t off = ivar_getOffset(ivars[i]);

		if (name == NULL || type == NULL ||
		    (strstr(name, "ive") == NULL && strstr(name, "repared") == NULL && strstr(name, "onfig") == NULL &&
		    strstr(name, "tate") == NULL && strstr(name, "tart") == NULL && strstr(name, "equest") == NULL)) {
			continue;
		}
		said++;
		if (type[0] == '@') {
			id value = object_getIvar(node, ivars[i]);

			say("hakios: cameracaptured:     %s %s = %s %s\n", name, type,
			    value != NULL ? object_getClassName(value) : "nil", object_text(value));
		} else if (type[0] == 'q' || type[0] == 'Q') {
			long long value = 0;

			memcpy(&value, (char *)node + off, sizeof(value));
			say("hakios: cameracaptured:     %s %s = %lld\n", name, type, value);
		} else if (type[0] == 'i' || type[0] == 'I') {
			int value = 0;

			memcpy(&value, (char *)node + off, sizeof(value));
			say("hakios: cameracaptured:     %s %s = %d\n", name, type, value);
		} else if (type[0] == 'c' || type[0] == 'C' || type[0] == 'B') {
			unsigned char value = 0;

			memcpy(&value, (char *)node + off, sizeof(value));
			say("hakios: cameracaptured:     %s %s = %u\n", name, type, value);
		}
	}
	free(ivars);
}

static void
dump_graph_nodes(id graph)
{
	static const char *const lists[] = { "_sourceNodes", "_sinkNodes" };
	id dot = answers(graph, "dotString") ? ((id (*)(id, SEL))objc_msgSend)(graph, sel_registerName("dotString")) : NULL;

	for (unsigned i = 0; i < sizeof(lists) / sizeof(lists[0]); i++) {
		id array = attribute_of(graph, lists[i]);
		long count = array != NULL ? ((long (*)(id, SEL))objc_msgSend)(array, sel_registerName("count")) : -1;

		say("hakios: cameracaptured: graph %s: %ld\n", lists[i], count);
		for (long j = 0; j < count && j < 20; j++) {
			id node = ((id (*)(id, SEL, long))objc_msgSend)(array, sel_registerName("objectAtIndex:"), j);

			say("hakios: cameracaptured:   %s [%s] %s: isLive %d, isPrepared %d, configurationID %lld\n", object_getClassName(node),
			    class_getImageName(object_getClass(node)) != NULL ? class_getImageName(object_getClass(node)) : "?",
			    object_text(attribute_of(node, "name")), answers(node, "isLive") ? (int)(BOOL)((BOOL (*)(id, SEL))objc_msgSend)(node, sel_registerName("isLive")) : -1,
			    answers(node, "isPrepared") ? (int)(BOOL)((BOOL (*)(id, SEL))objc_msgSend)(node, sel_registerName("isPrepared")) : -1,
			    answers(node, "configurationID") ? (long long)((long long (*)(id, SEL))objc_msgSend)(node, sel_registerName("configurationID")) : -1LL);
			dump_node_ivars(node, object_getClassName(node));
		}
	}
	say("hakios: cameracaptured: graph dotString: %s\n", dot != NULL ? object_text(dot) : "nil");
}

static void (*original_wait_public)(id, SEL);
static void
say_caller(const char *what)
{
	void *frames[16];
	int count = backtrace(frames, 16);

	say("hakios: cameracaptured: %s caller (%d frames):\n", what, count);
	for (int i = 0; i < count; i++) {
		say("hakios: cameracaptured:   %d %lx\n", i, (unsigned long)(uintptr_t)frames[i]);
	}
}

static void
dump_graph_groups(id graph, const char *where)
{
	static const struct { const char *name; ptrdiff_t fallback; } slots[] = {
		{ "_inflightConfigurationID", 0x90 }, { "_sourceNodesStartGroup", 0x98 }, { "_startGroup", 0xb0 },
		{ "_commitGroup", 0xb8 }, { "_graphStateTransitionTimeoutSeconds", 0x130 },
	};
	Class cls = object_getClass(graph);

	say("hakios: cameracaptured: graph groups at %s:", where);
	for (unsigned i = 0; i < sizeof(slots) / sizeof(slots[0]); i++) {
		Ivar ivar = class_getInstanceVariable(cls, slots[i].name);
		ptrdiff_t off = ivar != NULL ? ivar_getOffset(ivar) : slots[i].fallback;
		uint64_t value = 0;

		memcpy(&value, (char *)graph + off, sizeof(value));
		say(" %s=%#llx", slots[i].name, (unsigned long long)value);
	}
	say("\n");
}

static void
graph_wait_public(id self, SEL sel)
{
	static unsigned told;
	uint64_t began = now_ms();

	if (told++ < 5) {
		say("hakios: cameracaptured: waitForStartOrCommitToComplete begins, timeout %d s\n",
		    (int)(long)((long (*)(id, SEL))objc_msgSend)(self, sel_registerName("graphStateTransitionTimeoutSeconds")));
		dump_graph_nodes(self);
		dump_graph_groups(self, "wait begin");
		say_caller("waitForStartOrCommitToComplete");
	}
	original_wait_public(self, sel);
	if (told <= 5) {
		dump_graph_groups(self, "wait end");
		say("hakios: cameracaptured: waitForStartOrCommitToComplete ends after %llu ms\n",
		    (unsigned long long)(now_ms() - began));
	}
}

static void (*original_wait_stopping)(id, SEL, BOOL);
static void
graph_wait_stopping(id self, SEL sel, BOOL stopping)
{
	static unsigned told;
	uint64_t began = now_ms();

	if (told++ < 5) {
		say("hakios: cameracaptured: waitForStartOrCommitToComplete (will be stopped immediately %d) begins, timeout %d s\n",
		    (int)stopping, (int)(long)((long (*)(id, SEL))objc_msgSend)(self, sel_registerName("graphStateTransitionTimeoutSeconds")));
		dump_graph_nodes(self);
		dump_graph_groups(self, "wait (stopping) begin");
		say_caller("waitForStartOrCommitToComplete (stopping)");
	}
	{
		static unsigned skipped;

		if (stopping && skipped < 2 && boot_arg("camnowait=1")) {
			skipped++;
			say("hakios: cameracaptured: not waiting for the graph's start or commit (camnowait=1): the caller goes on\n");
			return;
		}
	}
	original_wait_stopping(self, sel, stopping);
	if (told <= 5) {
		say("hakios: cameracaptured: waitForStartOrCommitToComplete (stopping) ends after %llu ms\n",
		    (unsigned long long)(now_ms() - began));
	}
}

/*
 * At the commit that may trap: the graph's own class is named and its methods listed once, and the
 * timeout chain is hooked by name if it is there now (the class's category may come later than
 * the scans; the crash is in it, so it is there by this commit).
 */
static void
try_timeout_hooks(id graph)
{
	static bool dumped;
	Class cls = graph != NULL ? object_getClass(graph) : objc_getClass("BWGraph");

	if (cls == Nil) {
		return;
	}
	if (!dumped) {
		unsigned count = 0;
		Method *methods = class_copyMethodList(cls, &count);
		Class super = class_getSuperclass(cls);

		dumped = true;
		say("hakios: cameracaptured: the graph is a %s (%u method(s)), its superclass %s\n", class_getName(cls), count,
		    super != NULL ? class_getName(super) : "none");
		for (unsigned i = 0; i < count; i++) {
			say("hakios: cameracaptured:   -%s type %s\n", sel_getName(method_getName(methods[i])),
			    method_getTypeEncoding(methods[i]));
		}
		free(methods);
	}
	if (!timeout_hooked) {
		IMP was = NULL;

		if (replace_any(class_getName(cls),
		    "_timedOutWaitingForOperationToCompleteWithDescription:briefReason:offendingNodes:", (IMP)graph_timeout, &was)) {
			original_timeout = (timeout_fn)was;
			timeout_hooked = true;
		}
	}
	if (!attr_hooked) {
		IMP was = NULL;

		if (replace_any(class_getName(cls), "_attributeGraphTimeoutWithStopping:", (IMP)attr_timeout_hook, &was)) {
			original_attr_timeout = (attr_timeout_fn)was;
			attr_hooked = true;
		}
	}
	if (!wait_hooked) {
		IMP was = NULL;

		if (replace_any(class_getName(cls), "_waitForStartOrCommitToComplete", (IMP)graph_wait_hook, &was)) {
			original_graph_wait = (graph_wait_fn)was;
			wait_hooked = true;
		}
	}
	patch_timeout_entry();
	if (boot_arg("camwaitpatch=1")) {
		patch_wait_entry();
	}
	if (original_wait_public == NULL) {
		replace("BWGraph", "waitForStartOrCommitToComplete", "v@:", (IMP)graph_wait_public, (IMP *)&original_wait_public);
	}
	if (original_wait_stopping == NULL) {
		replace("BWGraph", "waitForStartOrCommitToCompleteWithWillBeStoppedImmediately:", "v@:B",
		    (IMP)graph_wait_stopping, (IMP *)&original_wait_stopping);
	}
	if (original_graph_start == NULL) {
		replace("BWGraph", "start:", "B@:^@", (IMP)graph_start, (IMP *)&original_graph_start);
	}
	if (original_graph_stop == NULL) {
		replace("BWGraph", "stop:", "B@:^@", (IMP)graph_stop, (IMP *)&original_graph_stop);
	}
}

/* where the still image request stops: the methods the runtime dump showed (v108) */
enum { LATE_INT, LATE_VOID, LATE_CAPTURE3 };
static const struct { const char *name; int kind; } late_extra[] = {
	{ "initiateStillImageCaptureNowWithSettings:", LATE_INT },
	{ "prepareStillImageCaptureNowWithSettings:", LATE_INT },
	{ "captureStillImageNowWithSettings:", LATE_INT },
	{ "captureStreamWillBeginStillImageCapture:", LATE_VOID },
	{ "captureStreamDidCompleteStillImageCapture:", LATE_VOID },
	{ "captureStillImageNowWithSettings:captureSettings:assetBundle:", LATE_CAPTURE3 },
};

/* methods watched by one hook: the arguments are forwarded as they came, and the class named at install */
struct raw_watch { const char *name; IMP original; bool first_object; unsigned told; };
static struct raw_watch raw_watches[128];
static unsigned raw_watch_count;

static bool
known_hooked(const char *name)
{
	for (unsigned i = 0; i < still_step_count; i++) {
		if (strcmp(still_steps[i].name, name) == 0) return true;
	}
	for (unsigned i = 0; i < int_step_count; i++) {
		if (strcmp(int_steps[i].name, name) == 0) return true;
	}
	for (unsigned i = 0; i < raw_watch_count; i++) {
		if (strcmp(raw_watches[i].name, name) == 0) return true;
	}
	return false;
}

static unsigned long
raw_watch_hook(id self, SEL sel, unsigned long a, unsigned long b, unsigned long c, unsigned long d)
{
	const char *name = sel_getName(sel);

	for (unsigned i = 0; i < raw_watch_count; i++) {
		if (strcmp(raw_watches[i].name, name) == 0) {
			unsigned long made = ((unsigned long (*)(id, SEL, unsigned long, unsigned long, unsigned long,
			    unsigned long))raw_watches[i].original)(self, sel, a, b, c, d);

			if (strstr(name, "setStillImageSceneMonitoringFlashMode") != NULL && raw_watches[i].told < 4) {
				void *frames[14];
				int count = backtrace(frames, 14);

				say("hakios: cameracaptured: still image: -%s caller (%d frames):\n", name, count);
				for (int k = 0; k < count; k++) {
					say("hakios: cameracaptured:   %d %lx\n", k, (unsigned long)(uintptr_t)frames[k]);
				}
			}
			if (raw_watches[i].told++ < 20) {
				if (raw_watches[i].first_object) {
					say("hakios: cameracaptured: still image: -%s(%s) -> %lx\n", name, object_text((id)a), made);
				} else {
					say("hakios: cameracaptured: still image: -%s(0x%lx, 0x%lx, 0x%lx, 0x%lx) -> %lx\n", name,
					    a, b, c, d, made);
				}
			}
			return made;
		}
	}
	return 0;
}

/* can the arguments be forwarded as they came: only integer and pointer ones, at most four */
static bool
watching_type(const char *t, bool *first_object)
{
	unsigned args = 0;
	bool after = false;

	*first_object = false;
	if (t == NULL) {
		return false;
	}
	for (const char *p = t; *p; ) {
		char c;

		if (*p == '"') {
			p++;
			while (*p != '\0' && *p != '"') p++;
			if (*p != '\0') p++;
			continue;
		}
		c = *p++;
		if (c >= '0' && c <= '9') continue;
		if (c == ':') { after = true; continue; }
		if (c == '^' || c == 'r' || c == 'n' || c == 'N' || c == 'o' || c == 'O' || c == 'R' || c == 'V' || c == 'A') continue;
		if (!after) continue;
		if (c == '@' && *p == '?') { p++; args++; continue; }
		if (c == 'f' || c == 'd' || c == 'D' || c == '{' || c == '(' || c == '[' || c == 'b' || c == 'j' || c == '!') {
			return false;
		}
		args++;
		if (args == 1 && c == '@') *first_object = true;
		if (args > 4) return false;
	}
	return args <= 4;
}

/*
 * The earlier steps of a photograph, hooked by what their names carry: the session's still image
 * coordinator and source pipeline, the device's capture methods, and the capture session's own.
 * One raw hook forwards the arguments (the type is checked for that), and each call says the
 * selector and what came back, up to 20 times.
 */
struct generic_class { const char *name; const char *const *parts; unsigned count; };
static const char *const still_parts[] = { "StillImage", "stillImage", "CapturePhoto", "capturePhoto",
	"prepareForStill", "PrepareForStill" };
static const char *const session_parts[] = { "CapturePhoto", "capturePhoto", "StillImage", "stillImage",
	"commitInflight", "updateGraphConfiguration" };
static const char *const live_parts[] = { "prepareForCurrentConfigurationToBecomeLive",
	"hasNonLiveConfigurationChanges", "configurationWithID", "didBecomeLive" };
static const char *const graph_parts[] = { "startDeferredSourceNodesIfNeeded", "cancelDeferredSourceNodeStart",
	"waitForNonDeferredSourceNodesToStart", "DispatchGroup", "BecomesLive", "notify" };
#define PARTS(x) x, sizeof(x) / sizeof(x[0])
static const struct generic_class generic_classes[] = {
	{ "BWFigCaptureSession", PARTS(still_parts) },
	{ "FigCaptureCameraSourcePipeline", PARTS(still_parts) },
	{ "BWMultiStreamCameraSourceNode", PARTS(still_parts) },
	{ "BWMultiStreamCameraSourceNode", PARTS(live_parts) },
	{ "BWFigVideoCaptureDevice", PARTS(still_parts) },
	{ "FigCaptureSession", PARTS(session_parts) },
	{ "BWGraph", PARTS(graph_parts) },
	{ "BWVideoOrientationMetadataNode", PARTS(live_parts) },
	{ "BWFileCoordinatorNode", PARTS(live_parts) },
	{ "BWIrisStagingNode", PARTS(live_parts) },
	{ "BWFanOutNode", PARTS(live_parts) },
	{ "BWNode", PARTS(live_parts) },
	{ "BWNodeInput", PARTS(live_parts) },
	{ "BWNodeOutput", PARTS(live_parts) },
	{ "BWQuickTimeMovieFileSinkNode", PARTS(live_parts) },
	{ "BWStillImageSampleBufferSinkNode", PARTS(live_parts) },
};

/* true when every class named is loaded (so the pass need not be made again) */
static bool
hook_generic(void)
{
	bool all = true;

	for (unsigned g = 0; g < sizeof(generic_classes) / sizeof(generic_classes[0]); g++) {
		Class cls = objc_getClass(generic_classes[g].name);
		unsigned methods_count = 0;
		Method *methods;

		if (cls == NULL) {
			all = false;
			continue;
		}
		methods = class_copyMethodList(cls, &methods_count);
		for (unsigned j = 0; j < methods_count && raw_watch_count < 64; j++) {
			const char *name = sel_getName(method_getName(methods[j]));
			bool want = false, first_object = false;

			for (unsigned k = 0; k < generic_classes[g].count; k++) {
				want = want || strstr(name, generic_classes[g].parts[k]) != NULL;
			}
			if (!want || known_hooked(name) || !watching_type(method_getTypeEncoding(methods[j]), &first_object)) {
				continue;
			}
			raw_watches[raw_watch_count].name = name;
			raw_watches[raw_watch_count].original = method_setImplementation(methods[j], (IMP)raw_watch_hook);
			raw_watches[raw_watch_count].first_object = first_object;
			raw_watches[raw_watch_count].told = 0;
			raw_watch_count++;
			say("hakios: cameracaptured: %s -%s watched, type %s\n", generic_classes[g].name, name,
			    method_getTypeEncoding(methods[j]));
		}
		free(methods);
	}
	return all;
}

/* what the runtime has, when the scan finds nothing: the classes by name, and their methods of interest */
static void
runtime_probe(unsigned scan)
{
	static const char *const wanted[] = { "BWStillImageCoordinatorNode", "BWFigVideoCaptureDevice", "BWGraph",
		"FigCaptureSession" };
	static const char *const parts[] = { "begin", "Begin", "Capture", "capture", "Still", "still", "substate",
		"timedOut", "updateState", "prepare", "Prepare" };
	int count = objc_getClassList(NULL, 0);

	say("hakios: cameracaptured: runtime at scan %u: %d class(es)\n", scan, count);
	for (unsigned i = 0; i < sizeof(wanted) / sizeof(wanted[0]); i++) {
		Class cls = objc_getClass(wanted[i]);
		unsigned methods_count = 0;
		Method *methods;

		if (cls == NULL) {
			say("hakios: cameracaptured:   %s: not loaded\n", wanted[i]);
			continue;
		}
		methods = class_copyMethodList(cls, &methods_count);
		say("hakios: cameracaptured:   %s (%s), %u method(s) of its own\n", wanted[i], class_getName(cls), methods_count);
		for (unsigned j = 0; j < methods_count; j++) {
			const char *name = sel_getName(method_getName(methods[j]));
			bool interesting = false;

			for (unsigned k = 0; k < sizeof(parts) / sizeof(parts[0]); k++) {
				interesting = interesting || strstr(name, parts[k]) != NULL;
			}
			if (interesting) {
				say("hakios: cameracaptured:     -%s type %s\n", name, method_getTypeEncoding(methods[j]));
			}
		}
		free(methods);
	}
}

static uint64_t
now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

/*
 * notifyWhenConfigurationID:becomesLive: is defined by more than one class (the subclasses
 * override it), so every class that has it of its own is hooked, and the original is kept for
 * each: the hook finds self's class in the table.
 */
static void
install_notify_hooks(void)
{
	static bool scanned;
	int count = objc_getClassList(NULL, 0);
	Class *classes;

	if (scanned || objc_getClass("BWQuickTimeMovieFileSinkNode") == NULL || objc_getClass("BWSinkNode") == NULL) {
		return;
	}
	scanned = true;
	if (count <= 0) {
		return;
	}
	classes = malloc(sizeof(Class) * (unsigned)count);
	if (classes == NULL) {
		return;
	}
	count = objc_getClassList(classes, count);
	static const char *const names[] = { "notifyWhenConfigurationID:becomesLive:", "notifyWhenActive:",
		"notifyWhenIdle:" };

	for (int i = 0; i < count && notify_owner_count < 24; i++) {
		unsigned methods_count = 0;
		Method *methods = class_copyMethodList(classes[i], &methods_count);

		for (unsigned j = 0; j < methods_count && notify_owner_count < 24; j++) {
			const char *name = sel_getName(method_getName(methods[j]));
			bool has_config = false, wanted = false;

			for (unsigned k = 0; k < sizeof(names) / sizeof(names[0]); k++) {
				if (strcmp(name, names[k]) == 0) {
					wanted = true;
					has_config = k == 0;
				}
			}
			if (!wanted) {
				continue;
			}
			if (method_getImplementation(methods[j]) == (IMP)notify_hook ||
			    method_getImplementation(methods[j]) == (IMP)notify_state_hook) {
				continue;
			}
			IMP was = method_setImplementation(methods[j], has_config ? (IMP)notify_hook : (IMP)notify_state_hook);

			notify_owners[notify_owner_count].cls = classes[i];
			notify_owners[notify_owner_count].sel = method_getName(methods[j]);
			notify_owners[notify_owner_count].original = was;
			notify_owners[notify_owner_count].has_config = has_config;
			notify_owner_count++;
			say("hakios: cameracaptured: %s [%s] -%s hooked, type %s (owners %u)\n",
			    class_getName(classes[i]), class_getImageName(classes[i]) != NULL ? class_getImageName(classes[i]) : "?",
			    name, method_getTypeEncoding(methods[j]), notify_owner_count);
		}
		free(methods);
	}
	free(classes);
}

/* the still image methods hooked by name, as soon as their classes are there (called at every entry) */
static void
install_still_hooks(void)
{
	if (original_will_prepare == NULL) {
		replace("BWFigCaptureSession", "stillImageCoordinator:willPrepareStillImageCaptureWithSettings:clientInitiated:",
		    "v@:@@B", (IMP)will_prepare_hook, (IMP *)&original_will_prepare);
	}
	if (original_qt_has_nonlive == NULL) {
		replace_any("BWQuickTimeMovieFileSinkNode", "hasNonLiveConfigurationChanges", (IMP)qt_has_nonlive,
		    (IMP *)&original_qt_has_nonlive);
	}
	if (original_qt_prepare == NULL) {
		replace_any("BWQuickTimeMovieFileSinkNode", "prepareForCurrentConfigurationToBecomeLive", (IMP)qt_prepare,
		    (IMP *)&original_qt_prepare);
	}
	if (original_qt_did_become_live == NULL) {
		replace_any("BWQuickTimeMovieFileSinkNode", "configurationWithID:updatedFormat:didBecomeLiveForInput:",
		    (IMP)qt_did_become_live, (IMP *)&original_qt_did_become_live);
	}
	if (original_source_make_live == NULL) {
		replace_any("BWMultiStreamCameraSourceNode", "makeCurrentConfigurationLive", (IMP)source_make_live,
		    (IMP *)&original_source_make_live);
	}
	if (original_source_prepare == NULL) {
		replace_any("BWMultiStreamCameraSourceNode", "prepareForCurrentConfigurationToBecomeLive", (IMP)source_prepare,
		    (IMP *)&original_source_prepare);
	}
	install_notify_hooks();
	if (original_source_state == NULL) {
		replace_any("BWSourceNode", "sourceStartState", (IMP)source_state, (IMP *)&original_source_state);
	}
	if (original_mrc_render == NULL) {
		replace_any("BWMRCNode", "renderSampleBuffer:forInput:", (IMP)mrc_render, (IMP *)&original_mrc_render);
	}
	if (original_transition_state == NULL) {
		replace_any("BWSourceNode", "transitionStateForMakeOutputsLiveWithWillBeStoppedImmediately:",
		    (IMP)transition_state, (IMP *)&original_transition_state);
	}
}

static bool
cmcapture_loaded(void)
{
	return objc_getClass("BWGraph") != NULL || objc_getClass("FigCaptureSession") != NULL;
}

/*
 * The still image methods found by their selectors, one walk of the class list for all of them,
 * at most a few walks in all (a walk for every image held up the camera's start, v106).
 */
static void
late_hooks(void)
{
	static bool done, generic_done;
	static unsigned scans;
	static bool said[sizeof(late_extra) / sizeof(late_extra[0])];
	Class found[sizeof(late_extra) / sizeof(late_extra[0])] = { Nil };
	const char *names[sizeof(late_extra) / sizeof(late_extra[0])];
	unsigned count = sizeof(late_extra) / sizeof(late_extra[0]), got, installed = 0;

	if (!cmcapture_loaded()) {
		return;
	}
	install_still_hooks();
	if ((done && generic_done) || scans >= 32) {
		return;
	}
	scans++;
	for (unsigned i = 0; i < count; i++) {
		names[i] = late_extra[i].name;
	}
	got = classes_with_selectors(names, found, count);
	if (scans == 1 || scans % 8 == 0) {
		say("hakios: cameracaptured: late scan %u: %u of %u methods found\n", scans, got, count);
	}
	if (scans == 1 || scans == 8 || scans == 16 || scans == 32) {
		runtime_probe(scans);
		if (!timeout_hooked) {
			IMP was = NULL;

			if (replace_any("BWGraph",
			    "_timedOutWaitingForOperationToCompleteWithDescription:briefReason:offendingNodes:", (IMP)graph_timeout, &was)) {
				original_timeout = (timeout_fn)was;
				timeout_hooked = true;
			}
		}
		if (!attr_hooked) {
			IMP was = NULL;

			if (replace_any("BWGraph", "_attributeGraphTimeoutWithStopping:", (IMP)attr_timeout_hook, &was)) {
				original_attr_timeout = (attr_timeout_fn)was;
				attr_hooked = true;
			}
		}
		if (!wait_hooked) {
			IMP was = NULL;

			if (replace_any("BWGraph", "_waitForStartOrCommitToComplete", (IMP)graph_wait_hook, &was)) {
				original_graph_wait = (graph_wait_fn)was;
				wait_hooked = true;
			}
		}
	}
	for (unsigned i = 0; i < count; i++) {
		Class cls = found[i];
		Method m = cls != Nil ? class_getInstanceMethod(cls, sel_registerName(late_extra[i].name)) : NULL;
		bool hooked = false;

		if (m == NULL) {
			continue;
		}
		switch (late_extra[i].kind) {
		case LATE_INT: {
			for (unsigned j = 0; j < int_step_count; j++) {
				hooked = hooked || strcmp(int_steps[j].name, late_extra[i].name) == 0;
			}
			if (!hooked && int_step_count < 8 && types_are(m, "i@:@")) {
				int_steps[int_step_count].name = sel_getName(method_getName(m));
				int_steps[int_step_count].original = method_setImplementation(m, (IMP)int_step_hook);
				int_step_count++;
				hooked = true;
			}
			break;
		}
		case LATE_VOID: {
			for (unsigned j = 0; j < still_step_count; j++) {
				hooked = hooked || strcmp(still_steps[j].name, late_extra[i].name) == 0;
			}
			if (!hooked && still_step_count < 8 && types_are(m, "v@:@")) {
				still_steps[still_step_count].name = sel_getName(method_getName(m));
				still_steps[still_step_count].original = method_setImplementation(m, (IMP)still_step_hook);
				still_step_count++;
				hooked = true;
			}
			break;
		}
		case LATE_CAPTURE3:
			hooked = original_capture3 != NULL;
			if (!hooked && types_are(m, "i@:@@@")) {
				original_capture3 = (capture3_fn)method_setImplementation(m, (IMP)capture3_hook);
				hooked = true;
			}
			break;
		}
		if (hooked) {
			installed++;
			if (!said[i]) {
				said[i] = true;
				say("hakios: cameracaptured: %s -%s hooked, type %s\n", class_getName(cls), late_extra[i].name,
				    method_getTypeEncoding(m));
			}
		} else if (!said[i]) {
			said[i] = true;
			say("hakios: cameracaptured: %s -%s type %s, not hooked\n", class_getName(cls), late_extra[i].name,
			    method_getTypeEncoding(m));
		}
	}
	if (installed >= count) {
		done = true;
	}
	install_still_hooks();
	if (hook_generic()) {
		generic_done = true;
	}
}

/* CMCapture may come after this library: the methods are replaced once its classes are there */
static void
image_added(__unused const struct mach_header *header, __unused intptr_t slide)
{
	static bool done;

	state_manager_probe();
	late_hooks();
	if (done || objc_getClass("FigFlashlightLocal") == NULL || objc_getClass("BWFigCaptureDeviceVendor") == NULL) {
		return;
	}
	done = true;
	if (torch >= 0) {
		flashlight_init();
	}
	if (camera) {
		camera_init();
	}
}

/*
 * The preview sink node is in the pipeline but never in the graph (v78: no addNode of it,
 * the 'Preview' output without a consumer): it is added and connected here, by hand, in the
 * init that builds the graph and before its commit. A graph that is already running cannot
 * take nodes ("Can't currently add nodes while running", v79), so it is left alone then.
 */
static void
wire_preview_sink_now(id pipeline, id graph, id source_preview, id sink, id configuration)
{
	id inputs = sink != NULL ? attribute_of(sink, "inputs") : NULL;
	id input = inputs != NULL && ((long (*)(id, SEL))objc_msgSend)(inputs, sel_registerName("count")) > 0 ?
	    ((id (*)(id, SEL, long))objc_msgSend)(inputs, sel_registerName("objectAtIndex:"), 0) : NULL;
	BOOL added = NO;
	int connected = -1;
	/* (the graph has no -isRunning in this build: asked for, and taken as not running when it is not there) */
	bool running = graph != NULL && class_respondsToSelector(object_getClass(graph), sel_registerName("isRunning")) &&
	    ((BOOL (*)(id, SEL))objc_msgSend)(graph, sel_registerName("isRunning"));

	wired_preview_pipeline = pipeline;
	{
		for (Class c = object_getClass(configuration); c != Nil; c = class_getSuperclass(c)) {
			Ivar ivar = class_getInstanceVariable(c, "_remoteVideoPreview");

			if (ivar != NULL) {
				wired_remote_preview = *(signed char *)((char *)configuration + ivar_getOffset(ivar)) != 0;
				break;
			}
		}
		say("hakios: cameracaptured: the client's remote video preview: %d\n", (int)wired_remote_preview);
	}
	say("hakios: cameracaptured: to wire now: sink %s, source preview %s, input %s, graph running %d\n", object_text(sink),
	    object_text(source_preview), object_text(input), (int)running);
	if (graph == NULL || sink == NULL || running) {
		return;
	}
	{
		static id wired_graph;

		if (wired_graph == graph) {
			say("hakios: cameracaptured:   the graph %s is wired already\n", object_text(graph));
			return;
		}
		if (attribute_of(input, "connection") != NULL) {
			say("hakios: cameracaptured:   the input %s has a connection already\n", object_text(input));
			return;
		}
		wired_graph = graph;
	}
	{
		id error = NULL;

		added = ((BOOL (*)(id, SEL, id, id *))objc_msgSend)(graph, sel_registerName("addNode:error:"), sink, &error);
		say("hakios: cameracaptured:   addNode %s: %d, error %s\n", object_text(sink), (int)added,
		    error != NULL ? error_text(error) : "none");
	}
	if (added && source_preview != NULL && input != NULL && original_connect != NULL) {
		connected = ((int (*)(id, SEL, id, id, int, BOOL))original_connect)(graph,
		    sel_registerName("connectOutput:toInput:pipelineStage:deferredAttach:"), source_preview, input, 0, NO);
		say("hakios: cameracaptured:   connect %s -> %s at stage 0: %d\n", object_text(source_preview),
		    object_text(input), connected);
		/* (the connect answers 1 when it took it, not 0: v85 stashed nothing for that) */
		if (connected != 0) {
			/*
			 * Apple's own stash, with the arguments _appendImageQueueSinkNodeToPreviewPipelineStage:
			 * gives it (rotation, dimensions packed width | height << 32, remote), so the payload
			 * has every key (SectionID from the sink's sinkID too). The sink's dimensions are set
			 * first: its CAImageQueue is made of them by the slot getter (_ensureImageQueue), and
			 * they were the defaults (640x480). The commit that follows sends the payload.
			 */
			id connection = attribute_of(configuration, "videoPreviewSinkConnectionConfiguration");
			long width = 1654, height = 1240;
			int rotation = 0;
			unsigned long long dimensions;

			if (connection == NULL) {
				for (Class c = object_getClass(configuration); c != Nil; c = class_getSuperclass(c)) {
					Ivar ivar = class_getInstanceVariable(c, "_videoPreviewSinkConnectionConfiguration");

					if (ivar != NULL) {
						connection = object_getIvar(configuration, ivar);
						break;
					}
				}
			}
			{
				id source_format = attribute_of(source_preview, "format");

				/* (the buffers are this size: the queue was made 1170x2532, the layer's layout, and the
				 * picture showed small inside it) */
				if (source_format != NULL) {
					width = (long)((long (*)(id, SEL))objc_msgSend)(source_format, sel_registerName("width"));
					height = (long)((long (*)(id, SEL))objc_msgSend)(source_format, sel_registerName("height"));
				}
				say("hakios: cameracaptured: the source preview's frame is %ldx%ld\n", width, height);
			}
			if (connection != NULL) {
				typedef struct { long first, second; } pair;
				pair transform = { 0, 0 };

				if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(connection, sel_registerName("respondsToSelector:"),
				    sel_registerName("transform"))) {
					transform = ((pair (*)(id, SEL))objc_msgSend)(connection, sel_registerName("transform"));
				}
				if (width == 0 && height == 0 && (transform.second & 0xffffffff) != 0 &&
				    (unsigned long long)transform.second >> 32 != 0) {
					width = (long)(transform.second & 0xffffffff);
					height = (long)((unsigned long long)transform.second >> 32);
				}
				if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(connection, sel_registerName("respondsToSelector:"),
				    sel_registerName("rotationDegrees"))) {
					rotation = (int)(long)((long (*)(id, SEL))objc_msgSend)(connection, sel_registerName("rotationDegrees"));
				}
			}
			rotation = ((rotation + 180) % 360 + 360) % 360;
			dimensions = ((unsigned long long)width & 0xffffffff) | ((unsigned long long)height << 32);
			{
				Ivar w_ivar = class_getInstanceVariable(object_getClass(sink), "_imageQueueWidth");
				Ivar h_ivar = class_getInstanceVariable(object_getClass(sink), "_imageQueueHeight");

				if (w_ivar != NULL && h_ivar != NULL) {
					*(int *)((char *)sink + ivar_getOffset(w_ivar)) = (int)width;
					*(int *)((char *)sink + ivar_getOffset(h_ivar)) = (int)height;
				}
			}
			(void)dimensions;
			{
				static bool listed;
				Method stash = class_getInstanceMethod(object_getClass(pipeline),
				    sel_registerName("_stashPreviewImageQueueUpdatedNotificationPayload:previewDimensions:remoteVideoPreview:"));

				if (!listed) {
					listed = true;
					for (Class c = object_getClass(pipeline); c != Nil; c = class_getSuperclass(c)) {
						unsigned count = 0;
						Method *methods = class_copyMethodList(c, &count);

						for (unsigned i = 0; i < count; i++) {
							const char *name = sel_getName(method_getName(methods[i]));

							if (strstr(name, "stash") != NULL || strstr(name, "NotificationPayload") != NULL) {
								say("hakios: cameracaptured:   %s -%s type %s\n", class_getName(c), name,
								    method_getTypeEncoding(methods[i]));
							}
						}
						free(methods);
					}
					say("hakios: cameracaptured:   the stash method looked up: %s\n", stash != NULL ? "found" : "not found");
				}
				stash_image_queue_payload(pipeline, sink);
			}
			say("hakios: cameracaptured:   slot %u, image queue %p, the payload ivar %s\n",
			    original_sink_slot != NULL ? original_sink_slot(sink, sel_registerName("imageQueueSlot")) : 0,
			    raw_pointer(sink, "_imageQueue"),
			    object_text(attribute_of(pipeline, "imageQueueUpdatedPayloadToBeSentAfterCommitConfiguration")));
		}
	}
}

__attribute__((constructor)) static void
capture_init(void)
{
	torch = open("/dev/hakios-torch", O_WRONLY);
	camera = access("/dev/hakios-camera", F_OK) == 0;
	if (torch < 0 && !camera) {
		return;                 /* neither a flashlight (torch=3) nor a camera (cam=5) in the kernel: Apple's code */
	}
	_dyld_register_func_for_add_image(image_added);
}
