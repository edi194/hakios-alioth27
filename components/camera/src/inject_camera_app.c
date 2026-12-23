/*
 * libhakios-camapp.dylib: Camera.app's preview given a size (iOS 26/27; etc/inject.conf names Camera), and the
 * session it runs said: its starts and stops, the notifications it is given, and the error it makes of one.
 *
 * The preview is an AVSpatialOverCaptureVideoPreviewLayer whose one sublayer shows the session's image queue
 * (contents a CASlotProxy). AVFoundation sizes that sublayer from the over-capture geometry: the wide camera's
 * frame within the ultra wide's, from their base zoom factors -- and there is one camera here, whose camera
 * information has no base zoom factor (cameracaptured's preview stitcher reads it as 0 too). The size came out
 * 0x0 at the layer's centre (a layer dump on com.hakios.layers, logs/041316-run.log in hakios-sm7325): the frames
 * reached the image queue about 8 a second, cameracaptured and the window server did their work, and the preview
 * was black. A sublayer of the preview layer given an empty or NaN size takes the preview layer's bounds instead:
 * the picture fills the preview, as AVLayerVideoGravityResizeAspectFill would with one camera.
 *
 * The diagnostics answer what the session error -11800 (underlying -16401) is: where AVCaptureSession makes it
 * (-_errorForFigCaptureSessionNotificationPayloadErrorStatus:userInfo:, -_postRuntimeError:) and which
 * notification came in before (-_handleNotification:payload:). Every method is replaced only after the class
 * that has it is loaded: this library's initializer can run before UIKit's and AVFoundation's.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <fcntl.h>
#include <math.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

typedef struct { double x, y, w, h; } rect;

static void
say(const char *format, ...)
{
	char line[1024];
	va_list ap;
	int fd, n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n <= 0) {
		return;
	}
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		write(fd, line, (size_t)n);
		close(fd);
	} else {
		write(2, line, (size_t)n);      /* (the console denied: the application's own error is all that is left) */
	}
}

/* a method's type encoding without the offsets ("B16@0:8" -> "B@:") */
static bool
types_are(Method m, const char *want)
{
	const char *t = m ? method_getTypeEncoding(m) : NULL;
	char out[64];
	size_t n = 0;

	if (t == NULL) {
		return false;
	}
	for (; *t != '\0' && n + 2 < sizeof(out); t++) {
		if (*t == '{') {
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

/* a string object as a C string, for a line (four at a time: each stays until four more are asked) */
static const char *
text_of(id object)
{
	static char buffers[4][120];
	static unsigned n;
	char *buffer = buffers[n++ % 4];
	SEL responds = sel_registerName("respondsToSelector:"), utf8 = sel_registerName("UTF8String");
	const char *text = NULL;

	if (object != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, responds, utf8)) {
		text = ((const char *(*)(id, SEL))objc_msgSend)(object, utf8);
	}
	if (text == NULL) {
		return object == NULL ? "nil" : "?";
	}
	strlcpy(buffer, text, sizeof(buffers[0]));
	return buffer;
}

/* any object as a line, by its -description (a dictionary, an array, an error's user info) */
static const char *
desc_of(id object)
{
	static char buffers[4][800];
	static unsigned n;
	char *buffer = buffers[n++ % 4];
	SEL description_sel = sel_registerName("description");

	if (object == nil) {
		return "nil";
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(object, sel_registerName("respondsToSelector:"), description_sel)) {
		id described = ((id (*)(id, SEL))objc_msgSend)(object, description_sel);
		const char *text = described != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(described,
		    sel_registerName("respondsToSelector:"), sel_registerName("UTF8String")) ?
		    ((const char *(*)(id, SEL))objc_msgSend)(described, sel_registerName("UTF8String")) : NULL;

		if (text != NULL) {
			size_t n = 0;

			/* (one line: a dictionary's description has newlines, and each would be a log line of its own) */
			for (; text[n] != '\0' && n < sizeof(buffers[0]) - 1; n++) {
				buffer[n] = text[n] == '\n' || text[n] == '\r' ? ' ' : text[n];
			}
			buffer[n] = '\0';
			return buffer;
		}
	}
	return text_of(object);
}

/* an NSError as a line: domain, code, description and its user info */
static const char *
error_text(id error)
{
	static char buffers[2][900];
	static unsigned n;
	char *buffer = buffers[n++ % 2];
	SEL domain_sel = sel_registerName("domain"), code_sel = sel_registerName("code");
	SEL description_sel = sel_registerName("localizedDescription"), info_sel = sel_registerName("userInfo");
	id domain = nil, description = nil, info = nil;
	long long code = 0;

	if (error == nil) {
		return "nil";
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(error, sel_registerName("respondsToSelector:"), domain_sel)) {
		domain = ((id (*)(id, SEL))objc_msgSend)(error, domain_sel);
		code = ((long long (*)(id, SEL))objc_msgSend)(error, code_sel);
		description = ((id (*)(id, SEL))objc_msgSend)(error, description_sel);
		info = ((id (*)(id, SEL))objc_msgSend)(error, info_sel);
	}
	snprintf(buffer, sizeof(buffers[0]), "%s %lld (%s) user info %s", text_of(domain), code, desc_of(description),
	    desc_of(info));
	return buffer;
}

static Class preview_class;
static id preview_layer_seen;
static id camtest_session, camtest_photo_output, camtest_device;
static bool camtest, camtest_scheduled;
static int camtest_step;
static unsigned camtest_generation, camtest_photo_generation;
static bool camtest_photo_done;
static bool camtest_running, camtest_config_live;
static unsigned camtest_photo_attempts;
static void camtest_next(void);
static void camtest_retry_later(void *context);
static void dump_preview_tree(void *context);
static void camtest_schedule(void);
static void camtest_schedule_later(void *context) { (void)context; camtest_schedule(); }

static bool
usable(rect r)
{
	return isfinite(r.x) && isfinite(r.y) && isfinite(r.w) && isfinite(r.h) && r.w > 0 && r.h > 0;
}

static void (*original_set_bounds)(id, SEL, rect);
static void (*original_set_frame)(id, SEL, rect);

static bool
is_preview(id layer)
{
	for (Class c = object_getClass(layer); c != Nil; c = class_getSuperclass(c)) {
		if (c == preview_class) {
			return true;
		}
	}
	return false;
}

static bool
fix(id self, rect *r, const char *what)
{
	static int told;
	id super;
	rect bounds;

	if (usable(*r) || preview_class == Nil) {
		return false;
	}
	super = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("superlayer"));
	if (super == nil || !is_preview(super)) {
		return false;
	}
	bounds = ((rect (*)(id, SEL))objc_msgSend)(super, sel_registerName("bounds"));
	if (!usable(bounds)) {
		return false;
	}
	if (!told) {
		told = 1;
		say("hakios: Camera: the preview's picture layer was given %s %g,%g %gx%g: the preview layer's %gx%g instead\n", what,
		    r->x, r->y, r->w, r->h, bounds.w, bounds.h);
	}
	*r = bounds;
	return true;
}

static void
set_bounds(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "bounds");
	original_set_bounds(self, sel, r);
}

static void
set_frame(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "frame");
	original_set_frame(self, sel, r);
}

/*
 * And where AVFoundation gives the sublayer no size at all (it stays at its first, 0x0), at the preview layer's
 * layout: each sublayer without a usable size gets the preview layer's bounds, centred.
 */
typedef void (*layout_fn)(id, SEL);
static layout_fn original_layouts[2];
static Class layout_classes[2];

static void
fix_sublayers(id self)
{
	static int told;

	if (preview_layer_seen == nil && is_preview(self)) {
		preview_layer_seen = self;
		((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("retain"));
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 30 * NSEC_PER_SEC), dispatch_get_main_queue(), self, dump_preview_tree);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 60 * NSEC_PER_SEC), dispatch_get_main_queue(), self, dump_preview_tree);
	}
	rect bounds = ((rect (*)(id, SEL))objc_msgSend)(self, sel_registerName("bounds"));
	id sublayers = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("sublayers"));
	long count = sublayers != nil ? ((long (*)(id, SEL))objc_msgSend)(sublayers, sel_registerName("count")) : 0;

	if (!usable(bounds)) {
		return;
	}
	for (long i = 0; i < count; i++) {
		id sub = ((id (*)(id, SEL, long))objc_msgSend)(sublayers, sel_registerName("objectAtIndex:"), i);
		rect b = ((rect (*)(id, SEL))objc_msgSend)(sub, sel_registerName("bounds"));
		struct { double x, y; } centre = { bounds.x + bounds.w / 2, bounds.y + bounds.h / 2 };

		if (usable(b)) {
			continue;
		}
		if (told < 3) {
			told++;
			say("hakios: Camera: the preview's sublayer %s had bounds %g,%g %gx%g at layout: the preview's %gx%g instead\n",
			    object_getClassName(sub), b.x, b.y, b.w, b.h, bounds.w, bounds.h);
		}
		original_set_bounds(sub, sel_registerName("setBounds:"), (rect){ 0, 0, bounds.w, bounds.h });
		((void (*)(id, SEL, typeof(centre)))objc_msgSend)(sub, sel_registerName("setPosition:"), centre);
	}
}

static void
layout_0(id self, SEL sel)
{
	original_layouts[0](self, sel);
	fix_sublayers(self);
}

static void
layout_1(id self, SEL sel)
{
	original_layouts[1](self, sel);
	fix_sublayers(self);
}

/* the preview layer's picture: what its contents is set to, and the layer tree it makes */
static void (*original_set_contents)(id, SEL, id);

static void
set_contents(id self, SEL sel, id contents)
{
	static unsigned told;

	if (contents != nil && told < 40 && preview_class != Nil) {
		id layer = self;
		bool near_preview = false;

		for (int depth = 0; layer != nil && depth < 12; depth++) {
			if (is_preview(layer)) {
				near_preview = true;
				break;
			}
			layer = ((id (*)(id, SEL))objc_msgSend)(layer, sel_registerName("superlayer"));
		}
		if (near_preview) {
			rect bounds = ((rect (*)(id, SEL))objc_msgSend)(self, sel_registerName("bounds"));

			told++;
			say("hakios: Camera: contents of %s at %g,%g %gx%g set to %s (%p)\n", object_getClassName(self),
			    bounds.x, bounds.y, bounds.w, bounds.h, object_getClassName(contents), contents);
		}
	}
	original_set_contents(self, sel, contents);
}

static void (*original_attach)(id, SEL, void *);

static void
attach_to_fig(id self, SEL sel, void *session)
{
	say("hakios: Camera: preview layer %s -attachToFigCaptureSession: %p\n", object_getClassName(self), session);
	original_attach(self, sel, session);
}

/* the session's connections, and what each is */
static void
say_session_connections(const char *what, id session)
{
	id connections;
	long count;

	if (session == nil) {
		return;
	}
	if (!((BOOL (*)(id, SEL, SEL))objc_msgSend)(session, sel_registerName("respondsToSelector:"),
	    sel_registerName("connections"))) {
		say("hakios: Camera: %s: %s has no connections\n", what, object_getClassName(session));
		return;
	}
	connections = ((id (*)(id, SEL))objc_msgSend)(session, sel_registerName("connections"));
	count = connections != nil ? ((long (*)(id, SEL))objc_msgSend)(connections, sel_registerName("count")) : 0;
	say("hakios: Camera: %s: %ld connection(s)\n", what, count);
	for (long i = 0; i < count && i < 8; i++) {
		id connection = ((id (*)(id, SEL, long))objc_msgSend)(connections, sel_registerName("objectAtIndex:"), i);

		say("hakios: Camera:   %s\n", desc_of(connection));
	}
}

static void (*original_add_input)(id, SEL, id);
static void (*original_add_connection)(id, SEL, id);

static void
add_input(id self, SEL sel, id input)
{
	original_add_input(self, sel, input);
	say("hakios: Camera: -addInput: %s\n", object_getClassName(input));
	if (camtest_device == nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(input, sel_registerName("respondsToSelector:"),
	    sel_registerName("device"))) {
		camtest_device = ((id (*)(id, SEL))objc_msgSend)(input, sel_registerName("device"));
	}
	say_session_connections("after addInput", self);
}

static void
add_connection(id self, SEL sel, id connection)
{
	say("hakios: Camera: -addConnection: %s\n", desc_of(connection));
	original_add_connection(self, sel, connection);
	say_session_connections("after addConnection", self);
}

/* the layer's image queue, when the session gives it one: the slot and the queue are what fills its contents */
/* the layer's own init: whether it is to make its connection */
static id (*original_init_with_session)(id, SEL, id, BOOL);

static id
init_with_session(id self, SEL sel, id session, BOOL make_connection)
{
	say("hakios: Camera: %s _initWithSession:%s makeConnection:%d\n", object_getClassName(self),
	    object_getClassName(session), (int)make_connection);
	return original_init_with_session(self, sel, session, make_connection);
}

/* and the image queue sink node's making, in the application too */
static id (*original_queue_alloc)(id, SEL);
static bool queue_alloc_watched;

static id
queue_alloc(id self, SEL sel)
{
	say("hakios: Camera: %s alloc\n", class_getName((Class)self));
	return original_queue_alloc(self, sel);
}

/* the slot the image queue is in: 0 or an odd value would say there is none */
static unsigned (*original_image_queue_slot)(id, SEL);

static unsigned
image_queue_slot(id self, SEL sel)
{
	unsigned slot = original_image_queue_slot(self, sel);
	static unsigned told;

	if (told++ < 12) {
		say("hakios: Camera: preview layer %s imageQueueSlot = %u\n", object_getClassName(self), slot);
	}
	return slot;
}

typedef struct { double width, height; } layer_size;
static void (*original_did_update)(id, SEL, unsigned, id, double, layer_size);
static unsigned monitor_cancelled, monitor_armed_said, monitor_timeout_said;

static void
did_update(id self, SEL sel, unsigned slot, id image_queue, double rotation, layer_size size)
{
	say("hakios: Camera: preview layer %s didUpdate: slot %u, image queue %s (%p), rotation %.0f, size %gx%g\n",
	    object_getClassName(self), slot, object_getClassName(image_queue), image_queue, rotation, size.width, size.height);
	if (slot != 0) {
		/*
		 * The monitor waits 9 s from its timer to the first displayed frame, and is armed again at every
		 * restart: the frame is given to it at every slot, and the timer is cancelled too (a no-op when
		 * it is not armed), so no arming can outlive the next slot.
		 */
		Class cls = object_getClass(self);
		Method m = class_getInstanceMethod(cls, sel_registerName("_previewMonitorDidDisplayFirstPreviewFrame"));

		if (m != NULL) {
			((void (*)(id, SEL))objc_msgSend)(self, method_getName(m));
		}
		m = class_getInstanceMethod(cls, sel_registerName("_cancelPreviewMonitorTimeoutTimer"));
		if (m != NULL) {
			((void (*)(id, SEL))objc_msgSend)(self, method_getName(m));
			if (monitor_cancelled++ < 6) {
				say("hakios: Camera: the preview monitor's timer cancelled at slot %u\n", slot);
			}
		}
	}
	original_did_update(self, sel, slot, image_queue, rotation, size);
}

typedef void (*monitor_fn)(id, SEL);
static monitor_fn original_monitor_activate, original_monitor_timeout;
static void
monitor_activate(id self, SEL sel)
{
	if (monitor_armed_said++ < 10) {
		say("hakios: Camera: preview monitor timer armed (%s)\n", object_getClassName(self));
	}
	original_monitor_activate(self, sel);
}

static void
monitor_timeout(id self, SEL sel)
{
	if (monitor_timeout_said++ < 10) {
		say("hakios: Camera: preview monitor timeout, suppressed (%s)\n", object_getClassName(self));
	}
	/* not the original: it only logs the fault, and the frames come */
}

/* the notification the preview layer is given: the image queue update arrives here or not at all */
static void (*original_layer_notification)(id, SEL, id, id);

static void
layer_notification(id self, SEL sel, id name, id payload)
{
	say("hakios: Camera: preview layer %s notification %s payload %s\n", object_getClassName(self), desc_of(name),
	    desc_of(payload));
	original_layer_notification(self, sel, name, payload);
}

/* the photograph asked for */
static void (*original_capture_photo)(id, SEL, id, id);

static void
capture_photo(id self, SEL sel, id settings, id delegate)
{
	say("hakios: Camera: -capturePhotoWithSettings: %s delegate %s\n", desc_of(settings), desc_of(delegate));
	original_capture_photo(self, sel, settings, delegate);
}

static id (*original_preview_add_connection)(id, SEL, id, id *);

static id
preview_add_connection(id self, SEL sel, id connection, id *error)
{
	id added = original_preview_add_connection(self, sel, connection, error);

	say("hakios: Camera: preview layer -addConnection: %s: %s, error %s\n", desc_of(connection), desc_of(added),
	    error != NULL && *error != NULL ? desc_of(*error) : "none");
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(self, sel_registerName("respondsToSelector:"), sel_registerName("session"))) {
		say_session_connections("after the preview layer's addConnection",
		    ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("session")));
	}
	return added;
}

static void (*original_set_vpl)(id, SEL, id);

static void
set_vpl(id self, SEL sel, id layer)
{
	say("hakios: Camera: AVCaptureConnection -setVideoPreviewLayer: %s\n", object_getClassName(layer));
	original_set_vpl(self, sel, layer);
}

static void (*original_set_session)(id, SEL, id);

static void
set_session(id self, SEL sel, id session)
{
	static bool told;

	camtest_session = session;
	say("hakios: Camera: preview layer %s -setSession: %s\n", object_getClassName(self), object_getClassName(session));
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(self, sel_registerName("respondsToSelector:"), sel_registerName("sinkID"))) {
		say("hakios: Camera:   its sink ID: %s\n", desc_of(((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("sinkID"))));
	}
	original_set_session(self, sel, session);
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(self, sel_registerName("respondsToSelector:"), sel_registerName("connection"))) {
		say("hakios: Camera:   its connection: %s\n", desc_of(((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("connection"))));
	}
	if (!told) {
		Class cls = object_getClass(self);
		unsigned count = 0;
		Method *methods = class_copyMethodList(cls, &count);

		told = true;
		say("hakios: Camera: %s, %u method(s); the ones of a connection, a session or contents:\n", class_getName(cls), count);
		for (unsigned i = 0; i < count; i++) {
			const char *name = sel_getName(method_getName(methods[i]));

			if (strstr(name, "onnection") != NULL || strstr(name, "ession") != NULL || strstr(name, "ontents") != NULL ||
			    strstr(name, "ueue") != NULL || strstr(name, "ink") != NULL || strstr(name, "ode") != NULL ||
			    strstr(name, "revie") != NULL) {
				say("hakios: Camera:   -%s type %s\n", name, method_getTypeEncoding(methods[i]));
			}
		}
		free(methods);
	}
	say_session_connections("after setSession", session);
}

static void
dump_layer(id layer, int depth, unsigned *count)
{
	rect bounds;
	id contents, sublayers;
	long n;

	if (layer == nil || depth > 5 || *count >= 24) {
		return;
	}
	bounds = ((rect (*)(id, SEL))objc_msgSend)(layer, sel_registerName("bounds"));
	contents = ((id (*)(id, SEL))objc_msgSend)(layer, sel_registerName("contents"));
	sublayers = ((id (*)(id, SEL))objc_msgSend)(layer, sel_registerName("sublayers"));
	n = sublayers != nil ? ((long (*)(id, SEL))objc_msgSend)(sublayers, sel_registerName("count")) : 0;
	(*count)++;
	say("hakios: Camera: layer %d %s at %g,%g %gx%g: contents %s (%p), %ld sublayer(s)\n", depth,
	    object_getClassName(layer), bounds.x, bounds.y, bounds.w, bounds.h, object_getClassName(contents), contents, n);
	for (long i = 0; i < n && i < 4; i++) {
		dump_layer(((id (*)(id, SEL, long))objc_msgSend)(sublayers, sel_registerName("objectAtIndex:"), i), depth + 1, count);
	}
}

static void
dump_preview_tree(void *context)
{
	unsigned count = 0;

	say("hakios: Camera: the preview layer tree:\n");
	dump_layer((id)context, 0, &count);
}

typedef void (*add_fn)(id, SEL, id);
typedef void (*insert_fn)(id, SEL, id, unsigned);
static add_fn original_add;
static insert_fn original_insert;

static void
add_sublayer(id self, SEL sel, id layer)
{
	original_add(self, sel, layer);
	fix_sublayers(self);
}

static void
insert_sublayer(id self, SEL sel, id layer, unsigned index)
{
	original_insert(self, sel, layer, index);
	fix_sublayers(self);
}

static void
hook_layout(void)
{
	static const char *const names[2] = { "AVCaptureVideoPreviewLayer", "AVSpatialOverCaptureVideoPreviewLayer" };
	static const IMP with[2] = { (IMP)layout_0, (IMP)layout_1 };
	SEL layout = sel_registerName("layoutSublayers");

	for (int i = 0; i < 2; i++) {
		Class c = objc_getClass(names[i]);
		Method m = c != Nil ? class_getInstanceMethod(c, layout) : NULL;

		if (m == NULL) {
			continue;
		}
		/* (a method of its own, or one it inherits: the latter is added to the class, not replaced in CALayer) */
		if (class_addMethod(c, layout, with[i], method_getTypeEncoding(m))) {
			original_layouts[i] = (layout_fn)method_getImplementation(m);
		} else {
			original_layouts[i] = (layout_fn)method_setImplementation(m, with[i]);
		}
		layout_classes[i] = c;
	}
	{
		Class c = objc_getClass("CALayer");
		Method m = c != Nil ? class_getInstanceMethod(c, sel_registerName("setContents:")) : NULL;

		if (m != NULL && types_are(m, "v@:@")) {
			original_set_contents = (void (*)(id, SEL, id))method_setImplementation(m, (IMP)set_contents);
			say("hakios: Camera: CALayer -setContents: hooked\n");
		} else {
			say("hakios: Camera: no CALayer -setContents: of type v@:@ (%s)\n", m != NULL ? method_getTypeEncoding(m) : "none");
		}
		c = objc_getClass("AVSpatialOverCaptureVideoPreviewLayer");
		if (c == Nil) {
			c = objc_getClass("AVCaptureVideoPreviewLayer");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("_initWithSession:makeConnection:")) : NULL;
		if (m != NULL && (types_are(m, "@@:@B") || types_are(m, "@@:@c"))) {
			original_init_with_session = (id (*)(id, SEL, id, BOOL))method_setImplementation(m, (IMP)init_with_session);
			say("hakios: %s -_initWithSession:makeConnection: hooked\n", class_getName(c));
		} else {
			say("hakios: no -_initWithSession:makeConnection: of type @@:@B (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("imageQueueSlot")) : NULL;
		if (m != NULL && types_are(m, "I@:")) {
			original_image_queue_slot = (unsigned (*)(id, SEL))method_setImplementation(m, (IMP)image_queue_slot);
			say("hakios: %s -imageQueueSlot hooked\n", class_getName(c));
		} else {
			say("hakios: no -imageQueueSlot of type I@: (%s)\n", m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c,
		    sel_registerName("didUpdatePreviewImageQueueSlot:imageQueue:rotationDegrees:size:")) : NULL;
		if (m != NULL && types_are(m, "v@:I@d{}")) {
			original_did_update = (void (*)(id, SEL, unsigned, id, double, layer_size))method_setImplementation(m,
			    (IMP)did_update);
			say("hakios: %s -didUpdatePreviewImageQueueSlot:imageQueue:rotationDegrees:size: hooked\n", class_getName(c));
		} else {
			say("hakios: no -didUpdatePreviewImageQueueSlot:imageQueue:rotationDegrees:size: of type v@:I@d{} (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("_activatePreviewMonitorTimeoutTimer")) : NULL;
		if (m != NULL && types_are(m, "v@:")) {
			original_monitor_activate = (monitor_fn)method_setImplementation(m, (IMP)monitor_activate);
			say("hakios: %s -_activatePreviewMonitorTimeoutTimer hooked\n", class_getName(c));
		} else {
			say("hakios: no -_activatePreviewMonitorTimeoutTimer of type v@: (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("_previewMonitorTimeout")) : NULL;
		if (m != NULL && types_are(m, "v@:")) {
			original_monitor_timeout = (monitor_fn)method_setImplementation(m, (IMP)monitor_timeout);
			say("hakios: %s -_previewMonitorTimeout hooked (suppressed)\n", class_getName(c));
		} else {
			say("hakios: no -_previewMonitorTimeout of type v@: (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("_handleNotification:payload:")) : NULL;
		if (m != NULL && types_are(m, "v@:@@")) {
			original_layer_notification = (void (*)(id, SEL, id, id))method_setImplementation(m,
			    (IMP)layer_notification);
			say("hakios: %s -_handleNotification:payload: hooked\n", class_getName(c));
		} else {
			say("hakios: no -_handleNotification:payload: of type v@:@@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("addConnection:error:")) : NULL;
		if (m != NULL && types_are(m, "@@:@^@")) {
			original_preview_add_connection = (id (*)(id, SEL, id, id *))method_setImplementation(m,
			    (IMP)preview_add_connection);
			say("hakios: Camera: %s -addConnection:error: hooked\n", class_getName(c));
		} else {
			say("hakios: Camera: no -addConnection:error: of type @@:@^@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		c = objc_getClass("AVCaptureVideoPreviewLayer");
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("attachToFigCaptureSession:")) : NULL;
		if (m != NULL && types_are(m, "v@:^{}")) {
			original_attach = (void (*)(id, SEL, void *))method_setImplementation(m, (IMP)attach_to_fig);
			say("hakios: Camera: AVCaptureVideoPreviewLayer -attachToFigCaptureSession: hooked\n");
		} else {
			say("hakios: Camera: no AVCaptureVideoPreviewLayer -attachToFigCaptureSession: of type v@:^{} (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
		m = c != Nil ? class_getInstanceMethod(c, sel_registerName("setSession:")) : NULL;
		if (m != NULL && types_are(m, "v@:@")) {
			original_set_session = (void (*)(id, SEL, id))method_setImplementation(m, (IMP)set_session);
			say("hakios: Camera: AVCaptureVideoPreviewLayer -setSession: hooked\n");
		}
	}
	{
		Class c = objc_getClass("AVCapturePhotoOutput");
		Method m = c != Nil ? class_getInstanceMethod(c, sel_registerName("capturePhotoWithSettings:delegate:")) : NULL;

		if (m != NULL && types_are(m, "v@:@@")) {
			original_capture_photo = (void (*)(id, SEL, id, id))method_setImplementation(m, (IMP)capture_photo);
			say("hakios: Camera: AVCapturePhotoOutput -capturePhotoWithSettings:delegate: hooked\n");
		} else {
			say("hakios: Camera: no AVCapturePhotoOutput -capturePhotoWithSettings:delegate: of type v@:@@ (%s)\n",
			    m != NULL ? method_getTypeEncoding(m) : "none");
		}
	}
	{
		Class c = objc_getClass("AVCaptureVideoPreviewLayer");
		SEL add = sel_registerName("addSublayer:"), insert = sel_registerName("insertSublayer:atIndex:");
		Method a = c != Nil ? class_getInstanceMethod(c, add) : NULL, n = c != Nil ? class_getInstanceMethod(c, insert) : NULL;

		if (a != NULL) {
			original_add = (add_fn)method_getImplementation(a);
			if (!class_addMethod(c, add, (IMP)add_sublayer, method_getTypeEncoding(a))) {
				original_add = (add_fn)method_setImplementation(a, (IMP)add_sublayer);
			}
		}
		if (n != NULL) {
			original_insert = (insert_fn)method_getImplementation(n);
			if (!class_addMethod(c, insert, (IMP)insert_sublayer, method_getTypeEncoding(n))) {
				original_insert = (insert_fn)method_setImplementation(n, (IMP)insert_sublayer);
			}
		}
	}
}

/* ---- the session: what it is asked to do, and the error it makes ---- */

/*
 * The movie file output is left out: it is what makes the movie file pipeline, whose
 * orientation metadata connection cannot resolve a format here (1654x1240 against
 * 1440x1080, v53), and with it the session's commit fails. A photograph needs none of it.
 */
static bool
is_movie_output(id output)
{
	for (Class c = object_getClass(output); c != Nil; c = class_getSuperclass(c)) {
		const char *name = class_getName(c);

		if (name != NULL && strcmp(name, "AVCaptureMovieFileOutput") == 0) {
			return true;
		}
	}
	return false;
}

static BOOL (*original_can_add_output)(id, SEL, id);
static void (*original_add_output)(id, SEL, id);
static void (*original_add_output_no_connections)(id, SEL, id);

static BOOL
can_add_output(id self, SEL sel, id output)
{
	if (is_movie_output(output)) {
		say("hakios: Camera: -canAddOutput: %s: NO (the movie file pipeline is left out)\n", object_getClassName(output));
		return NO;
	}
	return original_can_add_output(self, sel, output);
}

static void
add_output(id self, SEL sel, id output)
{
	if (is_movie_output(output)) {
		say("hakios: Camera: -addOutput: %s: refused (the movie file pipeline is left out)\n", object_getClassName(output));
		return;
	}
	say("hakios: Camera: -addOutput: %s\n", object_getClassName(output));
	original_add_output(self, sel, output);
	if (strcmp(object_getClassName(output), "AVCapturePhotoOutput") == 0) {
		camtest_photo_output = output;
		say("hakios: Camera: camtest: the photo output seen (%s)\n", desc_of(output));
	}
}

static void
add_output_no_connections(id self, SEL sel, id output)
{
	if (is_movie_output(output)) {
		say("hakios: Camera: -addOutputWithNoConnections: %s: refused (the movie file pipeline is left out)\n",
		    object_getClassName(output));
		return;
	}
	original_add_output_no_connections(self, sel, output);
}

typedef void (*void_fn)(id, SEL);
static void_fn original_session_start, original_session_stop, original_session_begin, original_session_commit;

/* the application's state at a session call: 0 active, 1 inactive, 2 background (UIApplicationState) */
static int
application_state(void)
{
	Class cls = objc_getClass("UIApplication");
	id app;
	long state = -1;

	if (cls == Nil) {
		return -1;
	}
	app = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("sharedApplication"));
	if (app != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(app, sel_registerName("respondsToSelector:"),
	    sel_registerName("applicationState"))) {
		state = (long)((long (*)(id, SEL))objc_msgSend)(app, sel_registerName("applicationState"));
	}
	return (int)state;
}

static void
session_start(id self, SEL sel)
{
	say("hakios: Camera: AVCaptureSession -startRunning (running %d, application state %d)\n",
	    (int)((BOOL (*)(id, SEL))objc_msgSend)(self, sel_registerName("isRunning")), application_state());
	original_session_start(self, sel);
	say("hakios: Camera: AVCaptureSession -startRunning returned (running %d, application state %d)\n",
	    (int)((BOOL (*)(id, SEL))objc_msgSend)(self, sel_registerName("isRunning")), application_state());
	say_session_connections("after startRunning", self);
}

static void
session_stop(id self, SEL sel)
{
	say("hakios: Camera: AVCaptureSession -stopRunning\n");
	original_session_stop(self, sel);
}

static void
session_begin(id self, SEL sel)
{
	say("hakios: Camera: AVCaptureSession -beginConfiguration\n");
	original_session_begin(self, sel);
}

static void
session_commit(id self, SEL sel)
{
	say("hakios: Camera: AVCaptureSession -commitConfiguration\n");
	original_session_commit(self, sel);
	say("hakios: Camera: AVCaptureSession -commitConfiguration done\n");
}

static void (*original_handle_notification)(id, SEL, id, id);

static void
handle_notification(id self, SEL sel, id name, id payload)
{
	{
		char event[96] = "(none)";

		if (name != NULL) {
			strlcpy(event, text_of(name), sizeof(event));
		}
		say("hakios: Camera: AVCaptureSession notification %s payload %s\n", event, desc_of(payload));
		if (camtest && strcmp(event, "DidStartRunning") == 0) {
			camtest_running = true;
			camtest_schedule();
		}
		if (camtest && strcmp(event, "ConfigurationDidBecomeLive") == 0) {
			camtest_config_live = true;
		}
		if (camtest && strcmp(event, "DidStopRunning") == 0) {
			camtest_running = false;
			camtest_config_live = false;
			/* (the sequence begins again when it runs again: the pending steps are no longer its) */
			say("hakios: Camera: camtest: the session stopped: the sequence will begin again\n");
			camtest_scheduled = false;
			camtest_step = 0;
			camtest_generation++;
		}
	}
	if (payload != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(payload, sel_registerName("respondsToSelector:"),
	    sel_registerName("allKeys"))) {
		id keys = ((id (*)(id, SEL))objc_msgSend)(payload, sel_registerName("allKeys"));
		long count = keys != nil ? ((long (*)(id, SEL))objc_msgSend)(keys, sel_registerName("count")) : 0;

		for (long i = 0; i < count && i < 10; i++) {
			id key = ((id (*)(id, SEL, long))objc_msgSend)(keys, sel_registerName("objectAtIndex:"), i);

			say("hakios: Camera:   %s = %s\n", text_of(key),
			    desc_of(((id (*)(id, SEL, id))objc_msgSend)(payload, sel_registerName("objectForKey:"), key)));
		}
	}
	original_handle_notification(self, sel, name, payload);
}

static id (*original_error_for_status)(id, SEL, int, id);

static id
error_for_status(id self, SEL sel, int status, id userInfo)
{
	say("hakios: Camera: AVCaptureSession error for status %d, user info %s\n", status, desc_of(userInfo));
	id error = original_error_for_status(self, sel, status, userInfo);

	say("hakios: Camera:   made %s\n", error_text(error));
	return error;
}

static void (*original_post_runtime_error)(id, SEL, id);

static void
post_runtime_error(id self, SEL sel, id error)
{
	say("hakios: Camera: AVCaptureSession -_postRuntimeError: %s\n", error_text(error));
	original_post_runtime_error(self, sel, error);
}

/* camtest=1 (boot-arg): the payload runs its own sequence: a photograph, then the zoom back to 1x */
static bool
boot_arg(const char *wanted)
{
	char args[1200];
	size_t size = sizeof(args) - 1;

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return false;
	}
	args[size] = '\0';
	return strstr(args, wanted) != NULL;
}

static void
photo_processed(id self, SEL sel, id output, id photo, id error)
{
	(void)self; (void)sel; (void)output;
	say("hakios: Camera: camtest: photograph processed %s, error %s\n", desc_of(photo), desc_of(error));
	if (photo != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(photo, sel_registerName("respondsToSelector:"),
	    sel_registerName("fileDataRepresentation"))) {
		id data = ((id (*)(id, SEL))objc_msgSend)(photo, sel_registerName("fileDataRepresentation"));
		unsigned long length = data != NULL ? ((unsigned long (*)(id, SEL))objc_msgSend)(data, sel_registerName("length")) : 0;

		say("hakios: Camera: camtest: the photograph's data %s, %lu bytes\n",
		    data != NULL ? object_getClassName(data) : "nil", length);
	}
}

static void
photo_finished(id self, SEL sel, id output, id settings, id error)
{
	(void)self; (void)sel; (void)output;
	say("hakios: Camera: camtest: capture finished %s, error %s\n", desc_of(settings), desc_of(error));
	if (camtest && camtest_scheduled && camtest_generation == camtest_photo_generation) {
		camtest_photo_done = true;
		if (error != nil && camtest_photo_attempts < 4) {
			camtest_photo_attempts++;
			camtest_step--;
			say("hakios: Camera: camtest: step %d failed: %s; retry %u in 1 s (when live)\n", camtest_step + 1,
			    desc_of(error), camtest_photo_attempts);
			dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_main_queue(),
			    (void *)(uintptr_t)++camtest_generation, camtest_retry_later);
			return;
		}
		camtest_photo_attempts = 0;
		camtest_generation++;
		camtest_next();
	}
}

/* any other event of the delegate: its name and what it brings (so no selector is missing) */
static void
photo_event(id self, SEL sel, id output, id first, id second)
{
	(void)self; (void)output;
	say("hakios: Camera: camtest: %s: %s, %s\n", sel_getName(sel), desc_of(first), desc_of(second));
}

static void
photo_event_two(id self, SEL sel, id output, id first)
{
	(void)self; (void)output;
	say("hakios: Camera: camtest: %s: %s\n", sel_getName(sel), desc_of(first));
}

static id
photo_delegate(void)
{
	static id delegate;

	if (delegate == nil) {
		Class cls = objc_allocateClassPair(objc_getClass("NSObject"), "HakiosPhotoDelegate", 0);

		if (cls != Nil) {
			/* (the selectors AVFoundation asks for: captureOutput:, not photoOutput:) */
			class_addMethod(cls, sel_registerName("captureOutput:didFinishProcessingPhoto:error:"), (IMP)photo_processed,
			    "v@:@@@");
			class_addMethod(cls, sel_registerName("photoOutput:didFinishProcessingPhoto:error:"), (IMP)photo_processed,
			    "v@:@@@");
			class_addMethod(cls, sel_registerName("captureOutput:didFinishCaptureForResolvedSettings:error:"),
			    (IMP)photo_finished, "v@:@@@");
			class_addMethod(cls, sel_registerName("photoOutput:didFinishCaptureForResolvedSettings:error:"),
			    (IMP)photo_finished, "v@:@@@");
			/* (all of them: a missing one is an exception, and this library cannot catch one) */
			class_addMethod(cls, sel_registerName("captureOutput:didFinishCapturingDeferredPhotoProxy:error:"),
			    (IMP)photo_event, "v@:@@@");
			class_addMethod(cls, sel_registerName("captureOutput:willBeginCaptureForResolvedSettings:"),
			    (IMP)photo_event_two, "v@:@@");
			class_addMethod(cls, sel_registerName("captureOutput:willCapturePhotoForResolvedSettings:"),
			    (IMP)photo_event_two, "v@:@@");
			class_addMethod(cls, sel_registerName("captureOutput:didCapturePhotoForResolvedSettings:"),
			    (IMP)photo_event_two, "v@:@@");
			class_addMethod(cls, sel_registerName("captureOutput:didFinishRecordingLivePhotoMovieForEventualFileAtURL:resolvedSettings:error:"),
			    (IMP)photo_event, "v@:@@@@");
			objc_registerClassPair(cls);
			delegate = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("new"));
		}
	}
	return delegate;
}

static id
camtest_output_of_class(const char *wanted)
{
	id outputs = camtest_session != NULL ? ((id (*)(id, SEL))objc_msgSend)(camtest_session, sel_registerName("outputs")) : nil;
	long count = outputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(outputs, sel_registerName("count")) : 0;

	for (long i = 0; i < count; i++) {
		id output = ((id (*)(id, SEL, long))objc_msgSend)(outputs, sel_registerName("objectAtIndex:"), i);

		for (Class c = object_getClass(output); c != Nil; c = class_getSuperclass(c)) {
			if (strcmp(class_getName(c), wanted) == 0) {
				return output;
			}
		}
	}
	return nil;
}

static void
camtest_take_photo(void *context)
{
	id delegate = photo_delegate(), settings;
	(void)context;
	if (camtest_photo_output == nil) {
		camtest_photo_output = camtest_output_of_class("AVCapturePhotoOutput");
	}
	if (camtest_photo_output == nil || delegate == nil) {
		say("hakios: Camera: camtest: no photo output (%s) or delegate\n", desc_of(camtest_photo_output));
		return;
	}
	if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(camtest_photo_output, sel_registerName("respondsToSelector:"),
	    sel_registerName("setAutoDeferredPhotoDeliveryEnabled:"))) {
		((void (*)(id, SEL, BOOL))objc_msgSend)(camtest_photo_output, sel_registerName("setAutoDeferredPhotoDeliveryEnabled:"),
		    NO);
		say("hakios: Camera: camtest: deferred photo delivery off\n");
	}
	settings = ((id (*)(Class, SEL))objc_msgSend)(objc_getClass("AVCapturePhotoSettings"),
	    sel_registerName("photoSettings"));
	say("hakios: Camera: camtest: capturePhotoWithSettings: %s delegate %s\n", desc_of(settings), desc_of(delegate));
	((void (*)(id, SEL, id, id))objc_msgSend)(camtest_photo_output, sel_registerName("capturePhotoWithSettings:delegate:"),
	    settings, delegate);
	say("hakios: Camera: camtest: capturePhotoWithSettings: asked\n");
}

static void
camtest_zoom_one(void *context)
{
	(void)context;
	if (camtest_device == nil) {
		say("hakios: Camera: camtest: no device to zoom\n");
		return;
	}
	/* (CGFloat is a double here, not a float: the float read was no number at all) */
	say("hakios: Camera: camtest: zoom now %.2f (%.2f to %.2f)\n", ((double (*)(id, SEL))objc_msgSend)(camtest_device,
	    sel_registerName("videoZoomFactor")), ((double (*)(id, SEL))objc_msgSend)(camtest_device,
	    sel_registerName("minAvailableVideoZoomFactor")), ((double (*)(id, SEL))objc_msgSend)(camtest_device,
	    sel_registerName("maxAvailableVideoZoomFactor")));
	if (((BOOL (*)(id, SEL, id *))objc_msgSend)(camtest_device, sel_registerName("lockForConfiguration:"), NULL)) {
		((void (*)(id, SEL, double))objc_msgSend)(camtest_device, sel_registerName("setVideoZoomFactor:"), 2.0);
		((void (*)(id, SEL))objc_msgSend)(camtest_device, sel_registerName("unlockForConfiguration"));
		say("hakios: Camera: camtest: zoom asked 2.0, it is %.2f\n", ((double (*)(id, SEL))objc_msgSend)(camtest_device,
		    sel_registerName("videoZoomFactor")));
		if (((BOOL (*)(id, SEL, id *))objc_msgSend)(camtest_device, sel_registerName("lockForConfiguration:"), NULL)) {
			((void (*)(id, SEL, double))objc_msgSend)(camtest_device, sel_registerName("setVideoZoomFactor:"), 1.0);
			((void (*)(id, SEL))objc_msgSend)(camtest_device, sel_registerName("unlockForConfiguration"));
			say("hakios: Camera: camtest: zoom asked 1.0, it is %.2f\n",
			    ((double (*)(id, SEL))objc_msgSend)(camtest_device, sel_registerName("videoZoomFactor")));
		}
	} else {
		say("hakios: Camera: camtest: the device would not lock\n");
	}
}

static void camtest_switch_back(void *context);

static void
camtest_switch_device(long wanted, bool quiet)
{
	id devices, chosen = nil, inputs, new_input = nil, error = nil;
	long count;
	const char *label = wanted == 4 ? "macro" : wanted == 3 ? "ultra" : wanted == 2 ? "front" : "back";
	if (camtest_session == nil) {
		say("hakios: Camera: camtest: no session to switch\n");
		return;
	}
	devices = ((id (*)(Class, SEL, id))objc_msgSend)(objc_getClass("AVCaptureDevice"),
	    sel_registerName("devicesWithMediaType:"), ((id (*)(Class, SEL, const char *))objc_msgSend)(objc_getClass("NSString"),
	    sel_registerName("stringWithUTF8String:"), "vide"));
	count = devices != NULL ? ((long (*)(id, SEL))objc_msgSend)(devices, sel_registerName("count")) : 0;
	for (long i = 0; i < count && chosen == nil; i++) {
		id device = ((id (*)(id, SEL, long))objc_msgSend)(devices, sel_registerName("objectAtIndex:"), i);

		say("hakios: Camera: camtest: device %ld %s, type %s, position %ld\n", i, desc_of(device),
		    desc_of(((id (*)(id, SEL))objc_msgSend)(device, sel_registerName("deviceType"))),
		    (long)((long (*)(id, SEL))objc_msgSend)(device, sel_registerName("position")));
		if (wanted == 3 || wanted == 4) {
			id dtype = ((id (*)(id, SEL))objc_msgSend)(device, sel_registerName("deviceType"));
			const char *text = dtype != NULL ? ((const char *(*)(id, SEL))objc_msgSend)(dtype, sel_registerName("UTF8String")) : NULL;

			if (text != NULL && strstr(text, wanted == 4 ? "Telephoto" : "UltraWide") != NULL) {
				chosen = device;
			}
		} else if (((long (*)(id, SEL))objc_msgSend)(device, sel_registerName("position")) == wanted) {
			chosen = device;
		}
	}
	if (chosen == nil && wanted == 3) {
		/* the ultra-wide may be a constituent of the back camera, not a device of its own in the list */
		for (long i = 0; i < count && chosen == nil; i++) {
			id device = ((id (*)(id, SEL, long))objc_msgSend)(devices, sel_registerName("objectAtIndex:"), i);
			id constituents = ((BOOL (*)(id, SEL, SEL))objc_msgSend)(device, sel_registerName("respondsToSelector:"),
			    sel_registerName("constituentDevices")) ?
			    ((id (*)(id, SEL))objc_msgSend)(device, sel_registerName("constituentDevices")) : nil;
			long n = constituents != NULL ? ((long (*)(id, SEL))objc_msgSend)(constituents, sel_registerName("count")) : 0;

			for (long j = 0; j < n && chosen == nil; j++) {
				id one = ((id (*)(id, SEL, long))objc_msgSend)(constituents, sel_registerName("objectAtIndex:"), j);
				id uid = ((id (*)(id, SEL))objc_msgSend)(one, sel_registerName("uniqueID"));
				const char *text = uid != NULL ? ((const char *(*)(id, SEL))objc_msgSend)(uid, sel_registerName("UTF8String")) : NULL;

				if (text != NULL && strstr(text, ":2") != NULL) {
					chosen = one;
					say("hakios: Camera: camtest: the ultra device from %s's constituents\n", desc_of(device));
				}
			}
		}
	}
	if (chosen != nil) {
		/* what the device offers, and whether the formats carry the session presets */
		id formats = ((id (*)(id, SEL))objc_msgSend)(chosen, sel_registerName("formats"));
		long n = formats != NULL ? ((long (*)(id, SEL))objc_msgSend)(formats, sel_registerName("count")) : 0;

		say("hakios: Camera: camtest: the %s device has %ld format(s)\n", label, n);
		for (long i = 0; i < n && i < 8; i++) {
			id format = ((id (*)(id, SEL, long))objc_msgSend)(formats, sel_registerName("objectAtIndex:"), i);
			id presets = ((BOOL (*)(id, SEL, SEL))objc_msgSend)(format, sel_registerName("respondsToSelector:"),
			    sel_registerName("AVCaptureSessionPresets")) ?
			    ((id (*)(id, SEL))objc_msgSend)(format, sel_registerName("AVCaptureSessionPresets")) : nil;

			say("hakios: Camera: camtest:   format %ld %s, presets %s\n", i, desc_of(format), desc_of(presets));
		}
	}
	if (chosen == nil && (wanted == 3 || wanted == 4)) {
		Class cls = objc_getClass("AVCaptureDevice");
		SEL by_type = sel_registerName("defaultDeviceWithDeviceType:mediaType:position:");

		if (cls != NULL && ((BOOL (*)(id, SEL, SEL))objc_msgSend)((id)cls, sel_registerName("respondsToSelector:"), by_type)) {
			id type = ((id (*)(Class, SEL, const char *))objc_msgSend)(objc_getClass("NSString"),
			    sel_registerName("stringWithUTF8String:"), wanted == 4 ? "AVCaptureDeviceTypeBuiltInTelephotoCamera" :
			    "AVCaptureDeviceTypeBuiltInUltraWideCamera");
			id media = ((id (*)(Class, SEL, const char *))objc_msgSend)(objc_getClass("NSString"),
			    sel_registerName("stringWithUTF8String:"), "vide");

			chosen = ((id (*)(Class, SEL, id, id, long))objc_msgSend)(cls, by_type, type, media, 1);
			say("hakios: Camera: camtest: the %s device by defaultDeviceWithDeviceType %s\n", label, desc_of(chosen));
		}
	}
	say("hakios: Camera: camtest: the %s device %s\n", label, desc_of(chosen));
	if (chosen == nil) {
		return;
	}
	new_input = ((id (*)(id, SEL, id, id *))objc_msgSend)(((id (*)(id, SEL))objc_msgSend)(objc_getClass("AVCaptureDeviceInput"),
	    sel_registerName("alloc")), sel_registerName("initWithDevice:error:"), chosen, &error);
	say("hakios: Camera: camtest: the %s input %s, error %s\n", label, desc_of(new_input), desc_of(error));
	if (new_input == nil) {
		return;
	}
	((void (*)(id, SEL))objc_msgSend)(camtest_session, sel_registerName("beginConfiguration"));
	inputs = ((id (*)(id, SEL))objc_msgSend)(camtest_session, sel_registerName("inputs"));
	count = inputs != NULL ? ((long (*)(id, SEL))objc_msgSend)(inputs, sel_registerName("count")) : 0;
	for (long i = 0; i < count; i++) {
		((void (*)(id, SEL, id))objc_msgSend)(camtest_session, sel_registerName("removeInput:"),
		    ((id (*)(id, SEL, long))objc_msgSend)(inputs, sel_registerName("objectAtIndex:"), i));
	}
	{
		id preset = ((id (*)(id, SEL))objc_msgSend)(camtest_session, sel_registerName("sessionPreset"));
		BOOL supports = ((BOOL (*)(id, SEL, id))objc_msgSend)(chosen, sel_registerName("supportsAVCaptureSessionPreset:"), preset);

		say("hakios: Camera: camtest: the %s device supports %s: %d\n", label, desc_of(preset), (int)supports);
		if (((BOOL (*)(id, SEL, SEL))objc_msgSend)(camtest_session, sel_registerName("respondsToSelector:"),
		    sel_registerName("_canAddInput:failureReason:"))) {
			id reason = nil;
			BOOL can = ((BOOL (*)(id, SEL, id, id *))objc_msgSend)(camtest_session,
			    sel_registerName("_canAddInput:failureReason:"), new_input, &reason);

			say("hakios: Camera: camtest: _canAddInput: %d, reason %s\n", (int)can, desc_of(reason));
		}
	}
	if (((BOOL (*)(id, SEL, id))objc_msgSend)(camtest_session, sel_registerName("canAddInput:"), new_input)) {
		((void (*)(id, SEL, id))objc_msgSend)(camtest_session, sel_registerName("addInput:"), new_input);
		camtest_device = chosen;
		say("hakios: Camera: camtest: the %s input added\n", label);
	} else {
		say("hakios: Camera: camtest: the session will not take the %s input\n", label);
	}
	((void (*)(id, SEL))objc_msgSend)(camtest_session, sel_registerName("commitConfiguration"));
	say("hakios: Camera: camtest: the configuration committed (%s)\n", label);
	if (quiet) {
		return;
	}
	if (wanted == 2 || wanted == 3) {
		/* after it is live: a photograph there, then back to the wide one and another */
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 3 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, camtest_take_photo);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 12 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, camtest_switch_back);
	} else {
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 3 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, camtest_take_photo);
	}
}

static void
camtest_switch_front(void *context)
{
	(void)context;
	camtest_switch_device(2, false);
}

static void
camtest_switch_back(void *context)
{
	(void)context;
	camtest_switch_device(1, false);
}

static void
camtest_next_later(void *context)
{
	unsigned gen = (unsigned)(uintptr_t)context;

	if (gen == camtest_generation) {
		camtest_next();
	}
}

static void
camtest_photo_timeout(void *context)
{
	unsigned gen = (unsigned)(uintptr_t)context;

	if (gen != camtest_generation || camtest_photo_done) {
		return;
	}
	say("hakios: Camera: camtest: no answer for the photograph in 10 s: on to the next step\n");
	camtest_photo_done = true;
	camtest_generation++;
	camtest_next();
}

static void
camtest_begin_photo(const char *what)
{
	unsigned gen;

	camtest_photo_done = false;
	gen = ++camtest_generation;
	camtest_photo_generation = gen;
	say("hakios: Camera: camtest: photograph %s: asked\n", what);
	camtest_take_photo(NULL);
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), dispatch_get_main_queue(),
	    (void *)(uintptr_t)gen, camtest_photo_timeout);
}

/* one step at a time: the next is planned when this one has answered (or its timeout has) */
static void
camtest_next(void)
{
	say("hakios: Camera: camtest: step %d\n", camtest_step);
	switch (camtest_step) {
	case 0:
		camtest_step++;
		camtest_begin_photo("back");
		break;
	case 1:
		camtest_step++;
		camtest_zoom_one(NULL);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 2:
		camtest_step++;
		camtest_switch_device(2, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 3:
		camtest_step++;
		camtest_begin_photo("front");
		break;
	case 4:
		camtest_step++;
		camtest_switch_device(1, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 5:
		camtest_step++;
		camtest_begin_photo("back again");
		break;
	case 6:
		camtest_step++;
		camtest_switch_device(3, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 7:
		camtest_step++;
		camtest_begin_photo("ultra");
		break;
	case 8:
		camtest_step++;
		camtest_switch_device(1, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 9:
		camtest_step++;
		camtest_switch_device(4, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 10:
		camtest_step++;
		camtest_begin_photo("macro");
		break;
	case 11:
		camtest_step++;
		camtest_switch_device(1, true);
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(),
		    (void *)(uintptr_t)camtest_generation, camtest_next_later);
		break;
	case 12:
		camtest_step++;
		camtest_begin_photo("back last");
		break;
	default:
		say("hakios: Camera: camtest: the sequence is done\n");
		break;
	}
}

static bool
camtest_live(void)
{
	return camtest_running && camtest_config_live;
}

static void
camtest_wait_live(void *context)
{
	unsigned gen = (unsigned)(uintptr_t)context;

	if (gen != camtest_generation || camtest_scheduled) {
		return;
	}
	if (!camtest_live()) {
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_main_queue(), context, camtest_wait_live);
		return;
	}
	camtest_scheduled = true;
	camtest_step = 0;
	camtest_photo_attempts = 0;
	say("hakios: Camera: camtest: the session is live: the sequence begins in 10 s (device %s)\n", desc_of(camtest_device));
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), dispatch_get_main_queue(),
	    (void *)(uintptr_t)gen, camtest_next_later);
}

static void
camtest_retry_later(void *context)
{
	unsigned gen = (unsigned)(uintptr_t)context;

	if (gen != camtest_generation || !camtest_scheduled) {
		return;
	}
	if (!camtest_live()) {
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_main_queue(), context, camtest_retry_later);
		return;
	}
	camtest_next();
}

static void
camtest_schedule(void)
{
	static unsigned tries;

	if (!camtest || camtest_scheduled) {
		return;
	}
	if (camtest_session == nil) {
		/* (the session is seen by a hook: wait for it, DidStartRunning or not; the photo output is looked up at the shutter) */
		if (tries++ < 40) {
			say("hakios: Camera: camtest: not yet (session %s): again in 1 s\n", desc_of(camtest_session));
			dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), dispatch_get_main_queue(), NULL, camtest_schedule_later);
		}
		return;
	}
	if (camtest_device != nil && ((long (*)(id, SEL))objc_msgSend)(camtest_device, sel_registerName("position")) == 2) {
		say("hakios: Camera: camtest: the session is on the front: back first (quietly)\n");
		camtest_switch_device(1, true);
	}
	{
		unsigned gen = ++camtest_generation;

		say("hakios: Camera: camtest: waiting for the session to be live (session %s, photo output %s, device %s)\n",
		    desc_of(camtest_session), desc_of(camtest_photo_output), desc_of(camtest_device));
		camtest_wait_live((void *)(uintptr_t)gen);
	}
}

static bool session_hooks;

static void
hook_session(void)
{
	Class cls = objc_getClass("AVCaptureSession");
	struct { const char *name; const char *types; IMP hook; IMP *original; } methods[] = {
		{ "startRunning", "v@:", (IMP)session_start, (IMP *)&original_session_start },
		{ "stopRunning", "v@:", (IMP)session_stop, (IMP *)&original_session_stop },
		{ "beginConfiguration", "v@:", (IMP)session_begin, (IMP *)&original_session_begin },
		{ "commitConfiguration", "v@:", (IMP)session_commit, (IMP *)&original_session_commit },
		{ "_handleNotification:payload:", "v@:@@", (IMP)handle_notification, (IMP *)&original_handle_notification },
		{ "_errorForFigCaptureSessionNotificationPayloadErrorStatus:userInfo:", "@@:i@", (IMP)error_for_status,
		    (IMP *)&original_error_for_status },
		{ "_postRuntimeError:", "v@:@", (IMP)post_runtime_error, (IMP *)&original_post_runtime_error },
		{ "addInput:", "v@:@", (IMP)add_input, (IMP *)&original_add_input },
		{ "addConnection:", "v@:@", (IMP)add_connection, (IMP *)&original_add_connection },
		{ "canAddOutput:", "B@:@", (IMP)can_add_output, (IMP *)&original_can_add_output },
		{ "addOutput:", "v@:@", (IMP)add_output, (IMP *)&original_add_output },
		{ "addOutputWithNoConnections:", "v@:@", (IMP)add_output_no_connections, (IMP *)&original_add_output_no_connections },
	};

	if (session_hooks) {
		return;
	}
	if (cls == Nil) {
		return;
	}
	session_hooks = true;
	for (unsigned i = 0; i < sizeof(methods) / sizeof(methods[0]); i++) {
		Method m = class_getInstanceMethod(cls, sel_registerName(methods[i].name));

		if (m == NULL) {
			say("hakios: Camera: no AVCaptureSession -%s\n", methods[i].name);
			continue;
		}
		if (!types_are(m, methods[i].types)) {
			say("hakios: Camera: AVCaptureSession -%s has type %s, not %s: left alone\n", methods[i].name,
			    method_getTypeEncoding(m), methods[i].types);
			continue;
		}
		*methods[i].original = method_setImplementation(m, methods[i].hook);
		say("hakios: Camera: AVCaptureSession -%s hooked\n", methods[i].name);
	}
}

/* ---- the devices, once they are registered ---- */

static bool devices_asked;

static void
list_devices(void)
{
	Class cls = objc_getClass("AVCaptureDevice");
	id media = ((id (*)(Class, SEL, const char *))objc_msgSend)(objc_getClass("NSString"),
	    sel_registerName("stringWithUTF8String:"), "vide");      /* AVMediaTypeVideo */
	id devices;
	long n;

	if (cls == Nil) {
		say("hakios: Camera: no AVCaptureDevice to list\n");
		return;
	}
	devices = ((id (*)(Class, SEL, id))objc_msgSend)(cls, sel_registerName("devicesWithMediaType:"), media);
	n = devices != NULL ? ((long (*)(id, SEL))objc_msgSend)(devices, sel_registerName("count")) : 0;
	say("hakios: Camera: %ld video device(s), camera authorization %ld\n", n,
	    (long)((long (*)(Class, SEL, id))objc_msgSend)(cls, sel_registerName("authorizationStatusForMediaType:"), media));
	for (long i = 0; i < n; i++) {
		id d = ((id (*)(id, SEL, long))objc_msgSend)(devices, sel_registerName("objectAtIndex:"), i);
		id formats = ((id (*)(id, SEL))objc_msgSend)(d, sel_registerName("formats"));
		long nf = formats != NULL ? ((long (*)(id, SEL))objc_msgSend)(formats, sel_registerName("count")) : 0;

		say("hakios: Camera: device %ld: type %s position %ld formats %ld uniqueID %s model %s\n", i,
		    text_of(((id (*)(id, SEL))objc_msgSend)(d, sel_registerName("deviceType"))),
		    (long)((long (*)(id, SEL))objc_msgSend)(d, sel_registerName("position")), nf,
		    text_of(((id (*)(id, SEL))objc_msgSend)(d, sel_registerName("uniqueID"))),
		    text_of(((id (*)(id, SEL))objc_msgSend)(d, sel_registerName("modelID"))));
	}
}

static void
install(void *context)
{
	(void)context;
	{
		Class layer = objc_getClass("CALayer");
		Class preview = objc_getClass("AVCaptureVideoPreviewLayer");
		Method bounds = layer != Nil ? class_getInstanceMethod(layer, sel_registerName("setBounds:")) : NULL;
		Method frame = layer != Nil ? class_getInstanceMethod(layer, sel_registerName("setFrame:")) : NULL;

		if (preview_class == Nil && layer != Nil && preview != Nil && bounds != NULL && frame != NULL) {
			preview_class = preview;
			original_set_bounds = (void (*)(id, SEL, rect))method_setImplementation(bounds, (IMP)set_bounds);
			original_set_frame = (void (*)(id, SEL, rect))method_setImplementation(frame, (IMP)set_frame);
			hook_layout();
			say("hakios: Camera: a sublayer of the preview layer without a size takes the preview's\n");
		}
	}
	hook_session();
	if (!queue_alloc_watched) {
		Class cls = objc_getClass("BWImageQueueSinkNode");

		if (cls != Nil) {
			Class meta = object_getClass(cls);
			Method inherited = class_getInstanceMethod(meta, sel_registerName("alloc"));

			if (inherited != NULL && class_addMethod(meta, sel_registerName("alloc"), (IMP)queue_alloc, "@@:")) {
				original_queue_alloc = (id (*)(id, SEL))method_getImplementation(inherited);
				queue_alloc_watched = true;
				say("hakios: Camera: BWImageQueueSinkNode +alloc watched\n");
			}
		}
	}
	if (!devices_asked && objc_getClass("AVCaptureDevice") != Nil) {
		devices_asked = true;
		/* (a little later: the devices are registered by then, and the app has asked for them) */
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 15 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL,
		    (dispatch_function_t)list_devices);
	}
}

static void
install_retry(void *context)
{
	install(context);
}

__attribute__((constructor))
static void
camera_app_init(void)
{
	const char *name = getprogname();

	say("hakios: Camera: the library is in: pid %d, progname %s\n", getpid(), name != NULL ? name : "(null)");
	camtest = boot_arg("camtest=1");
	if (camtest) {
		Class app_class = objc_getClass("UIApplication");
		id app = app_class != NULL ? ((id (*)(Class, SEL))objc_msgSend)(app_class, sel_registerName("sharedApplication")) : nil;

		if (app != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(app, sel_registerName("respondsToSelector:"),
		    sel_registerName("setIdleTimerDisabled:"))) {
			((void (*)(id, SEL, BOOL))objc_msgSend)(app, sel_registerName("setIdleTimerDisabled:"), YES);
			say("hakios: Camera: camtest: the idle timer is off\n");
		}
	}
	if (name == NULL || strcmp(name, "Camera") != 0) {
		return;
	}
	install(NULL);
	/* (this initializer may run before UIKit's and AVFoundation's: again once they are there) */
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 3 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, install_retry);
	dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, install_retry);
	/* (the session may already be running, its DidStartRunning notification gone: try by ourselves) */
	if (camtest) {
		dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 8 * NSEC_PER_SEC), dispatch_get_main_queue(), NULL, camtest_schedule_later);
	}
}
