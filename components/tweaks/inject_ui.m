/*
 * libhakios-ui.dylib: what Settings needs that no Metal of ours gives it.
 *
 *   main_prof=US   every US microseconds the threads of this process are looked at, and the main
 *                  thread's stack printed when it repeats: "ui-prof: main thread N x: image+off".
 *
 *   ui_plan=NAME   the lines of /hakios/etc/NAME run in order on a background thread, UI ones on the
 *                  main queue:
 *                     wait SECONDS     pause
 *                     dump             windows, then labelled or list-like views: class, frame, label
 *                     tap TEXT         the biggest on-screen element whose label contains TEXT is
 *                                      activated (accessibilityActivate), or touched at its centre
 *                     tapx X Y         a touch at the fraction X, Y of the screen (through /dev/hakios-touch)
 *                     scroll PAGES     the first scroll view's content offset, a page at a time
 *                  /hakios/etc/ui-plan-cellular and -about are the Settings tests.
 *
 * Injected into Preferences (darwin/userland/root26-darwin.sh): Settings has no Metal device of its
 * own, CoreAnimation draws it in the window server.
 */
#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <objc/runtime.h>
#import <objc/message.h>

#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <execinfo.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <unistd.h>

static void
say(const char *format, ...)
{
	char line[1200];
	va_list args;
	int n, fd;

	va_start(args, format);
	n = vsnprintf(line, sizeof(line), format, args);
	va_end(args);
	if (n <= 0) {
		return;
	}
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		(void)write(fd, line, (size_t)(n < (int)sizeof(line) ? n : (int)sizeof(line) - 1));
		close(fd);
	}
}

/* A number boot-arg NAME=VALUE in the kernel's boot-args (a whole word), or OTHERWISE. */
static long
boot_arg(const char *name, long otherwise)
{
	static char args[1024];
	size_t size = sizeof(args) - 1, n = strlen(name);

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return otherwise;
	}
	args[size] = '\0';
	for (const char *p = args; (p = strstr(p, name)) != NULL; p += n) {
		if ((p == args || p[-1] == ' ') && p[n] == '=') {
			return strtol(p + n + 1, NULL, 0);
		}
	}
	return otherwise;
}

/* The boot-arg's value as a string, "" when not given. */
static const char *
boot_arg_str(const char *name)
{
	static char value[128];
	static char args[1024];
	size_t size = sizeof(args) - 1, n = strlen(name);
	const char *at;
	size_t len;

	value[0] = '\0';
	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return value;
	}
	args[size] = '\0';
	at = strstr(args, name);
	if (at == NULL || (at != args && at[-1] != ' ') || at[n] != '=') {
		return value;
	}
	len = strcspn(at + n + 1, " ");
	if (len >= sizeof(value)) {
		len = sizeof(value) - 1;
	}
	memcpy(value, at + n + 1, len);
	value[len] = '\0';
	return value;
}

/* =================================================================================================================
 * the main thread's stack, when it repeats
 * ================================================================================================================= */

#define PROF_DEPTH 10

static unsigned prof_us;
static volatile unsigned main_ticks;   /* the __atomic builtins want a plain object, not _Atomic */
static pthread_t main_thread;           /* taken by the constructor, which runs on it */

/* The main queue's heartbeat: a timer on it adds to main_ticks every half second. A main thread that stops
 * turning (a page waiting on a lock, an XPC call, a deadlock) leaves the number where it is. */
static void
heartbeat(void)
{
	dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());

	dispatch_source_set_timer(timer, DISPATCH_TIME_NOW, 500ull * NSEC_PER_MSEC, 100ull * NSEC_PER_MSEC);
	dispatch_source_set_event_handler(timer, ^{
		__atomic_add_fetch(&main_ticks, 1, __ATOMIC_RELAXED);
	});
	dispatch_resume(timer);
}

/* The main thread's stack, taken now: pthread_main_np names it, not its thread name (which need not be set). */
static void
main_stack(unsigned stuck)
{
	thread_act_array_t threads;
	mach_msg_type_number_t count = 0;
	char line[900];
	size_t at;

	if (task_threads(mach_task_self(), &threads, &count) != KERN_SUCCESS) {
		say("ui-prof: task_threads failed\n");
		return;
	}
	for (mach_msg_type_number_t t = 0; t < count; t++) {
		pthread_t thread = pthread_from_mach_thread_np(threads[t]);
		arm_thread_state64_t state;
		mach_msg_type_number_t stateCount = ARM_THREAD_STATE64_COUNT;
		uint64_t stack[PROF_DEPTH] = { 0 };

		if (thread == NULL || thread != main_thread) {
			mach_port_deallocate(mach_task_self(), threads[t]);
			continue;
		}
		if (thread_suspend(threads[t]) == KERN_SUCCESS) {
			if (thread_get_state(threads[t], ARM_THREAD_STATE64, (thread_state_t)&state, &stateCount) == KERN_SUCCESS) {
				uint64_t sp = arm_thread_state64_get_sp(state), fp = arm_thread_state64_get_fp(state);
				uint64_t top = (uint64_t)(uintptr_t)pthread_get_stackaddr_np(thread);

				stack[0] = arm_thread_state64_get_pc(state);
				stack[1] = arm_thread_state64_get_lr(state);
				for (unsigned d = 2; d < PROF_DEPTH && top != 0 && fp >= sp && fp + 16 <= top && (fp & 15) == 0; d++) {
					const uint64_t *record = (const uint64_t *)(uintptr_t)fp;

					stack[d] = record[1];
					if (record[0] <= fp) {
						break;
					}
					fp = record[0];
				}
			}
			thread_resume(threads[t]);
		}
		mach_port_deallocate(mach_task_self(), threads[t]);
		bool runloop = false;

		at = (size_t)snprintf(line, sizeof(line), "ui-prof: main thread stuck %u x:", stuck);
		for (unsigned d = 0; d < PROF_DEPTH && stack[d] != 0 && at < sizeof(line) - 90; d++) {
			Dl_info where = { 0 };
			const char *image = "?";
			uint64_t offset = stack[d];

			if (dladdr((void *)(uintptr_t)stack[d], &where) != 0 && where.dli_fname != NULL) {
				const char *slash = strrchr(where.dli_fname, '/');

				image = slash != NULL ? slash + 1 : where.dli_fname;
				offset -= (uint64_t)(uintptr_t)where.dli_fbase;
			}
			/* a wait in the run loop itself is no hang: the top frames are mach_msg, CoreFoundation,
			 * GraphicsServices. A page blocked in a call has its XPC/CT/UIKit frames above that. */
			if (strstr(image, "GraphicsServices") != NULL) runloop = true;
			at += (size_t)snprintf(line + at, sizeof(line) - at, " %s+0x%llx", image, (unsigned long long)offset);
		}
		if (!runloop) {
			say("%s\n", line);
		}
		vm_deallocate(mach_task_self(), (vm_address_t)threads, count * sizeof(thread_t));
		return;
	}
	vm_deallocate(mach_task_self(), (vm_address_t)threads, count * sizeof(thread_t));
	say("ui-prof: no main thread found among %u\n", count);
}

static void *
prof_main(void *argument)
{
	unsigned last = __atomic_load_n(&main_ticks, __ATOMIC_RELAXED), stuck = 0, said = 0;

	(void)argument;
	say("ui-prof: sampling every %u us\n", prof_us);
	for (;;) {
		unsigned now;

		usleep(prof_us);
		now = __atomic_load_n(&main_ticks, __ATOMIC_RELAXED);
		if (now != last) {
			last = now;
			stuck = 0;
			continue;
		}
		stuck++;
		if (stuck >= 30 && said < 40) {   /* the main queue has not turned for 3 s */
			main_stack(stuck);
			stuck = 0;
			said++;
		}
	}
	return NULL;
}

/* =================================================================================================================
 * the Settings list, by what it says
 * ================================================================================================================= */

/* as include/board/input.h has it: 24 bytes, positions in 1/65535 of the display */
struct ui_touch {
	uint64_t time;
	uint32_t type, finger, x, y;
};

static void
tap_at(double fx, double fy)
{
	struct ui_touch touch = { 0, 1 /* down */, 0, 0, 0 };
	int fd = open("/dev/hakios-touch", O_WRONLY);

	if (fd < 0) {
		say("ui-ax: no touch device: %s\n", strerror(errno));
		return;
	}
	touch.x = (uint32_t)(fx * 65535.0 + 0.5);
	touch.y = (uint32_t)(fy * 65535.0 + 0.5);
	if (write(fd, &touch, sizeof(touch)) != sizeof(touch)) {
		say("ui-ax: touch write failed: %s\n", strerror(errno));
		close(fd);
		return;
	}
	usleep(80000);
	touch.type = 3;   /* up */
	(void)write(fd, &touch, sizeof(touch));
	close(fd);
	say("ui-ax: tapped %.3f,%.3f\n", fx, fy);
}

static NSArray<UIWindow *> *
all_windows(void)
{
	NSMutableArray<UIWindow *> *windows = [NSMutableArray array];

	for (UIScene *scene in [[UIApplication sharedApplication] connectedScenes]) {
		if ([scene isKindOfClass:[UIWindowScene class]]) {
			[windows addObjectsFromArray:((UIWindowScene *)scene).windows];
		}
	}
	if ([windows count] == 0) {
		[windows addObjectsFromArray:[[UIApplication sharedApplication] windows]];
	}
	return windows;
}

static NSString *
label_of(id node)
{
	if ([node isKindOfClass:[UILabel class]]) {
		return ((UILabel *)node).text;
	}
	if ([node isKindOfClass:[UITextView class]]) {
		return ((UITextView *)node).text;
	}
	if ([node isKindOfClass:[UITextField class]]) {
		return ((UITextField *)node).text;
	}
	if ([node respondsToSelector:@selector(accessibilityLabel)]) {
		return [node accessibilityLabel];
	}
	return nil;
}

/* The screen rectangle, in points, of a view (its window's) or of an accessibility element. */
static CGRect
screen_rect(id node, UIWindow *window)
{
	if ([node isKindOfClass:[UIView class]] && window != nil) {
		return [(UIView *)node convertRect:[(UIView *)node bounds] toView:window];
	}
	if ([node respondsToSelector:@selector(accessibilityFrame)]) {
		return [node accessibilityFrame];
	}
	return CGRectZero;
}

#define SCAN_LIMIT 40000

/* Every view and accessibility element below NODE, once each: VISIT gets the object, its label and its
 * screen rectangle. SwiftUI keeps its elements out of the view tree (accessibilityElements), so those are
 * followed too. */
static void
scan(id node, UIWindow *window, NSMutableSet *seen, unsigned *count, void (^visit)(id, NSString *, CGRect))
{
	NSString *label;
	CGRect rect;

	if (node == nil || *count >= SCAN_LIMIT || [seen containsObject:[NSValue valueWithPointer:(__bridge const void *)node]]) {
		return;
	}
	[seen addObject:[NSValue valueWithPointer:(__bridge const void *)node]];
	(*count)++;
	label = label_of(node);
	rect = screen_rect(node, window);
	visit(node, label, rect);
	if ([node isKindOfClass:[UIView class]]) {
		for (UIView *sub in [(UIView *)node subviews]) {
			scan(sub, window, seen, count, visit);
		}
	}
	if ([node respondsToSelector:@selector(accessibilityElements)]) {
		for (id element in [node accessibilityElements]) {
			scan(element, window, seen, count, visit);
		}
	}
}

static void
dump_tree(void)
{
	unsigned total = 0;

	for (UIWindow *window in all_windows()) {
		__block unsigned shown = 0;
	unsigned count = 0;
		NSMutableSet *seen = [NSMutableSet set];

		say("ui-ax: window %s %.0fx%.0f key=%d\n", class_getName([window class]), [window bounds].size.width,
		    [window bounds].size.height, [window isKeyWindow]);
		scan(window, window, seen, &count, ^(id node, NSString *label, CGRect rect) {
			const char *name = class_getName([node class]);
			const bool listy = strstr(name, "Cell") || strstr(name, "Table") || strstr(name, "Collection") ||
			                   strstr(name, "Button") || strstr(name, "Scroll") || strstr(name, "Text") ||
			                   strstr(name, "Label") || strstr(name, "Switch") || strstr(name, "Navigation");

			if ((label.length == 0 && !listy) || shown >= 200 || !CGRectIntersectsRect(rect, [window bounds]) ||
			    rect.size.width < 4 || rect.size.height < 4) {
				return;
			}
			say("ui-ax: %-30s %5.0f,%5.0f %5.0fx%-5.0f %s\n", name, rect.origin.x, rect.origin.y, rect.size.width,
			    rect.size.height, label.length != 0 ? [label UTF8String] : "");
			shown++;
		});
		total += shown;
	}
	say("ui-ax: %u elements\n", total);
}

static void
tap_text(NSString *want)
{
	__block id best = nil;
	__block CGRect bestRect = CGRectZero;
	__block CGFloat bestArea = 0;
	unsigned total = 0;

	for (UIWindow *window in all_windows()) {
		unsigned count = 0;
		NSMutableSet *seen = [NSMutableSet set];

		scan(window, window, seen, &count, ^(id node, NSString *label, CGRect rect) {
			CGFloat area;

			if ([label length] == 0 || [label rangeOfString:want options:NSCaseInsensitiveSearch].location == NSNotFound ||
			    !CGRectIntersectsRect(rect, [window bounds])) {
				return;
			}
			area = rect.size.width * rect.size.height;
			if (area > bestArea) {
				best = node;
				bestRect = rect;
				bestArea = area;
			}
		});
		total += count;
	}
	if (best == nil) {
		say("ui-ax: no %s (of %u elements)\n", [want UTF8String], total);
		return;
	}
	if ([best respondsToSelector:@selector(accessibilityActivate)] && [best accessibilityActivate]) {
		say("ui-ax: %s activated by %s\n", [want UTF8String], class_getName([best class]));
		return;
	}
	if ([best isKindOfClass:[UIView class]]) {
		for (UIView *view = [(UIView *)best superview]; view != nil; view = [view superview]) {
			if ([view accessibilityActivate]) {
				say("ui-ax: %s activated by %s (a parent)\n", [want UTF8String], class_getName([view class]));
				return;
			}
		}
	}
	{
		CGRect screen = [[UIScreen mainScreen] bounds];

		say("ui-ax: %s found (%s) but not activated; touching it\n", [want UTF8String], class_getName([best class]));
		tap_at((bestRect.origin.x + bestRect.size.width / 2) / screen.size.width,
		       (bestRect.origin.y + bestRect.size.height / 2) / screen.size.height);
	}
}

static void
scroll_pages(double pages)
{
	__block UIScrollView *found = nil;

	for (UIWindow *window in all_windows()) {
		unsigned count = 0;
		NSMutableSet *seen = [NSMutableSet set];

		scan(window, window, seen, &count, ^(id node, NSString *label, CGRect rect) {
			if (found == nil && [node isKindOfClass:[UIScrollView class]] && ![node isHidden] && rect.size.height > 100) {
				found = (UIScrollView *)node;
			}
		});
		if (found != nil) {
			break;
		}
	}
	{
		CGPoint offset;
		CGFloat most, to;

		if (found == nil) {
			say("ui-ax: no scroll view\n");
			return;
		}
		offset = [found contentOffset];
		most = MAX(0, [found contentSize].height - [found bounds].size.height);
		to = MIN(most, MAX(0, offset.y + pages * [found bounds].size.height));
		[found setContentOffset:CGPointMake(offset.x, to) animated:NO];
		[found layoutIfNeeded];
		say("ui-ax: scroll %.0f -> %.0f of %.0f\n", offset.y, to, most);
	}
}

/* =================================================================================================================
 * Cellular: what the page sees, and why it says "single sim"
 * ================================================================================================================= */

static void
ui_log_methods(Class cls, const char *filter)
{
	unsigned int count = 0, i;
	Method *list;
	char buffer[900];
	size_t used = 0;

	if (cls == Nil) {
		return;
	}
	list = class_copyMethodList(cls, &count);
	buffer[0] = 0;
	for (i = 0; list != NULL && i < count; i++) {
		const char *name = sel_getName(method_getName(list[i]));
		size_t length;

		if (filter != NULL && strstr(name, filter) == NULL) {
			continue;
		}
		length = strlen(name);
		if (used + length + 2 >= sizeof buffer) {
			break;
		}
		memcpy(buffer + used, name, length);
		used += length;
		buffer[used++] = ' ';
		buffer[used] = 0;
	}
	free(list);
	if (buffer[0] != 0) {
		say("ui-cell: %s methods %s: %s\n", class_getName(cls), filter != NULL ? filter : "(all)", buffer);
	}
}

static void
ui_log_ivars(id object, const char *tag)
{
	unsigned int count = 0, i;
	Ivar *ivars;
	Class cls;

	if (object == nil) {
		return;
	}
	cls = object_getClass(object);
	ivars = class_copyIvarList(cls, &count);
	for (i = 0; ivars != NULL && i < count && i < 80; i++) {
		const char *name = ivar_getName(ivars[i]);
		const char *type = ivar_getTypeEncoding(ivars[i]);
		long offset = (long)ivar_getOffset(ivars[i]);
		char line[360];

		if (name == NULL || type == NULL) {
			continue;
		}
		if (type[0] == '@') {
			id value = object_getIvar(object, ivars[i]);
			NSString *description = value != nil ? [value description] : nil;
			const char *text = description != nil ? description.UTF8String : "(nil)";

			snprintf(line, sizeof line, "ui-cell: %s %s.%s = %.190s\n", tag, class_getName(cls), name, text);
			say("%s", line);
		} else if (strchr("cBiIqQ", type[0]) != NULL) {
			const char *at = (const char *)(__bridge void *)object + offset;
			long long value = 0;

			switch (type[0]) {
			case 'c':
			case 'B': value = *(const char *)at; break;
			case 'i': value = *(const int *)at; break;
			case 'I': value = *(const unsigned *)at; break;
			case 'q': value = *(const long long *)at; break;
			case 'Q': value = (long long)*(const unsigned long long *)at; break;
			}
			snprintf(line, sizeof line, "ui-cell: %s %s.%s = %lld\n", tag, class_getName(cls), name, value);
			say("%s", line);
		}
	}
	free(ivars);
}

static void
ui_hook(Class cls, const char *name, IMP replacement, IMP *original)
{
	Method method;

	if (cls == Nil) {
		return;
	}
	method = class_getInstanceMethod(cls, sel_registerName(name));
	if (method == NULL) {
		say("ui-cell: no -%s on %s\n", name, class_getName(cls));
		return;
	}
	if (method_getImplementation(method) == replacement || (original != NULL && *original != NULL)) {
		return;
	}
	if (original != NULL) {
		*original = method_getImplementation(method);
	}
	method_setImplementation(method, replacement);
	say("ui-cell: hooked -%s on %s\n", name, class_getName(cls));
}

static NSArray *(*ui_orig_specifiers)(id, SEL);
static void (*ui_orig_setup)(id, SEL);
static BOOL (*ui_orig_isdual)(id, SEL);
static BOOL (*ui_orig_devdual)(id, SEL);
static NSArray *(*ui_orig_planitems)(id, SEL);
static NSArray *(*ui_orig_carrieritems)(id, SEL);
static NSArray *(*ui_orig_remoteplans)(id, SEL);

static NSArray *
ui_specifiers(id self, SEL _cmd)
{
	static int times;
	static int reloaded;
	NSArray *result = ui_orig_specifiers(self, _cmd);

	if (boot_arg("ui_force_dualsim", 0) != 0 && !reloaded) {
		reloaded = 1;
		dispatch_async(dispatch_get_main_queue(), ^{
			if ([self respondsToSelector:sel_registerName("reloadSpecifiers")]) {
				((void (*)(id, SEL))objc_msgSend)(self, sel_registerName("reloadSpecifiers"));
				say("ui-cell: reloaded the specifiers once with ui_force_dualsim=1\n");
			}
		});
	}
	if (times++ < 3) {
		say("ui-cell: -[PSUICellularController specifiers] -> %u specifier(s)\n", (unsigned)result.count);
		ui_log_ivars(self, "specifiers");
		for (id spec in result) {
			NSString *description = [spec description];

			say("ui-cell:   %.190s\n", description != nil ? description.UTF8String : "(nil)");
		}
	}
	return result;
}

static void
ui_setup(id self, SEL _cmd)
{
	static int times;

	if (times++ < 4) {
		say("ui-cell: setUpSubscriptionContextMenusGroup: before\n");
		ui_log_ivars(self, "setup");
	}
	ui_orig_setup(self, _cmd);
	if (times <= 4) {
		say("ui-cell: setUpSubscriptionContextMenusGroup: after\n");
		ui_log_ivars(self, "setup-after");
	}
}

static BOOL
ui_isdual(id self, SEL _cmd)
{
	static int logged;
	BOOL was = ui_orig_isdual != NULL ? ui_orig_isdual(self, _cmd) : NO;
	BOOL force = boot_arg("ui_force_dualsim", 0) != 0;

	if (logged++ < 6) {
		say("ui-cell: PSUICellularPlanManagerCache isDualSimSupported %d%s\n", was,
		    force ? " -> forced 1" : "");
		if (logged == 1) {
			ui_log_ivars(self, "plan-cache");
		}
	}
	return force ? YES : was;
}

static NSArray *
ui_planitems(id self, SEL _cmd)
{
	static int logged;
	NSArray *result = ui_orig_planitems(self, _cmd);

	if (logged++ < 6) {
		say("ui-cell: PSUICellularPlanManagerCache planItems %u\n", (unsigned)result.count);
	}
	return result;
}

static NSArray *
ui_carrieritems(id self, SEL _cmd)
{
	static int logged;
	NSArray *result = ui_orig_carrieritems(self, _cmd);

	if (logged++ < 6) {
		say("ui-cell: PSUICellularPlanManagerCache carrierItems %u\n", (unsigned)result.count);
	}
	return result;
}

static NSArray *
ui_remoteplans(id self, SEL _cmd)
{
	static int logged;
	NSArray *result = ui_orig_remoteplans(self, _cmd);

	if (logged++ < 6) {
		say("ui-cell: PSUICellularPlanManagerCache remotePlans %u\n", (unsigned)result.count);
	}
	return result;
}

static BOOL
ui_devdual(id self, SEL _cmd)
{
	static int logged;
	BOOL was = ui_orig_devdual != NULL ? ui_orig_devdual(self, _cmd) : NO;
	BOOL force = boot_arg("ui_force_dualsim", 0) != 0;

	if (logged++ < 6) {
		say("ui-cell: deviceIsDualSIMCapableAndPlansExist %d%s\n", was, force ? " -> forced 1" : "");
	}
	return force ? YES : was;
}

static void
ui_cellular_hooks(void)
{
	static int controller_done, cache_done, said_controller, said_cache;
	Class controller = objc_getClass("PSUICellularController");
	Class cache = objc_getClass("PSUICellularPlanManagerCache");

	if (controller == Nil && !said_controller) {
		said_controller = 1;
		say("ui-cell: PSUICellularController is not loaded yet; the hooks wait\n");
	}
	if (cache == Nil && !said_cache) {
		said_cache = 1;
		say("ui-cell: PSUICellularPlanManagerCache is not loaded yet; the hooks wait\n");
	}
	if (controller != Nil && !controller_done) {
		controller_done = 1;
		ui_hook(controller, "specifiers", (IMP)ui_specifiers, (IMP *)&ui_orig_specifiers);
		ui_hook(controller, "setUpSubscriptionContextMenusGroup:", (IMP)ui_setup, (IMP *)&ui_orig_setup);
		ui_hook(controller, "deviceIsDualSIMCapableAndPlansExist", (IMP)ui_devdual, (IMP *)&ui_orig_devdual);
		ui_log_methods(controller, "sim");
		ui_log_methods(controller, "ubscription");
	}
	if (cache != Nil && !cache_done) {
		cache_done = 1;
		ui_hook(cache, "isDualSimSupported", (IMP)ui_isdual, (IMP *)&ui_orig_isdual);
		ui_hook(cache, "planItems", (IMP)ui_planitems, (IMP *)&ui_orig_planitems);
		ui_hook(cache, "carrierItems", (IMP)ui_carrieritems, (IMP *)&ui_orig_carrieritems);
		ui_hook(cache, "remotePlans", (IMP)ui_remoteplans, (IMP *)&ui_orig_remoteplans);
		ui_log_methods(cache, "plan");
		ui_log_methods(cache, "sim");
	}
}

static void
plan_log(NSString *format, ...)
{
	va_list args;
	NSString *message;

	va_start(args, format);
	message = [[NSString alloc] initWithFormat:format arguments:args];
	va_end(args);
	say("ui-plan: %s\n", message.UTF8String);
	NSLog(@"ui-plan: %@", message);
}

static void
run_plan(void)
{
	const char *name = boot_arg_str("ui_plan");
	NSString *path, *plan;

	if (name[0] == '\0') {
		return;
	}
	path = [@"/hakios/etc/" stringByAppendingString:@(name)];
	plan = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:NULL];
	if (plan == nil) {
		plan_log(@"no %s", [path UTF8String]);
		return;
	}
	plan_log(@"running %s", [path UTF8String]);
	ui_cellular_hooks();
	dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
		unsigned number = 0;

		for (NSString *raw in [plan componentsSeparatedByString:@"\n"]) {
			NSString *line = [raw stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceCharacterSet]];
			NSArray<NSString *> *words;
			NSString *command;

			number++;
			if ([line length] == 0 || [line hasPrefix:@"#"]) {
				continue;
			}
			plan_log(@"line %u: %@", number, line);
			words = [line componentsSeparatedByString:@" "];
			command = words[0];
			if ([command isEqualToString:@"wait"]) {
				unsigned seconds = (unsigned)atoi([words.lastObject UTF8String]);

				plan_log(@"wait %u", seconds);
				sleep(seconds);
				continue;
			}
			dispatch_sync(dispatch_get_main_queue(), ^{
				if ([command isEqualToString:@"dump"]) {
					ui_cellular_hooks();
					dump_tree();
				} else if ([command isEqualToString:@"tap"] && [words count] > 1) {
					tap_text([[words subarrayWithRange:NSMakeRange(1, [words count] - 1)] componentsJoinedByString:@" "]);
				} else if ([command isEqualToString:@"tapx"] && [words count] > 2) {
					tap_at(atof([words[1] UTF8String]), atof([words[2] UTF8String]));
				} else if ([command isEqualToString:@"scroll"]) {
					scroll_pages([words count] > 1 ? atof([words[1] UTF8String]) : 1);
				} else {
					plan_log(@"unknown command: %@", command);
				}
			});
		}
		plan_log(@"done");
	});
}

/* ---- NSXPCConnection, named ---------------------------------------------------------------
 * The main thread hung in a synchronous XPC reply wait (Foundation -> libxpc ->
 * xpc_connection_send_message_with_reply_sync) and neither the service nor the message is in the
 * stack. Every connection made in this process says its service, so the one the hang follows is
 * named. */
static id (*xpc_orig_mach)(id, SEL, NSString *, NSUInteger);
static id (*xpc_orig_service)(id, SEL, NSString *);
static id (*xpc_orig_service_options)(id, SEL, NSString *, NSUInteger);
static id (*xpc_orig_sync)(id, SEL, id);

static NSString *
xpc_name(id connection)
{
	if ([connection respondsToSelector:sel_registerName("serviceName")]) {
		return ((id (*)(id, SEL))objc_msgSend)(connection, sel_registerName("serviceName"));
	}
	return nil;
}

static id
xpc_mach(id self, SEL cmd, NSString *name, NSUInteger options)
{
	say("ui-xpc: mach service %s options %lu\n", name.UTF8String ?: "?", (unsigned long)options);
	return xpc_orig_mach(self, cmd, name, options);
}

static id
xpc_service(id self, SEL cmd, NSString *name)
{
	say("ui-xpc: service %s\n", name.UTF8String ?: "?");
	return xpc_orig_service(self, cmd, name);
}

static id
xpc_service_options(id self, SEL cmd, NSString *name, NSUInteger options)
{
	say("ui-xpc: service %s options %lu\n", name.UTF8String ?: "?", (unsigned long)options);
	return xpc_orig_service_options(self, cmd, name, options);
}

static NSString *xpc_last;
static void log_callers(void);
static void (*proxy_orig_forward)(id, SEL, NSInvocation *);
static NSMethodSignature *(*proxy_orig_signature)(id, SEL, SEL);

static void
proxy_forward(id self, SEL cmd, NSInvocation *invocation)
{
	say("ui-xpc: %s sent to %s\n", sel_getName([invocation selector]), xpc_last.UTF8String ?: "?");
	proxy_orig_forward(self, cmd, invocation);
}

static NSMethodSignature *
proxy_signature(id self, SEL cmd, SEL selector)
{
	say("ui-xpc: signature of %s asked on %s\n", sel_getName(selector), xpc_last.UTF8String ?: "?");
	return proxy_orig_signature(self, cmd, selector);
}

/* The proxy of the last synchronous connection: what is sent through it is named before it
 * waits. Installed once (the proxy class is the same for every service). */
static void
proxy_watch(id proxy, NSString *service)
{
	static bool done;
	Class cls = object_getClass(proxy);
	Method method;

	xpc_last = service;
	if (done || cls == Nil) {
		return;
	}
	done = true;
	if ((method = class_getInstanceMethod(cls, sel_registerName("forwardInvocation:"))) != NULL) {
		proxy_orig_forward = (void *)method_setImplementation(method, (IMP)proxy_forward);
	}
	if ((method = class_getInstanceMethod(cls, sel_registerName("methodSignatureForSelector:"))) != NULL) {
		proxy_orig_signature = (NSMethodSignature *(*)(id, SEL, SEL))method_setImplementation(method, (IMP)proxy_signature);
	}
}

static id
xpc_sync(id self, SEL cmd, id handler)
{
	NSString *name = xpc_name(self);
	id proxy;

	say("ui-xpc: synchronous reply wait on %s\n", name.UTF8String ?: "?");
	if (pthread_main_np()) {
		static int logged;

		if (logged++ < 6) {
			say("ui-xpc:   the wait is on the main thread\n");
			log_callers();
		}
	}
	/* The wait is in the proxy's making, before any message: a failed connection is what a
	 * caller has to handle anyway, so the plan daemon's is failed here on purpose, with an error
	 * -- unless ui_stub_cpd=0 asks for the real one. */
	if ([name isEqualToString:@"com.apple.CellularPlanDaemon.xpc"] && handler != nil) {
		static int said;

		if (boot_arg("ui_stub_cpd", 1) != 0) {
			say("ui-xpc: stub for %s: no plans\n", name.UTF8String);
			((void (^)(id))handler)([NSError errorWithDomain:@"com.hakios.ui" code:4097 userInfo:nil]);
			return nil;
		}
		if (said++ == 0) {
			say("ui-xpc: the plan daemon is not stubbed (ui_stub_cpd=0)\n");
		}
	}
	proxy = xpc_orig_sync(self, cmd, handler);
	proxy_watch(proxy, name);
	return proxy;
}

static void
ui_xpc_hooks(void)
{
	Class cls = objc_getClass("NSXPCConnection");
	struct { const char *sel; IMP hook; IMP *orig; } table[] = {
		{ "initWithMachServiceName:options:", (IMP)xpc_mach, (IMP *)&xpc_orig_mach },
		{ "initWithServiceName:", (IMP)xpc_service, (IMP *)&xpc_orig_service },
		{ "initWithServiceName:options:", (IMP)xpc_service_options, (IMP *)&xpc_orig_service_options },
		{ "synchronousRemoteObjectProxyWithErrorHandler:", (IMP)xpc_sync, (IMP *)&xpc_orig_sync },
	};

	for (unsigned i = 0; cls != Nil && i < sizeof(table) / sizeof(table[0]); i++) {
		Method m = class_getInstanceMethod(cls, sel_registerName(table[i].sel));

		if (m != NULL) {
			*table[i].orig = (IMP)method_setImplementation(m, table[i].hook);
		}
	}
}

/* A wait on a dispatch semaphore or group is not NSXPC, so ui-xpc cannot name it. It is
 * only logged here -- the timeout is passed on unchanged -- with the callers' images and
 * offsets, as the modem test's stack showed TelephonyUtilities waiting on one. */
static void
log_callers(void)
{
	void *frames[12];
	int n = backtrace(frames, 12), i;
	char line[600];
	size_t used = 0;

	line[0] = 0;
	for (i = 2; i < n && used < 450; i++) {
		Dl_info info;

		if (dladdr(frames[i], &info) == 0 || info.dli_fname == NULL) {
			continue;
		}
		const char *slash = strrchr(info.dli_fname, '/');
		used += snprintf(line + used, sizeof(line) - used, "%s+0x%lx ",
		    slash != NULL ? slash + 1 : info.dli_fname,
		    (unsigned long)((uintptr_t)frames[i] - (uintptr_t)info.dli_fbase));
	}
	say("ui-xpc:   callers: %s\n", line);
}

static long
sem_wait_logged(dispatch_semaphore_t dsema, dispatch_time_t timeout)
{
	static int logged;

	if (timeout == DISPATCH_TIME_FOREVER && pthread_main_np() && logged++ < 6) {
		say("ui-xpc: main thread semaphore wait (only logged)\n");
		log_callers();
	}
	return dispatch_semaphore_wait(dsema, timeout);
}

static long
group_wait_logged(dispatch_group_t group, dispatch_time_t timeout)
{
	static int logged;

	if (timeout == DISPATCH_TIME_FOREVER && pthread_main_np() && logged++ < 6) {
		say("ui-xpc: main thread group wait (only logged)\n");
		log_callers();
	}
	return dispatch_group_wait(group, timeout);
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} ui_wait_interpose[] __attribute__((section("__DATA,__interpose"))) = {
	{ (const void *)sem_wait_logged, (const void *)dispatch_semaphore_wait },
	{ (const void *)group_wait_logged, (const void *)dispatch_group_wait },
};

__attribute__((constructor)) static void
ui_init(void)
{
	main_thread = pthread_self();
	ui_xpc_hooks();
	prof_us = (unsigned)boot_arg("main_prof", 0);
	if (prof_us >= 10000) {
		pthread_t thread;

		heartbeat();
		pthread_create(&thread, NULL, prof_main, NULL);
	}
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
		run_plan();
	});
}
