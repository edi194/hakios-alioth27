/*
 * libhakios-commcenter.dylib: Dual-Physical-SIM + 5G NR personality shim for CommCenter.
 *
 * Ported from the alioth iOS 16.5 port (inject_commcenter.c, MIT). The GOT/function
 * addresses below are that build's (20F66); a constructor checks each word before
 * patching, so on Darwin 27.2 it logs "GOT ... holds ..., expected ...; left alone"
 * and changes nothing. It also stays entirely off unless boot-arg dualsim=1/2 with
 * mdm_cc=1. The native AppleBaseband/CommCenter path itself does not need this shim.
 *
 * Leave MobileGestalt's ProductType/HWModelStr untouched (iPhone10,3/D22AP) so
 * AppleBasebandManager finds the matching Mav20 firmware directory cleanly.
 * Interpose RegionInfo -> CH/A (for dual physical SIM policy), patch CommCenter's
 * GOT entry for GsmRadioPersonality::create(registry, hwModel, productType) to call
 * GsmRadioPersonality::create(registry, HardwareConfiguration=28, hwModel, productType)
 * (D53gAP / SDX55M: supportsGemini=1, supports5G=1), and patch
 * GsmRadioPersonality::getDeviceHardwareConfiguration() to return "D22" so
 * system carrier bundles from the D22 IPSW (e.g. CMCC_cn.bundle) still load their
 * overrides_D20_D21_D22.plist (IMSConfig, VoLTE, SMS), while keeping "D53g" for
 * bundles that ship D53g overrides (e.g. CBN_cn.bundle for 5G NR).
 *
 * (2026-12-10, issue #6) From edi194's dual-SIM commit (2ca571e5): this file as it is in printlndarling/hakios-thyme
 * (userland/src/inject_commcenter.c, MIT, the same licence as this directory), whose dual-SIM personality approach it
 * is. Here a MODEM=1 package puts it into CommCenter only (build.sh's INJECT), and it does nothing unless the
 * boot-args have dualsim=1 (or 2) with mdm_cc=1: without them MGCopyAnswer passes every key through and no GOT entry
 * is touched. All of it is inside CommCenter's process: MobileGestalt itself, its cache and every other program keep
 * the phone's own answers (RegionInfo, ProductType iPhone10,3).
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dirent.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <libkern/OSCacheControl.h>
#include <limits.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach/mach.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <sys/ucontext.h>
#include <unistd.h>

extern CFTypeRef MGCopyAnswer(CFStringRef key);
extern const void *_dyld_get_shared_cache_range(size_t *length);

#define CACHE_BASE                     0x180000000UL
#define CC_CREATE_3ARG_VA              0x1ef78276cUL
#define CC_CREATE_4ARG_VA              0x1ef7827b8UL
#define CC_PERSONALITY_GET_HW_GOT_OFF  0x15170e0UL
#define CC_PERSONALITY_CREATE_GOT_OFF  0x15170e8UL
#define CC_OVERRIDE_LOOP_RET_OFF       0x00f03eb4UL
#define CC_CB_VERIFY_RET1_OFF          0x00c803a8UL
#define CC_CB_VERIFY_RET2_OFF          0x00c804e4UL
#define CC_CB_VERIFY_RET3_OFF          0x00c80600UL
#define HW_CONFIG_D53GAP_GEMINI_5G     28

void *real_create_with_hw;
static const char *(*real_get_hw_config)(void *self);
static uintptr_t dsc_slide;
static uintptr_t cc_base;

static void
say_raw(const char *msg)
{
	(void)write(STDERR_FILENO, msg, strlen(msg));
}

static void stub_sim_toolkit(void);

static void
report_fault(int sig, siginfo_t *info, void *opaque)
{
	ucontext_t *ctx = opaque;
	uintptr_t vals[5] = {
		(uintptr_t)sig,
		(uintptr_t)(info ? info->si_addr : NULL),
		(uintptr_t)ctx->uc_mcontext->__ss.__pc - dsc_slide,
		(uintptr_t)ctx->uc_mcontext->__ss.__pc - cc_base,
		(uintptr_t)ctx->uc_mcontext->__ss.__lr - dsc_slide,
	};
	char line[200] = "hakios.commcenter: FAULT sig/addr/pc-dsc/pc-cc/lr-dsc";
	size_t len = strlen(line);
	static const char hex[] = "0123456789abcdef";

	for (unsigned i = 0; i < 5; i++) {
		line[len++] = ' ';
		for (int s = (int)sizeof(uintptr_t) * 8 - 4; s >= 0; s -= 4) {
			line[len++] = hex[(vals[i] >> s) & 15];
		}
	}
	line[len++] = '\n';
	(void)write(STDERR_FILENO, line, len);
	kill(getpid(), sig);
}

static void
log_once(int *flag, const char *msg)
{
	if (__atomic_exchange_n(flag, 1, __ATOMIC_RELAXED) == 0) {
		say_raw(msg);
	}
}

/* A number boot-arg NAME=VALUE in the kernel's boot-args (a whole word), or `otherwise' (as audio_plugin.c's). */
static long
boot_arg(const char *args, const char *name, long otherwise)
{
	size_t n = strlen(name);

	for (const char *p = args; (p = strstr(p, name)) != NULL; p += n) {
		if ((p == args || p[-1] == ' ') && p[n] == '=') {
			return strtol(p + n + 1, NULL, 0);
		}
	}
	return otherwise;
}

/* (issue #6) dualsim=N with mdm_cc=1, else 0; read once (dyld may call the interposer before the constructor) */
static int
dualsim_level(void)
{
	static int level = -1;
	int seen = __atomic_load_n(&level, __ATOMIC_RELAXED);

	if (seen < 0) {
		char args[1024] = "";
		size_t size = sizeof(args) - 1;

		seen = 0;
		if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0 && boot_arg(args, "mdm_cc", 0) >= 1) {
			seen = (int)boot_arg(args, "dualsim", 0);
		}
		if (seen < 0) {
			seen = 0;
		}
		__atomic_store_n(&level, seen, __ATOMIC_RELAXED);
	}
	return seen;
}

/* sim_single=1 with dualsim=1: the CommCenter personality is one physical SIM, whatever the baseband reports
 * (the X55's UIM has two slots); the data subscription then has no second line to switch to. */
static int
sim_single_level(void)
{
	static int level = -1;
	int seen = __atomic_load_n(&level, __ATOMIC_RELAXED);

	if (seen < 0) {
		char args[1024] = "";
		size_t size = sizeof(args) - 1;

		seen = 0;
		if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0)
			seen = boot_arg(args, "sim_single", 0) != 0;
		__atomic_store_n(&level, seen, __ATOMIC_RELAXED);
	}
	return seen;
}

static CFTypeRef
my_MGCopyAnswer(CFStringRef key)
{
	static int logged_ri;

	if (key != NULL && dualsim_level() >= 1 && CFEqual(key, CFSTR("RegionInfo"))) {
		log_once(&logged_ri, "hakios.commcenter: RegionInfo -> CH/A\n");
		return CFRetain(CFSTR("CH/A"));
	}
	return MGCopyAnswer(key);
}

static bool
bundle_dir_has_d53g(const char *path)
{
	if (path == NULL || path[0] != '/') {
		return false;
	}
	DIR *dir = opendir(path);
	if (dir == NULL) {
		const char *slash = strrchr(path, '/');
		if (slash == NULL || slash == path) {
			return false;
		}
		size_t dir_len = (size_t)(slash - path);
		if (dir_len >= PATH_MAX) {
			return false;
		}
		char parent[PATH_MAX];
		memcpy(parent, path, dir_len);
		parent[dir_len] = '\0';
		dir = opendir(parent);
		if (dir == NULL) {
			return false;
		}
	}
	bool found = false;
	struct dirent *ent;
	while ((ent = readdir(dir)) != NULL) {
		if (strstr(ent->d_name, "D53g") != NULL) {
			found = true;
			break;
		}
	}
	closedir(dir);
	return found;
}

static bool
read_libcxx_string(uintptr_t addr, char *out, size_t out_sz)
{
	if (addr <= 0x100000000UL || (addr & 0x7UL) != 0 || out_sz < 2) {
		return false;
	}
	int8_t tag = *(const int8_t *)(addr + 23);
	const char *src = NULL;
	size_t len = 0;
	if (tag >= 0) {
		len = (size_t)tag;
		if (len > 22) {
			return false;
		}
		src = (const char *)addr;
	} else {
		src = *(const char *const *)addr;
		len = *(const size_t *)(addr + 8);
		if ((uintptr_t)src <= 0x100000000UL) {
			return false;
		}
	}
	if (len == 0 || len >= out_sz) {
		return false;
	}
	memcpy(out, src, len);
	out[len] = '\0';
	return true;
}

static const char *
my_get_device_hw_config(void *self)
{
	static int logged_d53g, logged_d22;
	uintptr_t ret_addr = (uintptr_t)__builtin_return_address(0);
	const char *ret = "D22";

	if (ret_addr == cc_base + CC_OVERRIDE_LOOP_RET_OFF) {
		uintptr_t caller_fp = (uintptr_t)__builtin_frame_address(1);
		if (caller_fp > 0x100000000UL && (caller_fp & 0x7UL) == 0) {
			CFStringRef *begin = *(CFStringRef **)(caller_fp - 0xd0);
			CFStringRef *end = *(CFStringRef **)(caller_fp - 0xc8);
			if (begin != NULL && end > begin && (uintptr_t)(end - begin) < 64) {
				bool has_d53g = false;
				bool has_d22 = false;
				for (CFStringRef *p = begin; p < end; p++) {
					CFStringRef s = *p;
					if (s == NULL || CFGetTypeID(s) != CFStringGetTypeID()) {
						continue;
					}
					if (CFStringFind(s, CFSTR("D53g"), 0).location != kCFNotFound) {
						has_d53g = true;
						break;
					}
					if (CFStringFind(s, CFSTR("D22"), 0).location != kCFNotFound) {
						has_d22 = true;
					}
				}
				if (has_d53g) {
					ret = "D53g";
				} else if (has_d22) {
					ret = "D22";
				}
			}
		}
	} else if (ret_addr == cc_base + CC_CB_VERIFY_RET1_OFF ||
	    ret_addr == cc_base + CC_CB_VERIFY_RET2_OFF ||
	    ret_addr == cc_base + CC_CB_VERIFY_RET3_OFF) {
		uintptr_t caller_fp = (uintptr_t)__builtin_frame_address(1);
		char path[PATH_MAX];
		if (caller_fp > 0x100000000UL && (caller_fp & 0x7UL) == 0 &&
		    read_libcxx_string(caller_fp - 0x150, path, sizeof(path)) &&
		    bundle_dir_has_d53g(path)) {
			ret = "D53g";
		}
	}

	if (strcmp(ret, "D53g") == 0) {
		if (__atomic_exchange_n(&logged_d53g, 1, __ATOMIC_RELAXED) == 0) {
			const char *orig = real_get_hw_config ? real_get_hw_config(self) : NULL;
			char buf[128];
			snprintf(buf, sizeof(buf),
			    "hakios.commcenter: getDeviceHardwareConfiguration (%s) -> D53g\n",
			    orig ? orig : "(null)");
			say_raw(buf);
		}
	} else {
		if (__atomic_exchange_n(&logged_d22, 1, __ATOMIC_RELAXED) == 0) {
			const char *orig = real_get_hw_config ? real_get_hw_config(self) : NULL;
			char buf[128];
			snprintf(buf, sizeof(buf),
			    "hakios.commcenter: getDeviceHardwareConfiguration (%s) -> D22\n",
			    orig ? orig : "(null)");
			say_raw(buf);
		}
	}
	return ret;
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} commcenter_mg_interpose __attribute__((section("__DATA,__interpose"))) = {
	(const void *)my_MGCopyAnswer, (const void *)MGCopyAnswer
};

__attribute__((naked)) static void
my_create_trampoline(void)
{
	__asm__ volatile(
	    "mov x3, x2\n"
	    "mov x2, x1\n"
	    "mov w1, #28\n"
	    "adrp x16, _real_create_with_hw@PAGE\n"
	    "ldr x16, [x16, _real_create_with_hw@PAGEOFF]\n"
	    "br x16\n"
	);
}


/* Darwin 27.2: libBasebandManagerICE's CPMSModule asserts (ABM ASSERT fCPMSAgent) when
 * +[CPMSAgent sharedCPMSAgent] is nil. Force the support methods on, and make
 * +sharedCPMSAgent return a CPMSAgent instance even if its own once-block cached nil. */
static BOOL cpms_supported_any(id self, SEL _cmd)
{
	(void)self; (void)_cmd;
	return YES;
}
static BOOL cpms_supported_client(id self, SEL _cmd, id client)
{
	(void)self; (void)_cmd; (void)client;
	return YES;
}
static void (*cpms_orig_register)(id, SEL);
static BOOL cpms_register_yes(id self, SEL _cmd)
{
	if (cpms_orig_register) cpms_orig_register(self, _cmd);
	return YES;
}
static id (*cpms_orig_shared)(id, SEL);
static id cpms_shared_fallback(id self, SEL _cmd)
{
	id a = cpms_orig_shared ? cpms_orig_shared(self, _cmd) : nil;
	if (a == nil) {
		a = class_createInstance((Class)self, 0);
		if (a != nil) {
			id r = ((id (*)(id, SEL))objc_msgSend)(a, sel_registerName("init"));
			if (r != nil) a = r;
		}
		say_raw("hakios.commcenter: sharedCPMSAgent nil -> fallback CPMSAgent instance\n");
	}
	return a;
}
static void cpms_install_fallback(void)
{
	Class c = objc_getClass("CPMSAgent");
	char buf[256];
	Method m1 = nil, m2 = nil, m3 = nil, m4 = nil;
	IMP i1 = NULL, i2 = NULL, i3 = NULL, i4 = NULL;
	if (c == Nil) {
		say_raw("hakios.commcenter: CPMSAgent class absent\n");
		return;
	}
	m1 = class_getClassMethod(c, sel_registerName("isCPMSSupportedForAnyClient"));
	m2 = class_getClassMethod(c, sel_registerName("isCPMSSupported"));
	m3 = class_getClassMethod(c, sel_registerName("isCPMSSupportedForClient:"));
	m4 = class_getClassMethod(c, sel_registerName("sharedCPMSAgent"));
	if (m1) i1 = method_setImplementation(m1, (IMP)cpms_supported_any);
	if (m2) i2 = method_setImplementation(m2, (IMP)cpms_supported_any);
	if (m3) i3 = method_setImplementation(m3, (IMP)cpms_supported_client);
	if (m4) {
		cpms_orig_shared = (id (*)(id, SEL))method_getImplementation(m4);
		i4 = method_setImplementation(m4, (IMP)cpms_shared_fallback);
	}
	{
		Method mr = class_getInstanceMethod(c, sel_registerName("registerForNotifications"));
		if (mr) cpms_orig_register = (void (*)(id, SEL))method_setImplementation(mr, (IMP)cpms_register_yes);
	}
	{
		BOOL any = ((BOOL (*)(id, SEL))objc_msgSend)((id)c, sel_registerName("isCPMSSupportedForAnyClient"));
		id agent = ((id (*)(id, SEL))objc_msgSend)((id)c, sel_registerName("sharedCPMSAgent"));
		snprintf(buf, sizeof(buf),
		    "hakios.commcenter: CPMSAgent class=%p m=%p/%p/%p/%p old=%p/%p/%p/%p any=%d agent=%p\n",
		    (void *)c, (void *)m1, (void *)m2, (void *)m3, (void *)m4,
		    (void *)i1, (void *)i2, (void *)i3, (void *)i4, (int)any, (void *)agent);
		say_raw(buf);
	}
}

/* iOS 27.2: capabilities::abs::shouldBoot() is the BootModule gate; returning 0 selects
 * ABM's native fake-boot path (waits for bootstage/Baseband alive without BBUpdater/FDR). */
static uint64_t
shouldboot_adrp(uint32_t insn, uint64_t pc)
{
	int64_t imm = (int64_t)(((insn >> 5) & 0x7ffff) << 2 | ((insn >> 29) & 3));
	if (imm & (1LL << 20)) imm -= (1LL << 21);
	return (pc & ~0xfffULL) + ((uint64_t)imm << 12);
}
static void
patch_should_boot(void)
{
	void *sym = dlsym(RTLD_DEFAULT, "_ZN12capabilities3abs10shouldBootEv");
	if (sym == NULL) sym = dlsym(RTLD_DEFAULT, "__ZN12capabilities3abs10shouldBootEv");
	if (sym == NULL) { say_raw("hakios.commcenter: shouldBoot symbol not found\n"); return; }
	uint32_t *w = (uint32_t *)sym;
	if ((w[0] & 0x9f00001f) != 0x90000008 || (w[1] & 0xff8003ff) != 0x91000108 ||
	    w[2] != 0x38bfc108 || w[3] != 0x36000088 ||
	    (w[4] & 0x9f00001f) != 0x90000008 || (w[5] & 0xffc003ff) != 0x39400100 ||
	    w[6] != 0xd65f03c0) {
		char b[140];
		snprintf(b, sizeof(b), "hakios.commcenter: shouldBoot prologue mismatch: %08x %08x %08x %08x %08x %08x %08x\n",
		    w[0], w[1], w[2], w[3], w[4], w[5], w[6]);
		say_raw(b);
		return;
	}
	uint64_t page = shouldboot_adrp(w[4], (uint64_t)sym + 16);
	uint64_t flag_addr = page + ((w[5] >> 10) & 0xfff);
	bool orig = ((bool (*)(void))sym)();
	uint64_t pg = flag_addr & ~0xfffULL;
	kern_return_t kr = vm_protect(mach_task_self(), (vm_address_t)pg, 0x1000, FALSE,
	    VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
	if (kr != KERN_SUCCESS) {
		char b[128];
		snprintf(b, sizeof(b), "hakios.commcenter: shouldBoot vm_protect(%p) failed (%d)\n",
		    (void *)(uintptr_t)pg, kr);
		say_raw(b);
		return;
	}
	*(volatile uint8_t *)(uintptr_t)flag_addr = 0;
	__sync_synchronize();
	char b[160];
	snprintf(b, sizeof(b), "hakios.commcenter: shouldBoot %d -> 0 (fake boot), sym=%p flag=%p\n",
	    orig ? 1 : 0, sym, (void *)(uintptr_t)flag_addr);
	say_raw(b);
}

static void
cap_make_writable(uintptr_t addr, int executable)
{
	vm_address_t page = (vm_address_t)addr & ~(vm_address_t)(vm_page_size - 1);
	vm_address_t end = (vm_address_t)(addr + 1);
	vm_address_t last = (end - 1) & ~(vm_address_t)(vm_page_size - 1);
	vm_prot_t prot = VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY;

	if (executable) {
		prot |= VM_PROT_EXECUTE;
	}
	for (vm_address_t p = page; p <= last; p += (vm_address_t)vm_page_size) {
		kern_return_t kr = vm_protect(mach_task_self(), p, (vm_size_t)vm_page_size, FALSE, prot);
		if (kr != KERN_SUCCESS) {
			char b[128];
			snprintf(b, sizeof(b), "hakios.commcenter: vm_protect(%p) failed (%d)\n",
			    (void *)(uintptr_t)p, kr);
			say_raw(b);
		}
	}
}

/* Give a patched text page its execute right back. vm_protect above passes no
 * VM_PROT_EXECUTE, so a page that keeps running code (CommCenter+0x960000 holds both
 * the needToLaunch call and the code the SIGBUS came from, 0x96019c) must be restored. */
static void
cap_make_executable(uintptr_t addr)
{
	vm_address_t page = (vm_address_t)addr & ~(vm_address_t)(vm_page_size - 1);
	kern_return_t kr = vm_protect(mach_task_self(), page, (vm_size_t)vm_page_size, FALSE,
	    VM_PROT_READ | VM_PROT_EXECUTE);

	if (kr != KERN_SUCCESS) {
		char b[128];
		snprintf(b, sizeof(b), "hakios.commcenter: vm_protect RX(%p) failed (%d)\n",
		    (void *)(uintptr_t)page, kr);
		say_raw(b);
	}
}

/* CommCenter's needToLaunchSetUpeSIMWithCompletion handler asks the plan controller, and that
 * call waits for the baseband's answer; in a RAM boot with no answer it never comes, so
 * CommCenter sends no reply and the synchronous caller in Settings hangs on it. The waiting
 * call in the handler (CommCenter+0x960420) is made to answer NO itself: the handler then sends
 * its own reply ("result=0") through the reply block it already holds. The instruction there is
 * blraa in the shipped binary and blr in the port's stripped system image, so both are taken. */
static uintptr_t
main_executable_base(const char **name_out, unsigned *count_out)
{
	uint32_t count = _dyld_image_count();
	uint32_t i;
	const char *name0 = count > 0 ? _dyld_get_image_name(0) : NULL;

	*count_out = count;
	*name_out = name0 != NULL ? name0 : "(none)";
	for (i = 0; i < count; i++) {
		const char *name = _dyld_get_image_name(i);

		if (name != NULL && strstr(name, "CommCenter") != NULL) {
			*name_out = name;
			return (uintptr_t)_dyld_get_image_header(i);
		}
	}
	for (i = 0; i < count; i++) {
		const struct mach_header *hdr = _dyld_get_image_header(i);

		if (hdr != NULL && hdr->filetype == MH_EXECUTE) {
			const char *name = _dyld_get_image_name(i);

			if (name != NULL) {
				*name_out = name;
			}
			return (uintptr_t)hdr;
		}
	}
	return (uintptr_t)_dyld_get_image_header(0);
}

static void
patch_need_to_launch(void)
{
	const char *name;
	unsigned count;
	uintptr_t base = main_executable_base(&name, &count);
	uint32_t magic = base != 0 ? *(const uint32_t *)base : 0;
	uint32_t *insn = (uint32_t *)(base + 0x960420UL);
	char b[256];

	snprintf(b, sizeof(b), "hakios.commcenter: base=%p (%s) images=%u magic=%08x\n",
	    (void *)base, name, count, magic);
	say_raw(b);
	if (magic != 0xfeedfacfU) {
		return;
	}
	{
		uint32_t was = *insn;

		snprintf(b, sizeof(b), "hakios.commcenter: at %p: %08x %08x %08x %08x\n",
		    (void *)(insn - 2), insn[-2], insn[-1], insn[0], insn[1]);
		say_raw(b);
		if (was != 0xd73f0910U && was != 0xd63f0100U) {  /* blraa x8, x16; blr x8 */
			snprintf(b, sizeof(b), "hakios.commcenter: needToLaunch call is %08x; left alone\n", was);
			say_raw(b);
			return;
		}
	}
	cap_make_writable((uintptr_t)insn, 1);
	*insn = 0xd2800000U;            /* mov x0, #0 */
	__sync_synchronize();
	cap_make_executable((uintptr_t)insn);
	/* (not __builtin___clear_cache: on arm64e it is a call to ___clear_cache, which libSystem does not export) */
	sys_icache_invalidate(insn, sizeof(*insn));
	snprintf(b, sizeof(b), "hakios.commcenter: needToLaunchSetUpeSIM call -> NO (%p)\n", (void *)insn);
	say_raw(b);
}

static void
cap_spoof_bool(const char *sym, size_t res_off, size_t flag_off, const char *name, int enable)
{
	void *fn = dlsym(RTLD_DEFAULT, sym);
	if (fn == NULL) {
		char b[160];
		snprintf(b, sizeof(b), "hakios.commcenter: %s symbol missing\n", name);
		say_raw(b);
		return;
	}
	int before = ((int (*)(void))fn)();
	if (enable != 0) {
		uint8_t *res = (uint8_t *)fn + res_off;
		uint8_t *flag = (uint8_t *)fn + flag_off;
		cap_make_writable((uintptr_t)res, 0);
		cap_make_writable((uintptr_t)flag, 0);
		*res = enable > 0 ? 1 : 0;   /* (the cached answer, then its valid flag) */
		__sync_synchronize();
		*flag = 1;
		__sync_synchronize();
	}
	int after = ((int (*)(void))fn)();
	char b[192];
	snprintf(b, sizeof(b), "hakios.commcenter: %s %d -> %d\n", name, before, after);
	say_raw(b);
}

static void
cap_log_bool(const char *sym, const char *name)
{
	void *fn = dlsym(RTLD_DEFAULT, sym);
	if (fn == NULL) {
		char b[160];
		snprintf(b, sizeof(b), "hakios.commcenter: %s symbol missing\n", name);
		say_raw(b);
		return;
	}
	int v = ((int (*)(void))fn)();
	char b[160];
	snprintf(b, sizeof(b), "hakios.commcenter: %s %d\n", name, v);
	say_raw(b);
}

__attribute__((constructor)) static void
hook_personality_create(void)
{
	patch_should_boot();
	cpms_install_fallback();
	patch_need_to_launch();
	stub_sim_toolkit();
	if (dualsim_level() < 1) {
		say_raw("hakios.commcenter: off (dualsim=1 with mdm_cc=1 turns it on)\n");
		return;
	}
	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_sigaction = report_fault;
	sa.sa_flags = SA_SIGINFO | SA_RESETHAND;
	sigemptyset(&sa.sa_mask);
	sigaction(SIGSEGV, &sa, NULL);
	sigaction(SIGBUS, &sa, NULL);

	/* iOS 27.2: GsmRadioPersonality moved behind the capabilities::ct table
	 * (libTelephonyCapabilities).  A Chinese iPhone with two physical SIM slots is
	 * selected by supportsDualPhysicalSIM()/supportsGemini(); the X55/Mav20
	 * itself already exposes two UIM slots.  Force the two caches true unless the
	 * live product already says so, and log the otherwise-unseen values. */
	const int single = sim_single_level();

	if (single)
		say_raw("hakios.commcenter: sim_single=1: supportsDualPhysicalSIM and supportsGemini forced 0\n");
	cap_spoof_bool("_ZN12capabilities2ct23supportsDualPhysicalSIMEv", 0x1fd4e6faUL, 0x1fd4ec0cUL,
	    "supportsDualPhysicalSIM", single ? -1 : 1);
	cap_spoof_bool("_ZN12capabilities2ct14supportsGeminiEv", 0x1fd6d0c4UL, 0x1fd6d5ecUL,
	    "supportsGemini", single ? -1 : 1);
	cap_log_bool("_ZN12capabilities2ct10supports5GEv", "supports5G");
	cap_log_bool("_ZN12capabilities2ct42supportsDualSIMSingleStackWithCrossMappingEv",
	    "supportsDualSIMSingleStackWithCrossMapping");
}

/* --- a stable, predictable label identity per slot ------------------------------------------
 *
 * iOS keys a message's line by the subscription's labelID (IMChat.lastAddressedSIMID holds it),
 * and draws the SIM badge from the label that labelID resolves to. A RAM boot has no data
 * partition, so anything remembered across boots is gone anyway; what CommCenter hands out must
 * therefore be predictable from the slot alone. Slot one always gets ...0001, slot two ...0002,
 * and the same value goes into the ivar the XPC encoding reads, not just into the getter.
 *
 * (2026-12-10, issue #6) edi194's 469e659, adapted to this tree: the ids and the label names are constant CFStrings
 * (469e659 kept stringWithUTF8String:'s autoreleased answer in a static without a retain -- freed when its pool
 * drains; the 36-character id is no tagged pointer); every hook refuses a slot that is already filled (as
 * libhakios.prefs' pm_hook: hooked twice, the slot would hold our own function -- a call loop); and nothing scans the
 * class list unless dualsim=2 asks for the probes (see the label record below).
 */
static const char *const cc_label_ids[3] = {
	NULL,
	"A1F00000-0000-4000-8000-000000000001",
	"A1F00000-0000-4000-8000-000000000002",
};

static id (*cc_orig_labelid)(id, SEL);
static void (*cc_orig_setlabelid)(id, SEL, id);
static void (*cc_orig_getsimlabel)(id, SEL, id, void (^)(id, id));
static Ivar cc_labelid_ivar;
static int cc_label_logged[3];

static BOOL
cc_responds(id object, const char *name)
{
	return object != nil && ((BOOL (*)(id, SEL, SEL))objc_msgSend)(object,
	    sel_registerName("respondsToSelector:"), sel_registerName(name));
}

static unsigned
cc_slot_of(id context)
{
	unsigned slot = 0;

	if (cc_responds(context, "slotID")) {
		slot = (unsigned)((unsigned long (*)(id, SEL))objc_msgSend)(context, sel_registerName("slotID"));
	}
	if (slot == 1 || slot == 2) {
		return slot;
	}
	if (cc_responds(context, "uuid")) {
		id uuid = ((id (*)(id, SEL))objc_msgSend)(context, sel_registerName("uuid"));
		if (cc_responds(uuid, "UUIDString")) {
			id text = ((id (*)(id, SEL))objc_msgSend)(uuid, sel_registerName("UUIDString"));
			const char *utf8 = cc_responds(text, "UTF8String") ?
			    ((const char *(*)(id, SEL))objc_msgSend)(text, sel_registerName("UTF8String")) : NULL;
			size_t length = utf8 != NULL ? strlen(utf8) : 0;

			if (length >= 4) {
				if (strcmp(utf8 + length - 4, "0001") == 0) {
					return 1;
				}
				if (strcmp(utf8 + length - 4, "0002") == 0) {
					return 2;
				}
			}
		}
	}
	return 0;
}

/* the slot's label id and label name: constant CFStrings (toll-free NSStrings, never freed) */
static id
cc_label_id(unsigned slot)
{
	switch (slot) {
	case 1:
		return (id)CFSTR("A1F00000-0000-4000-8000-000000000001");
	case 2:
		return (id)CFSTR("A1F00000-0000-4000-8000-000000000002");
	default:
		return nil;
	}
}

static id
cc_label_name(unsigned slot)
{
	return slot == 1 ? (id)CFSTR("Primary") : (slot == 2 ? (id)CFSTR("Secondary") : nil);
}

static id
cc_labelid_get(id self, SEL _cmd)
{
	id value = cc_orig_labelid != NULL ? cc_orig_labelid(self, _cmd) : nil;
	unsigned slot = cc_slot_of(self);
	id fixed = cc_label_id(slot);

	if (fixed == nil) {
		return value;
	}
	if (cc_labelid_ivar != NULL) {
		id current = object_getIvar(self, cc_labelid_ivar);
		if (current != fixed) {
			object_setIvar(self, cc_labelid_ivar, fixed);
		}
	}
	if (slot <= 2 && cc_label_logged[slot]++ < 3) {
		char line[220];
		const char *was = "(nil)";

		if (value != nil && cc_responds(value, "UTF8String")) {
			was = ((const char *(*)(id, SEL))objc_msgSend)(value, sel_registerName("UTF8String"));
		}
		snprintf(line, sizeof line, "hakios.commcenter: slot %u labelID %s -> %s\n",
		    slot, was != NULL ? was : "(nil)", cc_label_ids[slot]);
		say_raw(line);
	}
	return fixed;
}

static void
cc_labelid_set(id self, SEL _cmd, id value)
{
	unsigned slot = cc_slot_of(self);
	id fixed = cc_label_id(slot);

	if (cc_orig_setlabelid != NULL) {
		cc_orig_setlabelid(self, _cmd, fixed != nil ? fixed : value);
	}
	if (fixed != nil && slot <= 2 && cc_label_logged[slot] < 6) {
		char line[220];
		const char *was = "(nil)";

		cc_label_logged[slot]++;
		if (value != nil && cc_responds(value, "UTF8String")) {
			was = ((const char *(*)(id, SEL))objc_msgSend)(value, sel_registerName("UTF8String"));
		}
		snprintf(line, sizeof line, "hakios.commcenter: setLabelID slot %u %s -> %s\n",
		    slot, was != NULL ? was : "(nil)", cc_label_ids[slot]);
		say_raw(line);
	}
}

/* (issue #6) one hook per slot, as libhakios.prefs' pm_hook: a slot hooked twice would save our own function as
 * the "original" (a call loop) */
static void
cc_hook(Class cls, const char *name, IMP replacement, IMP *original)
{
	Method method;
	char line[200];

	if (cls == Nil || name == NULL) {
		return;
	}
	method = class_getInstanceMethod(cls, sel_registerName(name));
	if (method == NULL) {
		snprintf(line, sizeof line, "hakios.commcenter: no -%s on %s\n", name, class_getName(cls));
		say_raw(line);
		return;
	}
	if (method_getImplementation(method) == replacement || (original != NULL && *original != NULL)) {
		snprintf(line, sizeof line, "hakios.commcenter: %s-%s already hooked: left alone\n", class_getName(cls), name);
		say_raw(line);
		return;
	}
	if (original != NULL) {
		*original = method_getImplementation(method);
	}
	method_setImplementation(method, replacement);
}

static void
cc_log_methods(Class cls, const char *filter)
{
	unsigned int count = 0, i;
	Method *list = class_copyMethodList(cls, &count);
	char buffer[600];
	size_t used = 0;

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
		char line[760];
		snprintf(line, sizeof line, "hakios.commcenter: %s %s: %s\n", class_getName(cls),
		    filter != NULL ? filter : "(all)", buffer);
		say_raw(line);
	}
}

/* --- the subscription's label record ---------------------------------------------------------
 *
 * A subscription here is only half real: the contexts and the slot ids come from the modem, the
 * label name comes with them, but the label *record* the XPC label API reads is the piece iOS
 * normally keeps in its SIM label store -- and a RAM boot has no store. Answer for our two ids
 * instead, in CommCenter, so every client gets a CTSimLabel over XPC and nothing has to be patched
 * in the apps.
 *
 * (2026-12-10, issue #6) In iOS 16.5 (20F66) the record is answered by CommCenter's own XPC handler,
 * -[CTXPCClientHandler getSimLabel:completion:] (in the CommCenter binary; the block is
 * void (^)(CTSimLabel *, NSError *)): that one method is hooked, by name. 469e659 hooked whatever class the class
 * list gave first for class_getInstanceMethod -- in CommCenter that may as well be CoreTelephonyClient, the client
 * side, whose answer never leaves the process -- and asking class_getInstanceMethod of every class sends
 * +resolveInstanceMethod: (with +initialize) to each one that lacks the selector. labelNameForLabelID: is in 20F66
 * only on Mail's MFLocalActionPersistence_iOS (Message.framework): not hooked. CTSimLabel's only initializer in 20F66
 * is -initWithId:andText:andDidSetup: (unique_id, text, didSetup; CommCenter's own); the one 469e659 sent,
 * -initWithPhoneNumber:simLabel:uuid:isVoicePreferred:, does not exist there (an exception inside CommCenter). The
 * completion is called as a block (469e659 called the block literal's address as a function). didSetup is YES: a
 * label that exists. The class-list scan stays as a probe (dualsim=2): from the method lists only, and it hooks
 * nothing.
 */
static void
cc_getsimlabel_fn(id self, SEL _cmd, id context, void (^done)(id, id))
{
	unsigned slot = context != nil ? cc_slot_of(context) : 0;
	Class cls = objc_getClass("CTSimLabel");
	SEL init = sel_registerName("initWithId:andText:andDidSetup:");

	if (slot != 0 && done != NULL && cls != Nil && class_getInstanceMethod(cls, init) != NULL) {
		id made = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc"));

		made = ((id (*)(id, SEL, id, id, BOOL))objc_msgSend)(made, init, cc_label_id(slot), cc_label_name(slot), YES);
		if (cc_label_logged[slot] < 9) {
			char line[200];
			cc_label_logged[slot]++;
			snprintf(line, sizeof line, "hakios.commcenter: getSimLabel slot %u -> %s (%s)\n",
			    slot, cc_label_ids[slot], made != nil ? "CTSimLabel" : "nil");
			say_raw(line);
		}
		done(made, nil);
		if (made != nil) {
			((void (*)(id, SEL))objc_msgSend)(made, sel_registerName("release"));
		}
		return;
	}
	if (cc_orig_getsimlabel != NULL) {
		cc_orig_getsimlabel(self, _cmd, context, done);
	}
}

static const char *cc_label_spi[] = {
	"getSimLabel:completion:",
	"labelNameForLabelID:",
	"remapSimLabel:to:",
	"resolveSimLabel:",
	"phoneSubscriptionWithLabelID:",
};

/* probe (dualsim=2): who implements the label SPI in CommCenter -- logged from the method lists (no resolver, no
 * +initialize), nothing hooked */
static void
cc_scan_labels(void)
{
	int total = objc_getClassList(NULL, 0), i, found[8] = { 0 };
	Class *classes;

	if (total <= 0) {
		return;
	}
	classes = calloc((size_t)total, sizeof(Class));
	if (classes == NULL) {
		return;
	}
	total = objc_getClassList(classes, total);
	for (i = 0; i < total; i++) {
		unsigned int count = 0, j;
		Method *methods = class_copyMethodList(classes[i], &count);

		for (j = 0; methods != NULL && j < count; j++) {
			const char *sel = sel_getName(method_getName(methods[j]));
			int w;

			for (w = 0; w < (int)(sizeof cc_label_spi / sizeof cc_label_spi[0]); w++) {
				if (strcmp(sel, cc_label_spi[w]) == 0 && found[w]++ < 4) {
					char line[220];
					snprintf(line, sizeof line, "hakios.commcenter: %s on %s\n", cc_label_spi[w],
					    class_getName(classes[i]));
					say_raw(line);
				}
			}
		}
		free(methods);
	}
	free(classes);
}

/* --- the SIM toolkit menu: answer instead of waiting ----------------------------------------
 *
 * getSIMToolkitMenuForContext: was the last request CommCenter handled before it disappeared
 * (watchdog restart, no reply). The handler is an Objective-C method in CommCenter; rather than
 * an offset, the class list is scanned for its selector and, when the signature is the expected
 * void (context, block), the implementation is replaced with one that calls the block with an
 * empty menu. If the method is not there, the log says so and nothing changes.
 */
static void (*cc_orig_stk)(id, SEL, id, void (^)(id, id));
static int cc_stk_tries;

static void
cc_stk_stub(id self, SEL _cmd, id context, void (^done)(id, id))
{
	static int said;

	(void)self;
	(void)_cmd;
	(void)context;
	if (said++ < 6) {
		say_raw("hakios.commcenter: getSIMToolkitMenuForContext -> empty menu (stub)\n");
	}
	if (done != NULL) {
		Class array = objc_getClass("NSArray");
		id empty = array != Nil ? ((id (*)(id, SEL))objc_msgSend)((id)array, sel_registerName("array")) : nil;

		done(empty, nil);
	}
}

static void
cc_scan_stk_class(Class cls, int hook)
{
	unsigned int count = 0, i;
	Method *methods = class_copyMethodList(cls, &count);

	for (i = 0; methods != NULL && i < count; i++) {
		const char *name = sel_getName(method_getName(methods[i]));
		const char *types;
		unsigned args;
		char line[300];

		if (strncmp(name, "getSIMToolkitMenuForContext", 27) != 0) {
			continue;
		}
		types = method_getTypeEncoding(methods[i]);
		args = method_getNumberOfArguments(methods[i]);
		snprintf(line, sizeof line, "hakios.commcenter: %s on %s types=%s args=%u\n",
		    name, class_getName(cls), types != NULL ? types : "?", args);
		say_raw(line);
		if (hook && cc_orig_stk == NULL && args == 4 && types != NULL && types[0] == 'v' &&
		    strstr(types, "@?") != NULL) {
			cc_orig_stk = (void (*)(id, SEL, id, void (^)(id, id)))method_getImplementation(methods[i]);
			method_setImplementation(methods[i], (IMP)cc_stk_stub);
			say_raw("hakios.commcenter: getSIMToolkitMenuForContext stubbed\n");
		}
	}
	free(methods);
}

static void
stub_sim_toolkit(void)
{
	int total = objc_getClassList(NULL, 0), i;
	Class *classes;
	Class preferred = objc_getClass("CTXPCClientHandler");

	if (total <= 0) {
		return;
	}
	classes = calloc((size_t)total, sizeof(Class));
	if (classes == NULL) {
		return;
	}
	total = objc_getClassList(classes, total);
	if (preferred != Nil) {
		cc_scan_stk_class(preferred, 1);
	}
	for (i = 0; i < total; i++) {
		if (classes[i] != preferred) {
			cc_scan_stk_class(classes[i], cc_orig_stk == NULL ? 1 : 0);
		}
	}
	free(classes);
	if (cc_orig_stk == NULL) {
		say_raw("hakios.commcenter: no getSIMToolkitMenuForContext method found\n");
		if (cc_stk_tries++ < 2) {
			dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(8 * NSEC_PER_SEC)),
			    dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{ stub_sim_toolkit(); });
		}
	}
}

__attribute__((constructor)) static void
stable_label_id(void)
{
	Class ctx, handler;
	unsigned int count = 0, i;
	Ivar *ivars;

	if (dualsim_level() < 1) {
		return;         /* (hook_personality_create has said "off" already) */
	}
	ctx = objc_getClass("CTXPCServiceSubscriptionContext");
	if (ctx == Nil) {
		say_raw("hakios.commcenter: no CTXPCServiceSubscriptionContext\n");
		return;
	}
	ivars = class_copyIvarList(ctx, &count);
	for (i = 0; ivars != NULL && i < count; i++) {
		const char *name = ivar_getName(ivars[i]);

		if (name != NULL && strstr(name, "labelID") != NULL && cc_labelid_ivar == NULL) {
			cc_labelid_ivar = ivars[i];
			{
				char line[160];
				snprintf(line, sizeof line, "hakios.commcenter: labelID ivar is %s\n", name);
				say_raw(line);
			}
		}
	}
	free(ivars);
	if (cc_labelid_ivar == NULL) {
		say_raw("hakios.commcenter: no labelID ivar; the getter is the only way in\n");
	}
	if (dualsim_level() >= 2) {
		cc_log_methods(ctx, "abel");
		cc_log_methods(ctx, "init");
	}
	cc_hook(ctx, "labelID", (IMP)cc_labelid_get, (IMP *)&cc_orig_labelid);
	cc_hook(ctx, "setLabelID:", (IMP)cc_labelid_set, (IMP *)&cc_orig_setlabelid);
	handler = objc_getClass("CTXPCClientHandler");
	if (handler == Nil) {
		say_raw("hakios.commcenter: no CTXPCClientHandler: the label record is left to CommCenter\n");
	} else {
		cc_hook(handler, "getSimLabel:completion:", (IMP)cc_getsimlabel_fn, (IMP *)&cc_orig_getsimlabel);
		if (cc_orig_getsimlabel != NULL) {
			say_raw("hakios.commcenter: CTXPCClientHandler -getSimLabel:completion: answers slot 1/2's labels\n");
		}
	}
	if (dualsim_level() >= 2) {
		/* the probe 10 s later, off CommCenter's start */
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(10 * NSEC_PER_SEC)),
		    dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{ cc_scan_labels(); });
	}
	say_raw("hakios.commcenter: label identity is per slot (A1F00000-...-0001/0002)\n");
}
