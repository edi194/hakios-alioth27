/*
 * The Redmi K40's modem: an SDX55 outside the SoC, on PCIe2, whose GNSS receiver is the phone's GPS
 * (work/research/gps-sdx55.md, from Xiaomi's device tree and kernel for alioth). The first steps towards it,
 * a diagnostic: only with boot-arg mdm_step=N, N = 1 .. 6; nothing here runs otherwise.
 *
 *   1  reads   the SPMI arbiter's table: the channel of the modem's own PMIC's power-on block (PMX55,
 *              "pmxprairie", slave 8, peripheral 0x08 -- kona-pmic-overlay.dtsi's qcom,modem-reset), who may write
 *              through it, and the block's type and subtype
 *   2  writes  that block's warm reset, as Xiaomi's qpnp_pon_modem_pwr_off() makes it (SW_RST_S2_CTL2 0, 500 us,
 *              SW_RST_S2_CTL warm reset, SW_RST_S2_CTL2 enable, 500 us, SW_RST_GO 0xa5), 150 ms, then
 *              AP2MDM_STATUS (GPIO 56) high and AP2MDM_ERRFATAL (57) low, as esoc-mdm-pon.c's first power-on
 *              does; then watches MDM2AP_STATUS (GPIO 3) and MDM2AP_ERRFATAL (GPIO 1) for 2 s
 *   3  writes  PCIe2 up the way umi_pcie.c brings PCIe0 up for the Wi-Fi, with PCIe2's numbers (Linux
 *              gcc-sm8250.c, Xiaomi's kona-pcie.dtsi; its PHY's sequence in alioth_pcie2_phy.h); looks for the
 *              SDX55 (17cb:0306), sizes its BAR and reads its MHI registers -- the version, BHI, the execution
 *              environment. Bus mastering stays off: nothing of the modem's reaches memory.
 *   4  writes  the SMMU: a free match register sends the modem's stream (0x1d01: kona-pcie.dtsi's iommu-map for
 *              requester 0x100) through a free context with page tables of ours for 64 MB at 0x20000000
 *              (kona-mhi.dtsi's qcom,iommu-dma-addr-pool), PCIe2's BDF-to-SID route as umi_pcie.c makes PCIe0's,
 *              then bus mastering on; MHI (alioth_mhi.c): the SBL through BHI, READY, contexts, M0
 *   5  talks   Sahara: the SBL's images, up to mission mode. The images: fw/sdx55m/ of the system image, which
 *              fw/sdx55m/sahara.txt names ("bhi FILE" for the SBL, then "ID FILE" a line, from mdm_helper's
 *              arguments to Android's ks; work/research/gps-sdx55.md); never in a shared image (the modem's EFS
 *              copies hold the phone's IMEI and calibration)
 *   6  talks   QRTR (sys/alioth_qrtr.h) on the IPCR channels 20/21: our HELLO, then for 10 s what the modem tells of
 *              its services -- QMI LOC (0x10) is the GPS's; lookups of the modem's are answered "none"
 * After step 3 alone, or when a step fails, PERST (GPIO 85) is held asserted and the SMMU put back as it was; a
 * modem in mission mode is left running (boot-arg mdm_keep=0: stopped too). On the way back to the loader
 * (loader_return.c) alioth_mdm_quiesce() stops it either way.
 *
 * The SDX55's pins are all in the TLMM's SOUTH tile (Linux pinctrl-sm8250.c), the Wi-Fi's in the NORTH one.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>             /* (mdm_irq's wait: assert_wait_timeout, clear_wait) */
#include <kern/thread.h>
#include <os/atomic_private.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include "alioth_mhi.h"
#include "alioth_qrtr.h"
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <sys/uio_internal.h>
#include <sys/vnode.h>
#include <sys/vnode_if.h>
#include <sys/vnode_internal.h>
#include <stdarg.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "umi_baseband.h"
#include "board.h"
#include "log.h"
#include "umi_voice_audio.h"     /* (3d: voice_qrtr_fwd, diagnostics) */
#include "hakios.uim_status.h"
#include "alioth_pcie2_phy.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern uint64_t kvtophys(vm_offset_t va);
extern void hakios_tl(const char *, ...) __printflike(1, 2);
extern void hakios_spmi_lock(void);
extern void hakios_spmi_unlock(void);
extern int umi_rpmh_wifi_power(void);
extern int umi_rpmh_bcm_vote(const char *res, unsigned vote_x, unsigned vote_y);
extern kern_return_t thread_terminate(thread_t thread);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern lck_mtx_t hakios_smmu_lock;      /* (bsd/dev/hakios.wifi.c: the SMMU's global registers are shared) */
/*
 * Every line said to the console AND kept here, all of them said again on the way back to the loader
 * (alioth_mdm_quiesce(), as hakios.mic.c does): the loader's log keeps the boot's first 256 KB and the last 1 MB,
 * and iOS's own boot fills the first ~6 s after the modem's reset -- 2026-11-13, step 6's lines after that fell into
 * the middle that is not kept, and the modem only looked silent.
 */
extern void loader_log_putc(char c);
extern void thread_set_thread_name(thread_t thread, const char *name);
/* The port's one logger: to the loader's console log and the kernel's while interrupts are on (log.h).
 * The baseband bridge (iokit/Kernel/hakios.alioth_baseband.cpp) and lx_qca6390.inc call it too. */
/*
 * Firmware for the SDX55: /fw/<name> in the small image (hakios_image_file) or, as mkimage26.py
 * stages it for MODEM=1, /fw/<name> on the system image's root. The modem thread starts with the
 * other drivers before init switches to the system volume, so a name not in the RAM disk waits
 * for the root to come up (the caller loops below).
 */
static const uint8_t *
root_fw_file(const char *name, uint64_t *size)
{
	char path[96];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	if ((size_t)snprintf(path, sizeof(path), "/fw/%s", name) >= sizeof(path)) {
		return NULL;
	}
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size == 0 ||
	    attributes.va_data_size > (128u << 20)) {
		vnode_put(vnode);
		return NULL;
	}
	{
		vm_size_t bytes = round_page((vm_size_t)attributes.va_data_size);
		vm_offset_t memory = 0;

		if (kmem_alloc(kernel_map, &memory, bytes, KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			vnode_put(vnode);
			return NULL;
		}
		data = (uint8_t *)memory;
		error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
		    vfs_context_ucred(context), &left, vfs_context_proc(context));
		vnode_put(vnode);
		if (error != 0 || left != 0) {
			kmem_free(kernel_map, memory, bytes);
			return NULL;
		}
	}
	*size = attributes.va_data_size;
	return data;
}

static const uint8_t *
mdm_fw_file(const char *name, uint64_t *size, int *disk_out)
{
	const uint8_t *data = hakios_image_file("fw", name, size, disk_out);

	if (data != NULL) {
		return data;
	}
	return root_fw_file(name, size);
}

#define MDM_KEPT                (128 * 1024)    /* (48 KB filled up with step 6's repeated service lists, 11-14) */
static char mdm_kept[MDM_KEPT];
static uint32_t mdm_kept_len;
static bool mdm_kept_full;

static void mdm_say(const char *format, ...) __printflike(1, 2);

static void
mdm_say(const char *format, ...)
{
	char line[192];
	va_list list;
	size_t n;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	hakios_tl("%s", line);
	n = strlen(line);
	if (mdm_kept_len + n < MDM_KEPT) {
		memcpy(mdm_kept + mdm_kept_len, line, n);
		mdm_kept_len += (uint32_t)n;
	} else {
		mdm_kept_full = true;
	}
}
#define say mdm_say

/*
 * The key lines of the run in a small ring, replayed every minute and at the end of every bring-up.
 * The loader log keeps only its first 256 KB and last 1 MB, so a line from the middle of a 290 s run
 * (an IP_HW0 open, the activation phases) is otherwise lost. Callers: this file and the CommCenter
 * bridge (umi_baseband.h).
 */
static uint64_t since_reset_ms(void);
static uint64_t mdm_now_ms(void);
#define MDM_MILESTONES          256
#define MDM_MILESTONE_LEN       176
static char mdm_milestones[MDM_MILESTONES][MDM_MILESTONE_LEN];
static uint32_t mdm_milestone_head, mdm_milestone_count;

void
mdm_milestone(const char *format, ...)
{
	char line[MDM_MILESTONE_LEN];
	va_list list;
	size_t n;

	/* Each kept line carries the modem time it happened at, so the ring alone gives the order
	 * and the durations even when the log around it is gone. */
	const uint64_t at_ms = since_reset_ms();
	int used = snprintf(line, sizeof(line), "[%llu ms] ", (unsigned long long)at_ms);

	if (used < 0 || (size_t)used >= sizeof(line)) {
		return;
	}
	va_start(list, format);
	vsnprintf(line + used, sizeof(line) - (size_t)used, format, list);
	va_end(list);
	n = strlen(line);
	while (n && (line[n - 1] == '\n' || line[n - 1] == '\r')) {
		line[--n] = 0;
	}
	if (n == 0) {
		return;
	}
	mdm_milestone_head = (mdm_milestone_head + 1u) % MDM_MILESTONES;
	memcpy(mdm_milestones[mdm_milestone_head], line, n + 1u);
	if (mdm_milestone_count < MDM_MILESTONES) {
		mdm_milestone_count++;
	}
}

static void
mdm_milestones_replay(void)
{
	say("mdm: milestones, %u kept, oldest first:\n", mdm_milestone_count);
	for (uint32_t i = 0; i < mdm_milestone_count; i++) {
		const uint32_t at = (mdm_milestone_head + MDM_MILESTONES - mdm_milestone_count + 1u + i) % MDM_MILESTONES;

		say("mdm: > %s\n", mdm_milestones[at]);
	}
}

/* ---- registers --------------------------------------------------------------------------------------- */

#define GCC_PHYS        0x00100000UL
#define GCC_SIZE        0xa0000UL
#define TLMM_SOUTH_PHYS 0x0f500000UL
#define TLMM_SIZE       0x300000UL
#define PARF_PHYS       0x01c10000UL
#define PHY_PHYS        0x01c16000UL
#define DBI_PHYS        0x64000000UL
#define ATU_PHYS        0x64001000UL
#define CONF_PHYS       0x64100000UL
#define BAR_PHYS        0x64300000UL

/* the SPMI arbiter (as bsd/dev/hakios.torch.c has it) */
#define ARB_CORE_PHYS   0x0c440000UL
#define ARB_CNFG_PHYS   0x0c40a000UL
#define ARB_OBS_PHYS    0x0e600000UL
#define ARB_CHNLS_PHYS  0x0c600000UL
#define ARB_SYSTEM      0
#define ARB_CHANNEL(n)  (0x900 + 4 * (n))
#define ARB_OWNER(n)    (0x700 + 4 * (n))
#define ARB_MAX         512
#define CH_COMMAND      0x00
#define CH_STATUS       0x08
#define CH_WDATA0       0x10
#define OBS_DATA0       0x18
#define CMD_WRITE       (0u << 27)
#define CMD_READ        (1u << 27)

#define PMX55_PON       0x0808          /* slave 8, peripheral 0x08 (0x800) */
#define PON_TYPE        0x04
#define PON_SUBTYPE     0x05
#define PON_SW_RST_S2_CTL  0x62
#define PON_SW_RST_S2_CTL2 0x63
#define PON_SW_RST_GO      0x64
#define PON_WARM_RESET     0x01         /* PON_POWER_OFF_TYPE_WARM_RESET */
#define PON_HARD_RESET     0x07         /* PON_POWER_OFF_TYPE_HARD_RESET */
#define PON_RESET_EN       0x80         /* QPNP_PON_RESET_EN */
#define PON_GO             0xa5         /* QPNP_PON_SW_RST_GO_VAL */

#define GPIO_MDM2AP_ERRFATAL 1
#define GPIO_MDM2AP_STATUS   3
#define GPIO_AP2MDM_STATUS   56
#define GPIO_AP2MDM_ERRFATAL 57
#define GPIO_PERST           85
#define GPIO_CLKREQ          86
#define GPIO_WAKE            87

#define SDX55_ID        0x030617cbu     /* device 0306, vendor 17cb */
#define BIT(n)          (1u << (n))

static vm_offset_t gcc, tlmm, parf, phy, dbi, atu, conf, bar, arb_core, arb_cnfg, arb_obs;
static uint32_t mdm_step, mdm_keep = 1, bar_size;
static bool mdm_cc;
static volatile int mdm_link_state;
/* 1 while the bring-up steps run (step_power .. step_cc), 0 while waiting for a restart request: an ABM
 * reset asked during a bring-up must not queue another restart. */
static volatile uint32_t mdm_bringing_up;
/* Restarts allowed per boot. Each is a full X55 bring-up, and the known cold-boot IP_HW0 fault uses one
 * every boot; 4 was used up before the last MHI error of 2026-12-20, which then left the modem dead. */
#define MDM_MAX_RESTARTS 10u
static volatile uint32_t mdm_wake_seq, mdm_restart_req, mdm_restart_count;
static uint32_t mdm_auto_restart_ms = 1000;    /* (mdm_auto_restart_ms=N overrides: 4000 was the old test value) */
static uint32_t mdm_modem_node = 2;
static bool mdm_hello_heard, mcfg_dig_done;
static volatile bool mdm_quiescing;
static bool pcie2_powered;                              /* (the PCIe2 GDSC has been on: PARF is reachable) */
static uint64_t reset_at;                       /* mach_absolute_time() of the modem's warm reset */

static uint64_t
since_reset_ms(void)
{
	uint64_t ns = 0;

	if (reset_at == 0) {
		return 0;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - reset_at, &ns);
	return ns / 1000000;
}

/* Milliseconds since the boot, for timing that must not follow the modem's resets. */
static uint64_t
mdm_now_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

static uint32_t
rd(vm_offset_t a)
{
	uint32_t v = *(volatile uint32_t *)a;

	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static void
wr(vm_offset_t a, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)a = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static void
update(vm_offset_t a, uint32_t clear, uint32_t set)
{
	wr(a, (rd(a) & ~clear) | set);
}

static bool
wait_bits(vm_offset_t a, uint32_t mask, uint32_t wanted, unsigned timeout_us, const char *what)
{
	uint32_t v = 0;

	for (unsigned us = 0; us < timeout_us; us += 10) {
		v = rd(a);
		if ((v & mask) == wanted) {
			return true;
		}
		delay(10);
	}
	say("mdm: %s: timed out (%#x)\n", what, v);
	return false;
}

/* ---- the SPMI arbiter: the modem PMIC's power-on block ----------------------------------------------- */

static int pon_channel = -1;
static bool pon_writable;
static vm_offset_t pon_write;

static bool
spmi_wait(vm_offset_t ch)
{
	uint32_t status = 0;

	for (unsigned us = 0; us < 2000; us++) {
		status = rd(ch + CH_STATUS);
		if (status & 1) {
			return (status & 0xe) == 0;     /* done, and neither failed, denied nor dropped */
		}
		delay(1);
	}
	return false;
}

static bool
pon_read(uint8_t reg, uint8_t *value)
{
	vm_offset_t ch = arb_obs + 0x10000UL * ARB_SYSTEM + 0x80UL * (uint32_t)pon_channel;
	bool ok;

	hakios_spmi_lock();
	wr(ch + CH_COMMAND, CMD_READ | (uint32_t)reg << 4);
	ok = spmi_wait(ch);
	*value = (uint8_t)rd(ch + OBS_DATA0);
	hakios_spmi_unlock();
	return ok;
}

static bool
pon_put(uint8_t reg, uint8_t value)
{
	bool ok;

	if (!pon_writable || pon_write == 0) {
		return false;
	}
	// Bounded retry: a PON write the arbiter drops (the 2026-12-23 run ended right after it) is
	// tried twice more with a delay; the caller still sees false and skips the warm reset.
	for (unsigned attempt = 0; attempt < 3 && !ok; attempt++) {
		hakios_spmi_lock();
		wr(pon_write + CH_WDATA0, value);
		wr(pon_write + CH_COMMAND, CMD_WRITE | (uint32_t)reg << 4);
		ok = spmi_wait(pon_write);
		hakios_spmi_unlock();
		if (!ok) {
			say("mdm: PMX55 PON 0x%02x <- 0x%02x: the arbiter did not take it (attempt %u)\n", reg, value, attempt + 1u);
			delay(1000);
		}
	}
	return ok;
}

static bool
step_pon_find(void)
{
	uint8_t type = 0, subtype = 0;

	for (uint32_t n = 0; n < ARB_MAX; n++) {
		uint32_t map = rd(arb_core + ARB_CHANNEL(n));

		if (map != 0 && ((map >> 8) & 0xfff) == PMX55_PON) {
			uint32_t owner = rd(arb_cnfg + ARB_OWNER(n)) & 7;

			say("mdm: 1: arbiter channel %u is the PMX55's power-on block (%#x), written by system %u%s\n", n, map, owner,
			    owner == ARB_SYSTEM ? ", which is us" : "");
			if (pon_channel < 0 || owner == ARB_SYSTEM) {
				pon_channel = (int)n;
				pon_writable = owner == ARB_SYSTEM;
			}
		}
	}
	if (pon_channel < 0) {
		say("mdm: 1: NO CHANNEL of the arbiter is the PMX55's power-on block (slave 8, 0x800): no warm reset\n");
		return false;
	}
	pon_write = ml_io_map(ARB_CHNLS_PHYS + 0x10000UL * (uint32_t)pon_channel, 0x1000);
	if (!pon_read(PON_TYPE, &type) || !pon_read(PON_SUBTYPE, &subtype)) {
		say("mdm: 1: the PMX55's power-on block does not answer\n");
		return false;
	}
	say("mdm: 1: the PMX55's power-on block: type 0x%02x subtype 0x%02x (%s)\n", type, subtype,
	    type == 0x01 ? "a power-on block" : "NOT a power-on block");
	return type == 0x01;
}

/* ---- the modem's GPIOs (SOUTH tile: a register block of 0x1000 a pin, [9] output enable, [1] the output) ---- */

static void
gpio_out(unsigned pin, bool high, uint32_t config)
{
	vm_offset_t g = tlmm + (vm_offset_t)pin * 0x1000;

	update(g + 4, BIT(1), high ? BIT(1) : 0);       /* (the latch before the output is enabled: no glitch) */
	update(g, 0x3ff, config | BIT(9));
}

static bool
gpio_in(unsigned pin)
{
	return (rd(tlmm + (vm_offset_t)pin * 0x1000 + 4) & 1) != 0;
}

static bool
step_power(void)
{
	/*
	 * boot-arg mdm_pon_type=7 (or 8): the PMX55's HARD reset (PON_POWER_OFF_TYPE_HARD_RESET; 8 = DVDD_HARD_RESET)
	 * instead of the warm one -- its rails off and on again, the modem's PBL from cold as at the phone's power-on.
	 * (2026-10-31: after a warm reset the PBL takes the SBL's signature and every segment's hash and still refuses
	 * the image ~8 ms later, 0xef0e0003; Android's PBL, which takes it, starts from cold.)
	 */
	uint32_t type = mdm_restart_count > 0 ? PON_HARD_RESET : PON_WARM_RESET;

	if (PE_parse_boot_argn("mdm_pon_type", &type, sizeof(type)) && type != 1 && type != 7 && type != 8) {
		type = mdm_restart_count > 0 ? PON_HARD_RESET : PON_WARM_RESET;
	}
	gpio_out(GPIO_AP2MDM_ERRFATAL, false, 0);
	gpio_out(GPIO_AP2MDM_STATUS, false, 0);
	delay(1000);
	say("mdm: 2: the PMX55's %s reset (type %u), then AP2MDM_STATUS high (Xiaomi's sdx55m %s)\n",
	    type == PON_WARM_RESET ? "warm" : "HARD", type,
	    mdm_restart_count > 0 ? "restart" : "first power-on");
	say("mdm: 2: restart budget before this power-on %u/%u\n", mdm_restart_count, MDM_MAX_RESTARTS);
	mdm_milestone("power-on, budget before it %u/%u", mdm_restart_count, MDM_MAX_RESTARTS);
	/* The ring again at every power-on: the last power-on is near the log's end, so its copy is in
	 * the part the loader keeps (the per-bring-up replay can fall in the dropped middle). */
	mdm_milestones_replay();
	if (!pon_put(PON_SW_RST_S2_CTL2, 0)) {
		return false;
	}
	delay(500);
	if (!pon_put(PON_SW_RST_S2_CTL, (uint8_t)type) || !pon_put(PON_SW_RST_S2_CTL2, PON_RESET_EN)) {
		return false;
	}
	delay(500);
	if (!pon_put(PON_SW_RST_GO, PON_GO)) {
		return false;
	}
	reset_at = mach_absolute_time();
	/* (a hard reset takes the PMIC through its whole power-on sequence again: the pins wait longer for it) */
	delay((type == PON_WARM_RESET ? 150 : 600) * 1000);
	/* (inputs: function 0, no pull -- the modem drives them) */
	update(tlmm + GPIO_MDM2AP_STATUS * 0x1000, 0x3ff, 0);
	update(tlmm + GPIO_MDM2AP_ERRFATAL * 0x1000, 0x3ff, 0);
	gpio_out(GPIO_AP2MDM_ERRFATAL, false, 0);
	gpio_out(GPIO_AP2MDM_STATUS, true, 0);
	if (mdm_step == 2) {
		/* (step 2 alone: the modem's two pins watched for 2 s) */
		for (unsigned ms = 0; ms <= 2000; ms += 250) {
			say("mdm: 2: %u ms: MDM2AP_STATUS %d, MDM2AP_ERRFATAL %d\n", ms, gpio_in(GPIO_MDM2AP_STATUS),
			    gpio_in(GPIO_MDM2AP_ERRFATAL));
			delay(250 * 1000);
		}
	} else {
		/*
		 * Then straight on, as esoc-mdm-pon.c does without a PBLRDY pin (msleep(200)): Android's BHI comes some
		 * 0.3 s after the reset (its dmesg, 16.45 -> 16.75 s); ours came 3.5 s after it, and the PBL refused the
		 * image it read (2026-10-31).
		 */
		delay(200 * 1000);
	}
	say("mdm: 2: %llu ms after the reset: MDM2AP_STATUS %d, MDM2AP_ERRFATAL %d\n", since_reset_ms(),
	    gpio_in(GPIO_MDM2AP_STATUS), gpio_in(GPIO_MDM2AP_ERRFATAL));
	return true;
}

/* ---- PCIe2 (umi_pcie.c's PCIe0 bring-up, PCIe2's numbers: work/research/gps-sdx55.md) --------------------- */

static bool
xo(uint32_t cmd)
{
	update(gcc + cmd + 4, 0x371f, 1);       /* 19.2 MHz XO, divide by 1 */
	update(gcc + cmd, 0, 1);
	return wait_bits(gcc + cmd, 1, 0, 10000, "RCG update");
}

static bool
branch(uint32_t offset)
{
	update(gcc + offset, 0, 1);
	return wait_bits(gcc + offset, BIT(31), 0, 10000, "a clock branch");
}

static bool
pcie2_clocks(void)
{
	static const uint32_t gates[] = { 0x6010, 0x6014, 0x601c, 0x6024, 0x6028 };
	static const uint32_t resets[] = { 0x6000, 0x1f01c };     /* GCC_PCIE_2_BCR, GCC_PCIE_2_PHY_BCR */

	update(gcc + 0x6004, 7, 0);                             /* PCIE_2_GDSC on */
	delay(1);
	if (!wait_bits(gcc + 0x6004, BIT(31), BIT(31), 10000, "PCIE_2_GDSC") || !xo(0x6038) || !xo(0x6f014)) {
		return false;
	}
	if (!branch(0x8c00c) || !branch(0x6f02c) || !branch(0x9000c) || !branch(0x8d058)) {  /* MDM_CLKREF, PHY aux, TBUs */
		return false;
	}
	update(gcc + 0x601c, 0x6000, 0);                        /* (AXI and PIPE keep no memory/peripheral state) */
	update(gcc + 0x6014, 0x6002, 0);
	update(gcc + 0x6024, BIT(1), 0);
	update(gcc + 0x602c, 0x6000, 0);
	update(gcc + 0x52010, 0, 0x7c00);                       /* PCIe2's votes: slv_q2a, slv, mstr, cfg, aux; not PIPE */
	for (unsigned i = 0; i < sizeof(gates) / sizeof(gates[0]); i++) {
		if (!wait_bits(gcc + gates[i], BIT(31), 0, 10000, "a PCIe2 clock")) {
			return false;
		}
	}
	for (unsigned i = 0; i < sizeof(resets) / sizeof(resets[0]); i++) {
		update(gcc + resets[i], 0, 1);
		delay(1000);
		update(gcc + resets[i], 1, 0);
	}
	pcie2_powered = true;                                   /* (the PARF block can be touched from here on) */
	return true;
}

static bool
outbound(unsigned index, uint32_t type, uint32_t start, uint32_t end, uint32_t target)
{
	vm_offset_t a = atu + index * 0x200;

	wr(a + 4, 0);
	wr(a, type);
	wr(a + 8, start);
	wr(a + 12, 0);
	wr(a + 16, end);
	wr(a + 20, target);
	wr(a + 24, 0);
	wr(a + 4, BIT(31));
	return wait_bits(a + 4, BIT(31), BIT(31), 1000, "an outbound window");
}

static bool
step_pcie2(void)
{
	uint32_t id = 0, command, bar0, version, bhi;
	int error;

	say("mdm: 3: PCIe2 up, as PCIe0 is for the Wi-Fi\n");
	gpio_out(GPIO_PERST, false, 1);                         /* PERST asserted, pull-down */
	delay(1000);
	if ((error = umi_rpmh_wifi_power()) != 0) {             /* (PM8150 L5/L9 and CX, the PCIe rails) */
		say("mdm: 3: the PCIe rails: %d\n", error);
		return false;
	}
	update(tlmm + GPIO_CLKREQ * 0x1000, 0x3ff, 7);          /* CLKREQ: function 1 (pci_e2), pull-up */
	update(tlmm + GPIO_WAKE * 0x1000, 0x3ff, 3);            /* WAKE: input, pull-up */
	if (!pcie2_clocks()) {
		return false;
	}
	/*
	 * (a restart: the attempt before may have left LTSSM and the PIPE clock live. Both are turned off here,
	 * once pcie2_clocks() has the GDSC and the clocks on -- the PARF block is inside the PCIe2 power domain,
	 * and touching it while the GDSC is off faults the bus. The PHY and the controller are then set up from
	 * scratch, as at the first power-on.)
	 */
	update(parf + 0x1b0, BIT(8), 0);
	update(gcc + 0x52010, BIT(15), 0);
	wr(parf + 0x1000, 4);                                   /* a root complex */
	update(parf + 0x40, 1, 0);
	wr(parf + 0x350, 0);
	wr(parf, 0x365e);
	update(parf + 0x174, 0, BIT(4));
	wr(parf + 0x22c, 0);
	wr(parf + 0x358, 0x04000000);
	update(parf + 0x1a8, 0, BIT(31));
	for (unsigned i = 0; i < sizeof(alioth_pcie2_phy) / sizeof(alioth_pcie2_phy[0]); i++) {
		wr(phy + alioth_pcie2_phy[i].offset, alioth_pcie2_phy[i].value);
		if (alioth_pcie2_phy[i].delay_us) {
			delay(alioth_pcie2_phy[i].delay_us);
		}
	}
	delay(1000);
	update(gcc + 0x52010, 0, BIT(15));                      /* PIPE */
	if (!wait_bits(phy + 0xa14, BIT(6), 0, 100000, "the PHY")) {
		return false;
	}
	say("mdm: 3: the PHY is ready (%#x)\n", rd(phy + 0xa14));
	delay(10000);                                           /* (DT ep-latency 10 ms) */
	gpio_out(GPIO_PERST, true, 1);
	delay(1000);
	update(dbi + 0x80c, 0x1f00, 0x100);
	wr(dbi + 0x8a8, 0x20);
	update(dbi + 0x890, BIT(0), 0);
	update(dbi + 0x8bc, 0, BIT(0));
	wr(dbi + 0x154, 0x55555555);
	update(dbi + 0x8bc, BIT(0), 0);
	uint32_t target_gen;
	{
		/* Gen2 to begin with (the SDX55 can do Gen3 x2; Android trains it at 8 GT/s): boot-arg mdm_gen=1..3 */
		uint32_t gen = 2;

		PE_parse_boot_argn("mdm_gen", &gen, sizeof(gen));
		gen = gen < 1 ? 1 : gen > 3 ? 3 : gen;
		update(dbi + 0xa0, 0xf, gen);
		target_gen = gen;
		say("mdm: 3: the link's target speed: Gen%u\n", gen);
	}
	wr(dbi + 0x78, (rd(dbi + 0x78) & 0xffff) & ~0x7000u);   /* (the control half only; the upper half is W1C) */
	update(parf + 0x1b0, 0, BIT(8));                        /* LTSSM on */
	if (!wait_bits(dbi + 0xf28, BIT(10), BIT(10), 100000, "the link") ||
	    !wait_bits(dbi + 0x80, BIT(29), BIT(29), 100000, "the data link layer")) {
		say("mdm: 3: link status %#x, LTSSM %#x\n", rd(dbi + 0x80), rd(parf + 0x24));
		return false;
	}
	say("mdm: 3: THE LINK IS UP %llu ms after the reset: status %#x (Gen%u x%u)\n", since_reset_ms(), rd(dbi + 0x80),
	    (rd(dbi + 0x80) >> 16) & 0xf, (rd(dbi + 0x80) >> 20) & 0x3f);
	mdm_milestone("PCIe link up");
	/* The link can report up at Gen1 and finish training to the target a moment later; MHI started in
	 * between was seen to take the endpoint away (the first IP_HW0 open, MHISTATUS all ones). */
	{
		unsigned waited = 0;

		while (((rd(dbi + 0x80) >> 16) & 0xf) < target_gen && waited < 1000) {
			delay(1000);
			waited++;
		}
		say("mdm: 3: link speed Gen%u after %u ms (target Gen%u)\n", (rd(dbi + 0x80) >> 16) & 0xf, waited, target_gen);
	}
	wr(dbi + 0x18, 0x00010100);                             /* buses 0, 1, 1 */
	wr(dbi + 0x20, 0x64306430);                             /* a 1 MiB bridge window at 0x64300000 */
	wr(dbi + 0xb40, 0x14);
	if (!outbound(0, 4, CONF_PHYS, CONF_PHYS + 0xfff, 0x01000000)) {
		return false;
	}
	for (unsigned i = 0; i < 1000 && (id = rd(conf)) != SDX55_ID; i++) {
		delay(1000);
	}
	say("mdm: 3: the endpoint is %#x%s\n", id, id == SDX55_ID ? ": THE SDX55" : ", NOT the SDX55");
	if (id != SDX55_ID) {
		return false;
	}
	command = rd(conf + 4);
	bar0 = rd(conf + 0x10);
	say("mdm: 3: command %#x, BAR0 %#x\n", command, bar0);
	wr(conf + 4, ((command & 0xffff) & ~7u) | BIT(10));    /* no decode, no bus mastering, no INTx */
	/* the BAR's size, the usual way (all ones, read back), with decoding off */
	wr(conf + 0x10, 0xffffffffu);
	{
		uint32_t mask = rd(conf + 0x10) & ~15u;

		bar_size = mask == 0 ? 0 : ~mask + 1;
	}
	say("mdm: 3: BAR0 is %u KB%s\n", bar_size >> 10, bar_size > 0x100000 ? " (only its first megabyte is mapped)" : "");
	if (bar_size == 0 || bar_size > 0x100000) {
		bar_size = bar_size == 0 ? 0 : 0x100000;
	}
	if (bar_size < 0x1000) {
		say("mdm: 3: a BAR of less than 4 KB is not the SDX55's\n");
		return false;
	}
	/* the BDF-to-SID table may hold anything after a reset: zero, with bus mastering off (as umi_pcie.c for PCIe0) */
	for (unsigned i = 0; i < 256; i++) {
		wr(parf + 0x2000 + 4 * i, 0);
	}
	wr(conf + 0x10, (uint32_t)BAR_PHYS | (bar0 & 15));
	if ((bar0 & 6) == 4) {
		wr(conf + 0x14, 0);
	}
	/* the SDX55's second BAR (BAR2, config 0x18, 64-bit, 4 KB) where Android puts it, right after BAR0 */
	if ((bar0 & 6) == 4) {
		uint32_t bar2 = rd(conf + 0x18), mask;

		wr(conf + 0x18, 0xffffffffu);
		mask = rd(conf + 0x18) & ~15u;
		say("mdm: 3: BAR2 %#x, %u KB\n", bar2, mask == 0 ? 0 : (~mask + 1) >> 10);
		if (mask != 0 && ~mask + 1 <= 0x1000) {
			wr(conf + 0x18, ((uint32_t)BAR_PHYS + 0x1000) | (bar2 & 15));
			if ((bar2 & 6) == 4) {
				wr(conf + 0x1c, 0);
			}
		} else {
			wr(conf + 0x18, bar2);
		}
	}
	if (!outbound(1, 0, BAR_PHYS, BAR_PHYS + 0xfffff, BAR_PHYS)) {
		return false;
	}
	wr(dbi + 4, 2);                                         /* the root bridge: memory decode only */
	wr(conf + 4, ((command & 0xffff) & ~7u) | 2 | BIT(10)); /* the endpoint: memory decode, never bus mastering */
	version = rd(bar + 8);
	bhi = rd(bar + 0x28);
	say("mdm: 3: MHI: length %#x, version %#x, config %#x, BHI at %#x, BHIe at %#x\n", rd(bar), version, rd(bar + 0x10), bhi,
	    rd(bar + 0x2c));
	if (bhi != 0 && bhi < 0x1000) {
		say("mdm: 3: BHI: version %#x, execution environment %#x (0 PBL, 1 SBL, 2 AMSS), status %#x\n", rd(bar + bhi + 4),
		    rd(bar + bhi + 0x28), rd(bar + bhi + 0x2c));
	}
	return true;
}

/* ---- the modem's view of memory: a context of the SMMU (hakios.camera.c's way; hakios.wifi.c's PTEs for PCIe) ---- */

#define SMMU_PHYS               0x15000000UL
#define SMMU_SCR0               0x000
#define SMMU_IDR0               0x020
#define SMMU_IDR1               0x024
#define SMMU_SGFSR              0x048
#define SMMU_SGFSYNR1           0x054
#define SMMU_SMR(n)             (0x800 + 4 * (n))
#define SMMU_S2CR(n)            (0xc00 + 4 * (n))
#define SMMU_CBAR(n)            (4 * (n))
#define SMMU_CBAR_STAGE_1       (1u << 16 | 3u << 8 | 0xfu << 12)
#define SMMU_CBA2R(n)           (0x800 + 4 * (n))
#define SMMU_CB_SCTLR           0x00
#define SMMU_CB_TCR2            0x10
#define SMMU_CB_TTBR0           0x20
#define SMMU_CB_TTBR1           0x28
#define SMMU_CB_TCR             0x30
#define SMMU_CB_MAIR0           0x38
#define SMMU_CB_MAIR1           0x3c
#define SMMU_CB_FSR             0x58
#define SMMU_CB_FAR             0x60
#define SMMU_CB_FSYNR0          0x68
#define SMMU_CB_TLBIASID        0x610
#define SMMU_CB_TLBSYNC         0x7f0
#define SMMU_CB_TLBSTATUS       0x7f4
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SMMU_TCR_39_BITS        (25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23)
#define SMMU_TCR2               (1u | 1u << 4 | 7u << 15)
#define SMMU_MAIR0              0xf404ff44
#define SMMU_FSR_ALL            0xc00001fe
#define MDM_PTE                 (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)       /* hakios.wifi.c's RADIO_PTE */
/* boot-arg mdm_dma_cached=1: write-back cacheable (MAIR entry 1), inner shareable -- what Linux's io-pgtable makes
 * for a dma-coherent device (pcie2 is, and kona-mhi.dtsi asks for coherent page tables) */
#define MDM_PTE_CACHED          (3ull | 1ull << 2 | 1ull << 6 | 3ull << 8 | 1ull << 10 | 1ull << 11)
/*
 * boot-arg mdm_msi=1 (2026-11-13): the modem's MSI capability switched on before BHI, its writes going to the GIC's
 * register that raises an SPI, shown to the modem as a device's page at the last page of the window. The OnePlus 8 Pro's
 * port (the OnePlus 8 Pro port, docs/research/modem-sdx55.md step 4, the same SM8250 + SDX55 on PCIe 2) had
 * this PBL's 0xef0e0003 for the whole sbl1.mbn and then success with this and the cacheable mapping (our
 * mdm_dma_cached=1) changed at once; mdm_dma_cached=1 alone did not do it here (10-31). SPIs 960..991: nothing enables
 * them, so a write only makes one pending (the Wi-Fi's are 800..831, hakios.wifi.c RADIO_FIRST_SPI + 32).
 */
#define MDM_MSI_REGISTER        0x17a10040ull
#define MDM_MSI_SPI             960u
/*
 * (2026-11-26, WEEK-1121 N30) boot-arg mdm_irq=1 (with mdm_msi=1, and mdm_idle -- idle_set's): the modem's MHI
 * interrupts -- its event rings are told vectors 1-3 (alioth_mhi.c event_vectors), MHI's own is 0 -- each wake the
 * listen's thread. MDM_MSI_SPI (960) is past this GIC's last line (GICD_TYPER 0x7b041d: INTIDs to 959, run
 * 081521), so the MSI's writes went nowhere; with mdm_irq the MSI's data is MDM_IRQ_SPI instead -- the DT's
 * qcom,pcie2_msi block (GIC SPIs 832-863 = INTIDs 864-895; Wi-Fi's PCIe0 has 800-831) -- and SPI MDM_IRQ_SPI + v
 * is taken. From MDM_IDLE_AFTER_MS into the listen that thread then waits for one after every poll
 * (at most MDM_IRQ_WAIT_MS, or until the next HELLO / beat line) instead of mdm_idle's looks; a poll that took its
 * whole event budget polls again at once. If no interrupt has come by the first idle minute's end: mdm_idle's
 * looks as before. Masked in mdm_stop(). 0 / absent, the default: polled, as before.
 */
#define MDM_IRQ_SPI             864u
#define MDM_IRQ_VECTORS         7u
#define MDM_IRQ_WAIT_MS         1000u
static bool msi_on, mdm_irq_on;
static uint32_t mdm_irqs;
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid),
    void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_unmask(uint32_t intid);

/* the MSI's data: MDM_IRQ_SPI with mdm_irq=1, else MDM_MSI_SPI as before */
static uint32_t
mdm_msi_data(void)
{
	uint32_t want = 0;

	return PE_parse_boot_argn("mdm_irq", &want, sizeof(want)) && want != 0 ? MDM_IRQ_SPI : MDM_MSI_SPI;
}
#define MDM_PTE_DEVICE          (MDM_PTE | 2ull << 2 | 1ull << 53 | 1ull << 54)   /* MAIR entry 2 (Device-nGnRE), never executed */
/* kona-pcie.dtsi pcie2: iommu-map <0x100 &apps_smmu 0x1d01 1>: soc.dtsi smmu modem-stream, 0x1d01 if not given */
#define MDM_STREAM              (hakios_board() != NULL && hakios_board()->smmu.modem_stream[0] != 0 ? \
                                     hakios_board()->smmu.modem_stream[0] : 0x1d01u)
#define MDM_WINDOW              0x20000000ull   /* kona-mhi.dtsi: qcom,iommu-dma-addr-pool <0x20000000 ...> */
#define MDM_WINDOW_SIZE         (64ull << 20)
#define MDM_THIRDS              ((uint32_t)(MDM_WINDOW_SIZE >> 21))
#define MDM_MSI_IOVA            (MDM_WINDOW + MDM_WINDOW_SIZE - 4096)   /* (mdm_msi=1: never handed out by mdm_allocate) */

static vm_offset_t smmu, smmu_second, smmu_context, smmu_contexts[128], tables;
static uint32_t smmu_match = ~0u, smmu_context_n, smmu_old_smr, smmu_old_s2cr;
static bool smmu_on, dma_on, dma_cached, msi_page;
static uint64_t window_next;
static uint64_t window_base;    /* where the current bring-up started handing out the window */
/* what mdm_allocate() handed out: where the modem sees it, where it is, and our view of it
 * (for smmu_translation_check() and mdm_dma_physical()) */
struct mdm_allocation { uint64_t iova, physical, size; vm_offset_t bytes; };
static struct mdm_allocation allocations[128];
static unsigned allocation_count;
/* The bring-up before this one, in the order it asked: a restart (the X55 held in reset, not running)
 * gets that memory again instead of another kmem_alloc_contig, which after a few bring-ups has no
 * 4 MB piece left. Each piece still takes a new address from the window, as it did before. */
static struct mdm_allocation replay_source[128];
static unsigned replay_count, replay_at;
static bool replaying;
static LCK_GRP_DECLARE(mdm_sat_group, "alioth-mdm-sat");
static LCK_MTX_DECLARE(mdm_dma_lock, &mdm_sat_group);
static LCK_MTX_DECLARE(mdm_sat_lock, &mdm_sat_group);
static struct { uint64_t phys_base, size, iova_base; } sat_iommu_maps[32];
static unsigned sat_iommu_count;
static volatile uint32_t mdm_sat_active, mdm_sat_pending;
/* full6 diag: which offload ids the ADSP actually touched (ctxt/start counts, last rc) */
static struct { unsigned ctxt, start, stop, reset; int last_rc; } sat_seen[128];
void hakios_mdm_sat_report(void) {
	say("mdm: sat: seen:");
	for (unsigned i = 0; i < 128; i++) if (sat_seen[i].ctxt || sat_seen[i].start || sat_seen[i].stop || sat_seen[i].reset)
		say(" %u[ctxt=%u start=%u stop=%u reset=%u rc=%d]", i, sat_seen[i].ctxt, sat_seen[i].start, sat_seen[i].stop, sat_seen[i].reset, sat_seen[i].last_rc);
	say("\n");
}
static struct {
	bool busy, done, is_ctxt, is_er;
	unsigned cmd, id;
	uint64_t base, size;
	int error;
} mdm_sat_req;

/* A free match register (none may already cover the stream) and a context no match register sends anything to,
 * switched off and without a fault. With hakios_smmu_lock held. */
static bool
smmu_find(void)
{
	bool used[256] = { false };
	uint32_t idr0, idr1, contexts, page, pages;

	if (smmu == 0 && (smmu = ml_io_map(SMMU_PHYS, 0x1000)) == 0) {
		return false;
	}
	idr0 = rd(smmu + SMMU_IDR0);
	idr1 = rd(smmu + SMMU_IDR1);
	contexts = idr1 & 0xff;
	page = idr1 >> 31 ? 0x10000 : 0x1000;
	pages = 2u << (idr1 >> 28 & 7);
	if (2 * pages * page != 0x100000 || contexts > 128 || (rd(smmu + SMMU_SCR0) & BIT(3))) {
		say("mdm: 4: the SMMU's layout is not the one known here (idr1 %#x, scr0 %#x)\n", idr1, rd(smmu + SMMU_SCR0));
		return false;
	}
	smmu_match = ~0u;
	say("mdm: 4: SMMU scr0 %#x (a stream nobody matches %s)\n", rd(smmu + SMMU_SCR0),
	    rd(smmu + SMMU_SCR0) & BIT(10) ? "faults" : "PASSES UNTRANSLATED");
	for (uint32_t n = 0; n < (idr0 & 0xff) && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = rd(smmu + SMMU_SMR(n)), s2cr = rd(smmu + SMMU_S2CR(n));

		if (smr >> 31) {
			/* (any match of PCIe2's streams 0x1d00-0x1d01 said: one that passes them untranslated would let the
			 * modem read physical memory at its "address" -- 2026-10-31, the PBL refused what it read) */
			if ((((smr & 0x7fff) ^ 0x1d00) & ~((smr >> 16 & 0x7fff) | 1)) == 0) {
				say("mdm: 4: SMMU match register %u covers PCIe2's streams: smr %#x, s2cr %#x (%s, context %u)\n", n, smr,
				    s2cr, (s2cr >> 16 & 3) == 0 ? "translated" : (s2cr >> 16 & 3) == 1 ? "BYPASS" : "fault", s2cr & 0xff);
			}
			used[s2cr & 0xff] = true;
			if ((((smr & 0x7fff) ^ MDM_STREAM) & ~(smr >> 16 & 0x7fff)) == 0) {
				say("mdm: 4: SMMU match register %u (%#x) is somebody's for the modem's stream: left alone\n", n, smr);
				return false;
			}
		} else if (smmu_match == ~0u) {
			smmu_match = n;
			smmu_old_smr = smr;
			smmu_old_s2cr = s2cr;
		}
	}
	if (smmu_match == ~0u) {
		say("mdm: 4: the SMMU has no match register left\n");
		return false;
	}
	if (smmu_second == 0 && (smmu_second = ml_io_map(SMMU_PHYS + page, 0x1000)) == 0) {
		return false;
	}
	for (smmu_context_n = 0; smmu_context_n < contexts; smmu_context_n++) {
		if (used[smmu_context_n]) {
			continue;
		}
		if (smmu_contexts[smmu_context_n] == 0) {
			smmu_contexts[smmu_context_n] = ml_io_map(SMMU_PHYS + (uint64_t)(pages + smmu_context_n) * page, 0x1000);
		}
		smmu_context = smmu_contexts[smmu_context_n];
		if (smmu_context != 0 && !(rd(smmu_context + SMMU_CB_SCTLR) & 1) && !(rd(smmu_context + SMMU_CB_FSR) & SMMU_FSR_ALL)) {
			return true;
		}
	}
	smmu_match = ~0u;
	say("mdm: 4: the SMMU has no context left\n");
	return false;
}

static bool
smmu_put(vm_offset_t base, uint32_t offset, uint32_t value, uint32_t check)
{
	wr(base + offset, value);
	if ((rd(base + offset) & check) != (value & check)) {
		say("mdm: 4: SMMU %#x <- %#x, but it reads %#x\n", offset, value, rd(base + offset));
		return false;
	}
	return true;
}

static void
smmu_forget(void)
{
	wr(smmu_context + SMMU_CB_TLBIASID, smmu_context_n);
	wr(smmu_context + SMMU_CB_TLBSYNC, 1);
	for (unsigned i = 0; i < 100000 && (rd(smmu_context + SMMU_CB_TLBSTATUS) & 1); i++) {
	}
}

/* Tables of ours for the window (its pages filled in by mdm_allocate()), the context on, the stream through it. */
static bool
smmu_up(void)
{
	uint64_t *root, *second, table_root;
	bool ok;

	lck_mtx_lock(&hakios_smmu_lock);
	{
		/* mdm_window_skip_mb=N (diagnosis): the first bring-up starts handing out the window at N MB,
		 * to tell an X55 that dies on a low address from one that dies on the first open at all. */
		uint32_t skip_mb = 0;

		if (window_next == 0 && PE_parse_boot_argn("mdm_window_skip_mb", &skip_mb, sizeof(skip_mb)) && skip_mb != 0) {
			window_next = (uint64_t)skip_mb << 20;
			say("mdm: 4: the window starts at %u MB (mdm_window_skip_mb)\n", skip_mb);
		}
	}
	ok = smmu_find();
	if (ok && tables == 0) {
		ok = kmem_alloc(kernel_map, &tables, (2 + MDM_THIRDS) * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) ==
		    KERN_SUCCESS;
	}
	if (ok) {
		root = (uint64_t *)tables;
		second = (uint64_t *)(tables + 4096);
		root[MDM_WINDOW >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
		for (uint32_t t = 0; t < MDM_THIRDS; t++) {
			second[(MDM_WINDOW >> 21 & 0x1ff) + t] = kvtophys(tables + (2 + t) * 4096) | 3;
		}
		for (vm_offset_t line = tables; line < tables + (2 + MDM_THIRDS) * 4096; line += 64) {
			__asm__ volatile ("dc civac, %0" : : "r" (line));
		}
		__asm__ volatile ("dsb sy" ::: "memory");
		table_root = kvtophys(tables) | (uint64_t)smmu_context_n << 48;
		say("mdm: 4: SMMU: context %u gets our tables for %llu MB at %#llx; match register %u sends stream %#x through it\n",
		    smmu_context_n, MDM_WINDOW_SIZE >> 20, MDM_WINDOW, smmu_match, MDM_STREAM);
		ok = smmu_put(smmu_context, SMMU_CB_SCTLR, 0, ~0u) && smmu_put(smmu_second, SMMU_CBA2R(smmu_context_n), 1, 1) &&
		    smmu_put(smmu_second, SMMU_CBAR(smmu_context_n), SMMU_CBAR_STAGE_1, 0x30000) &&
		    smmu_put(smmu_context, SMMU_CB_TCR2, SMMU_TCR2, 0) && smmu_put(smmu_context, SMMU_CB_TCR, SMMU_TCR_39_BITS, ~0u) &&
		    smmu_put(smmu_context, SMMU_CB_TTBR0, (uint32_t)table_root, ~0u) &&
		    smmu_put(smmu_context, SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32), ~0u) &&
		    smmu_put(smmu_context, SMMU_CB_TTBR1, 0, ~0u) && smmu_put(smmu_context, SMMU_CB_TTBR1 + 4, 0, ~0u) &&
		    smmu_put(smmu_context, SMMU_CB_MAIR0, SMMU_MAIR0, ~0u) && smmu_put(smmu_context, SMMU_CB_MAIR1, 0, ~0u);
	}
	if (ok) {
		wr(smmu_context + SMMU_CB_FSR, SMMU_FSR_ALL);
		smmu_forget();
		ok = smmu_put(smmu_context, SMMU_CB_SCTLR, SMMU_SCTLR_ON, 1);
		smmu_on = ok;
	}
	if (ok) {
		ok = smmu_put(smmu, SMMU_S2CR(smmu_match), smmu_context_n, 0x300ff) &&
		    smmu_put(smmu, SMMU_SMR(smmu_match), 1u << 31 | MDM_STREAM, ~0u);
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	return ok;
}

static void
smmu_faults(void)
{
	uint32_t status, global;

	if (!smmu_on) {
		return;
	}
	status = rd(smmu_context + SMMU_CB_FSR);
	global = rd(smmu + SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) == 0 && global == 0) {
		say("mdm: the SMMU has refused the modem nothing (context %u)\n", smmu_context_n);
		return;
	}
	say("mdm: THE SMMU HAS REFUSED A REQUEST OF THE MODEM'S: context %u status %#x, address %#llx, syndrome %#x; global "
	    "status %#x, stream %#x\n", smmu_context_n, status,
	    (uint64_t)rd(smmu_context + SMMU_CB_FAR + 4) << 32 | rd(smmu_context + SMMU_CB_FAR), rd(smmu_context + SMMU_CB_FSYNR0),
	    global, rd(smmu + SMMU_SGFSYNR1));
}

/* As found: the match register, then the context. `leaving`: on the way back to the loader, no lock, no saying. */
static void
smmu_down(bool leaving)
{
	if (smmu_match == ~0u) {
		return;
	}
	if (!leaving) {
		smmu_faults();
		lck_mtx_lock(&hakios_smmu_lock);
	}
	wr(smmu + SMMU_SMR(smmu_match), smmu_old_smr);
	wr(smmu + SMMU_S2CR(smmu_match), smmu_old_s2cr);
	if (smmu_on) {
		uint32_t fsr = rd(smmu_context + SMMU_CB_FSR) & SMMU_FSR_ALL;

		wr(smmu_context + SMMU_CB_SCTLR, 0);
		smmu_forget();
		if (fsr != 0) {
			wr(smmu_context + SMMU_CB_FSR, fsr);
		}
	}
	smmu_on = false;
	smmu_match = ~0u;
	if (!leaving) {
		lck_mtx_unlock(&hakios_smmu_lock);
		say("mdm: the SMMU's match register and context put back as they were found\n");
	}
}

/* The window's PTEs for one piece, and the TLB told (mdm_dma_lock held). */
static void
mdm_map_ptes(uint64_t offset, uint64_t physical, size_t size)
{
	for (uint64_t at = offset; at < offset + size; at += 4096) {
		uint64_t *third = (uint64_t *)(tables + (2 + (at >> 21)) * 4096);

		third[at >> 12 & 0x1ff] = (physical + (at - offset)) | (dma_cached ? MDM_PTE_CACHED : MDM_PTE);
		__asm__ volatile ("dc civac, %0" : : "r" (&third[at >> 12 & 0x1ff]));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	smmu_forget();
}

/*
 * MHI's memory (alioth_mhi.h): in one physical piece, seen by the modem at the next addresses of the window and by
 * us through an uncached mapping (lx_os_radio_memory()'s way), so that neither side's caches stand between.
 * Handed out upwards; a bring-up after a reset is given the memory of the one before again, at new
 * addresses (mdm_dma_begin()), so no new physical memory is needed for it.
 */
static int
mdm_allocate(__unused void *context, size_t size, struct alioth_mhi_dma *dma)
{
	vm_offset_t cached = 0, uncached;
	uint64_t physical;

	size = round_page(size);
	lck_mtx_lock(&mdm_dma_lock);
	if (!smmu_on) {
		lck_mtx_unlock(&mdm_dma_lock);
		return ENODEV;
	}
	/* A restart gets the memory of the bring-up before, at new modem addresses: the X55 was held in
	 * reset and nothing of it can still be using them, and the addresses the run before was given
	 * stay out of the way (an X55 that died on one of them is not handed it again, until the window
	 * has to start over: mdm_dma_begin()). */
	if (replaying && replay_at < replay_count) {
		uint32_t find = replay_at;

		/* The same pieces, by size: a piece this bring-up did not ask for (a channel that did not
		 * open) is skipped so the ones after it still find the memory of their own. */
		while (find < replay_count && replay_source[find].size != size) {
			find++;
		}
		if (find < replay_count) {
			const struct mdm_allocation *a = &replay_source[find];

			if (find != replay_at) {
				say("mdm: dma: %u pieces the bring-up did not ask for skipped (mdm_dma_reuse)\n", find - replay_at);
			}
			if (window_next + size > MDM_WINDOW_SIZE - (msi_page ? 4096 : 0)) {
				lck_mtx_unlock(&mdm_dma_lock);
				return ENOMEM;
			}
			replay_at = find + 1;
			physical = a->physical;
			uncached = a->bytes;
			memset((void *)uncached, 0, size);
			if (dma_cached) {
				for (vm_offset_t line = uncached; line < uncached + size; line += 64) {
					__asm__ volatile ("dc civac, %0" : : "r" (line));
				}
				__asm__ volatile ("dsb sy" ::: "memory");
			}
			mdm_map_ptes(window_next, physical, size);
			dma->bytes = (void *)uncached;
			dma->address = MDM_WINDOW + window_next;
			dma->size = size;
			if (allocation_count < sizeof(allocations) / sizeof(allocations[0])) {
				allocations[allocation_count++] = (struct mdm_allocation){ dma->address, physical, size, uncached };
			}
			window_next += size;
			lck_mtx_unlock(&mdm_dma_lock);
			return 0;
		}
		say("mdm: dma: no %lu KB piece left to replay: new memory from here\n", (unsigned long)(size >> 10));
		replaying = false;
	}
	if (window_next + size > MDM_WINDOW_SIZE - (msi_page ? 4096 : 0)) {
		lck_mtx_unlock(&mdm_dma_lock);
		return ENOMEM;
	}
	if (kmem_alloc_contig(kernel_map, &cached, size, 0, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		lck_mtx_unlock(&mdm_dma_lock);
		say("mdm: no %lu KB of memory in one piece\n", (unsigned long)(size >> 10));
		return ENOMEM;
	}
	physical = kvtophys(cached);
	for (vm_offset_t line = cached; line < cached + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	if (dma_cached) {
		uncached = cached;                      /* (the cached view is the one used: mdm_sync() cleans it) */
	} else if ((uncached = ml_io_map_unmappable(physical, size, VM_WIMG_WCOMB)) == 0) {
		lck_mtx_unlock(&mdm_dma_lock);
		return ENOMEM;
	}
	mdm_map_ptes(window_next, physical, size);
	dma->bytes = (void *)uncached;
	dma->address = MDM_WINDOW + window_next;
	dma->size = size;
	if (allocation_count < sizeof(allocations) / sizeof(allocations[0])) {
		allocations[allocation_count++] = (struct mdm_allocation){ dma->address, physical, size, uncached };
	}
	window_next += size;
	lck_mtx_unlock(&mdm_dma_lock);
	return 0;
}

/* A bring-up starts with the X55 held in reset: remember what the one before asked for, to hand it out again. */
static void
mdm_dma_begin(void)
{
	uint32_t reuse = 1, window = 0;
	const uint64_t used = window_next - window_base, limit = MDM_WINDOW_SIZE - (msi_page ? 4096 : 0);

	PE_parse_boot_argn("mdm_dma_reuse", &reuse, sizeof reuse);
	PE_parse_boot_argn("mdm_window_reuse", &window, sizeof window);
	lck_mtx_lock(&mdm_dma_lock);
	memcpy(replay_source, allocations, sizeof replay_source);
	replay_count = allocation_count;
	replay_at = 0;
	replaying = reuse != 0 && replay_count != 0;
	allocation_count = 0;
	/* The addresses the bring-up before was given are not handed out again if there is room for
	 * another set (the X55's DDR keeps its content across the PMX55 reset, so a fresh set is the
	 * safer one), but appending forever runs the 64 MB out: 2026-12-20 the third bring-up got ENOMEM
	 * opening IP_HW0. So it starts over only when the next set would not fit. mdm_window_reuse=1
	 * starts over every time, =2 never does. */
	if (window == 1 || (window != 2 && window_next != 0 && window_next + used > limit)) {
		if (window_next != 0)
			say("mdm: dma: the window starts over (was at 0x%llx of 64 MB, the bring-up used 0x%llx)\n",
			    (unsigned long long)window_next, (unsigned long long)used);
		window_next = 0;
	}
	window_base = window_next;
	lck_mtx_unlock(&mdm_dma_lock);
	if (replay_count != 0) {
		say("mdm: dma: the bring-up before's %u pieces are %s (mdm_dma_reuse)\n", replay_count,
		    replaying ? "reused" : "not reused");
	}
}

/* Map an existing physical buffer/MMIO range (e.g. ADSP offload rings in 0x80b00000) into the modem's SMMU window. */
int
hakios_mdm_iommu_map(uint64_t phys, uint32_t size, uint64_t *iova_out)
{
	uint64_t page_base, page_off, map_size, pte_flags, iova_base;

	if (size == 0 || iova_out == NULL) {
		return EINVAL;
	}
	page_base = phys & ~0xfffull;
	page_off = phys & 0xfffull;
	map_size = round_page(page_off + size);
	if (map_size == 0 || map_size > MDM_WINDOW_SIZE) {
		return EINVAL;
	}
	lck_mtx_lock(&mdm_dma_lock);
	if (!smmu_on) {
		lck_mtx_unlock(&mdm_dma_lock);
		return ENODEV;
	}
	for (unsigned i = 0; i < sat_iommu_count; i++) {
		if (page_base >= sat_iommu_maps[i].phys_base &&
		    page_base + map_size <= sat_iommu_maps[i].phys_base + sat_iommu_maps[i].size) {
			*iova_out = sat_iommu_maps[i].iova_base + (phys - sat_iommu_maps[i].phys_base);
			lck_mtx_unlock(&mdm_dma_lock);
			return 0;
		}
	}
	if (window_next + map_size > MDM_WINDOW_SIZE - (msi_page ? 4096 : 0)) {
		lck_mtx_unlock(&mdm_dma_lock);
		return ENOMEM;
	}
	pte_flags = page_base < 0x80000000ull ? MDM_PTE_DEVICE : (dma_cached ? MDM_PTE_CACHED : MDM_PTE);
	for (uint64_t offset = 0; offset < map_size; offset += 4096) {
		uint64_t at = window_next + offset;
		uint64_t *third = (uint64_t *)(tables + (2 + (at >> 21)) * 4096);

		third[at >> 12 & 0x1ff] = (page_base + offset) | pte_flags;
		__asm__ volatile ("dc civac, %0" : : "r" (&third[at >> 12 & 0x1ff]));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	smmu_forget();
	iova_base = MDM_WINDOW + window_next;
	window_next += map_size;
	if (sat_iommu_count < sizeof(sat_iommu_maps) / sizeof(sat_iommu_maps[0])) {
		sat_iommu_maps[sat_iommu_count].phys_base = page_base;
		sat_iommu_maps[sat_iommu_count].size = map_size;
		sat_iommu_maps[sat_iommu_count].iova_base = iova_base;
		sat_iommu_count++;
	}
	*iova_out = iova_base + page_off;
	lck_mtx_unlock(&mdm_dma_lock);
	say("mdm: sat: IOMMU map phys %#llx size %u -> iova %#llx\n", phys, size, *iova_out);
	return 0;
}

/*
 * boot-arg mdm_ats=1 (diagnosis): the SMMU's own address translation (MMU-500's ATS1PR in the context bank, the
 * answer in its PAR) of every page of the first piece of the window -- the BHI image -- set beside the physical
 * pages behind it. Our hash of the image reads it through the CPU; a table entry that sent some page of it
 * elsewhere would hand the modem other bytes without a fault.
 */
#define SMMU_IDR0_ATOSNS        (1u << 26)
#define SMMU_CB_PAR             0x50
#define SMMU_CB_ATS1PR          0x800
#define SMMU_CB_ATSR            0x8f0

static void
smmu_translation_check(void)
{
	const struct mdm_allocation *a = &allocations[0];
	unsigned right = 0, elsewhere = 0, faults = 0, busy = 0;
	uint64_t first_par = 0;

	if (allocation_count == 0 || !smmu_on) {
		return;
	}
	if (rd(smmu + SMMU_IDR0) & SMMU_IDR0_ATOSNS) {
		say("mdm: 4: the SMMU has no address translation operations (idr0 %#x)\n", rd(smmu + SMMU_IDR0));
		return;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	for (uint64_t offset = 0; offset < a->size; offset += 4096) {
		uint64_t va = a->iova + offset, par;
		unsigned spin = 0;

		/* (one 64-bit write: the write is what starts the operation) */
		*(volatile uint64_t *)(smmu_context + SMMU_CB_ATS1PR) = va;
		__asm__ volatile ("dsb sy" ::: "memory");
		while ((rd(smmu_context + SMMU_CB_ATSR) & 1) && spin < 100000) {
			spin++;
		}
		if (spin == 100000) {
			busy++;
			break;
		}
		par = rd(smmu_context + SMMU_CB_PAR) | (uint64_t)rd(smmu_context + SMMU_CB_PAR + 4) << 32;
		if (offset == 0) {
			first_par = par;
		}
		if (par & 1) {
			if (faults++ < 3) {
				say("mdm: 4: translation of %#llx FAULTS: PAR %#llx\n", va, par);
			}
		} else if ((par & 0xfffffffff000ull) != a->physical + offset) {
			if (elsewhere++ < 4) {
				say("mdm: 4: %#llx TRANSLATES TO %#llx, its page is at %#llx\n", va, par & 0xfffffffff000ull, a->physical + offset);
			}
		} else {
			right++;
		}
	}
	lck_mtx_unlock(&hakios_smmu_lock);
	say("mdm: 4: the SMMU's own translation of the image's %llu pages (%#llx -> %#llx): %u right, %u elsewhere, "
	    "%u faults%s; PAR of the first %#llx\n", a->size >> 12, a->iova, a->physical, right, elsewhere, faults,
	    busy ? ", THE OPERATION NEVER FINISHED" : "", first_par);
}

/* PCIe2's requests from the endpoint (bus 1, devfn 0) through the SMMU as stream 0x1d01: umi_pcie_enable_dma()'s
 * route (CRC-8 of the BDF picks the table's entry; BDF, SID offset 1), translation instead of the bypass, then bus
 * mastering on. */
static bool
dma_route(void)
{
	static const uint8_t bdf[] = { 1, 0 };
	uint8_t hash = 0;
	uint32_t route, old, command;

	for (unsigned i = 0; i < sizeof(bdf); i++) {
		hash ^= bdf[i];
		for (unsigned b = 0; b < 8; b++) {
			hash = (uint8_t)((hash << 1) ^ ((hash & 0x80) ? 7 : 0));
		}
	}
	route = 0x2000 + 4u * hash;
	old = rd(parf + route);
	if (old != 0 && old != 0x01000100) {
		say("mdm: 4: PCIe2's BDF-to-SID entry %#x holds %#x already\n", route, old);
		return false;
	}
	wr(parf + route, 0x01000100);
	update(parf + 0x2c00, 1, 0);
	command = rd(conf + 4);
	if (rd(parf + route) != 0x01000100 || (rd(parf + 0x2c00) & 1) || command == UINT32_MAX || (command & 7) != 2) {
		say("mdm: 4: PCIe2's route did not take (entry %#x, configuration %#x, command %#x)\n", rd(parf + route),
		    rd(parf + 0x2c00), command);
		return false;
	}
	/*
	 * PCIe2's way to the memory (Linux's sm8250 interconnect: xm_pcie3_modem -> qns_pcie_modem_mem_noc, BCM SN12, which
	 * nothing keeps alive) voted for, as Android's MHI does before its BHI (msm-bus 108 -> 512, by link speed)
	 */
	{
		int vote = umi_rpmh_bcm_vote("SN12", 0x3fff, 0x3fff);

		say("mdm: 4: the bus vote for PCIe2's way to the memory (BCM SN12): %s (%d)\n", vote == 0 ? "taken" : "NOT TAKEN", vote);
	}
	wr(dbi + 4, 6);                                         /* the root bridge: memory, bus mastering */
	wr(conf + 4, (command & 0xffff) | 4);                   /* the endpoint: bus mastering */
	dma_on = true;
	say("mdm: 4: bus mastering on: the modem reaches our memory as stream %#x (command %#x)\n", MDM_STREAM, rd(conf + 4));
	return (rd(conf + 4) & 7) == 6;
}

/* In interrupt context (mdm_irq=1, N30): one of the modem's MHI vectors -- the listen's thread is told. */
static void
mdm_irq_arrived(__unused void *context, __unused uint32_t intid)
{
	os_atomic_inc(&mdm_irqs, relaxed);
	thread_wakeup((event_t)&mdm_irqs);
}

/* (mdm_irq=1) the vectors taken; false (and nothing taken) where they cannot be */
static bool
mdm_irq_attach(void)
{
	uint32_t want = 0;

	if (!PE_parse_boot_argn("mdm_irq", &want, sizeof(want)) || want == 0) {
		return false;
	}
	if (!msi_on) {
		say("mdm: 6: irq: mdm_irq=1 wants the MSI on (mdm_msi=1): looked at as before\n");
		return false;
	}
	for (unsigned v = 0; v < MDM_IRQ_VECTORS; v++) {
		kern_return_t kr = gic_v3_spi_attach(MDM_IRQ_SPI + v, true, mdm_irq_arrived, NULL);

		if (kr == KERN_NAME_EXISTS) {
			gic_v3_spi_unmask(MDM_IRQ_SPI + v);       /* (taken in an earlier start) */
		} else if (kr != KERN_SUCCESS) {
			say("mdm: 6: irq: vector %u (SPI %u) cannot be taken (%d): looked at as before\n", v, MDM_IRQ_SPI + v, kr);
			for (unsigned w = 0; w < v; w++) {
				gic_v3_spi_mask(MDM_IRQ_SPI + w);
			}
			return false;
		}
	}
	say("mdm: 6: irq: the modem's MHI vectors 0-%u (SPIs %u-%u) wake the listen; it waits for one after each poll, "
	    "at most %u ms (mdm_irq)\n", MDM_IRQ_VECTORS - 1, MDM_IRQ_SPI, MDM_IRQ_SPI + MDM_IRQ_VECTORS - 1, MDM_IRQ_WAIT_MS);
	return true;
}

static void
mdm_irq_mask(void)
{
	for (unsigned v = 0; mdm_irq_on && v < MDM_IRQ_VECTORS; v++) {
		gic_v3_spi_mask(MDM_IRQ_SPI + v);
	}
	mdm_irq_on = false;
}

/* The modem stopped (PERST), what it was given put back. `leaving`: alioth_mdm_quiesce(), the other cores stopped. */
static void
mdm_stop(bool leaving)
{
	__atomic_store_n(&mdm_sat_active, 0u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&mdm_sat_req);
	if (!leaving) {
		hakios_adsp_mhi_sat_notify();
	}
	mdm_irq_mask();                                 /* (mdm_irq: masked only -- a detach waits for handlers) */
	if (dma_on) {
		wr(dbi + 4, 2);                                 /* nothing upstream through the root bridge */
	}
	if (pcie2_powered) {
		update(parf + 0x1b0, BIT(8), 0);        /* LTSSM off before PERST */
	}
	gpio_out(GPIO_AP2MDM_STATUS, false, 0);
	gpio_out(GPIO_PERST, false, 1);
	for (unsigned i = 0; i < 4000; i++) {           /* (a millisecond or so, no timer needed) */
		(void)rd(tlmm + GPIO_PERST * 0x1000);
	}
	if (!leaving && pcie2_powered) {
		update(gcc + 0x52010, BIT(15), 0);      /* PIPE clock off so restart cleanly resets PHY/BCR */
	}
	dma_on = false;
	smmu_down(leaving);
}

/* ---- MHI and Sahara over it (bsd/dev/alioth_mhi.c) --------------------------------------------------------- */

#define MDM_IMAGES      32
static struct { uint32_t id; char name[40]; } images[MDM_IMAGES];
static unsigned image_count;
static char bhi_name[40];
static struct alioth_mhi mhi;
static struct alioth_mhi_io mhi_io;
/* IP_HW0's hardware event rings (mdm_cc): 4 and 5, or 5 and 6 with the audio DSP's offload ring (issue #7, voice_sat=1) */
#define IPHW_TX_ER              (mhi.offload_er ? 5u : 4u)
#define IPHW_RX_ER              (mhi.offload_er ? 6u : 5u)

/*
 * A piece of the modem's SMMU window for somebody else (hakios.sound.c's voice mailbox): the IOVA the modem writes
 * to, our view of the same memory, and its physical address (for the DSP's page tables). One piece, physical, as
 * mdm_allocate() gives it -- and only once the window is up, which is what the caller checks by the error.
 */
int
hakios_mdm_dma_allocate(size_t size, uint64_t *iova, void **bytes, uint64_t *physical)
{
	struct alioth_mhi_dma dma;
	int error;

	if (iova == NULL || bytes == NULL || physical == NULL || mhi.io == NULL || mhi.io->allocate == NULL) {
		return ENODEV;
	}
	memset(&dma, 0, sizeof dma);
	error = mhi.io->allocate(mhi.io->context, size, &dma);
	if (error != 0) {
		return error;
	}
	*physical = 0;
	for (unsigned i = 0; i < allocation_count; i++) {
		if (allocations[i].iova == dma.address) {
			*physical = allocations[i].physical;
			break;
		}
	}
	if (*physical == 0) {
		return EIO;
	}
	*iova = dma.address;
	*bytes = dma.bytes;
	say("mdm: %lu KB given to the voice mailbox: the modem's %#llx, physical %#llx\n", (unsigned long)(size >> 10),
	    *iova, *physical);
	return 0;
}

static bool mhi_ffff_logged;
static uint32_t
mhi_read(__unused void *context, uint32_t offset)
{
	uint32_t v = offset < bar_size && !(offset & 3) ? rd(bar + offset) : UINT32_MAX;

	if (v == UINT32_MAX && offset == 0x48 && !mhi_ffff_logged) {
		mhi_ffff_logged = true;
		say("mdm: MHI: MHISTATUS all ones: again %#x %#x %#x; MHICTRL %#x MHIVER %#x\n",
		    rd(bar + 0x48), rd(bar + 0x48), rd(bar + 0x48), rd(bar + 0x38), rd(bar + 0x08));
		say("mdm: MHI: at fault: link %#x LTSSM %#x; conf %#x/%#x/%#x\n",
		    rd(dbi + 0x80), rd(parf + 0x24), rd(conf), rd(conf + 4), rd(conf + 8));
		say("mdm: MHI: at fault: pins status %d errfatal %d\n",
		    gpio_in(GPIO_MDM2AP_STATUS), gpio_in(GPIO_MDM2AP_ERRFATAL));
	}
	return v;
}

static void
mhi_write(__unused void *context, uint32_t offset, uint32_t value)
{
	if (offset < bar_size && !(offset & 3)) {
		wr(bar + offset, value);
	}
}

static void
mhi_delay(__unused void *context, unsigned us)
{
	delay(us);
}

/* (mdm_dma_cached=1: what we wrote cleaned to the point of coherency, for a device that does not snoop after all) */
static void
mdm_sync(__unused void *context, const struct alioth_mhi_dma *dma)
{
	if (!dma_cached) {
		return;
	}
	for (vm_offset_t line = (vm_offset_t)dma->bytes & ~(vm_offset_t)63; line < (vm_offset_t)dma->bytes + dma->size; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
mhi_say(__unused void *context, const char *what, uint64_t a, uint64_t b, uint64_t c)
{
	say("mdm: %s %#llx %#llx %#llx\n", what, a, b, c);
}

/* fw/sdx55m/sahara.txt (devices/redmi-k40/sdx55m-sahara.txt): "bhi FILE", "ID FILE", '#' to the end of a line. */
static bool
config_load(void)
{
	uint64_t size = 0;
	const char *text = (const char *)mdm_fw_file("sdx55m/sahara.txt", &size, NULL), *end;

	if (text == NULL) {
		say("mdm: 4: no fw/sdx55m/sahara.txt in the system image (MODEM=1 with ~/hk/fw-modem)\n");
		return false;
	}
	end = text + size;
	image_count = 0;
	bhi_name[0] = 0;
	for (const char *p = text; p < end;) {
		const char *line_end = p, *q, *name;
		char word[8];
		unsigned n = 0, length;

		while (line_end < end && *line_end != '\n') {
			line_end++;
		}
		for (q = p; q < line_end && (*q == ' ' || *q == '\t'); q++) {
		}
		while (q < line_end && *q != ' ' && *q != '\t' && *q != '#' && n < sizeof(word) - 1) {
			word[n++] = *q++;
		}
		word[n] = 0;
		while (q < line_end && (*q == ' ' || *q == '\t')) {
			q++;
		}
		for (name = q, length = 0; q < line_end && *q != ' ' && *q != '\t' && *q != '#' && *q != '\r'; q++) {
			length++;
		}
		if (n != 0 && word[0] != '#' && length > 0 && length < sizeof(bhi_name)) {
			if (strcmp(word, "bhi") == 0) {
				memcpy(bhi_name, name, length);
				bhi_name[length] = 0;
			} else if (word[0] >= '0' && word[0] <= '9' && image_count < MDM_IMAGES) {
				images[image_count].id = (uint32_t)strtoul(word, NULL, 10);
				memcpy(images[image_count].name, name, length);
				images[image_count].name[length] = 0;
				image_count++;
			}
		}
		p = line_end + 1;
	}
	say("mdm: 4: sahara.txt: the SBL is %s, %u images by id\n", bhi_name[0] ? bhi_name : "NOT NAMED", image_count);
	return bhi_name[0] != 0;
}

static const uint8_t *
image_named(const char *name, uint64_t *size)
{
	char path[64];

	snprintf(path, sizeof(path), "sdx55m/%s", name);
	return mdm_fw_file(path, size, NULL);
}

static const uint8_t *
mdm_image(__unused void *context, uint64_t id, uint64_t *size)
{
	for (unsigned i = 0; i < image_count; i++) {
		if (images[i].id == id) {
			const uint8_t *data = image_named(images[i].name, size);

			say("mdm: 5: the SBL asks for image %llu: %s, %s%llu bytes\n", id, images[i].name, data ? "" : "NOT IN fw/sdx55m, ",
			    data ? *size : 0);
			return data;
		}
	}
	say("mdm: 5: the SBL asks for image %llu, which sahara.txt does not name\n", id);
	return NULL;
}

/*
 * ASPM off on both ends of PCIe2 before the first DMA. The r8q trees add no_aspm=true and
 * pci_disable_link_state(PCIE_LINK_STATE_ALL), and alioth's stock tree says qcom,no-l0s-supported: a
 * link that goes away on its first transfer is the classic L0s/L1 symptom. Only the ASPM enable bits
 * are cleared (device control and link control, bits 0-1); nothing else in the config space changes.
 */
static void
pcie_aspm_off(const char *when)
{
	uint32_t at = rd(conf + 0x34) & 0xfc, pcie = 0;

	for (unsigned n = 0; at >= 0x40 && at < 0x100 && n < 32; n++) {
		const uint32_t head = rd(conf + at);

		if ((head & 0xff) == 0x10) {
			pcie = at;
			break;
		}
		at = (head >> 8) & 0xfc;
	}
	if (pcie != 0) {
		const uint32_t device = rd(conf + pcie + 8), link = rd(conf + pcie + 0x10);

		wr(conf + pcie + 8, device & ~3u);
		wr(conf + pcie + 0x10, link & ~3u);
		say("mdm: %s: endpoint ASPM off: device control %#x -> %#x, link control %#x -> %#x\n", when,
		    device, rd(conf + pcie + 8), link, rd(conf + pcie + 0x10));
	}
	{
		const uint32_t device = rd(dbi + 0x78), link = rd(dbi + 0x80);

		wr(dbi + 0x78, device & ~3u);
		wr(dbi + 0x80, link & ~3u);
		say("mdm: %s: root ASPM off: device control %#x -> %#x, link control %#x -> %#x\n", when,
		    device, rd(dbi + 0x78), link, rd(dbi + 0x80));
	}
}

/*
 * Both ends' PCIe error state (did the modem's reads come back whole?): the endpoint's PCI Express capability (found
 * through its list: device control/status -- the correctable, non-fatal, fatal and unsupported-request flags, MPS,
 * MRRS -- and the link status) and its AER (extended capability 1: uncorrectable/correctable status, the header log
 * of the first error); the root port's the same (DWC: capability at 0x70, AER at 0x100).
 */
static void
pcie_errors(const char *when)
{
	uint32_t at = rd(conf + 0x34) & 0xfc, pcie = 0, aer = 0, msi = 0;

	for (unsigned n = 0; at >= 0x40 && at < 0x100 && n < 32; n++) {
		uint32_t head = rd(conf + at);

		if ((head & 0xff) == 0x10) {
			pcie = at;
		} else if ((head & 0xff) == 0x05) {
			msi = at;
		}
		at = (head >> 8) & 0xfc;
	}
	for (unsigned n = 0, x = 0x100; x >= 0x100 && x < 0x1000 && n < 32; n++) {
		uint32_t head = rd(conf + x);

		if (head == 0 || head == UINT32_MAX) {
			break;
		}
		if ((head & 0xffff) == 1) {
			aer = x;
			break;
		}
		x = head >> 20;
	}
	if (pcie != 0) {
		uint32_t dev = rd(conf + pcie + 8), link = rd(conf + pcie + 0x10);

		say("mdm: %s: endpoint device control/status %#x (status: correctable %u, non-fatal %u, fatal %u, UR %u; MPS %u, "
		    "MRRS %u), link status Gen%u x%u\n", when, dev, dev >> 16 & 1, dev >> 17 & 1, dev >> 18 & 1, dev >> 19 & 1,
		    128u << (dev >> 5 & 7), 128u << (dev >> 12 & 7), link >> 16 & 0xf, link >> 20 & 0x3f);
	}
	if (msi != 0) {
		say("mdm: %s: endpoint MSI control %#x (%s)\n", when, rd(conf + msi) >> 16, rd(conf + msi) & (1u << 16) ? "on" : "off");
	}
	if (aer != 0) {
		say("mdm: %s: endpoint AER: uncorrectable %#x (mask %#x), correctable %#x, header log %#x %#x %#x %#x\n", when,
		    rd(conf + aer + 4), rd(conf + aer + 8), rd(conf + aer + 0x10), rd(conf + aer + 0x1c), rd(conf + aer + 0x20),
		    rd(conf + aer + 0x24), rd(conf + aer + 0x28));
	}
	{
		uint32_t dev = rd(dbi + 0x78);

		say("mdm: %s: root device control/status %#x (status: correctable %u, non-fatal %u, fatal %u, UR %u; MPS %u, "
		    "MRRS %u); root AER (if at 0x100: %#x): uncorrectable %#x, correctable %#x, root status %#x\n", when, dev,
		    dev >> 16 & 1, dev >> 17 & 1, dev >> 18 & 1, dev >> 19 & 1, 128u << (dev >> 5 & 7), 128u << (dev >> 12 & 7),
		    rd(dbi + 0x100), rd(dbi + 0x104), rd(dbi + 0x110), rd(dbi + 0x130));
	}
}

/* Called by the MHI host (alioth_mhi.c) when the device stops answering or reports SYS_ERR: the PCIe link
 * state tells an AP-side link loss (LTSSM down, endpoint gone) from a modem-side failure (link L0, endpoint
 * there). One line, plus a milestone so it survives the log's truncation. */
void
mdm_mhi_link_down(const char *what)
{
	const uint32_t id = rd(conf), command = rd(conf + 4), link = rd(dbi + 0x80), ltssm = rd(parf + 0x24);
	const int ap = gpio_in(GPIO_MDM2AP_STATUS), errfatal = gpio_in(GPIO_MDM2AP_ERRFATAL);

	/* The values go into the milestone itself: the say line is in the part of the log that is
	 * dropped, the replayed milestone is not. */
	mdm_milestone("MHI %s: id %#x cmd %#x link %#x ltssm %#x ap %d errorfatal %d", what, id, command, link, ltssm, ap, errfatal);
	pcie_errors("MHI link down");
	smmu_faults();
	say("mdm: MHI %s: endpoint id %#x command %#x; root link control/status %#x LTSSM %#x; MHISTATUS %#x; MDM2AP_STATUS %d ERRFATAL %d\n",
	    what, id, command, link, ltssm, rd(bar + 0x48), ap, errfatal);
}

/*
 * mdm_msi=1: the GIC's SETSPI page put at the window's last page (a device's page, MAIR entry 2), then the endpoint's
 * MSI capability given that address and the data MDM_MSI_SPI, with every vector it offers, and switched on -- the
 * OnePlus 8 Pro port's msi_enable() (see MDM_MSI_REGISTER). Before BHI: the PBL probably raises its completion
 * interrupt and fails the transfer when it cannot. Returns whether the capability was there and is on.
 */
static bool
msi_enable(void)
{
	uint32_t at = rd(conf + 0x34) & 0xfc;

	if (!msi_page) {
		uint64_t offset = MDM_MSI_IOVA - MDM_WINDOW;
		uint64_t *third = (uint64_t *)(tables + (2 + (offset >> 21)) * 4096);

		lck_mtx_lock(&mdm_dma_lock);
		if (window_next > offset) {
			lck_mtx_unlock(&mdm_dma_lock);
			say("mdm: 4: msi: the window's last page is already handed out: no MSI\n");
			return false;
		}
		third[offset >> 12 & 0x1ff] = (MDM_MSI_REGISTER & ~0xfffull) | MDM_PTE_DEVICE;
		__asm__ volatile ("dc civac, %0" : : "r" (&third[offset >> 12 & 0x1ff]));
		__asm__ volatile ("dsb sy" ::: "memory");
		smmu_forget();
		msi_page = true;
		lck_mtx_unlock(&mdm_dma_lock);
		say("mdm: 4: msi: THE MODEM'S SMMU CONTEXT GETS AN ENTRY for the GIC's SETSPI register (%#llx) at %#llx, as a "
		    "device's page\n", MDM_MSI_REGISTER, MDM_MSI_IOVA);
	}
	for (unsigned n = 0; at >= 0x40 && at < 0x100 && n < 32; n++) {
		uint32_t head = rd(conf + at);

		if ((head & 0xff) == 0x05) {
			uint32_t control = head >> 16;
			bool wide = (control & 0x80) != 0;
			uint64_t address = MDM_MSI_IOVA + (MDM_MSI_REGISTER & 0xfff);
			uint32_t on = (control & ~0x70u) | (control >> 1 & 7u) << 4 | 1u;   /* MME = MMC: all it offers; enable */

			wr(conf + at + 4, (uint32_t)address);
			if (wide) {
				wr(conf + at + 8, (uint32_t)(address >> 32));
				wr(conf + at + 12, mdm_msi_data());
			} else {
				wr(conf + at + 8, mdm_msi_data());
			}
			wr(conf + at, (head & 0xffffu) | on << 16);
			say("mdm: 4: msi: capability at %#x (control %#x -> %#x, %s, %u vector%s): address %#llx, data %u\n", at,
			    control, rd(conf + at) >> 16, wide ? "64-bit" : "32-bit", 1u << (control >> 1 & 7),
			    (control >> 1 & 7) ? "s" : "", address, mdm_msi_data());
			return (rd(conf + at) >> 16 & 1) != 0;
		}
		at = (head >> 8) & 0xfc;
	}
	say("mdm: 4: msi: the endpoint has no MSI capability\n");
	return false;
}

static const uint8_t *sbl;
static uint64_t sbl_size;

/* sahara.txt and the SBL read before the modem is reset (step 2): from the reset to BHI only the hardware's work */
static bool
images_ready(void)
{
	if (!config_load()) {
		return false;
	}
	if ((sbl = image_named(bhi_name, &sbl_size)) == NULL) {
		say("mdm: 4: no fw/sdx55m/%s\n", bhi_name);
		return false;
	}
	{
		/* (the file as the kernel has it, FNV-1a: sbl1.mbn of ~/hk/fw-modem is 548056 bytes, 0xa4dfb904) */
		uint32_t hash = 2166136261u;

		for (uint64_t i = 0; i < sbl_size; i++) {
			hash = (hash ^ sbl[i]) * 16777619u;
		}
		say("mdm: 4: %s: %llu bytes, FNV-1a %#x, first bytes %02x %02x %02x %02x\n", bhi_name, sbl_size, hash, sbl[0],
		    sbl[1], sbl[2], sbl[3]);
	}
	return true;
}

static bool
step_mhi(void)
{
	/* (IP_HW0's event rings: IPHW_TX_ER / IPHW_RX_ER below, set once mhi.offload_er is known) */
	struct alioth_mhi_known known[] = {
		{ 2, ALIOTH_MHI_TO_DEVICE, 1 }, { 3, ALIOTH_MHI_FROM_DEVICE, 1 }, { 25, ALIOTH_MHI_FROM_DEVICE, 1 },
		{ 10, ALIOTH_MHI_TO_DEVICE, 1 }, { 11, ALIOTH_MHI_FROM_DEVICE, 1 },
		{ 20, ALIOTH_MHI_TO_DEVICE, 2 }, { 21, ALIOTH_MHI_FROM_DEVICE, 2 },
		{ 18, ALIOTH_MHI_TO_DEVICE, 2 }, { 19, ALIOTH_MHI_FROM_DEVICE, 2 },   /* IP_CTRL: DTR/RTS */
		{ 100, ALIOTH_MHI_TO_DEVICE, 4 }, { 101, ALIOTH_MHI_FROM_DEVICE, 5 },
	};
	uint64_t size = sbl_size;
	uint32_t ee = ~0u;
	int error;

	say("mdm: 4: the SMMU, bus mastering, MHI: the SBL through BHI, READY, M0\n");
	if (sbl == NULL) {
		return false;
	}
	{
		uint32_t cached_dma = 0;

		dma_cached = PE_parse_boot_argn("mdm_dma_cached", &cached_dma, sizeof(cached_dma)) && cached_dma != 0;
		say("mdm: 4: the modem's memory: %s\n", dma_cached ? "CACHED, write-back cacheable and inner shareable to the SMMU "
		    "(mdm_dma_cached=1, Android's way for a dma-coherent device)" : "uncached, non-cacheable to the SMMU (the Wi-Fi's way)");
	}
	mdm_dma_begin();
	if (!smmu_up() || !dma_route()) {
		return false;
	}
	{
		uint32_t want_msi = 0;

		if (PE_parse_boot_argn("mdm_msi", &want_msi, sizeof(want_msi)) && want_msi != 0) {
			msi_on = msi_enable();
		} else {
			say("mdm: 4: msi: left off (mdm_msi=1 switches it on before BHI)\n");
		}
	}
	/* (in the structure's order: "say" is this file's macro for hakios_tl, so no designators) */
	mhi_io = (struct alioth_mhi_io){ NULL, bar_size, MDM_WINDOW, MDM_WINDOW + MDM_WINDOW_SIZE - 1, mhi_read, mhi_write,
		                         mdm_allocate, mhi_delay, mhi_say, mdm_sync };
	memset(&mhi, 0, sizeof(mhi));
	mhi.use_hw_events = mdm_cc;
	{
		/* (issue #7, Otávio Henrique's call audio) voice_sat=1: event ring 4 is the audio DSP's MHI satellite's and
		 * IP_HW0 moves to 5 and 6 (kona's layout); otherwise IP_HW0 stays on 4 and 5, as before */
		uint32_t want_sat = 0;

		mhi.offload_er = mdm_cc && PE_parse_boot_argn("voice_sat", &want_sat, sizeof(want_sat)) && want_sat != 0;
		for (unsigned i = 0; i < sizeof(known) / sizeof(known[0]); i++) {
			if (known[i].number == 100 || known[i].number == 101) {
				known[i].event_ring = (uint8_t)(known[i].number == 100 ? IPHW_TX_ER : IPHW_RX_ER);
			}
		}
	}
	error = alioth_mhi_probe(&mhi, &mhi_io);
	{
		/* boot-arg mdm_bhi_probe=1 (diagnosis): BHI given an address of the window with nothing mapped behind it --
		 * if the modem's reads go through our context, it records a fault there */
		uint32_t probe = 0;

		if (PE_parse_boot_argn("mdm_bhi_probe", &probe, sizeof(probe)) && probe != 0) {
			mhi.bhi_probe = MDM_WINDOW + MDM_WINDOW_SIZE - 0x100000;
		}
	}
	if (error == 0) {
		error = alioth_mhi_execution_environment(&mhi, &ee);
	}
	if (error == 0 && ee != ALIOTH_MHI_EE_PBL) {
		say("mdm: 4: the modem is in execution environment %u, not its boot ROM: no BHI\n", ee);
		error = EBUSY;
	}
	if (error == 0) {
		const uint8_t *image = sbl;
		uint32_t corrupt = 0, ats = 0;

		/*
		 * boot-arg mdm_bhi_corrupt=N (diagnosis: which of the PBL's checks gives 0xef0e0003?): the image given with
		 * 1 the ELF magic's first byte flipped, 2 one byte flipped inside the first loaded segment (file offset
		 * 0x10000), 3 one byte flipped in the signature at the end, 4 only its first 64 KB, 5 one byte flipped at
		 * the file offset mdm_bhi_corrupt_at= says. (2026-10-31: 2 answers 0xef0a0105 after 26 ms -- a segment's hash
		 * -- where the image as it is gets 0xef0e0003 after 38 ms: the signature passes, the segments' hashes are
		 * checked one by one, and something after segment 5 stops the true image; 5 finds where.)
		 */
		if (PE_parse_boot_argn("mdm_bhi_corrupt", &corrupt, sizeof(corrupt)) && corrupt >= 1 && corrupt <= 5) {
			vm_offset_t copy = 0;
			uint64_t corrupt_at = 0;

			(void)PE_parse_boot_argn("mdm_bhi_corrupt_at", &corrupt_at, sizeof(corrupt_at));
			if (kmem_alloc(kernel_map, &copy, round_page(size), KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
				uint8_t *c = (uint8_t *)copy;
				uint64_t at = corrupt == 1 ? 0 : corrupt == 2 ? 0x10000 : corrupt == 5 ? corrupt_at : size - 16;

				memcpy(c, sbl, (size_t)size);
				if (corrupt == 4) {
					size = 0x10000;
				} else if (at < size) {
					c[at] ^= 0xff;
				}
				image = c;
				say("mdm: 4: THE IMAGE GIVEN IS MADE WRONG ON PURPOSE (mdm_bhi_corrupt=%u: %s, file offset %#llx)\n", corrupt,
				    corrupt == 1 ? "the ELF magic" : corrupt == 2 ? "a byte of the first segment" :
				    corrupt == 3 ? "a byte of the signature" : corrupt == 5 ? "a byte where mdm_bhi_corrupt_at says" :
				    "only its first 64 KB", corrupt == 4 ? 0x10000ull : at);
			}
		}
		pcie_aspm_off("4: before BHI");
		pcie_errors("4: before BHI");
		say("mdm: 4: BHI %llu ms after the reset (Android: some 300)\n", since_reset_ms());
		error = alioth_mhi_bhi(&mhi, image, (size_t)size, 2000);
		pcie_errors("4: after BHI");
		if (PE_parse_boot_argn("mdm_ats", &ats, sizeof(ats)) && ats != 0) {
			smmu_translation_check();
		}
	}
	if (error == 0) {
		error = alioth_mhi_ready(&mhi, known, sizeof(known) / sizeof(known[0]) - (mdm_cc ? 0 : 2), 5000);
	}
	say("mdm: 4: %s (%d): execution environment %u, MHI state %u; MDM2AP_STATUS %d, MDM2AP_ERRFATAL %d\n",
	    error ? "MHI STOPPED" : "THE SBL RUNS, MHI IN M0", error, mhi.ee, mhi.state, gpio_in(GPIO_MDM2AP_STATUS),
	    gpio_in(GPIO_MDM2AP_ERRFATAL));
	if (error == 0) {
		umi_bb_bootstage(1);            /* SBL: ABM's stage between PBL (0) and AMSS (2) */
		mdm_milestone("MHI ready, EE %u", mhi.ee);
	}
	if (error != 0) {
		/* the link and both ends' PCI status (bits 28/29: a target/master abort received, 27 signalled, 30 SERR):
		 * did a request of the modem's, or of ours, fail on the way? */
		say("mdm: 4: link status %#x, LTSSM %#x; endpoint command/status %#x, root command/status %#x\n", rd(dbi + 0x80),
		    rd(parf + 0x24), rd(conf + 4), rd(dbi + 4));
	}
	smmu_faults();
	return error == 0;
}

static bool
step_sahara(void)
{
	int error;

	say("mdm: 5: Sahara: the SBL's images, up to mission mode\n");
	error = alioth_mhi_sahara(&mhi, mdm_image, NULL, 5000);
	say("mdm: 5: %s (%d): execution environment %u; MDM2AP_STATUS %d, MDM2AP_ERRFATAL %d; %u events, %u link requests\n",
	    error ? "SAHARA STOPPED" : "THE MODEM IS IN MISSION MODE", error, mhi.ee, gpio_in(GPIO_MDM2AP_STATUS),
	    gpio_in(GPIO_MDM2AP_ERRFATAL), mhi.events, mhi.bandwidth_requests);
	mdm_milestone(error ? "sahara stopped (%d)" : "mission mode", error);
	smmu_faults();
	return error == 0;
}

/* ---- step 6: QRTR on the IPCR channels (20 to the modem, 21 from it, event ring 2): the modem's services ---- */

#define IPCR_TO_DEVICE          20
#define IPCR_FROM_DEVICE        21
#define IPCR_EVENT_RING         2
#define IPCR_ELEMENTS           32
#define IPCR_SLOT               0x2000
#define IPCR_QUEUE              32
#define IPCR_PACKET_MAX         0x4000
#define QRTR_OUR_NODE           1               /* the application processor's, as Linux numbers it */
#define IPCR_LISTEN_MS          60000           /* (11-13: the first 15 services came at once, then 30 s of nothing) */
#define MDM_IDLE_AFTER_MS       60000           /* (mdm_idle: the services, tftp and the GNSS session's start first) */
#define MDM_IDLE_QUIET_MS       20              /* (a request's answer, a burst's rest: within a few ms) */
#define MDM_SERVERS             128
#define SERVREG_SERVICE         64u
#define SERVREG_INSTANCE        257u
#define SERVREG_PORT            0x3002u
#define CC_QMI_PORT             0x1001u
#define CC_WDA_PORT             0x1004u
#define CC_DSD_ARM_PORT         0x1007u
#define CC_DSD_CFG_PORT         0x100eu
#define CC_DSD_STA_PORT         0x100fu

static struct {
	unsigned head, tail;
	uint32_t partial, dropped;
	bool skipping;
	uint32_t length[IPCR_QUEUE];
	uint8_t packet[IPCR_QUEUE][IPCR_PACKET_MAX];
} ipcr;
static struct qrtr_server servers[MDM_SERVERS];
static unsigned server_count;

/* (from the poll: only queued, answered by step_qrtr()'s loop; alioth_sahara's way) */
static void
ipcr_received(__unused void *context, __unused unsigned channel, const uint8_t *bytes, uint32_t length, bool end)
{
	unsigned slot = ipcr.tail % IPCR_QUEUE;

	if (ipcr.partial == 0 && !ipcr.skipping && ipcr.tail - ipcr.head == IPCR_QUEUE) {
		ipcr.skipping = true;
	}
	if (!ipcr.skipping) {
		if (ipcr.partial + length <= IPCR_PACKET_MAX) {
			memcpy(ipcr.packet[slot] + ipcr.partial, bytes, length);
		}
		ipcr.partial += length;
	}
	if (!end) {
		return;
	}
	if (ipcr.skipping) {
		ipcr.dropped++;
		ipcr.skipping = false;
		return;
	}
	ipcr.length[slot] = ipcr.partial <= IPCR_PACKET_MAX ? ipcr.partial : 0;
	ipcr.partial = 0;
	ipcr.tail++;
}

static int
ipcr_send(const uint8_t *packet, size_t length)
{
	return length == 0 ? EMSGSIZE : alioth_mhi_send(&mhi, IPCR_TO_DEVICE, packet, (uint32_t)length, true, 2000);
}

/*
 * ---- (3d, call sound) voice_qrtr_fwd=1: the audio DSP's QRTR (hakios.adsp.c) <-> this link's, across the AP ----
 * See hakios.adsp.c ("voice_qrtr_fwd"). Here: the DSP's datagrams for the modem's nodes are queued (from the DSP
 * link's thread) and sent by this, the modem's service thread, alone; the modem's datagrams for the DSP's node are
 * handed to the DSP's queue; NEW/DEL_SERVER of either side go to the other from the server's own node, and on a
 * sync request (the modem's HELLO, the DSP coming up, every call's start) each side's whole list is announced again.
 */
#define MDM_FWD_QUEUE   64
#define MDM_FWD_BYTES   2048
static struct {
	uint32_t type, src_node, src_port, confirm, dst_node, dst_port, size;
	uint8_t payload[MDM_FWD_BYTES];
} fwd_to_mdm[MDM_FWD_QUEUE];
static volatile uint32_t fwd_to_mdm_in, fwd_to_mdm_out, fwd_sync_wanted;
static uint32_t fwd_to_mdm_sent, fwd_to_mdm_dropped, fwd_from_mdm, fwd_from_mdm_dropped, fwd_syncs;
static bool fwd_synced_once;
static LCK_GRP_DECLARE(mdm_fwd_group, "alioth-mdm-fwd");
static LCK_MTX_DECLARE(mdm_fwd_lock, &mdm_fwd_group);
static struct { uint32_t node, service, instance; } mdm_lookups[16];
static unsigned mdm_lookup_count;

bool
hakios_qrtr_fwd_on(void)
{
	static int on = -1;
	uint32_t value = 0;

	if (on < 0) {
		on = PE_parse_boot_argn("voice_qrtr_fwd", &value, sizeof(value)) && value != 0;
	}
	return on > 0;
}

bool
hakios_servreg_fwd_on(void)
{
	static int on = -1;
	uint32_t value = 0;

	if (on < 0) {
		on = PE_parse_boot_argn("voice_servreg_fwd", &value, sizeof(value)) && value != 0;
	}
	return on > 0;
}

/* full9: is node:port a known servreg (64) server on the modem side? */
bool
hakios_mdm_is_servreg(uint32_t node, uint32_t port)
{
	for (unsigned i = 0; i < server_count; i++) {
		if (servers[i].service == 64u && servers[i].node == node && servers[i].port == port) {
			return true;
		}
	}
	return false;
}

uint32_t
hakios_mdm_fwd_node(void)
{
	return mdm_hello_heard ? mdm_modem_node : 0;
}

unsigned
hakios_mdm_fwd_servers(uint32_t (*out)[4], unsigned room)
{
	unsigned n = 0;

	for (unsigned i = 0; i < server_count && n < room; i++) {
		out[n][0] = servers[i].service;
		out[n][1] = servers[i].version | servers[i].instance << 8;
		out[n][2] = servers[i].node;
		out[n][3] = servers[i].port;
		n++;
	}
	return n;
}

void
hakios_mdm_fwd_sync_request(void)
{
	__atomic_store_n(&fwd_sync_wanted, 1u, __ATOMIC_RELEASE);
	umi_modem_wake();
}

int
hakios_mdm_fwd_queue(uint32_t type, uint32_t src_node, uint32_t src_port, uint32_t confirm, uint32_t dst_node,
    uint32_t dst_port, const void *payload, uint32_t size)
{
	int error = 0;

	if (size > MDM_FWD_BYTES || !mdm_hello_heard) {
		fwd_to_mdm_dropped++;
		return size > MDM_FWD_BYTES ? EMSGSIZE : ENOTCONN;
	}
	lck_mtx_lock(&mdm_fwd_lock);
	if (fwd_to_mdm_in - fwd_to_mdm_out >= MDM_FWD_QUEUE) {
		fwd_to_mdm_dropped++;
		error = ENOBUFS;
	} else {
		unsigned slot = fwd_to_mdm_in % MDM_FWD_QUEUE;

		fwd_to_mdm[slot].type = type;
		fwd_to_mdm[slot].src_node = src_node;
		fwd_to_mdm[slot].src_port = src_port;
		fwd_to_mdm[slot].confirm = confirm;
		fwd_to_mdm[slot].dst_node = dst_node;
		fwd_to_mdm[slot].dst_port = dst_port;
		fwd_to_mdm[slot].size = size;
		memcpy(fwd_to_mdm[slot].payload, payload, size);
		fwd_to_mdm_in++;
	}
	lck_mtx_unlock(&mdm_fwd_lock);
	if (error == 0) {
		umi_modem_wake();
	}
	return error;
}

/* (the modem's thread) a NEW_SERVER of each of the DSP's services to the modem, from the DSP's node */
static void
fwd_announce_dsp_services(uint32_t dst_node, uint32_t dst_port, uint32_t service)
{
	static uint8_t out[QRTR_V1_HEADER + QRTR_CONTROL_SIZE];
	uint32_t list[64][4];
	unsigned n = hakios_adsp_fwd_servers(list, 64);

	for (unsigned i = 0; i < n; i++) {
		if (service == 0 || service == ~0u || list[i][0] == service) {
			const uint32_t msg[5] = { QRTR_TYPE_NEW_SERVER, list[i][0], list[i][1], list[i][2], list[i][3] };

			(void)ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_NEW_SERVER, list[i][2], QRTR_PORT_CTRL, dst_node,
			    dst_port, msg, sizeof(msg), false));
		}
	}
}

/* (the modem's thread) the queue to the modem; and a sync: each side's services told to the other */
static bool
fwd_drain_to_modem(void)
{
	static uint8_t out[QRTR_V1_HEADER + MDM_FWD_BYTES];
	bool did = false;

	if ((!hakios_qrtr_fwd_on() && !hakios_servreg_fwd_on()) || !mdm_hello_heard) {
		return false;
	}
	if ((__atomic_load_n(&fwd_sync_wanted, __ATOMIC_ACQUIRE) || !fwd_synced_once) && hakios_adsp_fwd_node() != 0) {
		fwd_synced_once = true;
		uint32_t list[48][4];
		unsigned n;

		__atomic_store_n(&fwd_sync_wanted, 0u, __ATOMIC_RELEASE);
		uint32_t only = hakios_qrtr_fwd_on() ? ~0u : 64u; /* full9: servreg only */

		fwd_announce_dsp_services(2u, QRTR_PORT_CTRL, only);
		fwd_announce_dsp_services(3u, QRTR_PORT_CTRL, only);
		if (mdm_modem_node != 2u && mdm_modem_node != 3u) {
			fwd_announce_dsp_services(mdm_modem_node, QRTR_PORT_CTRL, only);
		}
		n = hakios_mdm_fwd_servers(list, 48);
		for (unsigned i = 0; i < n; i++) {
			if (only != ~0u && list[i][0] != only) {
				continue;
			}
			const uint32_t msg[5] = { QRTR_TYPE_NEW_SERVER, list[i][0], list[i][1], list[i][2], list[i][3] };

			(void)hakios_adsp_fwd_queue(QRTR_TYPE_NEW_SERVER, list[i][2], QRTR_PORT_CTRL, 0, hakios_adsp_fwd_node(),
			    QRTR_PORT_CTRL, msg, sizeof(msg));
		}
		if (fwd_syncs++ < 8) {
			say("voice-audio: qrtr-fwd sync: %u DSP services to the modem (node %u), %u modem services to the DSP (node %u)\n",
			    hakios_adsp_fwd_servers(list, 48), mdm_modem_node, n, hakios_adsp_fwd_node());
		}
		did = true;
	}
	while (fwd_to_mdm_out != fwd_to_mdm_in) {
		unsigned slot = fwd_to_mdm_out % MDM_FWD_QUEUE;
		size_t length = qrtr_make(out, sizeof(out), fwd_to_mdm[slot].type, fwd_to_mdm[slot].src_node,
		    fwd_to_mdm[slot].src_port, fwd_to_mdm[slot].dst_node, fwd_to_mdm[slot].dst_port, fwd_to_mdm[slot].payload,
		    fwd_to_mdm[slot].size, fwd_to_mdm[slot].confirm != 0);

		if (ipcr_send(out, length) == 0) {
			fwd_to_mdm_sent++;
		} else {
			fwd_to_mdm_dropped++;
		}
		lck_mtx_lock(&mdm_fwd_lock);
		fwd_to_mdm_out++;
		lck_mtx_unlock(&mdm_fwd_lock);
		did = true;
	}
	return did;
}

void
hakios_mdm_qrtr_report(void)
{
	char line[300];
	size_t at = 0;

	for (unsigned i = 0; i < mdm_lookup_count && i < 16; i++) {
		at += (size_t)snprintf(line + at, sizeof(line) - at, " %u:%u:%#x", mdm_lookups[i].node, mdm_lookups[i].service,
		    mdm_lookups[i].instance);
	}
	line[at] = 0;
	say("voice-audio: diag mdm-qrtr node=%u services=%u lookups=%u (node:service:instance):%s\n",
	    hakios_mdm_fwd_node(), server_count, mdm_lookup_count, at ? line : " none");
	say("voice-audio: diag mdm-qrtr fwd=%s to-modem sent=%u dropped=%u from-modem=%u dropped=%u syncs=%u\n",
	    hakios_qrtr_fwd_on() ? "on" : hakios_servreg_fwd_on() ? "servreg" : "off", fwd_to_mdm_sent, fwd_to_mdm_dropped, fwd_from_mdm, fwd_from_mdm_dropped,
	    fwd_syncs);
}

/*
 * ---- the AP's TFTP server over QRTR (service 4096, port 0x4002), as Android's tftp_server ----
 * (2026-11-14) In mission mode the SDX55 announced 15 services and then waited, silent, for 30 s: no DMS, NAS or LOC.
 * The OnePlus 8 Pro port (the OnePlus 8 Pro port docs/research/modem-sdx55.md, "TFTP service") found its MPSS and
 * application processor looking up [service 4096, instance 3] -- the AP's TFTP server, where they read their carrier
 * configs and keep their EFS -- "could not resolve remote host". So the server is announced to nodes 2 and 3 with
 * the instance words they tried (0..5 raw and 1|i<<8). FIRST STEP, nothing of the phone's storage is involved:
 * every read is logged and answered "File not found" (the modem partition's files are not in the system image yet
 * -- this says which ones it wants), every write is taken and thrown away (an EFS sync: never written anywhere).
 */
#define TFTP_SERVICE            4096u
#define TFTP_PORT               0x4002u
#define TFTP_BLOCK_MAX          7680u           /* (what the SDX55 asks: blksize=7680; one 8 KB IPCR element with QRTR's header) */

static unsigned tftp_reads, tftp_writes, tftp_blocks, tftp_said;
static uint64_t tftp_written;

static int
tftp_reply(uint32_t node, uint32_t port, const uint8_t *payload, uint32_t size)
{
	uint8_t out[QRTR_V1_HEADER + 160];

	return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_DATA, QRTR_OUR_NODE, TFTP_PORT, node, port, payload, size,
	    false));
}

static int
tftp_error(uint32_t node, uint32_t port, uint16_t code, const char *text)
{
	uint8_t p[64];
	size_t n = strlen(text);

	if (n > sizeof(p) - 5) {
		n = sizeof(p) - 5;
	}
	p[0] = 0, p[1] = 5, p[2] = (uint8_t)(code >> 8), p[3] = (uint8_t)code;
	memcpy(p + 4, text, n);
	p[4 + n] = 0;
	return tftp_reply(node, port, p, (uint32_t)(5 + n));
}

#define BB_HOST_SVCS_MAX 4
static struct {
	bool used;
	uint32_t service, version_instance, port;
} bb_host_svcs[BB_HOST_SVCS_MAX];

static int
host_announce_one(uint32_t dst_node, uint32_t dst_port, uint32_t service, uint32_t version_instance, uint32_t port)
{
	uint8_t out[QRTR_V1_HEADER + QRTR_CONTROL_SIZE];
	const uint32_t msg[5] = { QRTR_TYPE_NEW_SERVER, service, version_instance, QRTR_OUR_NODE, port };

	return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_NEW_SERVER, QRTR_OUR_NODE, QRTR_PORT_CTRL, dst_node,
	    dst_port, msg, sizeof(msg), false));
}

static int
host_announce_to(uint32_t dst_node, uint32_t dst_port, uint32_t filter_svc)
{
	int error = 0;

	if (filter_svc == ~0u || filter_svc == TFTP_SERVICE) {
		for (uint32_t i = 0; i <= 5 && error == 0; i++) {
			error = host_announce_one(dst_node, dst_port, TFTP_SERVICE, i, TFTP_PORT);
			if (error == 0 && i != 0) {
				error = host_announce_one(dst_node, dst_port, TFTP_SERVICE, 1u | (i << 8), TFTP_PORT);
			}
		}
	}
	if (error == 0 && mdm_cc && (filter_svc == ~0u || filter_svc == SERVREG_SERVICE)) {
		error = host_announce_one(dst_node, dst_port, SERVREG_SERVICE, SERVREG_INSTANCE, SERVREG_PORT);
	}
	if (error == 0 && mdm_cc) {
		for (unsigned k = 0; k < BB_HOST_SVCS_MAX && error == 0; k++) {
			if (bb_host_svcs[k].used && (filter_svc == ~0u || filter_svc == bb_host_svcs[k].service)) {
				error = host_announce_one(dst_node, dst_port, bb_host_svcs[k].service,
				    bb_host_svcs[k].version_instance, bb_host_svcs[k].port);
			}
		}
	}
	return error;
}

static int
tftp_announce(void)
{
	uint32_t nodes[3] = { 2, 3, mdm_modem_node };
	unsigned count = (mdm_modem_node != 2 && mdm_modem_node != 3) ? 3 : 2;
	int error = 0;

	for (unsigned n = 0; n < count && error == 0; n++) {
		error = host_announce_to(nodes[n], QRTR_PORT_CTRL, ~0u);
	}
	say("mdm: 6: host services announced to nodes 2/3 (tftp %u@%#x%s) (%d)\n", TFTP_SERVICE, TFTP_PORT,
	    mdm_cc ? ", servreg 64@0x3002" : "", error);
	return error;
}

/* The ADSP and modem links serve the same QMI service locator. */
#include "alioth_servreg.inc"

static int
servreg_packet(const struct qrtr_packet *p)
{
	uint8_t answer[1200], out[QRTR_V1_HEADER + sizeof(answer)];
	uint32_t found = 0, at;
	char wanted[64] = "";

	at = hakios_servreg_build_reply(p->payload, p->size, answer, sizeof(answer), wanted, sizeof(wanted), &found);
	if (at == 0) {
		if (p->size >= 7) {
			uint32_t msg_id = (uint32_t)p->payload[3] | ((uint32_t)p->payload[4] << 8);

			say("mdm: cc: servreg: message %#x (%u bytes); ignored\n", msg_id, p->size);
		}
		return 0;
	}
	say("mdm: cc: servreg: \"%s\" -> %u domains\n", wanted, found);
	return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_DATA, QRTR_OUR_NODE, SERVREG_PORT, p->src_node,
	    p->src_port, answer, at, false));
}

/*
 * (2026-11-14) /readwrite/ kept in memory: the modem WRITES /readwrite/mcfg.tmp and server_check.txt and READS them
 * back (the first rounds threw writes away, so its reads found nothing -- a candidate for its "not ready"). As
 * Android's tftp_server keeps them (/data/vendor/rfs), here in RAM only: TFTP_STORE in all, TFTP_FILE_MAX a file,
 * gone at the run's end, never written anywhere, their contents never said. Writes elsewhere are taken and thrown
 * away as before. A read is served as RFC 1350 with blksize/tsize/timeoutms/wsize (1)/seek/rsize.
 *
 * (2026-11-14, later) /readonly/firmware/image/... served from the system image: the modem then asked
 * modem_pr/mcfg/configs/mcfg_hw/mbn_hw.dig, mcfg_sw/mbn_sw.dig and (14 times) modem_pr/so/563_0_0.mbn and stayed "not
 * ready". The firmware partition's image/modem_pr -- the hardware and carrier configurations, public files of Xiaomi's
 * ROM (work/wsl/miui-pick.py takes NON-HLOS.bin out of it), nothing of this phone's -- is in /fw/mdm (userland/build.sh,
 * MODEM=1 with ../fw-modem/ro, staged by work/wsl/stage-modem-ro.py), stored plain: a file is used where it lies in the
 * RAM disk (hakios.image.c), no copy. A path after the prefix of at most TFTP_RO_DIRECT characters is fw/mdm/PATH; a
 * longer one (hakios.image.c's paths are 96) is fw/mdm/h/XXXXXXXX, the FNV-1a (32 bits) of PATH -- the staging script
 * uses the same rule and refuses two paths of one hash.
 */
#define TFTP_FILES              16
#define TFTP_STORE              (TFTP_FILES * TFTP_FILE_MAX)
#define TFTP_FILE_MAX           (128u * 1024)
#define TFTP_SESSIONS           8
#define TFTP_RO_DIRECT          80

static struct { bool used; char name[96]; uint32_t at, length; } tftp_files[TFTP_FILES];
static uint8_t tftp_store[TFTP_STORE];
static uint32_t tftp_store_used;
static struct {
	bool used, writing, done_last, is_dig;
	uint32_t node, port, blksize, size, base, block, at_ms;
	int file;                       /* a /readwrite/ file's (tftp_files), -1 for one of the image's */
	const uint8_t *data;            /* a read's file, whole: tftp_store's or the RAM disk's */
} tftp_sessions[TFTP_SESSIONS];
static unsigned tftp_served, tftp_kept, tftp_from_image, tftp_missing;
static uint64_t tftp_image_bytes;

/* the part of a /readonly/ path below the firmware partition's image/, or NULL */
static const char *
tftp_readonly(const char *path)
{
	static const char *const prefixes[] = { "/readonly/firmware/image/", "/readonly/vendor/firmware_mnt/image/" };

	for (unsigned i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
		size_t n = strlen(prefixes[i]);

		if (strncmp(path, prefixes[i], n) == 0 && path[n] != 0 && strnstr(path + n, "..", strlen(path + n)) == NULL) {
			return path + n;
		}
	}
	return NULL;
}

/*
 * that file of the system image's /fw/mdm (the rule above), where it lies; in lower case, as the staging script keeps
 * them -- Android's partition is vfat, where a name's case does not matter
 */
static const uint8_t *
tftp_image(const char *rel, uint32_t *size)
{
	char name[96], lower[192];
	uint64_t length = 0;
	const uint8_t *data;
	size_t n = strlcpy(lower, rel, sizeof(lower));

	if (n >= sizeof(lower)) {
		return NULL;
	}
	for (size_t i = 0; i < n; i++) {
		lower[i] = lower[i] >= 'A' && lower[i] <= 'Z' ? (char)(lower[i] + 32) : lower[i];
	}
	if (n <= TFTP_RO_DIRECT) {
		snprintf(name, sizeof(name), "mdm/%s", lower);
	} else {
		uint32_t h = 2166136261u;

		for (size_t i = 0; i < n; i++) {
			h = (h ^ (uint8_t)lower[i]) * 16777619u;
		}
		snprintf(name, sizeof(name), "mdm/h/%08x", h);
	}
	data = mdm_fw_file(name, &length, NULL);
	if (data == NULL || length > UINT32_MAX) {
		return NULL;
	}
	*size = (uint32_t)length;
	return data;
}

static int
tftp_file(const char *name, bool make)
{
	int free_slot = -1;

	for (int i = 0; i < TFTP_FILES; i++) {
		if (tftp_files[i].used && strcmp(tftp_files[i].name, name) == 0) {
			return i;
		}
		if (!tftp_files[i].used && free_slot < 0) {
			free_slot = i;
		}
	}
	if (!make || free_slot < 0 || tftp_store_used + TFTP_FILE_MAX > TFTP_STORE) {
		return -1;
	}
	tftp_files[free_slot].used = true;
	strlcpy(tftp_files[free_slot].name, name, sizeof(tftp_files[free_slot].name));
	tftp_files[free_slot].at = tftp_store_used;
	tftp_files[free_slot].length = 0;
	tftp_store_used += TFTP_FILE_MAX;
	return free_slot;
}

static int
tftp_session(uint32_t node, uint32_t port, bool make)
{
	int free_slot = -1;

	for (int i = 0; i < TFTP_SESSIONS; i++) {
		if (tftp_sessions[i].used && tftp_sessions[i].node == node && tftp_sessions[i].port == port) {
			return i;
		}
		if (!tftp_sessions[i].used && free_slot < 0) {
			free_slot = i;
		}
	}
	if (!make) {
		return -1;
	}
	free_slot = free_slot < 0 ? 0 : free_slot;     /* (the oldest overwritten) */
	memset(&tftp_sessions[free_slot], 0, sizeof(tftp_sessions[free_slot]));
	tftp_sessions[free_slot].used = true;
	tftp_sessions[free_slot].node = node;
	tftp_sessions[free_slot].port = port;
	tftp_sessions[free_slot].file = -1;
	return free_slot;
}

/* block `block` of a read session: DATA with the bytes from base + (block - 1) * blksize */
static int
tftp_data(int s)
{
	static uint8_t pkt[4 + TFTP_BLOCK_MAX], out[QRTR_V1_HEADER + 4 + TFTP_BLOCK_MAX + 8];
	uint32_t offset = (tftp_sessions[s].block - 1) * tftp_sessions[s].blksize, n = 0;
	const uint8_t *data = tftp_sessions[s].data + tftp_sessions[s].base;

	if (offset < tftp_sessions[s].size) {
		n = tftp_sessions[s].size - offset;
		n = n > tftp_sessions[s].blksize ? tftp_sessions[s].blksize : n;
		memcpy(pkt + 4, data + offset, n);
	}
	pkt[0] = 0, pkt[1] = 3, pkt[2] = (uint8_t)(tftp_sessions[s].block >> 8), pkt[3] = (uint8_t)tftp_sessions[s].block;
	tftp_sessions[s].done_last = n < tftp_sessions[s].blksize;
	return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_DATA, QRTR_OUR_NODE, TFTP_PORT, tftp_sessions[s].node,
	    tftp_sessions[s].port, pkt, 4 + n, false));
}

static int
tftp_packet(const struct qrtr_packet *p)
{
	const uint8_t *d = p->payload;
	uint32_t opcode = p->size >= 2 ? (uint32_t)(d[0] << 8 | d[1]) : 0;

	if (opcode == 1 || opcode == 2) {
		/* a request: file name, mode, then option/value pairs, each ended by a zero */
		const char *name = (const char *)d + 2, *end = (const char *)d + p->size, *at;
		char opts[120] = "", path[192];
		uint32_t blksize = 512, timeoutms = 0, seek = 0, rsize = UINT32_MAX, tsize_value = 0;
		bool oack = false, wsize = false, tsize = false, timeout = false, has_rsize = false, has_seek = false;
		int s, f;

		at = name + strnlen(name, (size_t)(end - name)) + 1;
		at += at < end ? strnlen(at, (size_t)(end - at)) + 1 : 0;
		while (at < end) {
			const char *value = at + strnlen(at, (size_t)(end - at)) + 1;

			if (value >= end) {
				break;
			}
			if (strncmp(at, "blksize", 8) == 0) {
				blksize = (uint32_t)strtoul(value, NULL, 10);
				blksize = blksize < 8 ? 8 : blksize > TFTP_BLOCK_MAX ? TFTP_BLOCK_MAX : blksize;
				oack = true;
			} else if (strncmp(at, "wsize", 6) == 0) {
				wsize = oack = true;
			} else if (strncmp(at, "tsize", 6) == 0) {
				tsize = oack = true;
				tsize_value = (uint32_t)strtoul(value, NULL, 10);
			} else if (strncmp(at, "timeoutms", 10) == 0) {
				timeoutms = (uint32_t)strtoul(value, NULL, 10);
				timeout = oack = true;
			} else if (strncmp(at, "seek", 5) == 0) {
				seek = (uint32_t)strtoul(value, NULL, 10);
				has_seek = oack = true;
			} else if (strncmp(at, "rsize", 6) == 0) {
				rsize = (uint32_t)strtoul(value, NULL, 10);
				has_rsize = oack = true;
			}
			strlcat(opts, at, sizeof(opts));
			strlcat(opts, "=", sizeof(opts));
			strlcat(opts, value, sizeof(opts));
			strlcat(opts, " ", sizeof(opts));
			at = value + strnlen(value, (size_t)(end - value)) + 1;
		}
		strlcpy(path, name, sizeof(path) < (size_t)(end - name) + 1 ? sizeof(path) : (size_t)(end - name) + 1);
		if (tftp_said++ < 120) {
			say("mdm: 6: tftp: %s \"%s\" from %u:%u, options %s\n", opcode == 1 ? "READ" : "WRITE", path, p->src_node,
			    p->src_port, opts[0] ? opts : "none");
		}
		f = strncmp(path, "/readwrite/", 11) == 0 && strlen(path) < sizeof(tftp_files[0].name) ?
		    tftp_file(path, opcode == 2) : -1;
		if (opcode == 1) {
			/* (a name longer than path[] is not looked up cut short) */
			const char *rel = f < 0 && strnlen(name, (size_t)(end - name)) < sizeof(path) ? tftp_readonly(path) : NULL;
			const uint8_t *data = NULL;
			uint32_t length = 0;

			tftp_reads++;
			if (f >= 0) {
				data = tftp_store + tftp_files[f].at;
				length = tftp_files[f].length;
			} else if (rel != NULL) {
				data = tftp_image(rel, &length);
				if (data == NULL && tftp_missing++ < 40) {
					say("mdm: 6: tftp: \"%s\": NOT IN the system image's /fw/mdm\n", path);
				}
			}
			if (data == NULL) {
				return tftp_error(p->src_node, p->src_port, 1, "File not found");
			}
			s = tftp_session(p->src_node, p->src_port, true);
			tftp_sessions[s].writing = false;
			tftp_sessions[s].file = f;
			tftp_sessions[s].data = data;
			tftp_sessions[s].blksize = blksize;
			seek = seek < length ? seek : length;
			tftp_sessions[s].base = seek;
			tftp_sessions[s].size = length - seek < rsize ? length - seek : rsize;
			tftp_sessions[s].block = 1;
			{
				size_t plen = strlen(path);

				tftp_sessions[s].is_dig = plen >= 10 && strcmp(path + plen - 10, "mbn_sw.dig") == 0;
			}
			tftp_served++;
			if (f < 0) {
				tftp_from_image++;
				tftp_image_bytes += tftp_sessions[s].size;
			}
			say("mdm: 6: tftp: \"%s\": %u bytes (of %u) served from %s (blksize %u)\n", path, tftp_sessions[s].size, length,
			    f >= 0 ? "memory" : "the image", blksize);
			if (!oack) {
				return tftp_data(s);
			}
			tftp_sessions[s].block = 0;             /* (the client's ACK 0 to the OACK asks for block 1) */
		} else {
			tftp_writes++;
			s = tftp_session(p->src_node, p->src_port, true);
			tftp_sessions[s].writing = true;
			tftp_sessions[s].file = f;
			tftp_sessions[s].blksize = blksize;
			if (f >= 0) {
				tftp_files[f].length = 0;       /* (a write replaces the file) */
			}
		}
		{
			/* the options taken (blksize at most ours; wsize must be answered, 1, or the client waits for ten blocks) */
			uint8_t o[128];
			int n = 2;

			if (!oack) {
				const uint8_t ack[4] = { 0, 4, 0, 0 };

				return tftp_reply(p->src_node, p->src_port, ack, 4);
			}
			o[0] = 0, o[1] = 6;
			n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "blksize%c%u%c", 0, blksize, 0);
			if (tsize) {
				/* (a read: the size served; a write: the client's own, echoed -- RFC 2349) */
				n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "tsize%c%u%c", 0,
				    opcode == 1 ? tftp_sessions[s].size : tsize_value, 0);
			}
			if (timeout) {
				n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "timeoutms%c%u%c", 0, timeoutms, 0);
			}
			if (wsize) {
				n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "wsize%c1%c", 0, 0);
			}
			if (has_rsize && opcode == 1 && rsize != UINT32_MAX) {
				n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "rsize%c%u%c", 0, rsize, 0);
			}
			if (has_seek && opcode == 1 && seek != 0) {
				n += snprintf((char *)o + n, sizeof(o) - (size_t)n, "seek%c%u%c", 0, seek, 0);
			}
			return tftp_reply(p->src_node, p->src_port, o, (uint32_t)n);
		}
	}
	if (opcode == 3 && p->size >= 4) {
		/* a block of a write: kept when the file is /readwrite/'s, thrown away otherwise; acknowledged either way */
		const uint8_t ack[4] = { 0, 4, d[2], d[3] };
		int s = tftp_session(p->src_node, p->src_port, false);
		uint32_t block = (uint32_t)(d[2] << 8 | d[3]), n = p->size - 4;

		tftp_blocks++;
		tftp_written += n;
		if (s >= 0 && tftp_sessions[s].writing && tftp_sessions[s].file >= 0 && block >= 1) {
			int f = tftp_sessions[s].file;
			uint32_t offset = (block - 1) * tftp_sessions[s].blksize;

			if (offset + n <= TFTP_FILE_MAX) {
				memcpy(tftp_store + tftp_files[f].at + offset, d + 4, n);
				tftp_files[f].length = offset + n > tftp_files[f].length ? offset + n : tftp_files[f].length;
				tftp_kept += n;
			}
		}
		if (s >= 0 && n < tftp_sessions[s].blksize) {
			if (tftp_sessions[s].file >= 0) {
				say("mdm: 6: tftp: \"%s\" written: %u bytes kept in memory\n", tftp_files[tftp_sessions[s].file].name,
				    tftp_files[tftp_sessions[s].file].length);
			}
			tftp_sessions[s].used = false;
		}
		return tftp_reply(p->src_node, p->src_port, ack, 4);
	}
	if (opcode == 4 && p->size >= 4) {
		/* an ACK of a read: the next block, or the end */
		int s = tftp_session(p->src_node, p->src_port, false);
		uint32_t block = (uint32_t)(d[2] << 8 | d[3]);

		if (s < 0 || tftp_sessions[s].writing || tftp_sessions[s].data == NULL) {
			return 0;
		}
		if (block >= 1 && block == tftp_sessions[s].block && tftp_sessions[s].done_last) {
			if (tftp_sessions[s].is_dig && !mcfg_dig_done) {
				mcfg_dig_done = true;
				say("mdm: cc: mbn_sw.dig TFTP done\n");
			}
			tftp_sessions[s].used = false;
			return 0;
		}
		tftp_sessions[s].block = block + 1;
		return tftp_data(s);
	}
	if (opcode == 5) {
		/* an ERROR from the client ends its session (ERROR 9 after a STAT read is normal) */
		int s = tftp_session(p->src_node, p->src_port, false);
		uint32_t errcode = p->size >= 4 ? (uint32_t)(d[2] << 8 | d[3]) : 0;

		if (s >= 0) {
			if (tftp_sessions[s].is_dig && errcode == 9 && !mcfg_dig_done) {
				mcfg_dig_done = true;
				say("mdm: cc: mbn_sw.dig TFTP finished (EOT)\n");
			}
			tftp_sessions[s].used = false;
		}
	}
	if (tftp_said++ < 120) {
		say("mdm: 6: tftp: opcode %u (%u bytes) from %u:%u%s\n", opcode, p->size, p->src_node, p->src_port,
		    opcode == 5 ? ": an ERROR from the client" : "");
	}
	return 0;
}

/*
 * ---- QMI LOC (service 0x10): a GNSS session of our own (boot-arg mdm_loc=1, with mdm_step=6) ----
 * (2026-11-14) With the TFTP server answering, the SDX55's MPSS came all the way up: 64 services, LOC (0x10) on node 3
 * among them. A client port of ours (node 1, LOC_PORT) asks, one after the other, waiting for each response (or 2 s):
 * INFORM_CLIENT_REVISION 2, REG_EVENTS (position, satellites, engine state, fix session state), SET_OPERATION_MODE
 * standalone (no SIM, no network: nothing to assist), SET_ENGINE_LOCK none (the OnePlus 8 Pro port saw every session
 * end at once with status 7, "engine locked", until it sent this), then START: session 1, periodic, high accuracy,
 * intermediate reports, 1 s. NO COORDINATE IS EVER SAID: the position report gives status, accuracy and the satellites'
 * count to the log; latitude/longitude are kept as their raw bits for iOS later (the owner's location is private).
 * Floating point is not used in the kernel: the accuracy is taken from its IEEE single's bits by integer arithmetic.
 */
#define LOC_PORT                0x4003u
#define QMI_REQUEST             0x00
#define QMI_RESPONSE            0x02
#define QMI_INDICATION          0x04
#define LOC_INFORM_REVISION     0x0020
#define LOC_REG_EVENTS          0x0021
#define LOC_START               0x0022
#define LOC_POSITION_REPORT     0x0024
#define LOC_SV_INFO             0x0025
#define LOC_INJECT_UTC_TIME     0x0038
#define LOC_INJECT_POSITION     0x0039
#define LOC_SET_ENGINE_LOCK     0x003a
#define LOC_SET_OPERATION_MODE  0x004a
#define LOC_EVENTS              (0x1ull | 0x2ull | 0x80ull | 0x100ull)    /* position, SV info, engine state, fix session */
#define LOC_ENGINE_STATE        0x002b

/*
 * sysctl kern.hakios.gnss (read-only, binary, version 1; the owner's 2026-11-14 ask: a GPS tab in System Check like the
 * GPS Status app): the modem's GNSS as LOC last told it -- the session's state, the latest position report's fields as
 * they came (doubles and floats as their IEEE bits: no floating point in the kernel; the application turns them into
 * numbers) and up to 64 satellites. The position is the owner's and is shown on the phone only: nothing here says it.
 */
#define GNSS_SATS               64
struct alioth_gnss_sat {
	uint32_t system;                /* QMI LOC: 1 GPS, 2 Galileo, 3 SBAS, 4 BeiDou (COMPASS), 5 GLONASS, 6 BDS, 7 QZSS */
	uint16_t prn;
	uint8_t status;                 /* 1 idle, 2 searched for, 3 tracked */
	uint8_t used;                   /* in the last fix (the position report's used list) */
	uint32_t elevation_bits, azimuth_bits, snr_bits;        /* degrees, degrees, dB-Hz: IEEE singles */
};
struct alioth_gnss {
	uint32_t version, size;         /* 1, sizeof(struct alioth_gnss) */
	uint64_t updated_ms;            /* since the modem's reset, of the last report of either kind; 0 none yet */
	uint32_t state;                 /* 0 not asked (no mdm_loc=1), 1 LOC not seen yet, 2 starting, 3 running */
	uint32_t engine_state;          /* LOC's last ENGINE_STATE: 1 on, 2 off, 0 not said */
	uint32_t session_status;        /* the last position report's: 0 success, 1 in progress, 3 timeout, 7 locked */
	uint32_t opmode;                /* DMS operating mode: 0 online, 1 low power, 3 offline; ~0 not asked */
	uint32_t reports, fixes, sv_reports;
	uint32_t valid;                 /* which fields below the last position report had: GNSS_V_... */
	uint64_t latitude_bits, longitude_bits;                 /* degrees: IEEE doubles */
	uint32_t accuracy_bits, altitude_ellipsoid_bits, altitude_msl_bits, speed_bits, heading_bits, vertical_bits;
	uint64_t utc_ms;
	uint32_t sat_count;
	struct alioth_gnss_sat sat[GNSS_SATS];
};
#define GNSS_V_POSITION         (1u << 0)
#define GNSS_V_ACCURACY         (1u << 1)
#define GNSS_V_ALTITUDE_ELL     (1u << 2)
#define GNSS_V_ALTITUDE_MSL     (1u << 3)
#define GNSS_V_SPEED            (1u << 4)
#define GNSS_V_HEADING          (1u << 5)
#define GNSS_V_VERTICAL         (1u << 6)
#define GNSS_V_UTC              (1u << 7)
#define GNSS_V_USED_LIST        (1u << 8)

static struct alioth_gnss gnss = { .version = 1, .size = sizeof(struct alioth_gnss), .opmode = UINT32_MAX };
SYSCTL_DECL(_kern_hakios);
SYSCTL_OPAQUE(_kern_hakios, OID_AUTO, alioth_gnss, CTLFLAG_RD | CTLFLAG_LOCKED, &gnss, sizeof(gnss), "S,alioth_gnss",
    "the modem's GNSS: LOC's session, its last position report (raw IEEE bits) and satellites");

/*
 * (2026-11-14, boot-arg mdm_xtra=1) XTRA, Qualcomm's predicted orbits: unassisted, the first fix took 370-771 s
 * indoors (rounds 35-37); the OnePlus 8 Pro port's came ~2 min after XTRA. The file is the one Android's xtra-daemon
 * fetches (xtrapath1..3.izatcloud.net/xtra3grcej.bin, ~48 KB, a few days' orbits); userland's gnss_feed fetches it over
 * Wi-Fi and writes it to kern.hakios.gnss_xtra (root only); the session then gives it to the engine with
 * INJECT_PREDICTED_ORBITS_DATA (0x35), a part at a time (mdm_xtra_part bytes, 1024 at most, QMI LOC's limit), the
 * next after the last one's response. Reading the sysctl gives the state: 0 not wanted, 1 waiting for the file,
 * 2 being given, 3 given, 4 refused by the modem.
 */
/*
 * (round 38, 11-14 08:15: every part of 0x35 refused, error 94 NOT_SUPPORTED and 3 INTERNAL -- the old message; newer
 * Qualcomm location stacks inject XTRA with INJECT_XTRA_DATA, 0xA7, the same fields.) So the session first asks LOC
 * which messages it has (GET_SUPPORTED_MSGS, 0x1E: a bit for each) and uses 0xA7 when it is there; boot-arg
 * mdm_xtra_msg=0x35|0xa7 to choose.
 */
#define LOC_INJECT_PREDICTED    0x0035
#define LOC_INJECT_XTRA_DATA    0x00a7
#define LOC_GET_SUPPORTED_MSGS  0x001e
#define XTRA_MAX                (256u * 1024)
#define XTRA_PART_MAX           1024u

static struct {
	uint32_t state;                 /* (the sysctl's value; written by both sides with __atomic) */
	uint8_t *data;
	uint32_t size, part_size, parts, sent, ok, refused, first_error;
	uint16_t msg;                   /* the message the parts go in: 0xA7, or 0x35 (the old one) */
	bool msg_forced;
	uint64_t began_ms;
} xtra;
#define LOC_INJECT_XTRA         (xtra.msg)

/* LOC's GET_SUPPORTED_MSGS answer: a bit for each message number (bit n of byte n / 8) */
static struct {
	bool asked, known;
	uint16_t bytes;
	uint8_t mask[64];
} loc_msgs;

static bool
loc_supports(uint16_t message)
{
	return loc_msgs.known && message / 8 < loc_msgs.bytes && (loc_msgs.mask[message / 8] >> (message % 8) & 1);
}

static int
gnss_xtra_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint32_t state = __atomic_load_n(&xtra.state, __ATOMIC_ACQUIRE);
	uint8_t *b;
	size_t n = req->newlen;
	int error = SYSCTL_OUT(req, &state, sizeof(state));

	if (error != 0 || req->newptr == USER_ADDR_NULL) {
		return error;
	}
	if (state != 1) {
		return state == 0 ? ENOTSUP : EBUSY;
	}
	if (n < 64 || n > XTRA_MAX) {
		return EINVAL;
	}
	b = kalloc_data(n, Z_WAITOK);
	if (b == NULL) {
		return ENOMEM;
	}
	error = SYSCTL_IN(req, b, n);
	if (error != 0) {
		kfree_data(b, n);
		return error;
	}
	xtra.data = b;
	xtra.size = (uint32_t)n;
	__atomic_store_n(&xtra.state, 2, __ATOMIC_RELEASE);  /* (last: the modem's thread sees the file whole or not at all) */
	return 0;
}
/*
 * (2026-11-14, every assistance) A SEED POSITION and a PRECISE TIME from userland (gnss_feed): root writes
 * kern.hakios.gnss_seed -- a coarse position (iOS's Wi-Fi location, never logged) given to the engine with QMI LOC
 * INJECT_POSITION (0x39) while it has no fix of its own -- and kern.hakios.gnss_time -- the time measured over the
 * network (SNTP) with its uncertainty, given with INJECT_UTC_TIME (0x38) again. Numbers as IEEE bits, as elsewhere.
 */
struct alioth_gnss_seed {
	uint64_t latitude_bits, longitude_bits;         /* degrees: doubles */
	uint32_t accuracy_bits, source;                 /* metres: a float; QMI LOC's position source (3 Wi-Fi) */
	uint64_t utc_ms;                                /* when it was measured */
};
struct alioth_gnss_time {
	uint64_t utc_ms;
	uint32_t uncertainty_ms, reserved;
};
static struct alioth_gnss_seed gnss_seed;
static struct alioth_gnss_time gnss_time;
static uint32_t gnss_seed_new, gnss_time_new;          /* (set by the sysctls, taken by the session; __atomic) */
static uint64_t gnss_time_at;                          /* (since_reset_ms() when the time was written)*/
static unsigned gnss_seeds_given, gnss_times_given;

/*
 * The writers of the seed and the time: gpsd, whose device library gives them (components/location/gnss_device.cpp),
 * and gpsd is _gpsd, not root -- com.apple.gpsd.plist's UserName, uid 267 in the system image's /etc/passwd -- or root.
 * They are assistance, not control: the generic driver's kern.hakios.gnss_inject is CTLFLAG_ANYBODY.
 */
#define GPSD_UID 267
static bool
gnss_writer(void)
{
	kauth_cred_t cred = kauth_cred_get();

	return kauth_cred_issuser(cred) || kauth_cred_getuid(cred) == GPSD_UID;
}

static int
gnss_seed_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, int arg2, struct sysctl_req *req)
{
	int error;

	if (req->newptr == USER_ADDR_NULL) {
		uint32_t given = arg2 ? gnss_times_given : gnss_seeds_given;

		return SYSCTL_OUT(req, &given, sizeof(given));
	}
	if (!gnss_writer()) {
		return EPERM;
	}
	if (arg2) {
		struct alioth_gnss_time t;

		if (req->newlen != sizeof(t) || (error = SYSCTL_IN(req, &t, sizeof(t))) != 0) {
			return req->newlen != sizeof(t) ? EINVAL : error;
		}
		gnss_time = t;
		gnss_time_at = since_reset_ms();
		__atomic_store_n(&gnss_time_new, 1, __ATOMIC_RELEASE);
	} else {
		struct alioth_gnss_seed s;

		if (req->newlen != sizeof(s) || (error = SYSCTL_IN(req, &s, sizeof(s))) != 0) {
			return req->newlen != sizeof(s) ? EINVAL : error;
		}
		gnss_seed = s;
		__atomic_store_n(&gnss_seed_new, 1, __ATOMIC_RELEASE);
	}
	return 0;
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, gnss_seed, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    gnss_seed_sysctl, "I", "a seed position for the modem's GNSS (root writes; read: how many were given)");
SYSCTL_PROC(_kern_hakios, OID_AUTO, gnss_time, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 1,
    gnss_seed_sysctl, "I", "the network's time for the modem's GNSS (root writes; read: how many were given)");

SYSCTL_PROC(_kern_hakios, OID_AUTO, alioth_gnss_xtra, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    gnss_xtra_sysctl, "I", "XTRA predicted orbits for the modem's GNSS: read the state (0 off, 1 waiting, 2 giving, "
    "3 given, 4 refused); root writes the file");

/*
 * (2026-11-14, the first session: every request accepted, the ENGINE STATE indication said 2 = off and no satellite
 * was ever reported.) The OnePlus 8 Pro port's modem had 20+ satellites in view at a window -- but its driver had put
 * the modem online with DMS first; the SDX55 comes up OFFLINE (3), RF dark. So the sequence now begins on DMS
 * (service 2): GET_OPERATING_MODE, and SET_OPERATING_MODE to boot-arg mdm_opmode (default 1 = LOW POWER: Android's
 * airplane mode, GNSS allowed and the cellular radio off; 0 = online) when it is not that already.
 */
#define DMS_SERVICE             2u
#define DMS_GET_SERIAL_NUMBERS  0x0025
#define DMS_GET_OPERATING_MODE  0x002d
#define DMS_SET_OPERATING_MODE  0x002e

static struct {
	bool wanted, found, dms_found;
	uint32_t node, port, dms_node, dms_port, opmode_wanted, opmode;
	uint16_t txn, waiting;          /* the request whose response is awaited (0: none) */
	unsigned step;                  /* 0 DMS mode?, 1 DMS set, 2 revision, 3 events, 4 mode, 5 lock, 6 start, 7 running */
	uint64_t sent_at;
	unsigned responses, reports, fixes, sv_infos, said;
	/* (11-14, the session running: DMS said "not ready" (52) to online; asked again every 20 s, and START sent again
	 * when a session ends in a timeout (status 3), as the OnePlus 8 Pro port does after ~255 s) */
	uint64_t again_at;
	bool restart_start;
	unsigned retries, restarts;
	/* (B4) DMS GET_DEVICE_SERIAL_NUMBERS once the session runs: the IMEI kept here, NEVER said -- only its length and
	 * whether its Luhn check digit is right (the proof it was read whole); for iOS's About page later */
	bool imei_asked, imei_luhn;
	char imei[20];
	unsigned imei_len;
	uint32_t best_m, last_status, most_sats;
	uint64_t lat_bits, lon_bits;    /* (the last fix's, never said) */
	/*
	 * (11-14 round 34: online with modem_pr, the engine on, 66 satellites "in view", 415 positions of status 1 -- IN
	 * PROGRESS, 1168 km down to 8.5 km: a seed, not a fix.) A fix is a report of status 0; the satellites' own
	 * reports say whether any is heard at all: how many with a signal (SNR >= 1 dB-Hz), tracked (status 3), the best
	 * SNR -- an antenna path that hears nothing shows "in view" (the almanac's) and no signal.
	 */
	unsigned done_fixes, most_heard, most_tracked;
	uint32_t best_done_m, best_snr, first_done_ms, said_m;
	bool time_wanted, time_sent;    /* (boot-arg mdm_time=1: INJECT_UTC_TIME once the session runs) */
} loc = { .best_m = UINT32_MAX, .best_done_m = UINT32_MAX, .said_m = UINT32_MAX, .opmode = UINT32_MAX };

/*
 * (B4) sysctl kern.hakios.mdm_imei: the IMEI DMS gave, ROOT ONLY (an iPhone gives its IMEI only to the clients
 * CommCenter allows), and only once it is whole (15 digits, Luhn right) -- for userland's hk_telephony, which answers
 * CoreTelephony in CommCenter's place and gives it to Settings' About alone. Never said, never logged.
 */
static int
mdm_imei_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	if (req->newptr != USER_ADDR_NULL) {
		return EPERM;
	}
	if (!kauth_cred_issuser(kauth_cred_get())) {
		return EPERM;
	}
	if (!loc.imei_luhn || loc.imei_len != 15) {
		return ENOENT;
	}
	return SYSCTL_OUT(req, loc.imei, loc.imei_len);
}
SYSCTL_PROC(_kern_hakios, OID_AUTO, mdm_imei, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_MASKED, NULL, 0,
    mdm_imei_sysctl, "A", "the modem's IMEI (root only; for hk_telephony)");

static uint32_t
loc_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

/* an IEEE single's value, whole metres (truncated), from its bits */
static uint32_t
loc_f32_metres(uint32_t bits)
{
	int exponent = (int)((bits >> 23) & 0xff) - 127;
	uint64_t mantissa = (bits & 0x7fffff) | 0x800000;

	if ((bits >> 31) || exponent < 0) {
		return 0;
	}
	if (exponent > 31) {
		return UINT32_MAX;
	}
	return (uint32_t)(exponent >= 23 ? mantissa << (exponent - 23) : mantissa >> (23 - exponent));
}

static int loc_send_to(uint32_t node, uint32_t port, uint16_t message, const uint8_t *tlvs, uint16_t tlv_bytes);

static int
loc_send(uint16_t message, const uint8_t *tlvs, uint16_t tlv_bytes)
{
	return loc_send_to(loc.node, loc.port, message, tlvs, tlv_bytes);
}

static int
loc_send_to(uint32_t node, uint32_t port, uint16_t message, const uint8_t *tlvs, uint16_t tlv_bytes)
{
	uint8_t q[7 + 64 + XTRA_PART_MAX], out[QRTR_V1_HEADER + sizeof(q) + 4];      /* (an XTRA part the biggest) */

	if (tlv_bytes > sizeof(q) - 7) {
		return EMSGSIZE;
	}
	loc.txn++;
	q[0] = QMI_REQUEST;
	q[1] = (uint8_t)loc.txn, q[2] = (uint8_t)(loc.txn >> 8);
	q[3] = (uint8_t)message, q[4] = (uint8_t)(message >> 8);
	q[5] = (uint8_t)tlv_bytes, q[6] = (uint8_t)(tlv_bytes >> 8);
	memcpy(q + 7, tlvs, tlv_bytes);
	loc.waiting = message;
	loc.sent_at = since_reset_ms();
	return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_DATA, QRTR_OUR_NODE, LOC_PORT, node, port, q,
	    (uint32_t)(7 + tlv_bytes), false));
}

/* a TLV of `n` bytes of `value` (little-endian) at t, its length */
static uint16_t
loc_tlv(uint8_t *t, uint8_t type, uint64_t value, uint16_t n)
{
	t[0] = type, t[1] = (uint8_t)n, t[2] = (uint8_t)(n >> 8);
	for (uint16_t i = 0; i < n; i++) {
		t[3 + i] = (uint8_t)(value >> (8 * i));
	}
	return (uint16_t)(3 + n);
}

static int
loc_start_send(void)
{
	uint8_t t[64];
	uint16_t n;

	n = loc_tlv(t, 0x01, 1, 1);                     /* session id */
	n += loc_tlv(t + n, 0x10, 1, 4);                /* fix recurrence: periodic */
	n += loc_tlv(t + n, 0x11, 3, 4);                /* horizontal accuracy: high */
	n += loc_tlv(t + n, 0x12, 1, 4);                /* intermediate reports: on */
	n += loc_tlv(t + n, 0x13, 1000, 4);             /* minimum interval, ms */
	return loc_send(LOC_START, t, n);
}

/* XTRA part `xtra.sent + 1`: total size, parts, its number, its bytes (a 16-bit count, then them), format 0 (XTRA) */
static int
xtra_send_part(void)
{
	uint8_t t[64 + XTRA_PART_MAX];          /* (the TLVs: 7 + 5 + 5 + 5 + part + 7 bytes) */
	uint32_t at = xtra.sent * xtra.part_size, n = xtra.size - at < xtra.part_size ? xtra.size - at : xtra.part_size;
	uint16_t k;

	k = loc_tlv(t, 0x01, xtra.size, 4);
	k += loc_tlv(t + k, 0x02, xtra.parts, 2);
	k += loc_tlv(t + k, 0x03, xtra.sent + 1, 2);
	t[k] = 0x04, t[k + 1] = (uint8_t)(n + 2), t[k + 2] = (uint8_t)((n + 2) >> 8);
	t[k + 3] = (uint8_t)n, t[k + 4] = (uint8_t)(n >> 8);
	memcpy(t + k + 5, xtra.data + at, n);
	k += (uint16_t)(5 + n);
	k += loc_tlv(t + k, 0x10, 0, 4);
	xtra.sent++;
	return loc_send(LOC_INJECT_XTRA, t, k);
}

/* the session running: a START again after a timeout, DMS asked again every 20 s while not in the wanted mode */
static int
loc_running(void)
{
	uint64_t now = since_reset_ms();

	if (loc.waiting != 0) {
		if (now - loc.sent_at < 2000) {
			return 0;
		}
		loc.waiting = 0;
	}
	if (loc.dms_found && !loc.imei_asked) {
		uint8_t none[1] = { 0 };

		loc.imei_asked = true;
		return loc_send_to(loc.dms_node, loc.dms_port, DMS_GET_SERIAL_NUMBERS, none, 0);
	}
	if (loc.time_wanted && !loc.time_sent) {
		/*
		 * (boot-arg mdm_time=1) INJECT_UTC_TIME (0x38): the time of day, which an engine with no network and no SIM
		 * must otherwise take from the satellites themselves: the calendar's (the loader's epoch= and the time
		 * since), ms since 1970, its uncertainty 3 s. Once, when the calendar is past 2025 (not before it is set).
		 */
		clock_sec_t secs = 0;
		clock_usec_t usecs = 0;

		clock_get_calendar_microtime(&secs, &usecs);
		if (secs > 1735689600) {
			uint8_t t[24];
			uint16_t n = loc_tlv(t, 0x01, (uint64_t)secs * 1000 + usecs / 1000, 8);

			n += loc_tlv(t + n, 0x02, 3000, 4);
			loc.time_sent = true;
			say("mdm: 7: loc: INJECT_UTC_TIME: the calendar's time, +-3 s (%llu ms after the reset)\n", now);
			return loc_send(LOC_INJECT_UTC_TIME, t, n);
		}
	}
	if (!loc_msgs.asked) {
		uint8_t none[1] = { 0 };

		loc_msgs.asked = true;
		return loc_send(LOC_GET_SUPPORTED_MSGS, none, 0);
	}
	if (__atomic_load_n(&xtra.state, __ATOMIC_ACQUIRE) == 2) {
		/* (the file written by gnss_feed: given a part at a time, each after the last one's response or 2 s) */
		if (xtra.sent == 0) {
			xtra.part_size = xtra.part_size >= 64 && xtra.part_size <= XTRA_PART_MAX ? xtra.part_size : XTRA_PART_MAX;
			xtra.parts = (xtra.size + xtra.part_size - 1) / xtra.part_size;
			xtra.began_ms = now;
			if (!xtra.msg_forced) {
				xtra.msg = !loc_msgs.known || loc_supports(LOC_INJECT_XTRA_DATA) ? LOC_INJECT_XTRA_DATA : LOC_INJECT_PREDICTED;
			}
			say("mdm: 7: loc: XTRA: %u bytes from userland, given in %u parts of %u with message %#x (%llu ms after the "
			    "reset)\n", xtra.size, xtra.parts, xtra.part_size, xtra.msg, now);
		}
		if (xtra.sent < xtra.parts) {
			return xtra_send_part();
		}
		__atomic_store_n(&xtra.state, xtra.refused ? 4 : 3, __ATOMIC_RELEASE);
		say("mdm: 7: loc: XTRA %s: %u parts in %llu ms, %u taken, %u refused (the first refusal: error %u)\n",
		    xtra.refused ? "PARTLY REFUSED" : "GIVEN", xtra.parts, now - xtra.began_ms, xtra.ok, xtra.refused,
		    xtra.first_error);
	}
	if (__atomic_exchange_n(&gnss_time_new, 0, __ATOMIC_ACQUIRE)) {
		/* the network's time (gnss_feed's SNTP), moved on by the time since it was written, with its uncertainty */
		uint8_t t[24];
		uint16_t n = loc_tlv(t, 0x01, gnss_time.utc_ms + (now - gnss_time_at), 8);

		n += loc_tlv(t + n, 0x02, gnss_time.uncertainty_ms ? gnss_time.uncertainty_ms : 1000, 4);
		gnss_times_given++;
		say("mdm: 7: loc: INJECT_UTC_TIME from the network: +-%u ms (%llu ms after the reset)\n", gnss_time.uncertainty_ms,
		    now);
		return loc_send(LOC_INJECT_UTC_TIME, t, n);
	}
	if (__atomic_exchange_n(&gnss_seed_new, 0, __ATOMIC_ACQUIRE) && loc.done_fixes == 0) {
		/*
		 * the seed position (iOS's Wi-Fi location), while the engine has no fix of its own: latitude, longitude, the
		 * circular uncertainty, 68% confidence, LOW reliability, its time, its source -- the position itself never said
		 */
		uint8_t t[64];
		uint16_t n = loc_tlv(t, 0x10, gnss_seed.latitude_bits, 8);

		n += loc_tlv(t + n, 0x11, gnss_seed.longitude_bits, 8);
		n += loc_tlv(t + n, 0x12, gnss_seed.accuracy_bits, 4);
		n += loc_tlv(t + n, 0x13, 68, 1);
		n += loc_tlv(t + n, 0x14, 2, 4);
		n += loc_tlv(t + n, 0x1b, gnss_seed.utc_ms, 8);
		n += loc_tlv(t + n, 0x1d, gnss_seed.source ? gnss_seed.source : 3, 4);
		gnss_seeds_given++;
		say("mdm: 7: loc: INJECT_POSITION: a seed of +-%u m from userland, source %u (%llu ms after the reset; the "
		    "position itself is not said)\n", loc_f32_metres(gnss_seed.accuracy_bits), gnss_seed.source ? gnss_seed.source : 3,
		    now);
		return loc_send(LOC_INJECT_POSITION, t, n);
	}
	if (loc.restart_start) {
		loc.restart_start = false;
		loc.restarts++;
		say("mdm: 7: loc: the session ended in a timeout: START again (%u)\n", loc.restarts);
		return loc_start_send();
	}
	if (loc.dms_found && loc.opmode != loc.opmode_wanted && now >= loc.again_at) {
		uint8_t none[1] = { 0 };

		loc.again_at = now + 20000;
		loc.retries++;
		return loc_send_to(loc.dms_node, loc.dms_port, DMS_GET_OPERATING_MODE, none, 0);
	}
	return 0;
}

/* the next request of the sequence, if the last one was answered or 2 s have gone by */
static int
loc_tick(void)
{
	uint8_t t[64];
	uint16_t n = 0;

	/* With CommCenter the modem's operating mode is its own: the X55 refuses our DMS read and write
	 * (result 1, error 17 and 1) while CommCenter keeps the modem online, so LOC goes straight to its
	 * session. Without it, low power (airplane) is the default for a GNSS-only listen. */
	if (mdm_cc && loc.step < 2) {
		static bool said;

		if (!said && loc.wanted) {
			said = true;
			say("mdm: 7: loc: DMS operating mode left to CommCenter (online): the LOC session next\n");
		}
		loc.step = 2;
		loc.opmode = 0;
		loc.waiting = 0;
	}
	/* (kern.hakios.gnss's counts and state, kept up with the session) */
	gnss.state = !loc.wanted ? 0 : !loc.found ? 1 : loc.step < 7 ? 2 : 3;
	gnss.opmode = loc.opmode;
	gnss.reports = loc.reports;
	gnss.fixes = loc.fixes;
	if (loc.wanted && loc.found && loc.step >= 7) {
		return loc_running();
	}
	if (!loc.wanted || !loc.found || (loc.waiting != 0 && since_reset_ms() - loc.sent_at < 2000)) {
		return 0;
	}
	if (loc.step < 2 && !loc.dms_found) {
		static bool said;
		if (!said) {
			said = true;
			say("mdm: 7: loc: step %u waits for DMS (found %d); LOC is %u:%u\n", loc.step, loc.dms_found, loc.node, loc.port);
		}
		return 0;                                       /* (DMS is announced in the same list: wait for it) */
	}
	if (loc.waiting != 0) {
		say("mdm: 7: loc: no response to %#x in 2 s: on to the next\n", loc.waiting);
		loc.waiting = 0;
		loc.step++;
	}
	switch (loc.step) {
	case 0:
		say("mdm: 7: loc: DMS at node %u port %u: the modem's operating mode?\n", loc.dms_node, loc.dms_port);
		return loc_send_to(loc.dms_node, loc.dms_port, DMS_GET_OPERATING_MODE, t, 0);
	case 1:
		n = loc_tlv(t, 0x01, loc.opmode_wanted, 1);
		say("mdm: 7: loc: DMS: operating mode %u -> %u (0 online, 1 low power, 3 offline)\n", loc.opmode, loc.opmode_wanted);
		return loc_send_to(loc.dms_node, loc.dms_port, DMS_SET_OPERATING_MODE, t, n);
	case 2:
		n = loc_tlv(t, 0x01, 2, 4);
		say("mdm: 7: loc: the session begins (LOC at node %u port %u): INFORM_CLIENT_REVISION 2\n", loc.node, loc.port);
		return loc_send(LOC_INFORM_REVISION, t, n);
	case 3:
		n = loc_tlv(t, 0x01, LOC_EVENTS, 8);
		return loc_send(LOC_REG_EVENTS, t, n);
	case 4:
		n = loc_tlv(t, 0x01, 4, 4);                     /* STANDALONE */
		return loc_send(LOC_SET_OPERATION_MODE, t, n);
	case 5:
		n = loc_tlv(t, 0x01, 1, 4);                     /* LOCK_NONE */
		return loc_send(LOC_SET_ENGINE_LOCK, t, n);
	case 6:
		loc.again_at = since_reset_ms() + 20000;
		return loc_start_send();
	}
	return 0;
}

/* kern.hakios.gnss from an indication of LOC's: its TLVs [tlv, end) as they came (see struct alioth_gnss) */
static void
gnss_update(uint16_t message, const uint8_t *tlv, const uint8_t *end, uint32_t status)
{
	if (message == LOC_ENGINE_STATE) {
		gnss.engine_state = status;
		return;
	}
	if (message == LOC_POSITION_REPORT) {
		uint32_t valid = 0;
		const uint8_t *used = NULL;
		unsigned used_n = 0;

		while (tlv + 3 <= end) {
			uint8_t type = tlv[0];
			uint16_t n = (uint16_t)(tlv[1] | tlv[2] << 8);
			const uint8_t *v = tlv + 3;

			if (v + n > end) {
				break;
			}
			switch (type) {
			case 0x10: if (n == 8) { memcpy(&gnss.latitude_bits, v, 8); valid |= GNSS_V_POSITION; } break;
			case 0x11: if (n == 8) { memcpy(&gnss.longitude_bits, v, 8); } break;
			case 0x12: if (n == 4) { gnss.accuracy_bits = loc_le32(v); valid |= GNSS_V_ACCURACY; } break;
			case 0x18: if (n == 4) { gnss.speed_bits = loc_le32(v); valid |= GNSS_V_SPEED; } break;
			case 0x1a: if (n == 4) { gnss.altitude_ellipsoid_bits = loc_le32(v); valid |= GNSS_V_ALTITUDE_ELL; } break;
			case 0x1b: if (n == 4) { gnss.altitude_msl_bits = loc_le32(v); valid |= GNSS_V_ALTITUDE_MSL; } break;
			case 0x1c: if (n == 4) { gnss.vertical_bits = loc_le32(v); valid |= GNSS_V_VERTICAL; } break;
			case 0x20: if (n == 4) { gnss.heading_bits = loc_le32(v); valid |= GNSS_V_HEADING; } break;
			case 0x25: if (n == 8) { memcpy(&gnss.utc_ms, v, 8); valid |= GNSS_V_UTC; } break;
			case 0x2c:                      /* the satellites used: a count, then 16-bit ids */
				if (n >= 1) {
					used = v + 1;
					used_n = v[0] <= (unsigned)(n - 1) / 2 ? v[0] : (unsigned)(n - 1) / 2;
					valid |= GNSS_V_USED_LIST;
				}
				break;
			default:
				break;
			}
			tlv = v + n;
		}
		gnss.valid = valid;
		gnss.session_status = status;
		for (unsigned i = 0; i < gnss.sat_count; i++) {
			bool in = false;

			for (unsigned k = 0; used != NULL && k < used_n && !in; k++) {
				in = (uint16_t)(used[2 * k] | used[2 * k + 1] << 8) == gnss.sat[i].prn;
			}
			gnss.sat[i].used = in;
		}
		gnss.updated_ms = since_reset_ms();
		return;
	}
	if (message == LOC_SV_INFO) {
		static bool said_tlvs;
		if (!said_tlvs) {
			char desc[160];
			uint32_t used = 0;

			said_tlvs = true;
			desc[0] = 0;
			for (const uint8_t *p = tlv; p + 3 <= end && used + 10 < sizeof desc; ) {
				uint16_t n = (uint16_t)(p[1] | p[2] << 8);

				if (p + 3 + n > end) break;
				used += (uint32_t)snprintf(desc + used, sizeof desc - used, "%s%02x:%u", used ? " " : "", p[0], n);
				p += 3 + n;
			}
			say("mdm: 7: loc: first SV info's TLVs [%s]\n", desc);
		}
		while (tlv + 3 <= end) {
			uint8_t type = tlv[0];
			uint16_t n = (uint16_t)(tlv[1] | tlv[2] << 8);
			const uint8_t *v = tlv + 3;

			if (v + n > end) {
				break;
			}
			if (type == 0x10 && n >= 1) {
				/* qmiLocSvInfoStructT_v02, packed: valid mask 4, system 4, id 2, health 1, status 4, info mask 1,
				 * elevation 4, azimuth 4, SNR 4 = 28 bytes */
				unsigned count = v[0];

				count = count <= (unsigned)(n - 1) / 28 ? count : (unsigned)(n - 1) / 28;
				count = count <= GNSS_SATS ? count : GNSS_SATS;
				for (unsigned i = 0; i < count; i++) {
					const uint8_t *e = v + 1 + 28 * i;

					gnss.sat[i].system = loc_le32(e + 4);
					gnss.sat[i].prn = (uint16_t)(e[8] | e[9] << 8);
					gnss.sat[i].status = (uint8_t)loc_le32(e + 11);
					gnss.sat[i].used = 0;
					gnss.sat[i].elevation_bits = loc_le32(e + 16);
					gnss.sat[i].azimuth_bits = loc_le32(e + 20);
					gnss.sat[i].snr_bits = loc_le32(e + 24);
				}
				gnss.sat_count = count;
			}
			tlv = v + n;
		}
		gnss.sv_reports++;
		gnss.updated_ms = since_reset_ms();
	}
}

static int
loc_packet(const struct qrtr_packet *p)
{
	const uint8_t *d = p->payload, *tlv, *end;
	uint16_t message, length;
	uint32_t status = UINT32_MAX, unc_bits = 0, sats = 0;
	bool have_unc = false, have_lat = false;

	if (p->size < 7) {
		return 0;
	}
	message = (uint16_t)(d[3] | d[4] << 8);
	length = (uint16_t)(d[5] | d[6] << 8);
	end = d + 7 + (length < p->size - 7 ? length : p->size - 7);
	for (tlv = d + 7; tlv + 3 <= end;) {
		uint8_t type = tlv[0];
		uint16_t n = (uint16_t)(tlv[1] | tlv[2] << 8);
		const uint8_t *v = tlv + 3;

		if (v + n > end) {
			break;
		}
		if (d[0] == QMI_RESPONSE && type == 0x02 && n >= 4) {
			status = (uint32_t)(v[0] | v[1] << 8) << 16 | (uint32_t)(v[2] | v[3] << 8);   /* result << 16 | error */
		} else if (d[0] == QMI_RESPONSE && message == LOC_GET_SUPPORTED_MSGS && type == 0x10 && n >= 2) {
			/* a 16-bit count of bytes, then the bit mask */
			uint16_t bytes = (uint16_t)(v[0] | v[1] << 8);

			bytes = bytes <= n - 2 ? bytes : (uint16_t)(n - 2);
			bytes = bytes <= sizeof(loc_msgs.mask) ? bytes : (uint16_t)sizeof(loc_msgs.mask);
			memcpy(loc_msgs.mask, v + 2, bytes);
			loc_msgs.bytes = bytes;
			loc_msgs.known = true;
		} else if (d[0] == QMI_RESPONSE && message == DMS_GET_OPERATING_MODE && type == 0x01 && n >= 1) {
			loc.opmode = v[0];
		} else if (d[0] == QMI_RESPONSE && message == DMS_GET_SERIAL_NUMBERS && type == 0x11 && n >= 1) {
			/* the IMEI, ASCII digits: kept, never said */
			unsigned len = n < sizeof(loc.imei) - 1 ? n : (unsigned)sizeof(loc.imei) - 1, sum = 0;
			bool digits = true;

			memcpy(loc.imei, v, len);
			loc.imei[len] = 0;
			loc.imei_len = len;
			for (unsigned i = 0; i < len; i++) {
				unsigned dgt = (unsigned)(loc.imei[len - 1 - i] - '0');

				digits = digits && loc.imei[len - 1 - i] >= '0' && loc.imei[len - 1 - i] <= '9';
				if (i % 2 == 1) {
					dgt *= 2;
					dgt = dgt > 9 ? dgt - 9 : dgt;
				}
				sum += dgt;
			}
			loc.imei_luhn = digits && len == 15 && sum % 10 == 0;
		} else if (d[0] == QMI_INDICATION && type == 0x01 && n >= 4) {
			status = loc_le32(v);
		} else if (message == LOC_POSITION_REPORT && type == 0x10 && n == 8) {
			memcpy(&loc.lat_bits, v, 8);
			have_lat = true;
		} else if (message == LOC_POSITION_REPORT && type == 0x11 && n == 8) {
			memcpy(&loc.lon_bits, v, 8);
		} else if (message == LOC_POSITION_REPORT && type == 0x12 && n == 4) {
			unc_bits = loc_le32(v);
			have_unc = true;
		} else if (message == LOC_SV_INFO && type == 0x10 && n >= 1) {
			sats = v[0];
		}
		tlv = v + n;
	}
	if (d[0] == QMI_RESPONSE) {
		loc.responses++;
		if (message == LOC_INJECT_XTRA) {
			if (status == 0) {
				xtra.ok++;
			} else if (xtra.refused++ == 0) {
				xtra.first_error = status & 0xffff;
			}
		}
		/* (XTRA's parts: the first, the last and the first three refusals said, not the 40 between) */
		if (message != LOC_INJECT_XTRA || xtra.sent <= 1 || xtra.sent == xtra.parts || (status != 0 && xtra.refused <= 3)) {
			say("mdm: 7: loc: response to %#x: result %u error %u\n", message, status >> 16, status & 0xffff);
		}
		if (message == loc.waiting && loc.step >= 7) {
			/* (the running session's own requests: no step to move on) */
			loc.waiting = 0;
			if (message == LOC_GET_SUPPORTED_MSGS) {
				unsigned count = 0;

				for (unsigned i = 0; i < (unsigned)loc_msgs.bytes * 8; i++) {
					count += loc_msgs.mask[i / 8] >> (i % 8) & 1;
				}
				say("mdm: 7: loc: LOC has %u messages (%u bytes of bits): INJECT_PREDICTED_ORBITS 0x35 %s, INJECT_XTRA_DATA "
				    "0xa7 %s, INJECT_UTC_TIME 0x38 %s, INJECT_POSITION 0x39 %s\n", count, loc_msgs.bytes,
				    loc_supports(LOC_INJECT_PREDICTED) ? "yes" : "NO", loc_supports(LOC_INJECT_XTRA_DATA) ? "yes" : "NO",
				    loc_supports(LOC_INJECT_UTC_TIME) ? "yes" : "NO", loc_supports(0x39) ? "yes" : "NO");
				return 0;
			}
			if (message == DMS_GET_SERIAL_NUMBERS) {
				say("mdm: 7: dms: serial numbers: result %u error %u; IMEI %s: %u characters, Luhn check digit %s "
				    "(the number itself is not said)\n", status >> 16, status & 0xffff, loc.imei_len ? "READ" : "not given",
				    loc.imei_len, loc.imei_luhn ? "RIGHT" : "wrong or absent");
				return 0;
			}
			if (message == DMS_GET_OPERATING_MODE) {
				if (loc.retries <= 3 || loc.retries % 5 == 0) {
					say("mdm: 7: loc: DMS (again, %u): operating mode %u\n", loc.retries, loc.opmode);
				}
				if (loc.opmode != loc.opmode_wanted) {
					uint8_t t[8];

					return loc_send_to(loc.dms_node, loc.dms_port, DMS_SET_OPERATING_MODE, t, loc_tlv(t, 0x01, loc.opmode_wanted, 1));
				}
				say("mdm: 7: loc: DMS: THE MODEM IS IN OPERATING MODE %u NOW (after %u tries)\n", loc.opmode, loc.retries);
			} else if (message == DMS_SET_OPERATING_MODE && (loc.retries <= 3 || loc.retries % 5 == 0 || status == 0)) {
				say("mdm: 7: loc: DMS set mode %u (again): result %u error %u\n", loc.opmode_wanted, status >> 16, status & 0xffff);
			}
			return 0;
		}
		if (message == loc.waiting) {
			loc.waiting = 0;
			loc.step++;
			if (message == DMS_GET_OPERATING_MODE) {
				say("mdm: 7: loc: DMS: the modem is in operating mode %u\n", loc.opmode);
				if (loc.opmode == loc.opmode_wanted) {
					loc.step++;                     /* (already as wanted: no SET) */
				}
			}
			if (loc.step == 7) {
				say("mdm: 7: loc: STARTED (%s)\n", status == 0 ? "accepted" : "REFUSED");
			}
		}
		return 0;
	}
	gnss_update(message, d + 7, end, status);       /* (indications only: the responses returned above) */
	if (message == LOC_POSITION_REPORT) {
		loc.reports++;
		loc.last_status = status;
		if (status == 3 && loc.step >= 7) {
			loc.restart_start = true;               /* (a timeout ends the session: loc_running starts another) */
		}
		if (have_lat && have_unc && status == 0) {
			uint32_t m = loc_f32_metres(unc_bits);

			loc.fixes++;
			loc.done_fixes++;
			loc.best_m = m < loc.best_m ? m : loc.best_m;
			loc.best_done_m = m < loc.best_done_m ? m : loc.best_done_m;
			if (loc.done_fixes == 1) {
				loc.first_done_ms = (uint32_t)since_reset_ms();
			}
			if (loc.done_fixes <= 5 || loc.done_fixes % 30 == 0) {
				say("mdm: 7: loc: A FIX (%u so far, status 0): accuracy %u m, %llu ms after the reset (the position itself "
				    "is not said)\n", loc.done_fixes, m, since_reset_ms());
			}
		} else if (have_lat && have_unc && status == 1) {
			uint32_t m = loc_f32_metres(unc_bits);

			loc.fixes++;                            /* (positions of either kind, as kern.hakios.gnss counts them) */
			if (m < loc.best_m) {
				/* (said when a quarter better: an estimate closing in second by second would fill the log) */
				if (loc.said_m == UINT32_MAX || m < loc.said_m / 4 * 3) {
					loc.said_m = m;
					say("mdm: 7: loc: a position IN PROGRESS (status 1), accuracy %u m now, report %u, %llu ms after the "
					    "reset\n", m, loc.reports, since_reset_ms());
				}
				loc.best_m = m;
			} else if (loc.fixes <= 3 || loc.fixes % 60 == 0) {
				say("mdm: 7: loc: positions in progress: %u, this one %u m (best %u m)\n", loc.fixes, m, loc.best_m);
			}
		} else if (loc.reports <= 10 || loc.reports % 30 == 0) {
			say("mdm: 7: loc: position report %u: status %u (0 done, 1 in progress, 3 timeout, 7 engine locked), no fix\n",
			    loc.reports, status);
		}
		return 0;
	}
	if (message == LOC_SV_INFO) {
		unsigned heard = 0, tracked = 0, strong = 0;
		uint32_t best = 0;

		loc.sv_infos++;
		if (sats > loc.most_sats) {
			loc.most_sats = sats;
		}
		for (unsigned i = 0; i < gnss.sat_count; i++) {
			uint32_t snr = loc_f32_metres(gnss.sat[i].snr_bits);     /* (whole dB-Hz) */

			heard += snr >= 1;
			strong += snr >= 25;
			tracked += gnss.sat[i].status == 3;
			best = snr > best ? snr : best;
		}
		loc.most_heard = heard > loc.most_heard ? heard : loc.most_heard;
		loc.most_tracked = tracked > loc.most_tracked ? tracked : loc.most_tracked;
		loc.best_snr = best > loc.best_snr ? best : loc.best_snr;
		if (loc.sv_infos <= 3 || loc.sv_infos % 30 == 0) {
			say("mdm: 7: loc: satellites in view: %u (most so far %u); with a signal %u, of them >= 25 dB-Hz %u, tracked "
			    "%u; best SNR %u dB-Hz (best so far %u)\n", sats, loc.most_sats, heard, strong, tracked, best, loc.best_snr);
		}
		return 0;
	}
	if (message == LOC_INJECT_XTRA) {
		/* (a part's own indication: only a status other than 0 said, five at most) */
		static unsigned bad;

		if (status != 0 && bad++ < 5) {
			say("mdm: 7: loc: XTRA part's indication: status %u\n", status);
		}
		return 0;
	}
	if (loc.said++ < 40) {
		say("mdm: 7: loc: indication %#x, status %u, %u bytes\n", message, status, length);
	}
	return 0;
}

static struct {
	bool active;
	uint32_t dst_port;
	uint16_t txn, msg;
	uint8_t *rsp;
	uint32_t room, got;
} cc_wait;
static uint64_t cc_bb_active_ms;

static bool
cc_handle_qmi_wait(const struct qrtr_packet *p)
{
	if (!cc_wait.active || p->dst_port != cc_wait.dst_port || p->size < 7) {
		return false;
	}
	if ((p->payload[0] & 0x06) == 0x04) {
		return false;                   /* indication: not our reply */
	}
	if (p->payload[0] != QMI_RESPONSE) {
		return false;
	}
	uint16_t rx_txn = (uint16_t)(p->payload[1] | ((uint16_t)p->payload[2] << 8));
	uint16_t rx_msg = (uint16_t)(p->payload[3] | ((uint16_t)p->payload[4] << 8));
	if (rx_txn != cc_wait.txn || rx_msg != cc_wait.msg) {
		return false;
	}
	uint32_t cp = p->size <= cc_wait.room ? p->size : cc_wait.room;
	memcpy(cc_wait.rsp, p->payload, cp);
	cc_wait.got = cp;
	return true;
}

static int
ipcr_handle(const uint8_t *bytes, uint32_t length)
{
	struct qrtr_packet p;
	struct qrtr_server s;
	uint8_t out[64];
	static unsigned unknown_data_logs;

	if (!qrtr_parse(bytes, length, &p)) {
		say("mdm: 6: %u bytes that are no QRTR packet (%02x %02x %02x %02x)\n", length, length > 0 ? bytes[0] : 0,
		    length > 1 ? bytes[1] : 0, length > 2 ? bytes[2] : 0, length > 3 ? bytes[3] : 0);
		return 0;
	}
	/* (3d, voice_qrtr_fwd) a datagram (or its flow control) for the audio DSP's node: across, untouched */
	if (hakios_adsp_fwd_node() != 0 && p.dst_node == hakios_adsp_fwd_node() &&
	    (p.type == QRTR_TYPE_DATA || p.type == QRTR_TYPE_RESUME_TX || p.type == QRTR_TYPE_DEL_CLIENT) &&
	    (hakios_qrtr_fwd_on() || (hakios_servreg_fwd_on() && p.type == QRTR_TYPE_DATA &&
	    (hakios_adsp_is_servreg(p.dst_node, p.dst_port) || hakios_mdm_is_servreg(p.src_node, p.src_port))))) {
		if (hakios_adsp_fwd_queue(p.type, p.src_node, p.src_port, p.confirm_rx, p.dst_node, p.dst_port, p.payload,
		    p.size) == 0) {
			fwd_from_mdm++;
		} else {
			fwd_from_mdm_dropped++;
		}
		return 0;
	}
	switch (p.type) {
	case QRTR_TYPE_HELLO:
		say("mdm: 6: HELLO from node %u (QRTR version %u)\n", p.src_node, p.version);
		mdm_modem_node = p.src_node;
		mdm_hello_heard = true;
		if (hakios_qrtr_fwd_on() || hakios_servreg_fwd_on()) {
			hakios_mdm_fwd_sync_request();
		}
		return tftp_announce();
	case QRTR_TYPE_NEW_SERVER:
	case QRTR_TYPE_DEL_SERVER:
		if (!qrtr_server_of(&p, &s)) {
			return 0;
		}
		if (s.service == 0 && s.node == 0 && s.port == 0) {
			say("mdm: 6: (the end of a list of servers)\n");
			return 0;
		}
		if (p.type == QRTR_TYPE_DEL_SERVER) {
			for (unsigned i = 0; i < server_count; ) {
				if (servers[i].service == s.service && servers[i].node == s.node && servers[i].port == s.port) {
					servers[i] = servers[--server_count];
				} else {
					i++;
				}
			}
			say("mdm: 6: GONE: service %u (%#x) version %u instance %u at node %u port %u\n",
			    s.service, s.service, s.version, s.instance, s.node, s.port);
			if ((hakios_qrtr_fwd_on() || (hakios_servreg_fwd_on() && s.service == 64u)) &&
			    hakios_adsp_fwd_node() != 0) {
				(void)hakios_adsp_fwd_queue(QRTR_TYPE_DEL_SERVER, s.node, QRTR_PORT_CTRL, 0, hakios_adsp_fwd_node(),
				    QRTR_PORT_CTRL, p.payload, QRTR_CONTROL_SIZE);
			}
			if (mdm_cc) {
				umi_bb_del_server(s.service, s.node, s.port);
			}
			return 0;
		}
		/* (the router sends its whole list again and again: each service said and kept once) */
		for (unsigned i = 0; i < server_count; i++) {
			if (servers[i].service == s.service && servers[i].instance == s.instance && servers[i].node == s.node &&
			    servers[i].port == s.port) {
				return 0;
			}
		}
		say("mdm: 6: NEW service %u (%#x) version %u instance %u at node %u port %u%s\n",
		    s.service, s.service, s.version, s.instance, s.node, s.port,
		    s.service == QRTR_SERVICE_LOC ? ": LOCATION (QMI LOC)" : "");
		if ((hakios_qrtr_fwd_on() || (hakios_servreg_fwd_on() && s.service == 64u)) &&
		    hakios_adsp_fwd_node() != 0) {
			(void)hakios_adsp_fwd_queue(QRTR_TYPE_NEW_SERVER, s.node, QRTR_PORT_CTRL, 0, hakios_adsp_fwd_node(),
			    QRTR_PORT_CTRL, p.payload, QRTR_CONTROL_SIZE);
		}
		if (server_count < MDM_SERVERS) {
			servers[server_count++] = s;
		}
		if (mdm_cc) {
			umi_bb_new_server(s.service, s.version | (s.instance << 8), s.node, s.port);
		}
		if ((!mdm_cc || loc.wanted) && s.service == QRTR_SERVICE_LOC && !loc.found) {
			loc.found = true;
			loc.node = s.node;
			loc.port = s.port;
		}
		if ((!mdm_cc || loc.wanted) && s.service == DMS_SERVICE && !loc.dms_found) {
			loc.dms_found = true;
			loc.dms_node = s.node;
			loc.dms_port = s.port;
		}
		return 0;
	case QRTR_TYPE_NEW_LOOKUP: {
		uint32_t wanted_svc = p.size >= QRTR_CONTROL_SIZE ? qrtr_le32(p.payload + 4) : 0;
		uint32_t wanted_inst = p.size >= QRTR_CONTROL_SIZE ? qrtr_le32(p.payload + 8) : 0;

		say("mdm: 6: node %u port %u looks for service %u instance %#x\n", p.src_node, p.src_port,
		    wanted_svc, wanted_inst);
		if (mdm_lookup_count < 16) {
			mdm_lookups[mdm_lookup_count].node = p.src_node;
			mdm_lookups[mdm_lookup_count].service = wanted_svc;
			mdm_lookups[mdm_lookup_count].instance = wanted_inst;
		}
		mdm_lookup_count++;
		if (hakios_qrtr_fwd_on() || (hakios_servreg_fwd_on() && wanted_svc == 64u)) {
			fwd_announce_dsp_services(p.src_node, p.src_port, wanted_svc);      /* (3d) the DSP's, if it has it */
		}
		if (mdm_cc) {
			(void)host_announce_to(p.src_node, p.src_port, wanted_svc == 0 ? ~0u : wanted_svc);
		}
		return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_NEW_SERVER, QRTR_OUR_NODE, QRTR_PORT_CTRL, p.src_node,
		    p.src_port, (const uint8_t[QRTR_CONTROL_SIZE]){ QRTR_TYPE_NEW_SERVER }, QRTR_CONTROL_SIZE, false));
	}
	case QRTR_TYPE_DATA: {
		int err = 0;

		if (p.dst_port == TFTP_PORT) {
			err = tftp_packet(&p);
		} else if (mdm_cc && p.dst_port == SERVREG_PORT) {
			err = servreg_packet(&p);
		} else if (p.dst_port == LOC_PORT) {
			err = loc_packet(&p);
		} else if (mdm_cc && cc_handle_qmi_wait(&p)) {
			err = 0;
		} else if (mdm_cc && umi_bb_qrtr(p.dst_port, p.src_node, p.src_port, p.payload, p.size)) {
			cc_bb_active_ms = since_reset_ms();
			err = 0;
		} else if (unknown_data_logs++ < 32) {
			say("mdm: 6: data from %u:%u to port %#x, %u bytes (no listener)%s\n", p.src_node, p.src_port,
			    p.dst_port, p.size, p.confirm_rx ? "; RESUME_TX sent" : "");
		}
		if (err != 0 || !p.confirm_rx) {
			return err;
		}
		if (p.confirm_rx) {
			uint8_t resume[QRTR_CONTROL_SIZE] = { 0 };

			qrtr_put32(resume, QRTR_TYPE_RESUME_TX);
			qrtr_put32(resume + 4, QRTR_OUR_NODE);
			qrtr_put32(resume + 8, p.dst_port);
			return ipcr_send(out, qrtr_make(out, sizeof(out), QRTR_TYPE_RESUME_TX, QRTR_OUR_NODE, p.dst_port, p.src_node,
			    p.src_port, resume, QRTR_CONTROL_SIZE, false));
		}
		return 0;
	}
	default:
		say("mdm: 6: control %u from %u:%u (%u bytes)\n", p.type, p.src_node, p.src_port, p.size);
		return 0;
	}
}

/*
 * ---- the EFS channels (10 to the modem, 11 from it): the SDX55's remote file system over Sahara ----
 * (2026-11-14) 103 s into the first GNSS session every register read all ones: the modem had restarted. The OnePlus 8
 * Pro port names the cause: the modem's application processor (remotefs_sahara.c) talks Sahara to the host on these
 * channels about 75-100 s after the mission begins -- HELLO, then memory debug (the host is to read its EFS image and
 * keep it: Qualcomm's ks -m) -- and with nobody answering it gives up with "ssr:AP:remotefs_sahara.c:850". So it is
 * answered as theirs does: HELLO_RESP, the table read, each region read in 4 KB pieces and COUNTED AND THROWN AWAY
 * (an EFS holds the IMEI: nothing of it is said or kept, nothing written anywhere), then RESET.
 */
#define EFS_TO_DEVICE           10
#define EFS_FROM_DEVICE         11
#define EFS_EVENT_RING          1               /* (step 4's known channels: 10/11 on event ring 1) */
#define EFS_ELEMENTS            16
#define EFS_SLOT                0x2000
#define EFS_QUEUE               8
#define EFS_PIECE               0x1000u

static struct {
	unsigned head, tail, dropped;
	uint32_t length[EFS_QUEUE];
	uint8_t packet[EFS_QUEUE][EFS_SLOT];
} efsq;

enum { EFS_IDLE, EFS_TABLE, EFS_REGION };
static struct {
	int state;
	bool is64, open;
	uint32_t want, got, table_length;
	uint8_t table[1024];
	uint64_t base[16], length[16], done, piece, bytes;
	unsigned entries, entry, sessions, regions, said;
} efs;

static void
efs_received(__unused void *context, __unused unsigned channel, const uint8_t *bytes, uint32_t length, __unused bool end)
{
	unsigned slot = efsq.tail % EFS_QUEUE;

	if (efsq.tail - efsq.head == EFS_QUEUE || length > EFS_SLOT) {
		efsq.dropped++;
		return;
	}
	memcpy(efsq.packet[slot], bytes, length);
	efsq.length[slot] = length;
	efsq.tail++;
}

static int
efs_send(const uint32_t *words, uint32_t length)
{
	uint8_t b[0x30];

	for (uint32_t i = 0; i < length / 4; i++) {
		qrtr_put32(b + 4 * i, words[i]);
	}
	return alioth_mhi_send(&mhi, EFS_TO_DEVICE, b, length, true, 2000);
}

static int
efs_read(uint64_t address, uint64_t length)
{
	if (efs.is64) {
		const uint32_t w[6] = { 0x11, 0x20, (uint32_t)address, (uint32_t)(address >> 32), (uint32_t)length,
			                (uint32_t)(length >> 32) };   /* MEM_READ64 */
		uint32_t padded[8] = { w[0], w[1], w[2], w[3], w[4], w[5], 0, 0 };

		return efs_send(padded, 0x20);
	} else {
		const uint32_t w[4] = { 0x0a, 0x10, (uint32_t)address, (uint32_t)length };   /* MEM_READ */

		return efs_send(w, 0x10);
	}
}

/* the next piece of the region being read, or the next region, or the end of the session */
static int
efs_next(void)
{
	while (efs.entry < efs.entries) {
		uint64_t left = efs.length[efs.entry] - efs.done;

		if (left == 0) {
			efs.entry++;
			efs.done = 0;
			continue;
		}
		efs.piece = left > EFS_PIECE ? EFS_PIECE : left;
		efs.want = (uint32_t)efs.piece;
		efs.got = 0;
		efs.state = EFS_REGION;
		return efs_read(efs.base[efs.entry] + efs.done, efs.piece);
	}
	{
		const uint32_t reset[2] = { 0x07, 0x08 };     /* RESET */

		say("mdm: 6: efs: memory debug %u done: %u regions, %llu bytes read and thrown away\n", efs.sessions, efs.regions,
		    efs.bytes);
		efs.state = EFS_IDLE;
		return efs_send(reset, 8);
	}
}

static int
efs_packet(const uint8_t *p, uint32_t length)
{
	uint32_t cmd;

	if (efs.state == EFS_TABLE || efs.state == EFS_REGION) {
		uint32_t take = length < efs.want - efs.got ? length : efs.want - efs.got;

		if (efs.state == EFS_TABLE && efs.got < sizeof(efs.table)) {
			memcpy(efs.table + efs.got, p, take < sizeof(efs.table) - efs.got ? take : sizeof(efs.table) - efs.got);
		}
		efs.got += take;
		if (efs.state == EFS_REGION) {
			efs.bytes += take;
		}
		if (efs.got < efs.want) {
			return 0;
		}
		if (efs.state == EFS_TABLE) {
			uint32_t entry_size = efs.is64 ? 64 : 52;

			efs.entries = efs.table_length / entry_size;
			efs.entries = efs.entries > 16 ? 16 : efs.entries;
			for (unsigned i = 0; i < efs.entries; i++) {
				const uint8_t *e = efs.table + i * entry_size;

				if (efs.is64) {
					efs.base[i] = (uint64_t)loc_le32(e + 8) | (uint64_t)loc_le32(e + 12) << 32;
					efs.length[i] = (uint64_t)loc_le32(e + 16) | (uint64_t)loc_le32(e + 20) << 32;
				} else {
					efs.base[i] = loc_le32(e + 4);
					efs.length[i] = loc_le32(e + 8);
				}
				say("mdm: 6: efs: region %u: %llu bytes\n", i, efs.length[i]);
			}
			efs.regions = efs.entries;
			efs.entry = 0;
			efs.done = 0;
		} else {
			efs.done += efs.piece;
		}
		return efs_next();
	}
	if (length < 8) {
		return 0;
	}
	cmd = loc_le32(p);
	if (efs.said++ < 20) {
		say("mdm: 6: efs: Sahara command %#x, %u bytes\n", cmd, length);
	}
	switch (cmd) {
	case 0x01: {                                    /* HELLO: answered with its own mode */
		const uint32_t reply[12] = { 0x02, 0x30, 2, 1, 0, length >= 24 ? loc_le32(p + 20) : 0, 0, 0, 0, 0, 0, 0 };

		return efs_send(reply, 0x30);
	}
	case 0x09:                                      /* MEM_DEBUG: table address, length */
	case 0x10: {                                    /* MEM_DEBUG64 */
		uint64_t address, table_length;

		efs.is64 = cmd == 0x10;
		if (length < (efs.is64 ? 24u : 16u)) {
			return 0;
		}
		address = efs.is64 ? ((uint64_t)loc_le32(p + 12) << 32 | loc_le32(p + 8)) : loc_le32(p + 8);
		table_length = efs.is64 ? ((uint64_t)loc_le32(p + 20) << 32 | loc_le32(p + 16)) : loc_le32(p + 12);
		efs.sessions++;
		efs.table_length = table_length > sizeof(efs.table) ? (uint32_t)sizeof(efs.table) : (uint32_t)table_length;
		efs.want = efs.table_length;
		efs.got = 0;
		efs.bytes = 0;
		efs.state = EFS_TABLE;
		say("mdm: 6: efs: memory debug %u (%s): a table of %llu bytes\n", efs.sessions, efs.is64 ? "64-bit" : "32-bit",
		    table_length);
		return efs_read(address, efs.table_length);
	}
	case 0x08:                                      /* RESET_RESP */
		say("mdm: 6: efs: reset answered\n");
		return 0;
	default:
		return 0;
	}
}

/* ---- mdm_cc: CommCenter AppleBaseband + QMAP (IP_HW0) bridge (ported from hakios-thyme) ---------------- */

#define IPHW_TO_DEVICE          100u
#define IPHW_FROM_DEVICE        101u
#define IPHW_ELEMENTS           256u
#define IPHW_PACKET             32768u

static bool iphw_open, iphw_tx_open, iphw_rx_open;
static uint64_t iphw_tx_count, iphw_rx_count, iphw_drop_count;
static uint64_t iphw_first_tx_ms;
static bool iphw_no_rx_said;
static uint8_t iphw_rx_buf[IPHW_PACKET], iphw_tx_buf[IPHW_PACKET];
static uint32_t iphw_rx_partial;
static bool iphw_rx_skip;

/* IP_CTRL, channels 18/19: the host's DTR/RTS state to the modem (Linux mhi_wwan_ctrl). */
#define IPCTL_TO_DEVICE         18u
#define IPCTL_FROM_DEVICE       19u
#define IPCTL_EVENT_RING        2u
#define IPCTL_ELEMENTS          16u
#define IPCTL_SLOT              256u
static bool ipctl_tx_open, ipctl_rx_open;
static uint32_t ipctl_rx_count;

static void
ipctl_received(__unused void *context, __unused unsigned channel, __unused const uint8_t *bytes, __unused uint32_t length,
    __unused bool end)
{
	ipctl_rx_count++;
}

/* struct mhi_dtr_ctrl_msg (Linux mhi_wwan_ctrl.c): preamble 'CTRL', host-state id 0x10, the data
 * channel's UL id, size 4, and the TIOCM bits mapped to DTR bit 0 / RTS bit 1. */
static int
ipctl_dtr(uint32_t bits)
{
	uint8_t msg[20];
	const uint32_t words[5] = { 0x4C525443u, 0x10u, IPHW_TO_DEVICE, 4u, bits };

	if (!ipctl_tx_open) {
		return -1;
	}
	for (unsigned i = 0; i < 5; i++) {
		msg[i * 4] = (uint8_t)words[i];
		msg[i * 4 + 1] = (uint8_t)(words[i] >> 8);
		msg[i * 4 + 2] = (uint8_t)(words[i] >> 16);
		msg[i * 4 + 3] = (uint8_t)(words[i] >> 24);
	}
	return alioth_mhi_send(&mhi, IPCTL_TO_DEVICE, msg, sizeof msg, true, 0);
}

static struct {
	uint16_t primary_gw, secondary_gw;
	unsigned card_present;
	unsigned ready_slot, logical_aid_len;
	uint8_t logical_aid[32];
} cc_uim_state;
static bool cc_dms_warmed, cc_uim_dig_switched;

void
umi_modem_wake(void)
{
	os_atomic_inc(&mdm_wake_seq, relaxed);
	thread_wakeup((event_t)&mdm_irqs);
}

int
umi_modem_state(void)
{
	return __atomic_load_n(&mdm_link_state, __ATOMIC_ACQUIRE);
}

int
umi_modem_bringing_up(void)
{
	return (int)__atomic_load_n(&mdm_bringing_up, __ATOMIC_ACQUIRE);
}

int
umi_modem_restart(void)
{
	if (!mdm_cc || umi_modem_state() != 2 || mdm_restart_count >= MDM_MAX_RESTARTS || mdm_quiescing) {
		return 0;
	}
	__atomic_store_n(&mdm_restart_req, 1, __ATOMIC_RELEASE);
	umi_modem_wake();
	return 1;
}

unsigned
umi_modem_restarts(void)
{
	return mdm_restart_count;
}

int
umi_bb_announce(uint32_t service, uint32_t version, uint32_t instance, uint32_t port)
{
	uint32_t vi = (version & 0xffu) | (instance << 8);
	int slot = -1;

	for (int i = 0; i < BB_HOST_SVCS_MAX; i++) {
		if (bb_host_svcs[i].used && bb_host_svcs[i].service == service &&
		    bb_host_svcs[i].version_instance == vi && bb_host_svcs[i].port == port) {
			slot = i;
			break;
		}
		if (!bb_host_svcs[i].used && slot < 0) {
			slot = i;
		}
	}
	if (slot < 0) {
		return ENOSPC;
	}
	bb_host_svcs[slot].used = true;
	bb_host_svcs[slot].service = service;
	bb_host_svcs[slot].version_instance = vi;
	bb_host_svcs[slot].port = port;
	if (mhi.ready && mdm_hello_heard) {
		return host_announce_one(mdm_modem_node, QRTR_PORT_CTRL, service, vi, port);
	}
	return 0;
}

static void
iphw_received(__unused void *context, __unused unsigned channel, const uint8_t *bytes, uint32_t length, bool end)
{
	if (iphw_rx_partial == 0 && !iphw_rx_skip && length > IPHW_PACKET) {
		iphw_rx_skip = true;
	}
	if (!iphw_rx_skip) {
		if (iphw_rx_partial + length <= IPHW_PACKET) {
			memcpy(iphw_rx_buf + iphw_rx_partial, bytes, length);
			iphw_rx_partial += length;
		} else {
			iphw_rx_skip = true;
		}
	}
	if (!end) {
		return;
	}
	if (iphw_rx_skip) {
		iphw_drop_count++;
		iphw_rx_partial = 0;
		iphw_rx_skip = false;
		return;
	}
	uint32_t rx_len = iphw_rx_partial, at = 0;

	iphw_rx_partial = 0;
	while (at + 4 <= rx_len) {
		uint32_t pad = iphw_rx_buf[at] & 0x3fu;
		bool cmd = (iphw_rx_buf[at] & 0xc0u) != 0;
		uint8_t mux = iphw_rx_buf[at + 1];
		uint32_t pkt = ((uint32_t)iphw_rx_buf[at + 2] << 8) | iphw_rx_buf[at + 3];

		if (pkt == 0 || pad > pkt || at + 4 + pkt > rx_len) {
			iphw_drop_count++;
			break;
		}
		if (!cmd) {
			static uint32_t rx_said;
			if (rx_said++ < 4u)
				mdm_milestone("IP_HW0 rx mux %u len %u pad %u", mux, pkt - pad, pad);
			if (umi_bb_data_input(mux, iphw_rx_buf + at + 4, pkt - pad)) {
				iphw_rx_count++;
			} else {
				iphw_drop_count++;
			}
			cc_bb_active_ms = since_reset_ms();
		}
		at += 4 + pkt;
	}
}

/* sat-diag full4: gated activation AFTER cellular ready (bridge live + IP_HW0 up + 15 s),
 * before any call, so the ADSP voice session is created with the satellite already up.
 * Full3 armed at conversation: HELLO/CTXT/START_CHAN 50/51 rc=0 but mailbox zero --
 * session created before satellite. Conversation call remains fallback. voice_sat=1 only. */
void
hakios_mdm_sat_arm(const char *reason)
{
	uint32_t want = 0;
	if (!PE_parse_boot_argn("voice_sat", &want, sizeof(want)) || want == 0) {
		say("mdm: sat: voice_sat off, satellite not armed (%s)\n", reason);
		return;
	}
	if (__atomic_load_n(&mdm_sat_active, __ATOMIC_ACQUIRE) != 0) {
		say("mdm: sat: already armed, ignoring trigger (%s)\n", reason);
		return;
	}
	say("mdm: sat: arming satellite: %s (voice_sat=1, %llu ms after reset)\n", reason, since_reset_ms());
	__atomic_store_n(&mdm_sat_active, 1u, __ATOMIC_RELEASE);
	say("mdm: sat: state at arm: ready %d, mhi.ready %d, poisoned %d, ee %u, quiescing %d\n",
	    hakios_mdm_sat_ready() ? 1 : 0, mhi.ready ? 1 : 0, mhi.poisoned ? 1 : 0, mhi.ee, mdm_quiescing ? 1 : 0);
	hakios_adsp_mhi_sat_notify();
	hakios_voice_early_kick(); /* full8: retry early mailbox now satellite is up */
}

bool
hakios_mdm_sat_ready(void)
{
	return __atomic_load_n(&mdm_sat_active, __ATOMIC_ACQUIRE) != 0 && !mdm_quiescing && mhi.ready && !mhi.poisoned &&
	       mhi.ee == ALIOTH_MHI_EE_AMSS;
}

static int
sat_submit_req(bool is_ctxt, bool is_er, unsigned cmd, unsigned id, uint64_t base, uint64_t size)
{
	int err = ENOTCONN;

	lck_mtx_lock(&mdm_sat_lock);
	while (mdm_sat_req.busy && hakios_mdm_sat_ready()) {
		assert_wait_timeout((event_t)&mdm_sat_req, THREAD_UNINT, 20, NSEC_PER_MSEC);
		lck_mtx_unlock(&mdm_sat_lock);
		(void)thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&mdm_sat_lock);
	}
	if (!hakios_mdm_sat_ready() || mdm_sat_req.busy) {
		lck_mtx_unlock(&mdm_sat_lock);
		return ENOTCONN;
	}
	mdm_sat_req.busy = true;
	mdm_sat_req.done = false;
	mdm_sat_req.is_ctxt = is_ctxt;
	mdm_sat_req.is_er = is_er;
	mdm_sat_req.cmd = cmd;
	mdm_sat_req.id = id;
	mdm_sat_req.base = base;
	mdm_sat_req.size = size;
	mdm_sat_req.error = EIO;
	__atomic_store_n(&mdm_sat_pending, 1u, __ATOMIC_RELEASE);
	umi_modem_wake();
	for (unsigned ms = 0; ms < 10000 && !mdm_sat_req.done && hakios_mdm_sat_ready(); ms += 20) {
		assert_wait_timeout((event_t)&mdm_sat_req, THREAD_UNINT, 20, NSEC_PER_MSEC);
		lck_mtx_unlock(&mdm_sat_lock);
		(void)thread_block(THREAD_CONTINUE_NULL);
		lck_mtx_lock(&mdm_sat_lock);
	}
	if (mdm_sat_req.done) {
		err = mdm_sat_req.error;
	} else {
		__atomic_store_n(&mdm_sat_pending, 0u, __ATOMIC_RELEASE);
		err = ETIMEDOUT;
	}
	mdm_sat_req.busy = false;
	lck_mtx_unlock(&mdm_sat_lock);
	thread_wakeup((event_t)&mdm_sat_req);
	return err;
}

int
hakios_mdm_sat_update_ctxt(bool is_er, unsigned id, uint64_t ctxt_base, uint64_t ctxt_size)
{
	return sat_submit_req(true, is_er, 0, id, ctxt_base, ctxt_size);
}

int
hakios_mdm_sat_chan_cmd(unsigned cmd, unsigned channel)
{
	return sat_submit_req(false, false, cmd, channel, 0, 0);
}

/* Executed exclusively on mdm_thread so host->commands / contexts are never raced across threads. */
static void
sat_service(void)
{
	bool is_ctxt, is_er;
	unsigned cmd, id;
	uint64_t base, size;
	int err;

	if (!__atomic_load_n(&mdm_sat_pending, __ATOMIC_ACQUIRE)) {
		return;
	}
	lck_mtx_lock(&mdm_sat_lock);
	if (!mdm_sat_req.busy || mdm_sat_req.done) {
		__atomic_store_n(&mdm_sat_pending, 0u, __ATOMIC_RELEASE);
		lck_mtx_unlock(&mdm_sat_lock);
		return;
	}
	is_ctxt = mdm_sat_req.is_ctxt;
	is_er = mdm_sat_req.is_er;
	cmd = mdm_sat_req.cmd;
	id = mdm_sat_req.id;
	base = mdm_sat_req.base;
	size = mdm_sat_req.size;
	lck_mtx_unlock(&mdm_sat_lock);

	err = is_ctxt ? alioth_mhi_offload_context(&mhi, is_er, id, base, size) : alioth_mhi_offload_command(&mhi, cmd, id);
	if (id < 128) { sat_seen[id].last_rc = err;
		if (is_ctxt) sat_seen[id].ctxt++;
		else if (cmd == ALIOTH_MHI_CMD_START) sat_seen[id].start++;
		else if (cmd == ALIOTH_MHI_CMD_STOP) sat_seen[id].stop++;
		else if (cmd == ALIOTH_MHI_CMD_RESET) sat_seen[id].reset++; }
	if (is_ctxt) {
		say("mdm: sat: CTXT_UPDATE %s %u base %#llx size %llu -> rc %d\n", is_er ? "ECA" : "CCA", id, base,
		    (unsigned long long)size, err);
	} else {
		say("mdm: sat: %s_CHAN %u -> rc %d\n",
		    cmd == ALIOTH_MHI_CMD_START ? "START" : cmd == ALIOTH_MHI_CMD_STOP ? "STOP" :
		    cmd == ALIOTH_MHI_CMD_RESET ? "RESET" : "CMD", id, err);
	}

	lck_mtx_lock(&mdm_sat_lock);
	mdm_sat_req.error = err;
	mdm_sat_req.done = true;
	__atomic_store_n(&mdm_sat_pending, 0u, __ATOMIC_RELEASE);
	lck_mtx_unlock(&mdm_sat_lock);
	thread_wakeup((event_t)&mdm_sat_req);
}

static int
cc_service_drain(unsigned *handled_out)
{
	int err;
	unsigned n = 0;

	sat_service();
	err = alioth_mhi_poll(&mhi);

	while (err == 0 && ipcr.head != ipcr.tail) {
		unsigned slot = ipcr.head++ % IPCR_QUEUE;

		err = ipcr_handle(ipcr.packet[slot], ipcr.length[slot]);
		n++;
	}
	while (err == 0 && efsq.head != efsq.tail) {
		unsigned slot = efsq.head++ % EFS_QUEUE;

		err = efs_packet(efsq.packet[slot], efsq.length[slot]);
		n++;
	}
	if (handled_out != NULL) {
		*handled_out = n;
	}
	return err;
}

static unsigned
cc_qrtr_pump(unsigned ms)
{
	uint64_t end = since_reset_ms() + ms;
	unsigned total = 0;

	while (!mdm_quiescing && !mhi.poisoned) {
		unsigned n = 0;

		if (cc_service_drain(&n) != 0) {
			break;
		}
		total += n;
		if (since_reset_ms() >= end) {
			break;
		}
		if (n == 0) {
			delay(1000);
		}
	}
	return total;
}

static bool
cc_find_service(uint32_t svc, uint32_t *node_out, uint32_t *port_out)
{
	int best = -1;

	for (unsigned i = 0; i < server_count; i++) {
		if (servers[i].service == svc && (best < 0 || servers[i].instance < servers[best].instance)) {
			best = (int)i;
		}
	}
	if (best < 0) {
		return false;
	}
	*node_out = servers[best].node;
	*port_out = servers[best].port;
	return true;
}

static uint32_t
cc_qmi_call(uint32_t src_port, uint32_t node, uint32_t port, const uint8_t *req, uint32_t req_len,
    const char *what, uint8_t *rsp, uint32_t rsp_room)
{
	uint8_t frame[QRTR_V1_HEADER + 128];

	if (req_len < 7 || QRTR_V1_HEADER + req_len > sizeof(frame)) {
		return 0;
	}
	cc_wait.active = true;
	cc_wait.dst_port = src_port;
	cc_wait.txn = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
	cc_wait.msg = (uint16_t)(req[3] | ((uint16_t)req[4] << 8));
	cc_wait.rsp = rsp;
	cc_wait.room = rsp_room;
	cc_wait.got = 0;

	if (ipcr_send(frame, qrtr_make(frame, sizeof(frame), QRTR_TYPE_DATA, QRTR_OUR_NODE, src_port, node, port,
	    req, req_len, false)) != 0) {
		cc_wait.active = false;
		return 0;
	}
	uint64_t deadline = since_reset_ms() + 5000;
	while (cc_wait.got == 0 && !mdm_quiescing && !mhi.poisoned && since_reset_ms() < deadline) {
		unsigned n = 0;

		if (cc_service_drain(&n) != 0) {
			break;
		}
		if (cc_wait.got == 0 && n == 0) {
			delay(1000);
		}
	}
	uint32_t got = cc_wait.got;

	cc_wait.active = false;
	if (got == 0) {
		say("mdm: cc: %s: timed out\n", what);
	}
	return got;
}

static void
cc_qmi_outcome(const uint8_t *qmi, uint32_t len, unsigned *result_out, unsigned *err_out)
{
	unsigned at = 7;

	*result_out = ~0u;
	*err_out = ~0u;
	if (len < 7) {
		return;
	}
	while (at + 3 <= len) {
		unsigned t = qmi[at], l = (unsigned)(qmi[at + 1] | (qmi[at + 2] << 8));

		if (at + 3 + l > len) {
			break;
		}
		if (t == 0x02 && l >= 4) {
			*result_out = (unsigned)(qmi[at + 3] | (qmi[at + 4] << 8));
			*err_out = (unsigned)(qmi[at + 5] | (qmi[at + 6] << 8));
			return;
		}
		at += 3 + l;
	}
}

static const uint8_t *
cc_qmi_rsp_tlv(const uint8_t *qmi, uint32_t len, unsigned type, uint32_t *size_out)
{
	unsigned at = 7;

	if (len < 7) {
		return NULL;
	}
	while (at + 3 <= len) {
		unsigned t = qmi[at], l = (unsigned)(qmi[at + 1] | (qmi[at + 2] << 8));

		if (at + 3 + l > len) {
			break;
		}
		if (t == type) {
			*size_out = l;
			return qmi + at + 3;
		}
		at += 3 + l;
	}
	return NULL;
}

static unsigned
cc_dms_mode(const uint8_t *qmi, uint32_t len)
{
	uint32_t sz = 0;
	const uint8_t *v = cc_qmi_rsp_tlv(qmi, len, 0x01, &sz);

	return (v != NULL && sz >= 1) ? v[0] : ~0u;
}

static unsigned
cc_dms_warmup(uint32_t node, uint32_t port, uint8_t *ans, uint32_t room)
{
	static const uint8_t event_report[] = { 0x00, 0x90, 0x00, 0x01, 0x00, 0x0c, 0x00, 0x14, 0x01, 0x00, 0x01, 0x17, 0x01, 0x00, 0x01, 0x19, 0x01, 0x00, 0x01 };
	static const uint8_t vendor_0003_pin[] = { 0x00, 0x91, 0x00, 0x03, 0x00, 0x04, 0x00, 0x12, 0x01, 0x00, 0x01 };
	static const uint8_t capabilities[] = { 0x00, 0x92, 0x00, 0x20, 0x00, 0x00, 0x00 };
	static const uint8_t vendor_005e[] = { 0x00, 0x93, 0x00, 0x5e, 0x00, 0x04, 0x00, 0x10, 0x01, 0x00, 0x01 };
	static const uint8_t ap_version[] = {
		0x00, 0x94, 0x00, 0x69, 0x00, 0x19, 0x00, 0x11, 0x16, 0x00,
		'M', 'I', 'U', 'I', 'O', 'S', '3', '.', '0', '.', '1', '0', '.', '0', '.', 'W', 'P', 'A', 'C', 'N', 'X', 'M'
	};
	static const uint8_t get_mode[] = { 0x00, 0x95, 0x00, 0x2d, 0x00, 0x00, 0x00 };
	static const uint8_t get_mfg[] = { 0x00, 0x96, 0x00, 0x21, 0x00, 0x00, 0x00 };
	static const uint8_t vendor_0003_rep[] = { 0x00, 0x97, 0x00, 0x03, 0x00, 0x08, 0x00, 0x14, 0x01, 0x00, 0x01, 0x15, 0x01, 0x00, 0x01 };
	static const struct {
		const uint8_t *msg;
		uint32_t sz;
		const char *what;
	} steps[] = {
		{ event_report, sizeof(event_report), "DMS set event report" },
		{ vendor_0003_pin, sizeof(vendor_0003_pin), "DMS vendor 0x0003 pin" },
		{ capabilities, sizeof(capabilities), "DMS get capabilities" },
		{ vendor_005e, sizeof(vendor_005e), "DMS vendor 0x005e" },
		{ ap_version, sizeof(ap_version), "DMS set AP version" },
		{ get_mode, sizeof(get_mode), "DMS get mode (warmup)" },
		{ get_mfg, sizeof(get_mfg), "DMS get mfg" },
		{ vendor_0003_rep, sizeof(vendor_0003_rep), "DMS vendor 0x0003 reports" },
	};
	unsigned mode = ~0u;

	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		uint32_t got = cc_qmi_call(CC_QMI_PORT, node, port, steps[i].msg, steps[i].sz, steps[i].what, ans, room);

		if (got != 0 && steps[i].msg == get_mode) {
			mode = cc_dms_mode(ans, got);
		}
	}
	return mode;
}

static bool
cc_dms_online(uint32_t node, uint32_t port, unsigned txn, uint8_t *ans, uint32_t room)
{
	uint8_t low[11] = { 0x00, (uint8_t)(txn + 0x10), 0x00, 0x2e, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, 0x01 };
	uint8_t set[11] = { 0x00, (uint8_t)(txn + 0x20), 0x00, 0x2e, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00 };
	unsigned res = ~0u, err = ~0u;
	uint32_t got = cc_qmi_call(CC_QMI_PORT, node, port, low, sizeof(low), "DMS LOW POWER", ans, room);

	cc_qmi_outcome(ans, got, &res, &err);
	if (got != 0 && res == 0) {
		(void)cc_qrtr_pump(2000);
	}
	got = cc_qmi_call(CC_QMI_PORT, node, port, set, sizeof(set), "DMS ONLINE", ans, room);
	cc_qmi_outcome(ans, got, &res, &err);
	return got != 0 && res == 0;
}

static void
cc_dms_early(uint32_t node, uint32_t port, uint8_t *ans, uint32_t room)
{
	uint8_t get_mode[7] = { 0x00, 0x20, 0x00, 0x2d, 0x00, 0x00, 0x00 };
	unsigned mode = ~0u;
	bool lowered = false;
	uint32_t got = cc_qmi_call(CC_QMI_PORT, node, port, get_mode, sizeof(get_mode), "DMS early get mode", ans, room);

	if (got != 0) {
		mode = cc_dms_mode(ans, got);
	}
	if (mode == 5 && !cc_dms_warmed) {
		uint8_t low[11] = { 0x00, 0x31, 0x00, 0x2e, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, 0x01 };
		unsigned res = ~0u, err = ~0u;

		got = cc_qmi_call(CC_QMI_PORT, node, port, low, sizeof(low), "DMS shutdown-window low power", ans, room);
		cc_qmi_outcome(ans, got, &res, &err);
		lowered = (got != 0 && res == 0);
	}
	if (mode != 0 && !cc_dms_warmed) {
		cc_dms_warmed = true;
		mode = cc_dms_warmup(node, port, ans, room);
	}
	if (mode == 0) {
		return;
	}
	if (lowered) {
		uint8_t set[11] = { 0x00, 0x41, 0x00, 0x2e, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00 };
		unsigned res = ~0u, err = ~0u;

		got = cc_qmi_call(CC_QMI_PORT, node, port, set, sizeof(set), "DMS online after shutdown low power", ans, room);
		cc_qmi_outcome(ans, got, &res, &err);
		if (got != 0 && res == 0) {
			return;
		}
	}
	(void)cc_dms_online(node, port, 0x21, ans, room);
}

static bool
cc_uim_parse_card_status(const uint8_t *qmi, uint32_t len)
{
	struct uim_inventory inv;
	unsigned res = ~0u, err = ~0u;
	uint32_t st_len = 0, at = 9;
	const uint8_t *st;

	memset(&cc_uim_state, 0, sizeof(cc_uim_state));
	cc_uim_state.primary_gw = UIM_NO_SESSION;
	cc_uim_state.secondary_gw = UIM_NO_SESSION;
	cc_qmi_outcome(qmi, len, &res, &err);
	if (res != 0) {
		return false;
	}
	st = cc_qmi_rsp_tlv(qmi, len, 0x10, &st_len);
	if (st == NULL || !uim_status_inventory(st, st_len, &inv)) {
		return false;
	}
	cc_uim_state.primary_gw = (uint16_t)inv.primary_gw;
	cc_uim_state.secondary_gw = (uint16_t)inv.secondary_gw;
	cc_uim_state.card_present = inv.present;
	for (unsigned slot = 0; slot < inv.slots && at + 6 <= st_len; slot++) {
		unsigned card = st[at], apps = st[at + 5];

		at += 6;
		for (unsigned a = 0; a < apps && at + 7 <= st_len; a++) {
			unsigned type = st[at], state = st[at + 1], aid = st[at + 6];
			bool complete = at + 7 + aid <= st_len;
			bool ready = complete && card == 1 && (state == 7 || state == 1) && (type == 1 || type == 2) && aid <= 32;

			if (ready) {
				if (cc_uim_state.ready_slot == 0) {
					cc_uim_state.ready_slot = slot + 1;
				}
				if (slot == 0 && cc_uim_state.logical_aid_len == 0) {
					cc_uim_state.logical_aid_len = aid;
					memcpy(cc_uim_state.logical_aid, st + at + 7, aid);
				}
			}
			at += 7 + aid + 7;
		}
	}
	say("mdm: cc: UIM slots=%u present=%u ready=%u gw=%#x ready_slot=%u aid=%u\n",
	    inv.slots, inv.present, inv.ready, cc_uim_state.primary_gw, cc_uim_state.ready_slot, cc_uim_state.logical_aid_len);
	return true;
}

static bool
cc_uim_ask_status(uint32_t node, uint32_t port, unsigned txn, unsigned tries, uint8_t *ans, uint32_t room)
{
	for (unsigned t = 0; t < tries; t++) {
		uint8_t req[7] = { 0x00, (uint8_t)(txn + t), 0x00, 0x2f, 0x00, 0x00, 0x00 };
		uint32_t got = cc_qmi_call(CC_QMI_PORT, node, port, req, sizeof(req), "UIM get card status", ans, room);

		if (got != 0 && cc_uim_parse_card_status(ans, got)) {
			return true;
		}
		if (t + 1 < tries) {
			(void)cc_qrtr_pump(3000);
		}
	}
	return false;
}

static bool
cc_uim_switch_allowed(void)
{
	int on = 1;

	PE_parse_boot_argn("pcie2_uiswitch", &on, sizeof(on));
	return on != 0 && cc_uim_state.card_present <= 1;
}

static bool
cc_uim_switch_slot(uint32_t node, uint32_t port, unsigned txn, unsigned physical, uint8_t *ans, uint32_t room)
{
	uint8_t sw[18] = { 0x00, (uint8_t)txn, 0x00, 0x46, 0x00, 0x0b, 0x00, 0x01, 0x01, 0x00, 0x01, 0x02, 0x04, 0x00, (uint8_t)physical, 0, 0, 0 };

	if (!cc_uim_switch_allowed()) {
		return false;
	}
	say("mdm: cc: UIM switching logical slot 1 -> physical slot %u\n", physical);
	return cc_qmi_call(CC_QMI_PORT, node, port, sw, sizeof(sw), "UIM switch slot", ans, room) != 0;
}

static bool
cc_uim_provision(uint32_t node, uint32_t port, unsigned txn, uint8_t *ans, uint32_t room)
{
	uint8_t pr[17 + 32];
	unsigned aid = cc_uim_state.logical_aid_len;

	if (!cc_uim_switch_allowed() || aid == 0 || aid > 32) {
		return false;
	}
	memset(pr, 0, sizeof(pr));
	pr[0] = 0x00; pr[1] = (uint8_t)txn; pr[2] = 0x00;
	pr[3] = 0x38; pr[4] = 0x00;
	pr[5] = (uint8_t)(10 + aid); pr[6] = 0x00;
	pr[7] = 0x01; pr[8] = 0x02; pr[9] = 0x00; pr[10] = 0x00; pr[11] = 0x01;
	pr[12] = 0x10; pr[13] = (uint8_t)(2 + aid); pr[14] = 0x00; pr[15] = 0x01; pr[16] = (uint8_t)aid;
	memcpy(pr + 17, cc_uim_state.logical_aid, aid);
	say("mdm: cc: UIM provisioning primary GW session (%u-byte AID)\n", aid);
	return cc_qmi_call(CC_QMI_PORT, node, port, pr, 17 + aid, "UIM provision", ans, room) != 0;
}

static bool
cc_uim_wait_ready(uint32_t node, uint32_t port, unsigned txn, unsigned tries, uint8_t *ans, uint32_t room)
{
	bool described = false;
	unsigned switches = 0;

	for (unsigned t = 0; t < tries; t++) {
		(void)cc_qrtr_pump(5000);
		described = cc_uim_ask_status(node, port, txn + t, 1, ans, room);
		if (described && (cc_uim_state.logical_aid_len != 0 || cc_uim_state.primary_gw != UIM_NO_SESSION)) {
			break;
		}
		if (described && cc_uim_state.primary_gw == UIM_NO_SESSION && cc_uim_state.logical_aid_len == 0 &&
		    cc_uim_state.ready_slot > 1 && switches < 2) {
			(void)cc_uim_switch_slot(node, port, txn + 0x10, cc_uim_state.ready_slot, ans, room);
			switches++;
		}
	}
	return described;
}

static uint32_t
cc_qmi_open(uint8_t *req, uint16_t txn, uint16_t msg)
{
	req[0] = 0x00;
	req[1] = (uint8_t)txn;
	req[2] = (uint8_t)(txn >> 8);
	req[3] = (uint8_t)msg;
	req[4] = (uint8_t)(msg >> 8);
	req[5] = 0;
	req[6] = 0;
	return 7;
}

static uint32_t
cc_qmi_put(uint8_t *req, uint32_t at, uint8_t type, const void *val, uint16_t sz)
{
	req[at] = type;
	req[at + 1] = (uint8_t)sz;
	req[at + 2] = (uint8_t)(sz >> 8);
	memcpy(req + at + 3, val, sz);
	return at + 3u + sz;
}

static void
cc_qmi_seal(uint8_t *req, uint32_t at)
{
	uint32_t b = at - 7;

	req[5] = (uint8_t)b;
	req[6] = (uint8_t)(b >> 8);
}

static void
cc_dsd_settings_client(uint8_t *ans, uint32_t room)
{
	static const struct {
		uint16_t message;
		uint8_t length;
		uint8_t tlvs[20];
	} cfg[] = {
		{ 0x0027, 7, { 0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0027, 7, { 0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0027, 7, { 0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0034, 7, { 0x12, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0065, 14, { 0x11, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00, 0x12, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00 } },
		{ 0x006d, 0, { 0 } },
		{ 0x0025, 4, { 0x13, 0x01, 0x00, 0x01 } },
		{ 0x0038, 4, { 0x15, 0x01, 0x00, 0x01 } },
		{ 0x0047, 0, { 0 } },
		{ 0x004f, 0, { 0 } },
		{ 0x0038, 4, { 0x18, 0x01, 0x00, 0x01 } },
		{ 0x0065, 7, { 0x10, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0069, 12, { 0x10, 0x01, 0x00, 0x01, 0x11, 0x01, 0x00, 0x01, 0x12, 0x01, 0x00, 0x01 } },
		{ 0x0068, 0, { 0 } },
		{ 0x0068, 0, { 0 } },
		{ 0x0038, 8, { 0x1e, 0x01, 0x00, 0x01, 0x1f, 0x01, 0x00, 0x01 } },
		{ 0x0068, 0, { 0 } },
	}, sta[] = {
		{ 0x0027, 7, { 0x01, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00 } },
		{ 0x0038, 12, { 0x15, 0x01, 0x00, 0x01, 0x18, 0x01, 0x00, 0x01, 0x1a, 0x01, 0x00, 0x01 } },
		{ 0x0024, 0, { 0 } },
		{ 0x0025, 0, { 0 } },
		{ 0x0047, 0, { 0 } },
		{ 0x0025, 4, { 0x10, 0x01, 0x00, 0x00 } },
		{ 0x0024, 0, { 0 } },
		{ 0x0025, 4, { 0x10, 0x01, 0x00, 0x01 } },
		{ 0x0024, 0, { 0 } },
	};
	uint32_t node = 0, port = 0;

	if (!cc_find_service(0x2au, &node, &port)) {
		uint8_t lframe[QRTR_V1_HEADER + QRTR_CONTROL_SIZE];
		const uint32_t lmsg[5] = { QRTR_TYPE_NEW_LOOKUP, 0x2au, 1u, 0u, 0u };

		(void)ipcr_send(lframe, qrtr_make(lframe, sizeof(lframe), QRTR_TYPE_NEW_LOOKUP, QRTR_OUR_NODE, CC_DSD_CFG_PORT,
		    QRTR_NODE_BCAST, QRTR_PORT_CTRL, lmsg, sizeof(lmsg), false));
		(void)cc_qrtr_pump(800);
		if (!cc_find_service(0x2au, &node, &port)) {
			return;
		}
	}
	for (unsigned i = 0, silent = 0; i < sizeof(cfg) / sizeof(cfg[0]); i++) {
		uint8_t req[64];
		uint32_t at = cc_qmi_open(req, (uint16_t)(0x1600 + i), cfg[i].message);

		if (cfg[i].length != 0) {
			memcpy(req + at, cfg[i].tlvs, cfg[i].length);
			at += cfg[i].length;
		}
		cc_qmi_seal(req, at);
		if (cc_qmi_call(CC_DSD_CFG_PORT, node, port, req, at, "DSD settings cfg", ans, room) != 0) {
			silent = 0;
		} else if (++silent >= 3) {
			break;
		}
	}
	for (unsigned i = 0, silent = 0; i < sizeof(sta) / sizeof(sta[0]); i++) {
		uint8_t req[64];
		uint32_t at = cc_qmi_open(req, (uint16_t)(0x1700 + i), sta[i].message);

		if (sta[i].length != 0) {
			memcpy(req + at, sta[i].tlvs, sta[i].length);
			at += sta[i].length;
		}
		cc_qmi_seal(req, at);
		if (cc_qmi_call(CC_DSD_STA_PORT, node, port, req, at, "DSD settings sta", ans, room) != 0) {
			silent = 0;
		} else if (++silent >= 3) {
			break;
		}
	}
}

static void
cc_dsd_arm(uint8_t *ans, uint32_t room)
{
	uint32_t node = 0, port = 0, at;
	uint8_t req[32];
	static const uint8_t on = 1, off = 0;

	if (!cc_find_service(0x2au, &node, &port)) {
		return;
	}
	at = cc_qmi_open(req, 0x1df, 0x0025);
	at = cc_qmi_put(req, at, 0x10, &on, 1);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD status change 1", ans, room);

	at = cc_qmi_open(req, 0x1e0, 0x0069);
	at = cc_qmi_put(req, at, 0x10, &off, 1);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD 0x0069 zero", ans, room);

	at = cc_qmi_open(req, 0x1e1, 0x0025);
	at = cc_qmi_put(req, at, 0x10, &off, 1);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD status change 0", ans, room);

	at = cc_qmi_open(req, 0x1e2, 0x0024);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD get system status", ans, room);

	at = cc_qmi_open(req, 0x1e3, 0x0069);
	at = cc_qmi_put(req, at, 0x10, &on, 1);
	at = cc_qmi_put(req, at, 0x11, &on, 1);
	at = cc_qmi_put(req, at, 0x12, &on, 1);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD 0x0069 ones", ans, room);

	at = cc_qmi_open(req, 0x1e4, 0x0068);
	cc_qmi_seal(req, at);
	(void)cc_qmi_call(CC_DSD_ARM_PORT, node, port, req, at, "DSD get 0x0068", ans, room);
}

static int
cc_data_link(uint32_t wda_node, uint32_t wda_port, uint32_t *dl_max_out)
{
	static const uint8_t wda_req[] = {
		0x00, 0x01, 0x00, 0x20, 0x00, 0x2e, 0x00,
		0x11, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00,
		0x12, 0x04, 0x00, 0x05, 0x00, 0x00, 0x00,
		0x13, 0x04, 0x00, 0x05, 0x00, 0x00, 0x00,
		0x15, 0x04, 0x00, 0x20, 0x00, 0x00, 0x00,
		0x16, 0x04, 0x00, 0x00, 0x80, 0x00, 0x00,
		0x17, 0x08, 0x00, 0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
	};
	uint8_t ans[256];
	uint32_t got, proto = 0, ul = 0, dl = 0, dl_max = 0;
	unsigned res = ~0u, qerr = ~0u;
	int err;

	if (!iphw_open) {
		/* mdm_iphw_rx_first=1 and mdm_iphw_elements=N (diagnosis): the order and the ring size of the
		 * IP_HW0 channels, the two other things that could make the first RX START fail. */
		uint32_t rx_first = 0, elements = IPHW_ELEMENTS, gap_ms = 0, hw_late = 0;

		(void)PE_parse_boot_argn("mdm_iphw_rx_first", &rx_first, sizeof(rx_first));
		(void)PE_parse_boot_argn("mdm_iphw_gap_ms", &gap_ms, sizeof(gap_ms));
		(void)PE_parse_boot_argn("mdm_iphw_hw_events_late", &hw_late, sizeof(hw_late));
		if (PE_parse_boot_argn("mdm_iphw_elements", &elements, sizeof(elements))) {
			elements = elements < 2 ? 2 : elements > 1024 ? 1024 : elements;
		}
		if (rx_first || elements != IPHW_ELEMENTS) {
			say("mdm: cc: IP_HW0: %s first, %u elements (mdm_iphw_rx_first/mdm_iphw_elements)\n",
			    rx_first ? "RX 101" : "TX 100", elements);
		}
		/* mdm_iphw_hw_events_late=1 (diagnosis): the hardware event rings are armed after both IP_HW0
		 * channels are started, not before the first one. */
		if (!hw_late) {
			err = alioth_mhi_enable_hw_events(&mhi);
			if (err != 0) {
				say("mdm: cc: IP_HW0 enable_hw_events failed (%d)\n", err);
				return err;
			}
		}
		for (unsigned pass = 0; pass < 2; pass++) {
			const bool rx = (pass == 0) == (rx_first != 0);

			if (rx && !iphw_rx_open) {
				/* mdm_iphw_gap_ms=N (diagnosis): time between the TX and the RX START, the device
				 * given the chance to settle after the first one. */
				if (iphw_tx_open && gap_ms) {
					say("mdm: cc: waiting %u ms between IP_HW0 TX and RX (mdm_iphw_gap_ms)\n", gap_ms);
					for (uint32_t waited = 0; waited < gap_ms; waited += 100) {
						(void)cc_service_drain(NULL);
						delay_for_interval(100, NSEC_PER_MSEC);
					}
				}
				alioth_mhi_report_state(&mhi);
				err = alioth_mhi_open(&mhi, IPHW_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, IPHW_RX_ER, elements,
				    IPHW_PACKET, iphw_received, NULL);
				if (err != 0) {
					say("mdm: cc: IP_HW0 ch 101 failed (%d)\n", err);
					mdm_milestone("IP_HW0 RX start failed (%d)", err);
					return err;
				}
				iphw_rx_open = true;
				mdm_milestone("IP_HW0 RX open");
			} else if (!rx && !iphw_tx_open) {
				alioth_mhi_report_state(&mhi);
				err = alioth_mhi_open(&mhi, IPHW_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, IPHW_TX_ER, elements,
				    IPHW_PACKET, NULL, NULL);
				if (err != 0) {
					say("mdm: cc: IP_HW0 ch 100 failed (%d)\n", err);
					mdm_milestone("IP_HW0 TX start failed (%d)", err);
					return err;
				}
				iphw_tx_open = true;
				mdm_milestone("IP_HW0 TX open");
				if (ipctl_tx_open) {
					const int dtr = ipctl_dtr(3);
					mdm_milestone("IP_CTRL DTR/RTS sent rc %d", dtr);
					say("mdm: cc: IP_CTRL DTR/RTS sent (%d)\n", dtr);
				} else {
					mdm_milestone("IP_CTRL not open: no DTR/RTS (mdm_ipctrl)");
				}
			}
		}
		if (hw_late) {
			err = alioth_mhi_enable_hw_events(&mhi);
			if (err != 0) {
				say("mdm: cc: IP_HW0 enable_hw_events (late) failed (%d)\n", err);
				return err;
			}
			say("mdm: cc: hardware event rings armed after the IP_HW0 channels (mdm_iphw_hw_events_late)\n");
		}
		iphw_open = true;
	}
	got = cc_qmi_call(CC_WDA_PORT, wda_node, wda_port, wda_req, sizeof(wda_req), "WDA set data format", ans, sizeof(ans));
	if (got == 0) {
		return ETIMEDOUT;
	}
	cc_qmi_outcome(ans, got, &res, &qerr);
	if (res != 0 || qerr != 0) {
		say("mdm: cc: WDA format refused res=%u err=%u\n", res, qerr);
		return EIO;
	}
	for (uint32_t at = 7; at + 3 <= got; ) {
		uint32_t t = ans[at], l = (uint32_t)ans[at + 1] | ((uint32_t)ans[at + 2] << 8);

		if (at + 3 + l > got) {
			break;
		}
		if (l == 4) {
			uint32_t v = qrtr_le32(ans + at + 3);

			if (t == 0x11) proto = v;
			else if (t == 0x12) ul = v;
			else if (t == 0x13) dl = v;
			else if (t == 0x16) dl_max = v;
		}
		at += 3 + l;
	}
	say("mdm: cc: WDA format proto=%u ul=%u dl=%u dl_max=%u\n", proto, ul, dl, dl_max);
	if (proto != 2 || ul != 5 || dl != 5 || dl_max == 0 || dl_max > IPHW_PACKET) {
		return EPROTONOSUPPORT;
	}
	*dl_max_out = dl_max;
	return 0;
}

static void
cc_bb_send(uint32_t local_port, uint32_t node, uint32_t port, const void *message, uint32_t length)
{
	static uint8_t frame[QRTR_V1_HEADER + IPCR_PACKET_MAX + 8];
	uint32_t sp = local_port == 0xfffe ? QRTR_PORT_CTRL : local_port;
	uint32_t dn = node == 0xffff ? QRTR_NODE_BCAST : node;
	uint32_t dp = port == 0xfffe ? QRTR_PORT_CTRL : port;

	if (length > IPCR_PACKET_MAX - 64) {
		say("mdm: cc: tx port %#x dropped (%u bytes)\n", local_port, length);
		return;
	}
	size_t n = qrtr_make(frame, sizeof(frame), QRTR_TYPE_DATA, QRTR_OUR_NODE, sp, dn, dp, message, length, false);

	if (n == 0 || ipcr_send(frame, n) != 0) {
		say("mdm: cc: tx port %#x send failed\n", local_port);
	}
}

static void
cc_bb_release(uint32_t local_port)
{
	uint8_t frame[QRTR_V1_HEADER + QRTR_CONTROL_SIZE];
	const uint32_t del[5] = { QRTR_TYPE_DEL_CLIENT, QRTR_OUR_NODE, local_port, 0, 0 };

	(void)ipcr_send(frame, qrtr_make(frame, sizeof(frame), QRTR_TYPE_DEL_CLIENT, QRTR_OUR_NODE, local_port,
	    QRTR_NODE_BCAST, QRTR_PORT_CTRL, del, sizeof(del), false));
}

/* mdm_loc=1 and what it brings (time, XTRA, opmode): once per boot, for both the CommCenter path
 * (step_cc) and the plain QRTR one (step_qrtr). The LOC service is taken only when loc.wanted is set
 * before the QRTR services are seen: (!mdm_cc || loc.wanted) in the service loop. */
static void
loc_args(void)
{
	static bool done;

	if (done) {
		return;
	}
	done = true;
	{
		uint32_t want = 0;

		loc.wanted = PE_parse_boot_argn("mdm_loc", &want, sizeof(want)) && want != 0;
		/* low power (airplane) keeps only GNSS; with CommCenter the radio stays online (mdm_opmode still wins) */
		loc.opmode_wanted = (mdm_cc || loc.wanted) ? 0 : 1;
		(void)PE_parse_boot_argn("mdm_opmode", &loc.opmode_wanted, sizeof(loc.opmode_wanted));
		{
			uint32_t time_arg = 0;

			/*
			 * (2026-11-14, the owner: "能加的辅助就都要给") every assistance ON with the session: the time (mdm_time=0
			 * leaves it out), XTRA (mdm_xtra=0), and the seed position and precise time from userland
			 * (kern.hakios.gnss_seed / gnss_time, always taken when written)
			 */
			time_arg = 1;
			(void)PE_parse_boot_argn("mdm_time", &time_arg, sizeof(time_arg));
			loc.time_wanted = loc.wanted && time_arg != 0;
			/* (kern.hakios.gnss_xtra waits for the file from userland; mdm_xtra_part=N bytes a part) */
			time_arg = 1;
			(void)PE_parse_boot_argn("mdm_xtra", &time_arg, sizeof(time_arg));
			if (loc.wanted && time_arg != 0) {
				xtra.part_size = XTRA_PART_MAX;
				(void)PE_parse_boot_argn("mdm_xtra_part", &xtra.part_size, sizeof(xtra.part_size));
				time_arg = 0;
				if (PE_parse_boot_argn("mdm_xtra_msg", &time_arg, sizeof(time_arg)) &&
				    (time_arg == LOC_INJECT_PREDICTED || time_arg == LOC_INJECT_XTRA_DATA)) {
					xtra.msg = (uint16_t)time_arg;
					xtra.msg_forced = true;
				}
				__atomic_store_n(&xtra.state, 1, __ATOMIC_RELEASE);
			}
		}
		say("mdm: 7: loc: %s\n", loc.wanted ? "a GNSS session once LOC is there (mdm_loc=1), listened to for 240 s" :
		    "not asked for (mdm_loc=1 starts a GNSS session)");
	}
}

static bool cc_timing_on = true;
/* mdm_timing=0 turns these off: how long each bring-up stage took, from the modem's reset. */
static void
cc_timing(const char *what)
{
	if (cc_timing_on) {
		say("mdm: timing: %s at %llu ms\n", what, since_reset_ms());
	}
}

static bool
step_cc(void)
{
	static uint8_t ans[1024], hello[64], lookup[64];
	uint32_t uim_node = 0, uim_port = 0, dms_node = 0, dms_port = 0, wda_node = 0, wda_port = 0, tmp_n, tmp_p;
	bool dms_early_done = false, announced = false;
	unsigned data_retries = 0;
	uint64_t data_retry_ms = 0, state_at = 0, replay_at = 60000;
	int err;

	loc_args();
	cc_timing("bring-up start");
	memset(&ipcr, 0, sizeof(ipcr));
	memset(&efsq, 0, sizeof(efsq));
	memset(&cc_wait, 0, sizeof(cc_wait));
	memset(&cc_uim_state, 0, sizeof(cc_uim_state));
	cc_uim_state.primary_gw = UIM_NO_SESSION;
	cc_uim_state.secondary_gw = UIM_NO_SESSION;
	server_count = 0;
	mdm_modem_node = 2;
	mdm_hello_heard = false;
	mcfg_dig_done = false;
	cc_dms_warmed = false;
	cc_uim_dig_switched = false;
	iphw_open = false;
	iphw_tx_open = false;
	iphw_rx_open = false;
	iphw_rx_partial = 0;
	iphw_rx_skip = false;
	/* One line per step_cc call: the service loop's 30 s line never prints when IP_HW0 fails before
	 * it, which is what a log that keeps only its ends made impossible to tell. */
	say("mdm: cc: step_cc at %llu ms: restarts %u/%u, IP_HW0 starts from closed\n", since_reset_ms(),
	    mdm_restart_count, MDM_MAX_RESTARTS);

	err = alioth_mhi_open(&mhi, IPCR_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, IPCR_EVENT_RING, IPCR_ELEMENTS, IPCR_SLOT, NULL, NULL);
	if (err == 0) {
		err = alioth_mhi_open(&mhi, IPCR_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, IPCR_EVENT_RING, IPCR_ELEMENTS, IPCR_SLOT,
		    ipcr_received, NULL);
	}
	if (err != 0) {
		say("mdm: cc: IPCR open failed (%d)\n", err);
		return false;
	}
	(void)alioth_mhi_open(&mhi, EFS_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, EFS_EVENT_RING, EFS_ELEMENTS, EFS_SLOT, NULL, NULL);
	efs.open = alioth_mhi_open(&mhi, EFS_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, EFS_EVENT_RING, EFS_ELEMENTS, EFS_SLOT,
	    efs_received, NULL) == 0;
	/* IP_CTRL/DTR only when asked for (mdm_ipctrl=1): it is the stock sequence, but not yet shown
	 * to be needed, and the v16 run with it lost what v14 had. */
	uint32_t ipctrl = 0;
	if (PE_parse_boot_argn("mdm_ipctrl", &ipctrl, sizeof(ipctrl)) && ipctrl != 0) {
		ipctl_tx_open = alioth_mhi_open(&mhi, IPCTL_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, IPCTL_EVENT_RING,
		    IPCTL_ELEMENTS, IPCTL_SLOT, NULL, NULL) == 0;
		ipctl_rx_open = alioth_mhi_open(&mhi, IPCTL_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, IPCTL_EVENT_RING,
		    IPCTL_ELEMENTS, IPCTL_SLOT, ipctl_received, NULL) == 0;
		if (!ipctl_tx_open || !ipctl_rx_open)
			say("mdm: cc: IP_CTRL 18/19 not open (tx %d rx %d); no DTR/RTS to the modem\n",
			    ipctl_tx_open ? 1 : 0, ipctl_rx_open ? 1 : 0);
	}
	/* sat-diag: satellite stays OFF here; armed late at first call conversation (voice_sat=1) */

	/* Hello + wildcard lookup + early announcement */
	for (unsigned r = 0; r < 12 && !mdm_quiescing && !mhi.poisoned && !cc_find_service(0x0bu, &uim_node, &uim_port); r++) {
		unsigned quiet = 0, heard = 0;
		size_t hlen = qrtr_make_control(hello, sizeof(hello), QRTR_TYPE_HELLO, QRTR_OUR_NODE,
		    r == 0 ? QRTR_NODE_BCAST : mdm_modem_node, NULL);

		if (ipcr_send(hello, hlen) != 0) {
			break;
		}
		if (r == 0) {
			const uint32_t lwords[4] = { 0, 0, 0, 0 };
			size_t llen = qrtr_make_control(lookup, sizeof(lookup), QRTR_TYPE_NEW_LOOKUP, QRTR_OUR_NODE,
			    QRTR_NODE_BCAST, lwords);

			(void)ipcr_send(lookup, llen);
		}
		/* Two quiet rounds before anything is known; one once UIM and DMS are (their list comes in a burst,
		 * and the NAS/WDS/WDA wait below covers a straggler). */
		while ((quiet < 1 || (quiet < 2 && !(cc_find_service(0x0bu, &uim_node, &uim_port) &&
		    cc_find_service(0x02u, &dms_node, &dms_port)))) && heard < 240 && !mdm_quiescing && !mhi.poisoned) {
			unsigned n = 0;
			int derr = cc_service_drain(&n);

			if (derr != 0) {
				break;
			}
			if (n == 0) {
				uint32_t wait_ms = (r == 0 && heard == 0) ? 3000u : 1200u;
				uint64_t deadline = since_reset_ms() + wait_ms;

				while (n == 0 && !mdm_quiescing && !mhi.poisoned) {
					derr = cc_service_drain(&n);
					if (derr != 0 || n != 0 || since_reset_ms() >= deadline) {
						break;
					}
					delay(1000);
				}
				if (derr != 0) {
					break;
				}
				if (n == 0) {
					quiet++;
					continue;
				}
			}
			quiet = 0;
			heard += n;
			if (!announced && mdm_hello_heard) {
				(void)tftp_announce();
				announced = true;
			}
			if (!dms_early_done && cc_find_service(0x02u, &dms_node, &dms_port)) {
				dms_early_done = true;
				say("mdm: cc: early DMS contact at %u:%u (round %u)\n", dms_node, dms_port, r);
				cc_dms_early(dms_node, dms_port, ans, sizeof(ans));
			}
		}
		if (!announced) {
			(void)tftp_announce();
			announced = true;
		}
		(void)cc_find_service(0x02u, &dms_node, &dms_port);
		(void)cc_find_service(0x0bu, &uim_node, &uim_port);
		say("mdm: cc: round %u: %u msgs, %u svcs, dms=%u uim=%u\n", r, heard, server_count, dms_port, uim_port);
		if (dms_early_done) {
			(void)cc_qrtr_pump(800);
		}
	}

	cc_timing("QRTR services");
	/* Wait for mbn_sw.dig TFTP window, switch UIM at dig, and move DMS ONLINE */
	if (cc_find_service(0x02u, &dms_node, &dms_port)) {
		uint8_t get_mode[7] = { 0x00, 0x50, 0x00, 0x2d, 0x00, 0x00, 0x00 };
		unsigned mode = ~0u;
		uint32_t got = cc_qmi_call(CC_QMI_PORT, dms_node, dms_port, get_mode, sizeof(get_mode), "DMS pre-card mode",
		    ans, sizeof(ans));
		bool online;

		if (got != 0) {
			mode = cc_dms_mode(ans, got);
		}
		online = (mode == 0);
		if (!online && !cc_dms_warmed) {
			cc_dms_warmed = true;
			mode = cc_dms_warmup(dms_node, dms_port, ans, sizeof(ans));
			online = (mode == 0);
		}
		(void)cc_find_service(0x0bu, &uim_node, &uim_port);
		for (unsigned slice = 0; slice < 80; slice++) {
			if (mcfg_dig_done) {
				if (uim_port != 0) {
					bool desc = cc_uim_ask_status(uim_node, uim_port, 0x70, 1, ans, sizeof(ans));

					if (desc && cc_uim_state.primary_gw == UIM_NO_SESSION && cc_uim_state.logical_aid_len == 0 &&
					    cc_uim_state.ready_slot > 1 && cc_uim_switch_slot(uim_node, uim_port, 0x71,
					    cc_uim_state.ready_slot, ans, sizeof(ans))) {
						cc_uim_dig_switched = true;
						for (unsigned p = 0; p < 8; p++) {
							(void)cc_qrtr_pump(700);
							(void)cc_uim_ask_status(uim_node, uim_port, 0x72 + p, 1, ans, sizeof(ans));
							if (cc_uim_state.card_present == 0 && cc_uim_state.logical_aid_len == 0) {
								break;
							}
						}
					} else {
						(void)cc_uim_ask_status(uim_node, uim_port, 0x72, 1, ans, sizeof(ans));
					}
				}
				if (!online) {
					uint8_t set_on[11] = { 0x00, 0x58, 0x00, 0x2e, 0x00, 0x04, 0x00, 0x01, 0x01, 0x00, 0x00 };

					(void)cc_qmi_call(CC_QMI_PORT, dms_node, dms_port, set_on, sizeof(set_on),
					    "DMS ONLINE at dig", ans, sizeof(ans));
					online = cc_dms_online(dms_node, dms_port, 0x59, ans, sizeof(ans));
				}
				break;
			}
			(void)cc_qrtr_pump(250);
		}
	}

	cc_timing("DMS/dig");
	/* Ensure UIM logical slot 1 & primary GW provisioning before handing off to CommCenter */
	if (cc_find_service(0x0bu, &uim_node, &uim_port)) {
		bool desc = cc_uim_ask_status(uim_node, uim_port, 0x40, 3, ans, sizeof(ans));

		if (desc) {
			if (cc_uim_state.primary_gw == UIM_NO_SESSION && cc_uim_state.logical_aid_len == 0 &&
			    cc_uim_state.ready_slot > 1 && !cc_uim_dig_switched) {
				if (cc_uim_switch_slot(uim_node, uim_port, 0x43, cc_uim_state.ready_slot, ans, sizeof(ans)) &&
				    cc_uim_switch_allowed()) {
					desc = cc_uim_wait_ready(uim_node, uim_port, 0x44, 6, ans, sizeof(ans));
				}
			} else if (cc_uim_state.logical_aid_len == 0 && cc_uim_dig_switched) {
				desc = cc_uim_wait_ready(uim_node, uim_port, 0x45, 6, ans, sizeof(ans));
			}
			if (desc && cc_uim_state.primary_gw == UIM_NO_SESSION && cc_uim_state.logical_aid_len != 0) {
				if (cc_uim_provision(uim_node, uim_port, 0x4b, ans, sizeof(ans))) {
					(void)cc_qrtr_pump(2000);
					(void)cc_uim_ask_status(uim_node, uim_port, 0x4c, 2, ans, sizeof(ans));
				}
			}
		}
	}

	cc_timing("UIM provisioning");
	/* Wait briefly for NAS (0x03), WDS (0x01), WDA (0x1a) */
	for (unsigned w = 0; w < 20 && !mdm_quiescing && !mhi.poisoned && (!cc_find_service(0x03u, &tmp_n, &tmp_p) ||
	    !cc_find_service(0x01u, &tmp_n, &tmp_p) || !cc_find_service(0x1au, &tmp_n, &tmp_p)); w++) {
		(void)cc_qrtr_pump(500);
	}
	if (mdm_quiescing || mhi.poisoned) {
		__atomic_store_n(&mdm_link_state, 2, __ATOMIC_RELEASE);
		mdm_milestone("modem lost: %s", mdm_quiescing ? "quiesce before IP_HW0" : "MHI poisoned before IP_HW0");
		umi_bb_modem_lost();
		return false;
	}
	{
		/* mdm_iphw_delay_ms=N (diagnosis): the X55 can be given more time before IP_HW0 is started,
		 * if the first open fails because its data path is not up yet. 0: straight on. */
		uint32_t delay_ms = 0;

		if (PE_parse_boot_argn("mdm_iphw_delay_ms", &delay_ms, sizeof(delay_ms)) && delay_ms != 0) {
			say("mdm: cc: waiting %u ms before IP_HW0 (mdm_iphw_delay_ms)\n", delay_ms);
			for (uint32_t waited = 0; waited < delay_ms; waited += 100) {
				(void)cc_service_drain(NULL);
				delay_for_interval(100, NSEC_PER_MSEC);
			}
		}
	}
	{
		uint32_t m3 = 0;

		/* The downstream tree suspends and resumes PCIe 200 ms after mission mode; this is the
		 * MHI half of that (M3, 50 ms, M0), before the data path is configured. Off unless asked
		 * for (mdm_m3=1): the v16 run that had it on lost the kProvisioned state v14 reached. */
		if (PE_parse_boot_argn("mdm_m3", &m3, sizeof(m3)) && m3 != 0 && !mhi.poisoned) {
			const int merr = alioth_mhi_m3_cycle(&mhi, 50);

			say("mdm: cc: M3 cycle before IP_HW0: %s (%d)\n", merr == 0 ? "M3 entered and left" : "refused", merr);
		}
	}
	if (cc_find_service(0x1au, &wda_node, &wda_port)) {
		uint32_t dl_max = 0;
		int derr;

		derr = cc_data_link(wda_node, wda_port, &dl_max);
		umi_bb_link(derr == 0 ? dl_max : 0);
		mdm_milestone(derr == 0 ? "IP_HW0 up, dl_max %u" : "IP_HW0 deferred (%d)", derr == 0 ? dl_max : (uint32_t)derr);
		if (derr != 0) {
			data_retries = 1;
			data_retry_ms = since_reset_ms() + 2000;
			say("mdm: cc: IP_HW0 deferred (err %d); retry scheduled\n", derr);
		}
	}
	if (mhi.poisoned || mdm_quiescing) {
		__atomic_store_n(&mdm_link_state, 2, __ATOMIC_RELEASE);
		mdm_milestone("modem lost: %s", mdm_quiescing ? "quiesce at IP_HW0" : "MHI poisoned at IP_HW0");
		umi_bb_modem_lost();
		return false;
	}
	cc_timing("IP_HW0");
	cc_dsd_settings_client(ans, sizeof(ans));
	cc_dsd_arm(ans, sizeof(ans));

	mdm_irq_on = mdm_irq_attach();
	__atomic_store_n(&mdm_link_state, 1, __ATOMIC_RELEASE);
	umi_bb_modem_ready();
	(void)cc_find_service(0x02u, &dms_node, &dms_port);
	(void)cc_find_service(0x0bu, &uim_node, &uim_port);
	(void)cc_find_service(0x1au, &wda_node, &wda_port);
	cc_timing("bridge live");
	say("mdm: cc: CommCenter bridge live (%u services, dms=%u uim=%u wda=%u dig=%u sim=%u gw=%#x, IP_HW0 %s)\n",
	    server_count, dms_port, uim_port, wda_port, mcfg_dig_done ? 1u : 0u, cc_uim_state.card_present,
	    cc_uim_state.primary_gw, iphw_open ? "up" : "deferred");

	uint64_t quiet_ms = since_reset_ms(), report_ms = quiet_ms + 60000;
	uint64_t sat_arm_at_ms = quiet_ms + 15000; /* full4 */
	bool sat_arm_tried = false;
	cc_bb_active_ms = quiet_ms;
	mhi.event_budget = mdm_irq_on ? IPCR_QUEUE / 2 : 0;
	const char *lost_reason = "loop left";

	while (!mdm_quiescing) {
		unsigned did = 0;
		uint32_t ev_before = mhi.events;
		uint32_t ev_delta;
		bool hit_budget, wedged = false;

		if (!sat_arm_tried && iphw_open && since_reset_ms() >= sat_arm_at_ms) {
			sat_arm_tried = true;
			hakios_mdm_sat_arm("cellular ready: bridge live + IP_HW0 up + 15s");
		}
		err = cc_service_drain(&did);
		if (err == 0 && umi_bb_wds_wedged()) {
			wedged = true;
			err = EIO;
		}
		if (err != 0) {
			if (wedged) {
				alioth_mhi_report_channels(&mhi);
				say("mdm: cc: WDS has not answered since the Stop: taking the link down for a restart\n");
			} else {
				say("mdm: cc: MHI fault (%d); stopping link\n", err);
			}
			lost_reason = wedged ? "WDS wedge" : "MHI fault";
			break;
		}
		ev_delta = mhi.events - ev_before;
		hit_budget = mhi.event_budget != 0 && ev_delta >= mhi.event_budget;
		if (did != 0 || ev_delta != 0) {
			quiet_ms = cc_bb_active_ms = since_reset_ms();
		}
		/* Every 30 s, so a log that keeps only its ends still shows how the run went: the data path,
		 * the restart budget and the MHI event count at that moment. state_at is per step_cc call:
		 * since_reset_ms() starts over at each bring-up, so a static one (set in a bring-up that lived
		 * longer) hid the line in the next one. */
		if (since_reset_ms() >= state_at) {
			say("mdm: cc: state at %llu ms: IP_HW0 %s tx=%llu rx=%llu drop=%llu, restarts %u/%u, MHI events %u\n",
			    since_reset_ms(), iphw_open ? "open" : "closed", iphw_tx_count, iphw_rx_count, iphw_drop_count,
			    mdm_restart_count, MDM_MAX_RESTARTS, mhi.events);
			state_at = since_reset_ms() + 30000;
		}
		/* The milestone ring again: the loader log keeps only its ends, so the last copy is the one
		 * that survives. */
		if (since_reset_ms() >= replay_at) {
			mdm_milestones_replay();
			replay_at = since_reset_ms() + 60000;
		}
		if (!iphw_open && data_retries < 8 && since_reset_ms() >= data_retry_ms &&
		    cc_find_service(0x1au, &wda_node, &wda_port)) {
			uint32_t dl_max = 0;
			int derr = cc_data_link(wda_node, wda_port, &dl_max);

			umi_bb_link(derr == 0 ? dl_max : 0);
			if (derr == 0) {
				say("mdm: cc: IP_HW0 up on retry #%u (dl_max=%u)\n", data_retries, dl_max);
				mdm_milestone("IP_HW0 up on retry %u, dl_max %u", data_retries, dl_max);
			} else {
				data_retries++;
				data_retry_ms = since_reset_ms() + 2000;
			}
		}
		if (iphw_open && alioth_mhi_tx_room(&mhi, IPHW_TO_DEVICE) > 0) {
			uint8_t mux = 1;
			uint32_t n = umi_bb_data_take(&mux, iphw_tx_buf + 4, IPHW_PACKET - 4);

			if (n == 0) {
				goto no_tx;
			}
			iphw_tx_buf[0] = 0;
			iphw_tx_buf[1] = mux;
			iphw_tx_buf[2] = (uint8_t)(n >> 8);
			iphw_tx_buf[3] = (uint8_t)n;
			const uint64_t done0 = alioth_mhi_channel_done(&mhi, IPHW_TO_DEVICE);
			const int tx_rc = alioth_mhi_send(&mhi, IPHW_TO_DEVICE, iphw_tx_buf, n + 4, true, 0);
			static uint32_t tx_said;
			if (tx_rc == 0) {
				// thyme sends one element and waits for its completion before the next; sending
				// while the device is not ready is one reason it never answers.
				for (unsigned spin = 0; spin < 200 && alioth_mhi_channel_done(&mhi, IPHW_TO_DEVICE) == done0; spin++)
					delay(1000);
				iphw_tx_count++;
				cc_bb_active_ms = since_reset_ms();
			}
			if (tx_said++ < 8u) {
				char ih[3 * 16 + 1];
				uint32_t iu = 0;
				for (uint32_t k = 0; k < n && k < 16u; k++)
					iu += (uint32_t)snprintf(ih + iu, sizeof ih - iu, "%02x", iphw_tx_buf[4 + k]);
				ih[iu] = 0;
				mdm_milestone("IP_HW0 tx mux %u len %u hdr %02x%02x%02x%02x rc %d done %llu->%llu room %u dbw %u db_mode %d ip %s", mux, n,
				    iphw_tx_buf[0], iphw_tx_buf[1], iphw_tx_buf[2], iphw_tx_buf[3], tx_rc,
				    (unsigned long long)done0, (unsigned long long)alioth_mhi_channel_done(&mhi, IPHW_TO_DEVICE),
				    alioth_mhi_tx_room(&mhi, IPHW_TO_DEVICE), alioth_mhi_channel_db_writes(&mhi, IPHW_TO_DEVICE),
				    alioth_mhi_channel_db_mode(&mhi, IPHW_TO_DEVICE) ? 1 : 0, ih);
			}
			if (!iphw_first_tx_ms) {
				iphw_first_tx_ms = since_reset_ms() ? since_reset_ms() : 1u;
				alioth_mhi_dump_tx_state(&mhi, IPHW_TO_DEVICE);
			}
		}
no_tx:
		if (iphw_first_tx_ms && !iphw_rx_count && !iphw_no_rx_said && since_reset_ms() - iphw_first_tx_ms > 10000u) {
			iphw_no_rx_said = true;
			mdm_milestone("IP_HW0 10 s after the first tx: rx 0 (tx %llu)", (unsigned long long)iphw_tx_count);
		}
		if (umi_bb_poll(cc_bb_send, cc_bb_release) != 0) {
			cc_bb_active_ms = since_reset_ms();
		}
		if ((fwd_to_mdm_out != fwd_to_mdm_in || fwd_sync_wanted || (!fwd_synced_once && (hakios_qrtr_fwd_on() || hakios_servreg_fwd_on()))) &&
		    fwd_drain_to_modem()) {
			cc_bb_active_ms = since_reset_ms();     /* (3d, voice_qrtr_fwd) */
		}
		if (loc.wanted) {
			(void)loc_tick();
		}
		uint64_t now = since_reset_ms();
		if (now >= report_ms) {
			say("mdm: cc: IP_HW0 tx=%llu rx=%llu drop=%llu\n",
			    (unsigned long long)iphw_tx_count, (unsigned long long)iphw_rx_count, (unsigned long long)iphw_drop_count);
			umi_bb_report((unsigned)(now / 1000));
			report_ms = now + 60000;
		}
		if (!hit_budget && did == 0 && ipcr.head == ipcr.tail && efsq.head == efsq.tail) {
			uint64_t sq = now - quiet_ms, sa = now - cc_bb_active_ms;
			uint32_t hold_ms = (sq < 50 || sa < 50) ? 1 : (sq < 200 || sa < 200) ? 10 :
			    (sq < 500 || sa < 500) ? 50 : mdm_irq_on ? 1000 : 100;
			uint32_t irqs_before = os_atomic_load(&mdm_irqs, relaxed);
			uint32_t wake_before = os_atomic_load(&mdm_wake_seq, relaxed);

			assert_wait_timeout((event_t)&mdm_irqs, THREAD_UNINT, hold_ms, NSEC_PER_MSEC);
			if (os_atomic_load(&mdm_irqs, relaxed) != irqs_before ||
			    os_atomic_load(&mdm_wake_seq, relaxed) != wake_before) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				(void)thread_block(THREAD_CONTINUE_NULL);
			}
		}
	}
	mhi.event_budget = 0;
	__atomic_store_n(&mdm_sat_active, 0u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&mdm_sat_req);
	hakios_adsp_mhi_sat_notify();
	__atomic_store_n(&mdm_link_state, 2, __ATOMIC_RELEASE);
	mdm_milestone("modem lost: service loop ended (%s)", lost_reason);
	umi_bb_modem_lost();
	return false;
}

static bool
step_qrtr(void)
{
	uint8_t hello[64];
	unsigned locations = 0;
	int error;

	say("mdm: 6: QRTR on the IPCR channels: our HELLO, then what the modem tells of its services\n");
	memset(&ipcr, 0, sizeof(ipcr));
	server_count = 0;
	loc_args();
	error = alioth_mhi_open(&mhi, IPCR_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, IPCR_EVENT_RING, IPCR_ELEMENTS, IPCR_SLOT, NULL, NULL);
	if (error == 0) {
		error = alioth_mhi_open(&mhi, IPCR_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, IPCR_EVENT_RING, IPCR_ELEMENTS, IPCR_SLOT,
		    ipcr_received, NULL);
	}
	if (error == 0) {
		error = ipcr_send(hello, qrtr_make_control(hello, sizeof(hello), QRTR_TYPE_HELLO, QRTR_OUR_NODE, QRTR_NODE_BCAST, NULL));
	}
	if (error == 0) {
		error = tftp_announce();
	}
	if (error == 0) {
		/* the EFS channels for the modem's remote file system (see efs_packet); not fatal if they do not open */
		int e;

		memset(&efsq, 0, sizeof(efsq));
		e = alioth_mhi_open(&mhi, EFS_TO_DEVICE, ALIOTH_MHI_TO_DEVICE, EFS_EVENT_RING, EFS_ELEMENTS, EFS_SLOT, NULL, NULL);
		if (e == 0) {
			e = alioth_mhi_open(&mhi, EFS_FROM_DEVICE, ALIOTH_MHI_FROM_DEVICE, EFS_EVENT_RING, EFS_ELEMENTS, EFS_SLOT,
			    efs_received, NULL);
		}
		efs.open = e == 0;
		say("mdm: 6: efs: channels 10/11 %s (%d)\n", efs.open ? "open" : "DID NOT OPEN", e);
	}
	/*
	 * (2026-11-13) Listened to for IPCR_LISTEN_MS by the clock, with a line every second: the first listen on the phone
	 * went silent for good after the modem's second HELLO (15 services in), with no line to say where it was.
	 */
	{
		uint64_t start = since_reset_ms(), beat = start + 1000, hello_at = start + 5000, now;
		uint64_t listen_ms = loc.wanted ? 240000 : IPCR_LISTEN_MS;      /* (a GNSS cold start with no help: minutes) */
		uint32_t listen_s = 0;
		unsigned handled = 0;
		/*
		 * boot-arg mdm_idle=N (1..100; 11-23, WEEK-1121 N17): the loop looks every millisecond (~880 wakes a second on
		 * an idle phone, the census 192936/194009) for ~12 packets a second. With N, from MDM_IDLE_AFTER_MS into the
		 * listen, once nothing has come or gone (no MHI event) for MDM_IDLE_QUIET_MS, it looks N ms apart; any event
		 * brings back the millisecond. Nothing is lost waiting: the modem's completions stay in its rings until read.
		 * But a nap's packets come in one poll, and ipcr's queue holds IPCR_QUEUE: a poll then takes at most
		 * IPCR_QUEUE / 2 events of a ring (mhi.event_budget), the rest on the next look (the beat line's "dropped"
		 * says whether that holds). 0 / absent, the default: every millisecond, every event a poll, the old way.
		 */
		uint32_t idle_ms = 0, seen_events = mhi.events;
		uint64_t quiet_from = start, idle_say = start + MDM_IDLE_AFTER_MS + 60000, naps = 0, looks = 0;
		uint64_t irq_waits = 0, irq_woken = 0;
		uint32_t irqs_before = 0, events_before = 0;

		/* boot-arg mdm_listen=S: listened to for S seconds (run the kernel longer than that: loader_return_after) */
		if (PE_parse_boot_argn("mdm_listen", &listen_s, sizeof(listen_s)) && listen_s != 0) {
			listen_ms = (uint64_t)listen_s * 1000;
		}
		if (!PE_parse_boot_argn("mdm_idle", &idle_ms, sizeof(idle_ms))) {
			idle_ms = 0;
		} else if (idle_ms > 100) {
			idle_ms = 100;
		}
		say("mdm: 6: listening for %llu s\n", listen_ms / 1000);
		if (idle_ms != 0) {
			mdm_irq_on = mdm_irq_attach();
		}
		if (idle_ms != 0) {
			say("mdm: 6: idle: after %u s, quiet %u ms: a look every %u ms, %u events a poll (mdm_idle)\n",
			    MDM_IDLE_AFTER_MS / 1000, MDM_IDLE_QUIET_MS, idle_ms, IPCR_QUEUE / 2);
		}

		while (error == 0 && (now = since_reset_ms()) - start < listen_ms) {
			/* (a line a second for the first 20 s, then every 10 s: the kept lines have room for the GNSS session) */
			if (now >= beat) {
				say("mdm: 6: listening, %llu ms after the reset: %u packets handled, %u services, %u dropped, %u partial bytes, "
				    "%u events in all; tftp %u reads, %u writes, %u blocks; loc step %u, %u reports, %u fixes, best %u m, "
				    "%u satellites at most\n", now, handled, server_count, ipcr.dropped, ipcr.partial, mhi.events, tftp_reads,
				    tftp_writes, tftp_blocks, loc.step, loc.reports, loc.fixes, loc.best_m, loc.most_sats);
				beat += now - start < 20000 ? 1000 : 10000;
			}
			if (error == 0) {
				error = loc_tick();
			}
			/* (our HELLO again every 5 s: does the router's answer -- its list of services -- grow?) */
			if (now >= hello_at) {
				error = ipcr_send(hello, qrtr_make_control(hello, sizeof(hello), QRTR_TYPE_HELLO, QRTR_OUR_NODE,
				    QRTR_NODE_BCAST, NULL));
				hello_at += 5000;
			}
			irqs_before = os_atomic_load(&mdm_irqs, relaxed);   /* (mdm_irq: one coming from here on ends the wait) */
			events_before = mhi.events;
			error = alioth_mhi_poll(&mhi);
			while (error == 0 && ipcr.head != ipcr.tail) {
				unsigned slot = ipcr.head++ % IPCR_QUEUE;

				error = ipcr_handle(ipcr.packet[slot], ipcr.length[slot]);
				handled++;
			}
			while (error == 0 && efsq.head != efsq.tail) {
				unsigned slot = efsq.head++ % EFS_QUEUE;

				error = efs_packet(efsq.packet[slot], efsq.length[slot]);
			}
			if (idle_ms != 0 && now - start >= MDM_IDLE_AFTER_MS) {
				mhi.event_budget = IPCR_QUEUE / 2;
				if (mhi.events != seen_events) {
					seen_events = mhi.events;
					quiet_from = now;
				}
				if (mdm_irq_on && mhi.events - events_before < mhi.event_budget) {
					/* (mdm_irq, N30) wait for an interrupt: at most MDM_IRQ_WAIT_MS, or until the next HELLO / beat line */
					uint64_t until = hello_at < beat ? hello_at : beat;
					uint32_t wait_ms = until <= now ? 1 : until - now > MDM_IRQ_WAIT_MS ? MDM_IRQ_WAIT_MS : (uint32_t)(until - now);

					assert_wait_timeout((event_t)&mdm_irqs, THREAD_UNINT, wait_ms, NSEC_PER_MSEC);
					if (os_atomic_load(&mdm_irqs, relaxed) != irqs_before) {
						clear_wait(current_thread(), THREAD_AWAKENED);
						irq_woken++;
					} else if (thread_block(THREAD_CONTINUE_NULL) == THREAD_AWAKENED) {
						irq_woken++;
					}
					irq_waits++;
				} else if (mdm_irq_on) {
					looks++;                        /* (its whole budget taken: again at once) */
				} else if (now - quiet_from >= MDM_IDLE_QUIET_MS) {
					delay(idle_ms * 1000);
					naps++;
				} else {
					delay(1000);
					looks++;
				}
				if (now >= idle_say && mdm_irq_on) {
					say("mdm: 6: irq: a minute: %llu waits, %llu of them ended by an interrupt; %u interrupts in all, %u "
					    "events, %u dropped (mdm_irq)\n", irq_waits, irq_woken, os_atomic_load(&mdm_irqs, relaxed), mhi.events,
					    ipcr.dropped + efsq.dropped);
					if (os_atomic_load(&mdm_irqs, relaxed) == 0) {
						say("mdm: 6: irq: no interrupt in a minute: mdm_idle's looks as before (mdm_irq)\n");
						mdm_irq_mask();
					}
					irq_waits = irq_woken = 0;
				}
				if (now >= idle_say) {
					say("mdm: 6: idle: a minute: %llu naps of %u ms, %llu short looks; %u events, %u dropped in all "
					    "(mdm_idle)\n", naps, idle_ms, looks, mhi.events, ipcr.dropped + efsq.dropped);
					naps = looks = 0;
					idle_say = now + 60000;
				}
			} else {
				delay(1000);
			}
		}
		mhi.event_budget = 0;
		if (error != 0) {
			say("mdm: 6: the listen stopped on an error (%d) after %llu ms, %u packets handled\n", error,
			    since_reset_ms() - start, handled);
		}
	}
	for (unsigned i = 0; i < server_count; i++) {
		locations += servers[i].service == QRTR_SERVICE_LOC;
	}
	say("mdm: 6: %s (%d): %u services of the modem's; location (QMI LOC, 0x10) %s; %u packets dropped; tftp: %u reads "
	    "(%u served, %u of them from the image, %llu bytes; %u not in it), %u writes, %u blocks, %llu bytes written "
	    "(%u kept in memory)\n",
	    error ? "QRTR STOPPED" : "listened", error, server_count, locations ? "IS THERE" : "not seen", ipcr.dropped,
	    tftp_reads, tftp_served, tftp_from_image, tftp_image_bytes, tftp_missing, tftp_writes, tftp_blocks, tftp_written,
	    tftp_kept);
	say("mdm: 6: efs: %u memory debug sessions, %u regions, %llu bytes thrown away, %u packets dropped, state %d\n",
	    efs.sessions, efs.regions, efs.bytes, efsq.dropped, efs.state);
	if (loc.wanted) {
		say("mdm: 7: loc: %s: step %u, %u responses, %u position reports (last status %u), %u FIXES (status 0; best %u m, "
		    "the first %u ms after the reset), %u positions of either kind (best %u m); %u satellites in view at most, %u "
		    "with a signal, %u tracked, best SNR %u dB-Hz; operating mode %u (wanted %u, asked %u times), %u restarts\n",
		    loc.done_fixes ? "A GNSS FIX" : loc.fixes ? "positions in progress only, NO FIX" : "no position", loc.step,
		    loc.responses, loc.reports, loc.last_status, loc.done_fixes, loc.best_done_m, loc.first_done_ms, loc.fixes,
		    loc.best_m, loc.most_sats, loc.most_heard, loc.most_tracked, loc.best_snr, loc.opmode, loc.opmode_wanted,
		    loc.retries, loc.restarts);
	}
	return error == 0 && server_count > 0;
}

/* On the way back to the loader (osfmk/arm64/loader_return.c), the other cores stopped: the modem held in reset,
 * the SMMU as it was found. */
void alioth_mdm_quiesce(void);

void
alioth_mdm_quiesce(void)
{
	mdm_quiescing = true;
	__atomic_store_n(&mdm_sat_active, 0u, __ATOMIC_RELEASE);
	thread_wakeup((event_t)&mdm_sat_req);
	thread_wakeup((event_t)&mdm_irqs);
	if (dma_on || smmu_match != ~0u) {
		mdm_stop(true);
	}
	mdm_milestones_replay();
	if (mdm_kept_len != 0) {
		for (const char *c = "mdm: what happened in this run, again (the log's middle is not kept):\n"; *c != 0; c++) {
			loader_log_putc(*c);
		}
		for (uint32_t i = 0; i < mdm_kept_len; i++) {
			if (i == 0 || mdm_kept[i - 1] == '\n') {
				loader_log_putc('>');
				loader_log_putc(' ');
			}
			loader_log_putc(mdm_kept[i]);
		}
		if (mdm_kept[mdm_kept_len - 1] != '\n') {
			loader_log_putc('\n');
		}
		if (mdm_kept_full) {
			for (const char *c = "> (and more: the kept lines filled their 48 KB)\n"; *c != 0; c++) {
				loader_log_putc(*c);
			}
		}
	}
	umi_voice_diag_replay();
	umi_voice_codec_replay();
}

/* ---- the steps ------------------------------------------------------------------------------------------ */

/* Replays the milestone ring every 20 s whatever the bring-up thread does: when that thread stops
 * logging (the 2026-12-20 run after its first QRTR packet) this still shows the last state, and the
 * warning says how long nothing has moved. */
static void
mdm_watchdog_thread(__unused void *arg, __unused wait_result_t wr_result)
{
	uint32_t last_head = 0, last_count = 0, warned_ms = 0;
	uint64_t last_change = mdm_now_ms();

	for (;;) {
		delay_for_interval(5, NSEC_PER_SEC);
		const uint64_t now = mdm_now_ms();
		const uint32_t head = mdm_milestone_head, count = mdm_milestone_count;

		if (head != last_head || count != last_count) {
			/* only when the ring changed: the replay is ~70 lines and filled the whole log in v22 */
			mdm_milestones_replay();
			last_head = head;
			last_count = count;
			last_change = now;
			warned_ms = 0;
		} else if (now - last_change >= 60000u && now - last_change - warned_ms >= 60000u) {
			warned_ms = (uint32_t)(now - last_change);
			say("mdm: cc: no new milestone for %u s (bring-up marked %u, link state %d, restarts %u)\n",
			    warned_ms / 1000u, __atomic_load_n(&mdm_bringing_up, __ATOMIC_ACQUIRE),
			    __atomic_load_n(&mdm_link_state, __ATOMIC_RELAXED), mdm_restart_count);
		}
	}
}

static void
mdm_thread(__unused void *arg, __unused wait_result_t wr_result)
{
	bool ok = true;

	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	tlmm = ml_io_map(TLMM_SOUTH_PHYS, TLMM_SIZE);
	parf = ml_io_map(PARF_PHYS, 0x3000);
	phy = ml_io_map(PHY_PHYS, 0x2000);
	dbi = ml_io_map(DBI_PHYS, 0x1000);
	atu = ml_io_map(ATU_PHYS, 0x1000);
	conf = ml_io_map(CONF_PHYS, 0x1000);
	bar = ml_io_map(BAR_PHYS, 0x100000);
	arb_core = ml_io_map(ARB_CORE_PHYS, 0x1100);
	arb_cnfg = ml_io_map(ARB_CNFG_PHYS, 0x1000);
	arb_obs = ml_io_map(ARB_OBS_PHYS, 0x10000);
	if (!gcc || !tlmm || !parf || !phy || !dbi || !atu || !conf || !bar || !arb_core || !arb_cnfg || !arb_obs) {
		say("mdm: the registers could not be mapped\n");
		thread_terminate(current_thread());
		return;
	}
	ok = step_pon_find();
	if (ok && mdm_step >= 4) {
		/* firmware is /fw/sdx55m in the system image or the small image: wait for the root mount */
		for (unsigned waited = 0; waited < 300; waited++) {
			uint64_t fw_size = 0;

			if (mdm_fw_file("sdx55m/sahara.txt", &fw_size, NULL) != NULL) {
				break;
			}
			delay_for_interval(100, NSEC_PER_MSEC);
		}
		ok = images_ready();
	}
	/* A link that went away once is first tried again without a power-on (the X55 may have reset
	 * itself and be back in PBL): at most two such tries per boot, and they spend no restart. */
	bool soft = false;
	unsigned soft_tries = 0;
	unsigned no_m0 = 0;
	for (;;) {
		__atomic_store_n(&mdm_link_state, 2, __ATOMIC_RELEASE);
		__atomic_store_n(&mdm_bringing_up, 1u, __ATOMIC_RELEASE);
		bool powered = false;
		if (ok && mdm_step >= 2 && !soft) {
			uint32_t twice = 0;

			powered = true;
			ok = step_power();
			/* mdm_double_reset=1 (diagnosis): the first bring-up's IP_HW0 RX START failed and
			 * worked after another reset; a second power-on sequence here tries that without
			 * the whole bring-up in between. Only the first bring-up of a boot. */
			if (ok && mdm_restart_count == 0 && PE_parse_boot_argn("mdm_double_reset", &twice, sizeof(twice)) && twice) {
				say("mdm: 2: a second power-on sequence (mdm_double_reset)\n");
				ok = step_power();
			}
		}
		if (ok && mdm_step >= 3) {
			ok = step_pcie2();
		}
		if (ok && mdm_step >= 4) {
			ok = step_mhi();
		}
		if (ok && mdm_step >= 5) {
			ok = step_sahara();
		}
		if (ok && mdm_step >= 6) {
			ok = mdm_cc ? step_cc() : step_qrtr();
		}
		if (mdm_step >= 3 && (!ok || mdm_step < 5 || !mdm_keep || mdm_cc)) {
			uint32_t soft_arg = 1;

			/* Three bring-ups in a row without M0 is not a transient: stop instead of spending
			 * the whole restart budget (the 2026-12-23 runs hung after the failed loops). */
			if (!ok && mhi.poisoned && ++no_m0 >= 3u) {
				say("mdm: cc: %u bring-ups without M0: stopping here\n", no_m0);
				mdm_milestone("%u bring-ups without M0: stopped", no_m0);
				mdm_stop(false);
				break;
			}

			/* Before the PERST and the SMMU teardown: try the MHI bring-up again on the link as it
			 * is. No power-on, no restart spent; if it fails the normal restart follows. */
			/* Only when the MHI registers answer again: retrying on a dead BAR left the
			 * 2026-12-20 run in a state where no later power-on brought the link back. */
			if (!soft && soft_tries < 1 && mhi.poisoned && rd(bar + 0x48) != UINT32_MAX &&
			    (!PE_parse_boot_argn("mdm_soft_recover", &soft_arg, sizeof(soft_arg)) || soft_arg != 0)) {
				soft_tries++;
				soft = true;
				mdm_milestone("soft recovery %u, no power-on", soft_tries);
				say("mdm: cc: soft recovery %u: the MHI bring-up again without a power-on\n", soft_tries);
				ok = true;
				continue;
			}
			soft = false;
			mdm_stop(false);
		}
		mdm_milestones_replay();
		__atomic_store_n(&mdm_bringing_up, 0u, __ATOMIC_RELEASE);
		if (!mdm_cc || mdm_quiescing || mdm_restart_count >= MDM_MAX_RESTARTS) {
			say("mdm: cc: not restarting: mdm_cc %d, quiescing %d, restarts %u/%u\n", mdm_cc, mdm_quiescing,
			    mdm_restart_count, MDM_MAX_RESTARTS);
			break;
		}
		__atomic_store_n(&mdm_link_state, 2, __ATOMIC_RELEASE);
		say("mdm: cc: waiting for restart request (restarts %u/%u%s)\n", mdm_restart_count, MDM_MAX_RESTARTS,
		    mdm_auto_restart_ms ? ", auto-restart armed" : "");
		uint32_t waited_ms = 0;
		while (!mdm_quiescing && __atomic_load_n(&mdm_restart_req, __ATOMIC_ACQUIRE) == 0) {
			uint32_t wake_before = os_atomic_load(&mdm_wake_seq, relaxed);

			assert_wait_timeout((event_t)&mdm_irqs, THREAD_UNINT, 1000, NSEC_PER_MSEC);
			if (os_atomic_load(&mdm_wake_seq, relaxed) != wake_before) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				(void)thread_block(THREAD_CONTINUE_NULL);
			}
			waited_ms += 1000;
			if (mdm_auto_restart_ms && waited_ms >= mdm_auto_restart_ms) {
				say("mdm: cc: no ABM restart request after %u ms; requesting restart\n", waited_ms);
				__atomic_store_n(&mdm_restart_req, 1, __ATOMIC_RELEASE);
				break;
			}
		}
		if (mdm_quiescing) {
			break;
		}
		__atomic_store_n(&mdm_restart_req, 0, __ATOMIC_RELEASE);
		/* Only a bring-up that actually powered the modem spends the budget. A missing image
		 * (step_pon_find/images_ready false) used to burn one restart per second without any
		 * reset, which is how a run reached 6/6 with a single power-on in its log. */
		if (powered) {
			mdm_restart_count++;
		} else {
			say("mdm: cc: no power-on ran; the restart budget stays at %u/%u\n", mdm_restart_count, MDM_MAX_RESTARTS);
		}
		ok = step_pon_find() && images_ready();
	}
	__atomic_store_n(&mdm_link_state, 0, __ATOMIC_RELEASE);
	say("mdm: steps 1..%u %s\n", mdm_step, ok ? "done" : "STOPPED (see above)");
	thread_terminate(current_thread());
}

/* Called while the system starts (bsd/dev/hakios.input.c), with the other device's drivers. */
void alioth_mdm_init(void);

void
alioth_mdm_init(void)
{
	thread_t thread;
	uint32_t cc_arg = 0, mhi_mode = 0;

	if (!hakios_board_has(HAKIOS_HAS_MODEM_SDX55)) {
		return;
	}
	if ((PE_parse_boot_argn("mdm_cc", &cc_arg, sizeof(cc_arg)) && cc_arg != 0) ||
	    (PE_parse_boot_argn("pcie2_mhi", &mhi_mode, sizeof(mhi_mode)) && mhi_mode == 2)) {
		mdm_cc = true;
		mdm_step = 6;
	} else if (!PE_parse_boot_argn("mdm_step", &mdm_step, sizeof(mdm_step)) || mdm_step == 0) {
		return;
	}
	if (mdm_step > 6) {
		mdm_step = 6;
	}
	PE_parse_boot_argn("mdm_keep", &mdm_keep, sizeof(mdm_keep));
	PE_parse_boot_argn("mdm_auto_restart_ms", &mdm_auto_restart_ms, sizeof(mdm_auto_restart_ms));
	{
		uint32_t timing = 1;

		cc_timing_on = !PE_parse_boot_argn("mdm_timing", &timing, sizeof(timing)) || timing != 0;
	}
	if (mdm_cc) {
		umi_bb_publish();
	}
	if (kernel_thread_start(mdm_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "alioth_mdm:mdm_thread");
		thread_deallocate(thread);
	}
	if (mdm_cc && kernel_thread_start(mdm_watchdog_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "alioth_mdm:watchdog");
		thread_deallocate(thread);
	}
}
