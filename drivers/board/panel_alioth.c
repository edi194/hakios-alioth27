/*
 * Alioth's K11A command-mode panel: switch it from the UEFI's 60 Hz timing to 120 Hz through DSI0 DCS, update
 * INTF1's tear-check line count and raise the MDP clock to 400 MHz (PLL1 / 1.5) so the auto-refresh can send
 * every 8.2 ms TE. Adapted from the validated iOS 16 alioth port (devices/redmi-k40/.../alioth_dsi.c).
 *
 * Called once from board/adreno.c's hakios_display_scan_start() after the display bus clocks are on.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

#include "board.h"
#include "log.h"

#define say hakios_say

extern vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size);
extern int umi_rpmh_arc_level(const char *res, unsigned corner);
extern int umi_rpmh_bcm_vote(const char *res, unsigned vote_x, unsigned vote_y);

#define DSI0_PHYS                0x0ae94000UL
#define INTF1_PHYS               0x0ae6b800UL
#define DISPCC_PHYS              0x0af00000UL

#define DSI_HW_VERSION           0x000
#define DSI_CTRL                 0x004
#define DSI_STATUS               0x008
#define DSI_CMD_DMA_CTRL         0x03c
#define DSI_DMA_CMD_LENGTH       0x04c
#define DSI_TRIG_CTRL            0x084
#define DSI_CMD_DMA_SW_TRIGGER   0x090
#define DSI_INT_CTRL             0x110
#define DSI_TPG_CTRL             0x15c
#define DSI_TPG_CMD_DMA_INIT     0x17c
#define DSI_TPG_DMA_FIFO_RESET   0x1ec

#define STATUS_DMA_BUSY          (1u << 1)
#define STATUS_MDP_BUSY          (1u << 2)
#define INT_DMA_DONE             (1u << 0)
#define INT_ENABLE_BITS          0xaaaaaaaau
#define TPG_FIFO_ON              (3u << 16 | 1u << 2 | 1u << 1)
#define TRIGGER_SW               4u
#define MAX_PAYLOAD              60

#define TEAR_SYNC_CONFIG_VSYNC   0x288
#define TEAR_SYNC_CONFIG_HEIGHT  0x28c
#define TEAR_VSYNC_INIT_VAL      0x294
#define TEAR_INT_COUNT_VAL       0x298
#define TEAR_SYNC_THRESH         0x29c
#define TEAR_START_POS           0x2a0
#define TEAR_LINE_COUNT          0x2b0
#define TEAR_AUTOREFRESH_CONFIG  0x2b4
#define INTF_FRAME_COUNT         0x0ac

static volatile uint32_t *dsi;
static volatile uint32_t *intf;
static volatile uint32_t *dispcc;
static bool tried, failed, dsi_dead;
static unsigned dsi_failures;

static inline uint32_t
dsi_rd(uint32_t off)
{
	return dsi[off / 4];
}

static inline void
dsi_wr(uint32_t off, uint32_t v)
{
	dsi[off / 4] = v;
}

static inline uint32_t
intf_rd(uint32_t off)
{
	return intf[off / 4];
}

static inline void
intf_wr(uint32_t off, uint32_t v)
{
	__asm__ volatile("dsb oshst" ::: "memory");
	intf[off / 4] = v;
	__asm__ volatile("dsb osh" ::: "memory");
}

static void
spin_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static bool
dsi_init(void)
{
	vm_offset_t va;

	if (dsi != NULL) {
		return true;
	}
	if (dsi_dead) {
		return false;
	}
	va = ml_io_map(DSI0_PHYS, 0x400);
	if (va == 0) {
		say("panel: DSI0 could not be mapped\n");
		dsi_dead = true;
		return false;
	}
	dsi = (volatile uint32_t *) va;
	{
		uint32_t ver = dsi_rd(DSI_HW_VERSION), ctrl = dsi_rd(DSI_CTRL);

		if ((ver >> 28) != 2 || (ctrl & 0x5u) != 0x5u) {
			say("panel: DSI0 %#x ctrl %#x is not a running command-mode DSI 2.x controller\n", ver, ctrl);
			dsi_dead = true;
			return false;
		}
		say("panel: DSI0 version %#x ctrl %#x status %#x, command FIFO ready\n", ver, ctrl, dsi_rd(DSI_STATUS));
	}
	if (intf == NULL) {
		va = ml_io_map(INTF1_PHYS, 0x1000);
		if (va == 0) {
			say("panel: INTF1 could not be mapped\n");
			dsi_dead = true;
			return false;
		}
		intf = (volatile uint32_t *) va;
	}
	return true;
}

/* One DCS write to the panel on virtual channel 0 through the DSI0 command FIFO. 0: DMA done. */
static int
dsi_dcs_write(const uint8_t *buf, uint32_t len, bool lp, uint8_t force_type)
{
	uint32_t words[2 + MAX_PAYLOAD / 4];
	uint32_t n = 0, i, bytes;
	int rc = 0;
	uint8_t dt = force_type ? force_type : len == 1 ? 0x05 : len == 2 ? 0x15 : 0x39;

	if (!dsi_init() || len == 0 || len > MAX_PAYLOAD) {
		return -1;
	}
	if (dt == 0x05 || dt == 0x15) {
		words[n++] = 1u << 31 | (uint32_t) dt << 16 | (len >= 2 ? (uint32_t) buf[1] << 8 : 0u) | buf[0];
	} else {
		words[n++] = 1u << 31 | 1u << 30 | (uint32_t) dt << 16 | len;
		for (i = 0; i < len; i += 4) {
			uint32_t w = 0;

			for (uint32_t b = 0; b < 4 && i + b < len; b++) {
				w |= (uint32_t) buf[i + b] << (8 * b);
			}
			words[n++] = w;
		}
	}
	bytes = n * 4;
	if (n & 1u) {
		words[n++] = 0;
	}
	if (dsi_dead) {
		return -1;
	}
	for (i = 0; i < 250 && (dsi_rd(DSI_STATUS) & STATUS_DMA_BUSY); i++) {
		spin_us(20);
	}
	if (dsi_rd(DSI_STATUS) & STATUS_DMA_BUSY) {
		rc = -2;
		goto out;
	}
	for (i = 0; i < 1000 && (dsi_rd(DSI_STATUS) & STATUS_MDP_BUSY); i++) {
		spin_us(20);
	}
	{
		uint32_t tpg = dsi_rd(DSI_TPG_CTRL), dma = dsi_rd(DSI_CMD_DMA_CTRL), trig = dsi_rd(DSI_TRIG_CTRL);
		bool done = false;

		if ((trig & 0xfu) != TRIGGER_SW) {
			dsi_wr(DSI_TRIG_CTRL, (trig & ~0xfu) | TRIGGER_SW);
		}
		dsi_wr(DSI_INT_CTRL, (dsi_rd(DSI_INT_CTRL) & INT_ENABLE_BITS) | INT_DMA_DONE);
		dsi_wr(DSI_TPG_CTRL, TPG_FIFO_ON);
		for (uint32_t w = 0; w < n; w++) {
			dsi_wr(DSI_TPG_CMD_DMA_INIT, words[w]);
		}
		dsi_wr(DSI_CMD_DMA_CTRL, (dma & ~(1u << 31 | 1u << 30 | 1u << 26)) | 1u << 28 | (lp ? 1u << 26 : 0u));
		dsi_wr(DSI_DMA_CMD_LENGTH, bytes);
		__builtin_arm_dsb(0xf);
		dsi_wr(DSI_CMD_DMA_SW_TRIGGER, 1);
		__builtin_arm_dsb(0xf);
		for (i = 0; i < 1250 && !done; i++) {
			done = (dsi_rd(DSI_INT_CTRL) & INT_DMA_DONE) != 0;
			if (!done) {
				spin_us(20);
			}
		}
		dsi_wr(DSI_INT_CTRL, (dsi_rd(DSI_INT_CTRL) & INT_ENABLE_BITS) | INT_DMA_DONE);
		dsi_wr(DSI_TPG_CTRL, 0);
		dsi_wr(DSI_TPG_DMA_FIFO_RESET, 1);
		__builtin_arm_dsb(0xf);
		spin_us(1);
		dsi_wr(DSI_TPG_DMA_FIFO_RESET, 0);
		dsi_wr(DSI_TPG_CTRL, tpg);
		dsi_wr(DSI_CMD_DMA_CTRL, dma);
		if ((trig & 0xfu) != TRIGGER_SW) {
			dsi_wr(DSI_TRIG_CTRL, trig);
		}
		__builtin_arm_dsb(0xf);
		if (!done) {
			rc = -3;
		}
	}
out:
	if (rc != 0) {
		dsi_failures++;
		say("panel: DCS %#x (%u bytes) failed %d, status %#x int %#x (failure %u)\n", buf[0], len, rc,
		    dsi_rd(DSI_STATUS), dsi_rd(DSI_INT_CTRL), dsi_failures);
		if (dsi_failures >= 3) {
			dsi_dead = true;
		}
	} else {
		dsi_failures = 0;
	}
	return rc;
}

static int
send_120_switch(void)
{
	const uint8_t c60[] = { 0x60, 0x10 };
	const uint8_t f0_on[] = { 0xf0, 0x5a, 0x5a }, fc_on[] = { 0xfc, 0x5a, 0x5a };
	const uint8_t b0[] = { 0xb0, 0x16 }, d1[] = { 0xd1, 0x2e };
	const uint8_t fc_off[] = { 0xfc, 0xa5, 0xa5 }, f0_off[] = { 0xf0, 0xa5, 0xa5 };
	const struct { const uint8_t *b; uint32_t n; } set[] = {
		{ c60, 2 }, { f0_on, 3 }, { fc_on, 3 }, { b0, 2 }, { d1, 2 }, { fc_off, 3 }, { f0_off, 3 },
	};

	for (unsigned i = 0; i < sizeof(set) / sizeof(set[0]); i++) {
		int rc = dsi_dcs_write(set[i].b, set[i].n, true, 0x39);

		if (rc != 0) {
			return rc;
		}
	}
	return 0;
}

static uint64_t
lucid_hz(uint32_t pll)
{
	uint32_t l = dispcc[(pll + 0x4) / 4] & 0xffff, a = dispcc[(pll + 0x40) / 4] & 0xffff;

	return (19200000ULL * l) + (19200000ULL * a >> 16);
}

static void
mdp_clock(uint32_t hz)
{
	uint32_t mhz = hz == 120 ? 400 : 0, cfg, want, i;

	(void) PE_parse_boot_argn("mdp_clk", &mhz, sizeof(mhz));
	if (mhz != 400 && mhz != 300) {
		return;
	}
	if (dispcc == NULL) {
		vm_offset_t va = ml_io_map(DISPCC_PHYS, 0x10000);

		if (va == 0) {
			say("panel: DISPCC could not be mapped\n");
			return;
		}
		dispcc = (volatile uint32_t *) va;
	}
	cfg = dispcc[0x20cc / 4];
	{
		uint32_t src = cfg >> 8 & 7;

		if (src != 4 || lucid_hz(0x1000) != 600000000ULL) {
			say("panel: MDP clock not from 600 MHz PLL1 (cfg %#x, source %u, PLL1 %llu Hz): left alone\n", cfg, src,
			    lucid_hz(0x1000));
			return;
		}
	}
	want = (cfg & ~0x1fu) | (mhz == 400 ? 2u : 3u);
	if (mhz > 300) {
		int rc = umi_rpmh_arc_level("mmcx.lvl", 256);
		uint32_t ddr = 1;

		if (rc != 0) {
			say("panel: no MMCX vote (%d): MDP left at 300 MHz\n", rc);
			return;
		}
		(void) PE_parse_boot_argn("ddr_vote", &ddr, sizeof(ddr));
		if (ddr) {
			(void) umi_rpmh_bcm_vote("MC0", 0x3fff, 0x3fff);
			(void) umi_rpmh_bcm_vote("SH0", 0x3fff, 0x3fff);
		}
	}
	if (want == cfg) {
		say("panel: MDP already %u MHz\n", mhz);
		return;
	}
	dispcc[0x20cc / 4] = want;
	__asm__ volatile("dsb sy" ::: "memory");
	dispcc[0x20c8 / 4] = dispcc[0x20c8 / 4] | 1u;
	for (i = 0; i < 500 && (dispcc[0x20c8 / 4] & 1u); i++) {
		delay_for_interval(1, NSEC_PER_USEC);
	}
	say("panel: MDP %u MHz (cfg %#x -> %#x, update %s)\n", mhz, cfg, dispcc[0x20cc / 4],
	    (dispcc[0x20c8 / 4] & 1u) ? "STILL PENDING" : "taken");
}

/*
 * Called once from hakios_display_scan_start() (board/adreno.c) after the display bus clocks are on.
 * panel_hz=60|90|120 (default 120) chooses the panel timing; panel_dcs=0 leaves the panel alone.
 */
void
hakios_alioth_panel_rate_start(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t hz = 120, dcs = 1, sync, count, want = 64, f0, f1;
	uint64_t t0, t1, ns;

	if (tried) {
		return;
	}
	tried = true;
	if (board == NULL || strcmp(board->name, "alioth") != 0) {
		return;
	}
	if (PE_parse_boot_argn("panel_dcs", &dcs, sizeof(dcs)) && !dcs) {
		say("panel: panel_dcs=0: refresh left as the UEFI set it\n");
		return;
	}
	(void) PE_parse_boot_argn("panel_hz", &hz, sizeof(hz));
	if (hz != 60 && hz != 90 && hz != 120) {
		say("panel: panel_hz=%u: 60, 90 or 120 only; left as is\n", hz);
		return;
	}
	if (hz != 120) {
		say("panel: panel_hz=%u: only the 120 Hz switch is implemented; leaving %u Hz as is\n", hz, hz);
		return;
	}
	if (dsi == NULL && !dsi_init()) {
		failed = true;
		return;
	}
	if (intf == NULL) {
		vm_offset_t va = ml_io_map(INTF1_PHYS, 0x1000);

		if (va == 0) {
			say("panel: INTF1 could not be mapped\n");
			failed = true;
			return;
		}
		intf = (volatile uint32_t *) va;
	}
	sync = intf_rd(TEAR_SYNC_CONFIG_VSYNC);
	count = sync & 0x7ffff;
	say("panel: tear check sync %#x (vsync_count %u, %s), height %#x, init %u, count %#x, autorefresh %#x\n",
	    sync, count, (sync & (1u << 20)) ? "TE pin" : "internal", intf_rd(TEAR_SYNC_CONFIG_HEIGHT),
	    intf_rd(TEAR_VSYNC_INIT_VAL), intf_rd(TEAR_INT_COUNT_VAL), intf_rd(TEAR_AUTOREFRESH_CONFIG));
	if (!(sync & (1u << 19)) || count == 0) {
		say("panel: the tear check is not counting: refresh left alone\n");
		failed = true;
		return;
	}
	(void) PE_parse_boot_argn("panel_vsync", &want, sizeof(want));
	if (count != want) {
		int rc = send_120_switch();

		if (rc != 0) {
			say("panel: switch to 120 Hz failed (%d); panel left at its current timing\n", rc);
			failed = true;
			return;
		}
		intf_wr(TEAR_SYNC_CONFIG_VSYNC, (sync & ~0x7ffffu) | (want & 0x7ffff));
		say("panel: 120 Hz timing set: vsync_count %u -> %u\n", count, want);
	} else {
		say("panel: 120 Hz timing already set (vsync_count %u)\n", count);
	}
	mdp_clock(120);
	delay_for_interval(50, NSEC_PER_MSEC);
	f0 = intf_rd(INTF_FRAME_COUNT);
	t0 = mach_absolute_time();
	delay_for_interval(200, NSEC_PER_MSEC);
	f1 = intf_rd(INTF_FRAME_COUNT);
	t1 = mach_absolute_time();
	absolutetime_to_nanoseconds(t1 - t0, &ns);
	say("panel: %u frames in %llu ms (%llu Hz), tear check %#x, autorefresh %#x\n", f1 - f0, ns / NSEC_PER_MSEC,
	    ns ? (uint64_t) (f1 - f0) * 1000000000ULL / ns : 0, intf_rd(TEAR_SYNC_CONFIG_VSYNC),
	    intf_rd(TEAR_AUTOREFRESH_CONFIG));
}
