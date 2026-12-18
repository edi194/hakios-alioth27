/*
 * USB on the Redmi K40 / POCO F3 (alioth): the SM8250's USB 3.0 DRD controller -- a Synopsys
 * DWC3, behind the apps SMMU as stream 0, with the Qualcomm wrapper (QSCRATCH) 0xf8800 into its
 * window -- the USB2/USB3 PHYs, the PM8150B's Type-C port, its OTG boost and its PD PHY.
 *
 *   usb=1   a look, reading only: the controller's power and clocks (GCC), the wrapper's VBUS
 *           override, the DWC3's identity, role, device state, event buffer and endpoints, and
 *           what the apps SMMU does with stream 0 (which match takes it, which context bank, and
 *           whether that translates, bypasses or faults). Nothing is written, so it is safe while
 *           the loader serves its own USB link on another core (bootcpu=7 cpus=7).
 *
 * The addresses are the board's (soc.dtsi usb { controller }, clocks { gcc }, smmu { apps }), never
 * one phone's. The register offsets are from Linux's sm8250.dtsi (usb_1, usb_1_dwc3, apps_smmu),
 * gcc-sm8250.c (USB30_PRIM branches and GDSC), dwc3-qcom.c (QSCRATCH) and drivers/usb/dwc3/core.h
 * (the DWC3's own registers).
 */
#include <stdarg.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <mach/mach_types.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

#include "board.h"
#include "kernel.h"
#include "log.h"

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

#include "smmu.h"

/* the Qualcomm wrapper and the DWC3's registers, in the controller's window */
#define QSCRATCH_HS_PHY_CTRL    0xf8810
#define DWC3_GCTL               0xc110
#define DWC3_GSTS               0xc118
#define DWC3_GSNPSID            0xc120
#define DWC3_GHWPARAMS0         0xc140
#define DWC3_GUSB2PHYCFG0       0xc200
#define DWC3_GUSB3PIPECTL0      0xc2c0
#define DWC3_GEVNTADRLO0        0xc400
#define DWC3_GEVNTADRHI0        0xc404
#define DWC3_GEVNTSIZ0          0xc408
#define DWC3_GEVNTCOUNT0        0xc40c
#define DWC3_DCFG               0xc700
#define DWC3_DCTL               0xc704
#define DWC3_DEVTEN             0xc708
#define DWC3_DSTS               0xc70c
#define DWC3_DALEPENA           0xc720
#define DWC3_DEPCMDPAR2(n)      (0xc800 + 0x10 * (n))
#define DWC3_DEPCMD(n)          (0xc80c + 0x10 * (n))

/* GCC's USB30_PRIM block, in the global clock controller */
#define GCC_USB30_PRIM_BCR      0xf000
#define GCC_USB30_PRIM_GDSCR    0xf004
#define GCC_USB30_PRIM_MASTER   0xf010
#define GCC_USB30_PRIM_SLEEP    0xf018

#define USB_SID                 0x0u

static uint32_t level;
static vm_offset_t dwc, gcc, smmu;
static volatile bool usb_leaving;

HAKIOS_DEFINE_SAY(!usb_leaving && ml_get_interrupts_enabled());

static uint32_t
reg_rd(vm_offset_t base, uint32_t offset)
{
	return rd(base + offset);
}

static void
look_power(void)
{
	static const struct { uint32_t offset; const char *name; } branches[] = {
		{ 0xf010, "usb30_prim_master" }, { 0xf018, "usb30_prim_sleep" }, { 0xf01c, "usb30_prim_mock_utmi" },
		{ 0xf054, "usb3_prim_phy_aux" }, { 0xf058, "usb3_prim_phy_com_aux" }, { 0xf05c, "usb3_prim_phy_pipe" },
		{ 0xf00c, "usb30_prim_master RCG cmd" }, { 0xf024, "usb30_prim_mock_utmi RCG cmd" },
	};
	uint32_t gdscr = reg_rd(gcc, GCC_USB30_PRIM_GDSCR);

	say("usb: GCC USB30_PRIM GDSC %#x: %s%s; BCR %#x\n", gdscr, gdscr & (1u << 31) ? "powered" : "OFF",
	    gdscr & 1 ? " (software collapse asked)" : "", reg_rd(gcc, GCC_USB30_PRIM_BCR));
	for (unsigned i = 0; i < sizeof(branches) / sizeof(branches[0]); i++) {
		uint32_t v = reg_rd(gcc, branches[i].offset);

		say("usb: GCC %s (%#x) = %#x%s\n", branches[i].name, branches[i].offset, v,
		    i < 6 ? (v & (1u << 31) ? ": clock OFF" : ": clock running") : "");
	}
}

/* Readable only with its power and the master/sleep clocks on (else an external abort): checked first. */
static bool
dwc_readable(void)
{
	return (reg_rd(gcc, GCC_USB30_PRIM_GDSCR) & (1u << 31)) &&
	    !(reg_rd(gcc, GCC_USB30_PRIM_MASTER) & (1u << 31)) && !(reg_rd(gcc, GCC_USB30_PRIM_SLEEP) & (1u << 31));
}

static void
look_controller(void)
{
	uint32_t gctl, dsts, dctl, evlo, evhi, evsiz, hs;

	if (!dwc_readable()) {
		say("usb: the controller's power or clocks are off: its registers are not read\n");
		return;
	}
	gctl = reg_rd(dwc, DWC3_GCTL);
	dsts = reg_rd(dwc, DWC3_DSTS);
	dctl = reg_rd(dwc, DWC3_DCTL);
	evlo = reg_rd(dwc, DWC3_GEVNTADRLO0);
	evhi = reg_rd(dwc, DWC3_GEVNTADRHI0);
	evsiz = reg_rd(dwc, DWC3_GEVNTSIZ0);
	hs = reg_rd(dwc, QSCRATCH_HS_PHY_CTRL);
	say("usb: DWC3 GSNPSID %#x, GHWPARAMS0 %#x; GCTL %#x (port role %u: %s), GSTS %#x\n", reg_rd(dwc, DWC3_GSNPSID),
	    reg_rd(dwc, DWC3_GHWPARAMS0), gctl, (gctl >> 12) & 3,
	    ((gctl >> 12) & 3) == 1 ? "host" : ((gctl >> 12) & 3) == 2 ? "device" : ((gctl >> 12) & 3) == 3 ? "OTG" : "?",
	    reg_rd(dwc, DWC3_GSTS));
	say("usb: DCFG %#x (speed %u, address %u), DCTL %#x (%s%s), DEVTEN %#x, DSTS %#x (speed %u, link state %u%s), DALEPENA %#x\n",
	    reg_rd(dwc, DWC3_DCFG), reg_rd(dwc, DWC3_DCFG) & 7, (reg_rd(dwc, DWC3_DCFG) >> 3) & 0x7f, dctl,
	    dctl & (1u << 31) ? "run" : "stopped", dctl & (1u << 30) ? ", soft reset" : "", reg_rd(dwc, DWC3_DEVTEN), dsts,
	    dsts & 7, (dsts >> 18) & 0xf, dsts & (1u << 22) ? ", halted" : "", reg_rd(dwc, DWC3_DALEPENA));
	say("usb: event buffer 0 at %#x:%08x, size %#x (interrupt %s), %u bytes of events pending\n", evhi, evlo, evsiz & 0xffff,
	    evsiz & (1u << 31) ? "masked" : "on", reg_rd(dwc, DWC3_GEVNTCOUNT0) & 0xffff);
	say("usb: GUSB2PHYCFG %#x, GUSB3PIPECTL %#x, QSCRATCH HS_PHY_CTRL %#x (VBUS override %s)\n",
	    reg_rd(dwc, DWC3_GUSB2PHYCFG0), reg_rd(dwc, DWC3_GUSB3PIPECTL0), hs,
	    (hs & ((1u << 20) | (1u << 28))) == ((1u << 20) | (1u << 28)) ? "on" : "off");
	for (unsigned ep = 0; ep < 6; ep++) {
		say("usb: endpoint %u%s: DEPCMD %#x, DEPCMDPAR2 %#x%s\n", ep / 2, ep & 1 ? " IN" : " OUT",
		    reg_rd(dwc, DWC3_DEPCMD(ep)), reg_rd(dwc, DWC3_DEPCMDPAR2(ep)),
		    reg_rd(dwc, DWC3_DALEPENA) & (1u << ep) ? " (enabled)" : "");
	}
}

/* The apps SMMU (an Arm MMU-500, the SMMUv2 programming model): which matches take stream 0, and where they send it. */
static void
look_smmu(void)
{
	uint32_t scr0 = reg_rd(smmu, SMMU_SCR0), id0 = reg_rd(smmu, SMMU_IDR0), id1 = reg_rd(smmu, SMMU_IDR1);
	unsigned page = (id1 >> 31) ? 0x10000 : 0x1000, pages = 2u << ((id1 >> 28) & 7);
	unsigned matches = id0 & 255, contexts = id1 & 255, found = 0;
	vm_offset_t gr1 = ml_io_map(hakios_board()->smmu.apps + page, 0x1000);

	say("usb: SMMU sCR0 %#x (unmatched streams %s), IDR0 %#x (%u matches), IDR1 %#x (%u contexts)\n", scr0,
	    scr0 & (1u << 10) ? "FAULT" : "BYPASS", id0, matches, id1, contexts);
	for (unsigned i = 0; i < matches && i < 128; i++) {
		uint32_t smr = reg_rd(smmu, SMMU_SMR(i)), s2cr = reg_rd(smmu, SMMU_S2CR(i));
		uint32_t id = smr & 0x7fff, mask = (smr >> 16) & 0x7fff;

		if (!(smr & (1u << 31)) || ((id ^ USB_SID) & ~mask)) {
			continue;
		}
		found++;
		say("usb: SMR%u %#x (id %#x mask %#x) takes stream 0: S2CR %#x, type %u (%s), context %u\n", i, smr, id, mask,
		    s2cr, (s2cr >> 16) & 3, ((s2cr >> 16) & 3) == 0 ? "translation" : ((s2cr >> 16) & 3) == 1 ? "BYPASS" : "FAULT",
		    s2cr & 255);
		if (((s2cr >> 16) & 3) == 0 && (s2cr & 255) < contexts && gr1) {
			unsigned cb = s2cr & 255;
			vm_offset_t ctx = ml_io_map(hakios_board()->smmu.apps + (uint64_t)(pages + cb) * page, 0x1000);

			say("usb:   CBAR%u %#x CBA2R%#x\n", cb, reg_rd(gr1, SMMU_CBAR(cb)), reg_rd(gr1, SMMU_CBA2R(cb)));
			if (ctx) {
				say("usb:   CB%u SCTLR %#x TCR %#x TCR2 %#x TTBR0 %#x:%08x MAIR0 %#x FSR %#x FAR %#x:%08x\n", cb,
				    reg_rd(ctx, SMMU_CB_SCTLR), reg_rd(ctx, SMMU_CB_TCR), reg_rd(ctx, SMMU_CB_TCR2),
				    reg_rd(ctx, SMMU_CB_TTBR0 + 4), reg_rd(ctx, SMMU_CB_TTBR0), reg_rd(ctx, SMMU_CB_MAIR0),
				    reg_rd(ctx, SMMU_CB_FSR), reg_rd(ctx, SMMU_CB_FAR + 4), reg_rd(ctx, SMMU_CB_FAR));
			}
		}
	}
	if (found == 0) {
		say("usb: no SMMU match takes stream 0: the controller's DMA goes %s\n",
		    scr0 & (1u << 10) ? "NOWHERE (unmatched streams fault)" : "straight to physical addresses (bypass)");
	}
}

void hakios_usb_init(void);

void
hakios_usb_init(void)
{
	if (!PE_parse_boot_argn("usb", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_USB_DWC3)) {
		say("usb: disabled: this board's board.dts lists no \"usb-dwc3\"\n");
		level = 0;
		return;
	}
	if (hakios_board()->usb.controller == 0 || hakios_board()->clocks.gcc == 0 || hakios_board()->smmu.apps == 0) {
		say("usb: disabled: the board does not say where the controller, GCC and the SMMU are (usb, clocks, smmu in soc.dtsi)\n");
		level = 0;
		return;
	}
	gcc = ml_io_map(hakios_board()->clocks.gcc, 0x10000 + 0xf000);
	dwc = ml_io_map(hakios_board()->usb.controller, 0x100000);
	smmu = ml_io_map(hakios_board()->smmu.apps, 0x1000);
	if (gcc == 0 || dwc == 0 || smmu == 0) {
		say("usb: cannot map the registers\n");
		level = 0;
		return;
	}
	level = level > 3 ? 3 : level;
	say("usb: level %u: %s\n", level, level == 1 ? "a look, reading only" : "a look, then the controller for the kernel");
	look_power();
	look_controller();
	look_smmu();
}

