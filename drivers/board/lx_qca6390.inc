/*
 * QCA6390 on PCIe0/MHI: the Wi-Fi transport and firmware bring-up for the UMI-style Kona
 * radio hardware (Redmi K40 / POCO F3, Mi 10), adapted from the working iOS 16 alioth port
 * (xiongnemo/hakios-alioth: hakios.wifi.c, umi_wifi.c, umi_pcie.c, umi_mhi.c, umi_rpmh.c).
 *
 * Included by drivers/board/lx.c after the kernel/lx callbacks. It provides the PCIe and MHI
 * bootstrap, the QCA6390 PMIC/RPMh rails, and the QRTR-over-MHI port ath11k uses instead of
 * the WPSS/GLINK path in board/wifi.c.
 */
#ifndef HAKIOS_LX_QCA6390_INC
#define HAKIOS_LX_QCA6390_INC

#include <stdbool.h>
#include <stdint.h>

extern int hakios_wifi_tell(const char *format, ...) __printflike(1, 2);
extern size_t hakios_wifi_last_tell(char *out, size_t size, uint64_t *at_ns);
extern const uint8_t *hakios_wifi_driver_file(const char *name, uint64_t *size);
extern bool hakios_wifi_radio_msi(unsigned long long *address, uint32_t *data, uint32_t *first_spi);
extern bool hakios_wifi_radio_map_at(uint64_t physical, uint64_t size, unsigned long long address);
extern bool hakios_wifi_umi_smmu_run(int (*action)(void *), void *context);
extern void hakios_wifi_umi_smmu_quiesce(void);
extern void hakios_wifi_join_file(void);
extern void hakios_lx_net_early(void);
extern void hakios_rpmh_lock(void);
extern void hakios_rpmh_unlock(void);

/* ---- RPMh rails and helpers (umi_rpmh.c) ---- */
/* UMI PM8150A L1 ACTIVE vote through the SM8250 RPMh apps DRV.
 * Adapted from the validated older UMI project; bounded waits, no recovery
 * or sleep/wake programming. Used by the gated UMI touch and PCIe clients. */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>

/* Preserve hardware diagnostics in the USB log even in quiet UI boots. */
extern void hakios_tl(const char *, ...) __printflike(1, 2);
#define printf hakios_tl
extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern lck_mtx_t hakios_rsc_lock;
int umi_rpmh_vreg_enable(const char *res, unsigned mv);
int umi_rpmh_wifi_power(void);
int umi_rpmh_bluetooth_power(void);
int umi_rpmh_camera_vreg(unsigned rail, bool enable);

/* Live downstream DT has two positional reg entries, no reg-names. */
#define RH_RSC_PA       0x18220000u
#define RH_TCS_PA       0x18220d00u
#define RH_TCS_SIZE     0x3000u
#define RH_DICT_PA      0x0c3f000cu
#define RH_DRV          2u
#define RH_ACTIVE_N     2u       /* DT order: ACTIVE 2, SLEEP 3, WAKE 3 */
#define RH_NORMAL_N     8u       /* hidden CONTROL TCS is not in this bank */
#define RH_TCS_STRIDE   0x2a0u
#define RH_CMD_STRIDE   0x14u
#define RH_IRQ_EN       0x00u
#define RH_IRQ_STATUS   0x04u
#define RH_IRQ_CLEAR    0x08u
#define RH_WAIT         0x10u
#define RH_CONTROL      0x14u
#define RH_STATUS       0x18u
#define RH_ENABLE       0x1cu
#define RH_MSGID        0x30u
#define RH_ADDR         0x34u
#define RH_DATA         0x38u
#define RH_CMD_STATUS   0x3cu
#define RH_AMC_EN       (1u << 16)
#define RH_TRIGGER      (1u << 24)
#define RH_ISSUED       (1u << 8)
#define RH_COMPLETE     (1u << 16)
#define RH_WRITE_ACK    (8u | (1u << 8) | (1u << 16))
#define RH_DB_MAGIC     0x0c0330dbu
#define RH_DB_HEADER    144u
#define RH_DB_ENTRY     24u
#define RH_DB_MAX       0x100000u /* policy bound, not a DT size */
#define RH_VRM          4u
#define RH_BCM          5u       /* (a bus clock manager: umi_rpmh_bcm_vote) */
#define RH_TIMEOUT_US   100000u

static vm_offset_t rh_rsc, rh_tcs, rh_db, rh_gic;
static uint32_t rh_db_size;
static unsigned rh_ncpt;
static unsigned rh_lock;
static bool rh_poisoned;
static uint32_t rh_uncertain_irq;

/*
 * The one TCS is every voter's here (the GPU's and the bus's votes, the cameras' rails, the radios'),
 * and they come from different threads at boot: wait a while for it rather than fail. Bluetooth, finding
 * it taken by the cameras' rails at cam=5, gave up for the whole boot ("power/clock setup failed errno=16").
 */
static bool
rh_take(void)
{
	for (unsigned waited = 0; waited < 500; waited++) {
		if (!__atomic_exchange_n(&rh_lock, 1, __ATOMIC_ACQUIRE)) {
			return true;
		}
		delay(1000);
	}
	printf("UMI RPMH: the TCS stayed busy for 500 ms\n");
	return false;
}

static uint32_t
rh_read(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
rh_write(vm_offset_t base, uint32_t off, uint32_t value)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = value;
	__asm__ volatile("dsb osh" ::: "memory");
}

static bool
rh_sync(uint32_t off, uint32_t value)
{
	rh_write(rh_tcs, off, value);
	for (unsigned i = 0; i < 1000; ++i) {
		if (rh_read(rh_tcs, off) == value) {
			return true;
		}
		delay(1);
	}
	printf("UMI RPMH: readback timeout off=%#x want=%#x got=%#x\n",
	    off, value, rh_read(rh_tcs, off));
	return false;
}

/* DB is little endian; avoid packed structs and unaligned Device loads. */
static uint16_t
rh_db16(uint32_t off)
{
	uint32_t v = rh_read(rh_db, off & ~3u);
	return (uint16_t)(v >> (8u * (off & 3u)));
}

static bool
rh_range(uint32_t off, uint32_t size)
{
	return off <= rh_db_size && size <= rh_db_size - off;
}

static int
rh_map(void)
{
	if (!rh_gic) rh_gic = ml_io_map(0x17a00000, 0x10000);
	if (!rh_rsc) {
		rh_rsc = ml_io_map(RH_RSC_PA, 0x100);
	}
	if (!rh_tcs) {
		rh_tcs = ml_io_map(RH_TCS_PA, RH_TCS_SIZE);
	}
	if (!rh_rsc || !rh_tcs) {
		printf("UMI RPMH: RSC/locator mapping failed\n");
		return ENOMEM;
	}
	uint32_t id = rh_read(rh_rsc, 0);
	uint32_t solver = rh_read(rh_rsc, 4);
	uint32_t config = rh_read(rh_rsc, 0x0c);
	unsigned major = (id >> 16) & 0xffu;
	unsigned count = (config >> (6u * RH_DRV)) & 0x3fu;
	rh_ncpt = (config >> 27) & 0x1fu;
	printf("UMI RPMH: rsc=%#x tcs=%#x DRV=%u id=%#x solver=%#x config=%#x TCS=%u ncpt=%u\n",
	    RH_RSC_PA, RH_TCS_PA, RH_DRV, id, solver, config, count, rh_ncpt);
	/* This client implements the pre-v3 layout only; do not guess v3 offsets. */
	if ((major != 1 && major != 2) || config == 0xffffffffu ||
	    solver == 0xffffffffu || count < RH_NORMAL_N ||
	    count > RH_TCS_SIZE / RH_TCS_STRIDE || rh_ncpt < 3 || rh_ncpt > 16) {
		printf("UMI RPMH: unsupported RSC geometry/revision\n");
		return ENODEV;
	}
	if (!rh_db) {
		/* umi live DT reserved-memory/cmd_db, not sweet's IMEM locator. */
		uint32_t pa = 0x80860000u;
		uint32_t size = 0x20000u;
		printf("UMI RPMH: cmd-db locator=%#x pa=%#x size=%#x\n", RH_DICT_PA, pa, size);
		/* Firmware supplies the reserved RAM address; never scan physical RAM. */
		if (pa < 0x80000000u || (pa & 3u) || (size & 3u) ||
		    size < RH_DB_HEADER || size > RH_DB_MAX ||
		    (uint64_t)pa + size > 0x100000000ULL) {
			printf("UMI RPMH: invalid cmd-db locator\n");
			return EINVAL;
		}
		rh_db = ml_io_map(pa, size);
		if (!rh_db) {
			return ENOMEM;
		}
		rh_db_size = size;
	}
	uint32_t db_version = rh_read(rh_db, 0);
	uint32_t magic = rh_read(rh_db, 4);
	uint32_t flags = rh_read(rh_db, 140);
	printf("UMI RPMH: cmd-db version=%#x magic=%#x checksum=%#x flags=%#x\n",
	    db_version, magic, rh_read(rh_db, 136), flags);
	/* Linux only checks magic; version 1 is an intentionally stricter policy. */
	if (magic != RH_DB_MAGIC || db_version != 1 || (flags & 1u)) {
		printf("UMI RPMH: unsupported/standalone cmd-db\n");
		return EINVAL;
	}
	return 0;
}

/* A resource of cmd-db: its address, and (ARC) where its levels are. VRM: rh_lookup(). */
static int
rh_lookup_slave(const char *res, unsigned want, uint32_t *address, uint32_t *aux_at, uint32_t *aux_len)
{
	uint32_t key[2] = {0, 0};
	for (unsigned i = 0; i < 8 && res[i]; ++i) {
		key[i / 4] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4));
	}
	unsigned matches = 0;
	for (unsigned i = 0; i < 8; ++i) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = rh_db16(h);
		if (!slave) {
			break;
		}
		uint32_t entries = RH_DB_HEADER + rh_db16(h + 2);
		uint32_t aux = RH_DB_HEADER + rh_db16(h + 4);
		unsigned count = rh_db16(h + 6);
		if (slave < 3 || slave > 5 || (entries & 3u) ||
		    !rh_range(entries, count * RH_DB_ENTRY) || !rh_range(aux, 0)) {
			printf("UMI RPMH: malformed cmd-db slave header %u\n", i);
			return EINVAL;
		}
		for (unsigned j = 0; j < count; ++j) {
			uint32_t e = entries + RH_DB_ENTRY * j;
			if (rh_read(rh_db, e) != key[0] || rh_read(rh_db, e + 4) != key[1]) {
				continue;
			}
			uint32_t addr = rh_read(rh_db, e + 16);
			/* (a regulator's address is 16-byte aligned, a bus clock manager's only 4: MC0 is 0x50000, SH0 is
			 * not -- its votes, the GPU's and the screen-off one, failed "invalid entry" until 2026-10-31) */
			if (slave != want || (addr >> 16) != want || (addr & (want == RH_BCM ? 3u : 15u)) ||
			    !rh_range(aux + rh_db16(e + 22), rh_db16(e + 20))) {
				printf("UMI RPMH: invalid entry for %s (slave %u, wanted %u)\n", res, slave, want);
				return EINVAL;
			}
			if (aux_at != NULL) *aux_at = aux + rh_db16(e + 22);
			if (aux_len != NULL) *aux_len = rh_db16(e + 20);
			/* UMI's firmware repeats some VRM entries across slave headers.
			 * An alias is harmless only when it resolves to the same register. */
			if (matches && *address != addr) {
				printf("UMI RPMH: conflicting addresses for %s: %#x / %#x\n", res, *address, addr);
				return EINVAL;
			}
			*address = addr;
			++matches;
			printf("UMI RPMH: %s addr=%#x slave=%u aux-version=%#x priority=%#x:%#x\n",
			    res, addr, slave, rh_db16(h + 8),
			    rh_read(rh_db, e + 8), rh_read(rh_db, e + 12));
		}
	}
	if (matches == 0) {
		printf("UMI RPMH: %s lookup matches=%u; refusing\n", res, matches);
		return ENODEV;
	}
	return 0;
}

static int
rh_lookup(const char *res, uint32_t *address)
{
	return rh_lookup_slave(res, RH_VRM, address, NULL, NULL);
}

static bool
rh_free(unsigned t)
{
	uint32_t b = t * RH_TCS_STRIDE;
	/* UEFI leaves AMC_EN set on an empty idle ACTIVE slot. No trigger,
	 * commands, wait mask or pending completion may remain. */
	return rh_read(rh_tcs, b + RH_STATUS) != 0 &&
	    rh_read(rh_tcs, b + RH_STATUS) != 0xffffffffu &&
	    (rh_read(rh_tcs, b + RH_CONTROL) & ~RH_AMC_EN) == 0 &&
	    rh_read(rh_tcs, b + RH_ENABLE) == 0 &&
	    rh_read(rh_tcs, b + RH_WAIT) == 0 &&
	    !(rh_read(rh_tcs, RH_IRQ_STATUS) & (1u << t));
}

/* One ACTIVE request of up to three commands (address + offsets[c] = values[c]) to one resource. */
static int
rh_send_cmds_locked(uint32_t address, const uint32_t *offsets, const uint32_t *values, unsigned commands)
{
	int chosen = -1;
	for (unsigned t = 0; t < RH_ACTIVE_N; ++t) {
		uint32_t b = t * RH_TCS_STRIDE;
		uint32_t enabled = rh_read(rh_tcs, b + RH_ENABLE);
		printf("UMI RPMH: ACTIVE TCS%u idle=%#x control=%#x enable=%#x wait=%#x\n",
		    t, rh_read(rh_tcs, b + RH_STATUS), rh_read(rh_tcs, b + RH_CONTROL),
		    enabled, rh_read(rh_tcs, b + RH_WAIT));
		if (enabled & ~((1u << rh_ncpt) - 1u)) {
			return EIO;
		}
		for (unsigned c = 0; c < rh_ncpt; ++c) {
			if ((enabled & (1u << c)) &&
			    (rh_read(rh_tcs, b + RH_ADDR + c * RH_CMD_STRIDE) & ~15u) == address) {
				printf("UMI RPMH: conflicting inherited VRM request in TCS%u\n", t);
				return EBUSY;
			}
		}
		if (chosen < 0 && rh_free(t)) {
			chosen = (int)t;
		}
	}
	if (chosen < 0) {
		printf("UMI RPMH: no empty idle ACTIVE TCS; leaving inherited state intact\n");
		return EBUSY;
	}
	unsigned t = (unsigned)chosen;
	uint32_t b = t * RH_TCS_STRIDE, bit = 1u << t;
	uint32_t irq_en = rh_read(rh_tcs, RH_IRQ_EN);
	uint32_t inherited_control = rh_read(rh_tcs, b + RH_CONTROL);
	if (irq_en == 0xffffffffu || !rh_free(t)) {
		return EBUSY;
	}
	rh_uncertain_irq = bit;
	/* Only this TCS's source is masked. Other sources/CPU IRQs remain intact. */
	if (!rh_sync(RH_IRQ_EN, irq_en & ~bit)) {
		rh_poisoned = true;
		return EIO;
	}
	if (!rh_free(t)) {
		/* No payload was touched. Do not acknowledge somebody else's IRQ. */
		if (!rh_sync(RH_IRQ_EN, (rh_read(rh_tcs, RH_IRQ_EN) & ~bit) | (irq_en & bit))) {
			rh_poisoned = true;
		}
		return EBUSY;
	}
	/* From here an uncertain write/timeout quarantines our slot for this boot. */
	rh_poisoned = true;
	uint32_t command_mask = (1u << commands) - 1;
	printf("UMI RPMH: TCS%u ACTIVE %#x = %u commands=%u second=%u irq-enable=%#x\n",
	    t, address, values[0], commands, commands > 1 ? values[1] : 0, irq_en);
	for (unsigned c = 0; c < commands; ++c) {
		uint32_t cmd = b + c * RH_CMD_STRIDE;
		if (!rh_sync(cmd + RH_MSGID, RH_WRITE_ACK) ||
		    !rh_sync(cmd + RH_ADDR, address + offsets[c]) ||
		    !rh_sync(cmd + RH_DATA, values[c])) {
			return EIO;
		}
	}
	if (!rh_sync(b + RH_WAIT, command_mask) || !rh_sync(b + RH_ENABLE, command_mask) ||
	    !rh_sync(b + RH_CONTROL, 0) || !rh_sync(b + RH_CONTROL, RH_AMC_EN)) {
		return EIO;
	}
	/* The live DT's DRV2 interrupt is SPI5 (GIC INTID37), level high.
	 * Latch a completion IRQ only while that line is masked at the GIC and
	 * belongs to nonsecure Group1. No GIC state is changed. Without this
	 * latch, a fast transaction can finish before the first busy sample and
	 * leave only CMD_STATUS values identical to the previous transaction.
	 */
	bool latch_irq = rh_gic && (rh_read(rh_gic, 0x84) & (1u << 5)) &&
	    !(rh_read(rh_gic, 0x104) & (1u << 5)) && !(rh_read(rh_gic, 0xc08) & (2u << 10));
	if (latch_irq && !rh_sync(RH_IRQ_EN, rh_read(rh_tcs, RH_IRQ_EN) | bit)) return EIO;
	rh_write(rh_tcs, b + RH_CONTROL, RH_AMC_EN | RH_TRIGGER);
	uint32_t irq = 0, idle = 0, status[3] = {0, 0, 0};
	bool done = false, progress = false;
	for (unsigned us = 0; us < RH_TIMEOUT_US; ++us) {
		irq = rh_read(rh_tcs, RH_IRQ_STATUS);
		idle = rh_read(rh_tcs, b + RH_STATUS);
		bool complete = true;
		for (unsigned c = 0; c < commands; ++c) {
			status[c] = rh_read(rh_tcs, b + RH_CMD_STATUS + c * RH_CMD_STRIDE);
			complete &= status[c] != 0xffffffffu &&
			    (status[c] & (RH_ISSUED | RH_COMPLETE)) == (RH_ISSUED | RH_COMPLETE);
		}
		/* A fresh IRQ or observed execution transition excludes stale CMD_STATUS. */
		progress |= idle == 0 || !complete;
		if (idle && idle != 0xffffffffu && irq != 0xffffffffu &&
		    ((irq & bit) || progress) && complete) {
			done = true;
			break;
		}
		delay(1);
	}
	printf("UMI RPMH: TCS%u done=%d latch=%d irq=%#x idle=%#x control=%#x cmd-status=%#x/%#x/%#x\n",
	    t, done, latch_irq, irq, idle, rh_read(rh_tcs, b + RH_CONTROL), status[0], status[1], status[2]);
	if (!done) {
		printf("UMI RPMH: timeout; TCS quarantined, IRQ remains masked; no reset/retry\n");
		return ETIMEDOUT;
	}
	/* Proven completion: clear trigger before mode, then free only our commands. */
	if (!rh_sync(RH_IRQ_EN, rh_read(rh_tcs, RH_IRQ_EN) & ~bit) ||
	    !rh_sync(b + RH_CONTROL, RH_AMC_EN) || !rh_sync(b + RH_CONTROL, inherited_control) ||
	    !rh_sync(b + RH_ENABLE, 0) || !rh_sync(b + RH_WAIT, 0)) {
		return EIO;
	}
	rh_write(rh_tcs, RH_IRQ_CLEAR, bit); /* W1C: never clear other TCS bits */
	if ((rh_read(rh_tcs, RH_IRQ_STATUS) & bit) ||
	    !rh_sync(RH_IRQ_EN, (rh_read(rh_tcs, RH_IRQ_EN) & ~bit) | (irq_en & bit))) {
		return EIO;
	}
	rh_poisoned = false;
	printf("UMI RPMH: ACTIVE vote complete (rail voltage requires hardware verification)\n");
	return 0;
}

static int
rh_send_cmds(uint32_t address, const uint32_t *offsets, const uint32_t *values, unsigned commands)
{
	/* Share the sequencer lock with ADSP/MPSS. Panic cleanup cannot wait for
	 * a mutex held by another stopped CPU.
	 */
	if (ml_get_interrupts_enabled()) lck_mtx_lock(&hakios_rsc_lock);
	else if (!lck_mtx_try_lock(&hakios_rsc_lock)) return EBUSY;
	int error = rh_send_cmds_locked(address, offsets, values, commands);
	if (rh_poisoned && rh_uncertain_irq) {
		uint32_t irq_en = rh_read(rh_tcs, RH_IRQ_EN);
		if (irq_en != 0xffffffffu) (void)rh_sync(RH_IRQ_EN, irq_en & ~rh_uncertain_irq);
	}
	if (!rh_poisoned) rh_uncertain_irq = 0;
	lck_mtx_unlock(&hakios_rsc_lock);
	return error;
}

static int
rh_send_state(uint32_t address, unsigned mv, bool set_ldo_mode, bool enable)
{
	/* Touch's PMIC5 LDO needs HPM. Wi-Fi's shared SMPS/LDO rails retain
	 * their inherited mode; a PMIC5 LDO mode must not be applied to an SMPS. */
	const uint32_t offsets[3] = {0, set_ldo_mode ? 8u : 4u, 4};
	const uint32_t values[3] = {mv, set_ldo_mode ? 7u : (uint32_t)enable, (uint32_t)enable};
	return rh_send_cmds(address, offsets, values, set_ldo_mode ? 3 : 2);
}

static int
rh_send(uint32_t address, unsigned mv, bool set_ldo_mode)
{
	return rh_send_state(address, mv, set_ldo_mode, true);
}

/*
 * An ACTIVE vote for a power domain's level (an ARC resource of cmd-db, "mmcx.lvl", say): the lowest of
 * its levels (cmd-db's aux data, 16-bit corners: 64 low SVS, 128 SVS, 192 SVS L1, 256 NOM, 384 turbo) that
 * is at least `corner`, sent as that level's index -- as Linux rpmhpd does. Held until reset; a vote
 * only raises the domain (the levels of the other voters still count).
 */
#define RH_ARC          3u
int umi_rpmh_arc_level(const char *res, unsigned corner);
int umi_rpmh_bcm_vote(const char *res, unsigned vote_x, unsigned vote_y);

/*
 * An ACTIVE vote of a bus clock manager (a BCM resource of cmd-db: "MC0" the DDR, "SH0" the system
 * cache's fabric): x the average, y the peak, in the BCM's own units, 14 bits each (Linux
 * include/soc/qcom/tcs.h BCM_TCS_CMD: commit 30, valid 29, x << 14, y). 0x3fff each asks for the most
 * the bus has. Held until reset.
 */

int
umi_rpmh_bcm_vote(const char *res, unsigned vote_x, unsigned vote_y)
{
	uint32_t address = 0, aux = 0, len = 0;
	int error = EIO;

	if (!rh_take()) return EBUSY;
	if (rh_poisoned) goto out;
	error = rh_map();
	if (!error) error = rh_lookup_slave(res, RH_BCM, &address, &aux, &len);
	if (!error) {
		const uint32_t offsets[1] = {0};
		const uint32_t values[1] = {1u << 30 | 1u << 29 | (vote_x & 0x3fffu) << 14 | (vote_y & 0x3fffu)};

		printf("UMI RPMH: %s BCM unit data %#x %#x\n", res, len >= 4 ? rh_read(rh_db, aux & ~3u) : 0, len);
		error = rh_send_cmds(address, offsets, values, 1);
	}
out:
	printf("UMI RPMH: %s ACTIVE bus vote %#x/%#x: error %d\n", res, vote_x, vote_y, error);
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

int
umi_rpmh_arc_level(const char *res, unsigned corner)
{
	uint32_t address = 0, aux = 0, len = 0, level = 0;
	int error = EIO;
	char levels[96];
	int n = 0;
	bool found = false;

	if (!rh_take()) return EBUSY;
	if (rh_poisoned) goto out;
	error = rh_map();
	if (!error) error = rh_lookup_slave(res, RH_ARC, &address, &aux, &len);
	if (!error && (len < 2 || len > 32 || (len & 1u))) {
		printf("UMI RPMH: %s has %u bytes of levels\n", res, len);
		error = EINVAL;
	}
	for (uint32_t i = 0; !error && i < len / 2; i++) {
		unsigned c = rh_db16(aux + 2 * i);

		n += snprintf(levels + n, sizeof(levels) - (size_t)n, " %u", c);
		if (!found && c >= corner) {
			level = i;
			found = true;
		}
	}
	if (!error) {
		printf("UMI RPMH: %s levels:%s; corner %u is level %u\n", res, levels, corner, found ? level : 99);
		if (!found) error = ERANGE;
	}
	if (!error) {
		const uint32_t offsets[1] = {0}, values[1] = {level};

		error = rh_send_cmds(address, offsets, values, 1);
	}
out:
	printf("UMI RPMH: %s ACTIVE corner %u: error %d\n", res, corner, error);
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

/* Camera owns these three PM8009 supplies. Wi-Fi, Bluetooth and touch use
 * other resources. Drop only votes successfully established by this client.
 * Values are the actual Android rear-1x startup requests, including L1's
 * PMIC voltage-step rounding to 1104 mV.
 */
int
umi_rpmh_camera_vreg(unsigned rail, bool enable)
{
	static const struct { const char *resource; unsigned mv; } rails[] = {
		{ "ldof6", 2850 }, { "ldof7", 1800 }, { "ldof1", 1104 },
	};
	static bool owned[3];
	if (rail >= sizeof(rails) / sizeof(rails[0])) return EINVAL;
	if (!rh_take()) return EBUSY;
	int error = 0;
	uint32_t address = 0;
	if (owned[rail] == enable) goto out;
	if (rh_poisoned) { error = EIO; goto out; }
	error = rh_map();
	if (!error) error = rh_lookup(rails[rail].resource, &address);
	if (!error) error = rh_send_state(address, rails[rail].mv, true, enable);
	if (!error) owned[rail] = enable;
	printf("UMI RPMH: camera %s %u mV enable=%u error=%d\n",
	    rails[rail].resource, rails[rail].mv, enable, error);
out:
	if (error) printf("UMI RPMH: camera supply %u enable=%u refused errno=%d poisoned=%u\n",
	    rail, enable, error, rh_poisoned);
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

/*
 * alioth: the PM8150A LDOs its cameras use (hakios.camera.c), by name and only at the device tree's
 * voltages: L2C 1.2 V (the macro's VDIG; the display's DVDD too, which the camera driver never switches
 * off), L3C 1.2 V (the ultra-wide's VDIG), L5C 1.8 V (the four sensors' VIO), L7C 2.856 V (the wide one's
 * lens motor). PMIC5 LDO high power mode, enabled or not.
 */
int umi_rpmh_camera_ldo(const char *res, unsigned mv, bool enable);

int
umi_rpmh_camera_ldo(const char *res, unsigned mv, bool enable)
{
	static const struct { const char *resource; unsigned mv; } rails[] = {
		{ "ldoc2", 1200 }, { "ldoc3", 1200 }, { "ldoc5", 1800 }, { "ldoc7", 2856 },
	};
	bool known = false;

	for (unsigned i = 0; res != NULL && i < sizeof(rails) / sizeof(rails[0]); i++) {
		known |= strcmp(res, rails[i].resource) == 0 && mv == rails[i].mv;
	}
	if (!known) {
		printf("UMI RPMH: camera rail %s at %u mV is not one of alioth's\n", res ? res : "(none)", mv);
		return EINVAL;
	}
	if (!rh_take()) return EBUSY;
	int error = EIO;
	uint32_t address = 0;
	if (rh_poisoned) goto out;
	error = rh_map();
	if (!error) error = rh_lookup(res, &address);
	if (!error) error = rh_send_state(address, mv, true, enable);
	printf("UMI RPMH: camera %s %u mV enable=%u error=%d\n", res, mv, enable, error);
out:
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

/*
 * (12-04) alioth: the PM8150B PD PHY's supply (hakios.pd.c, usb_pd=1): vdd-pdphy = PM8150 L2 ("ldoa2") at the device
 * tree's 3.072 V, PMIC5 LDO high power mode (Linux's PD PHY driver asks 3 mA of it), enabled. Held until reset.
 */
int umi_rpmh_pdphy_ldo(void);

int
umi_rpmh_pdphy_ldo(void)
{
	if (!rh_take()) return EBUSY;
	int error = EIO;
	uint32_t address = 0;
	if (rh_poisoned) goto out;
	error = rh_map();
	if (!error) error = rh_lookup("ldoa2", &address);
	if (!error) error = rh_send_state(address, 3072, true, true);
	printf("UMI RPMH: PD PHY ldoa2 3072 mV enable error=%d\n", error);
out:
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

int
umi_rpmh_vreg_enable(const char *res, unsigned mv)
{
	/* Board-specific helper: do not apply PMIC5-LDO policy to arbitrary resources. */
	/* umi: st,fts vdd-supply -> PM8150A L1, resource ldoc1, exactly 1.8V. */
	if (!res || strcmp(res, "ldoc1") || mv != 1800) {
		printf("UMI RPMH: expected ldoc1 at 1800 mV\n");
		return EINVAL;
	}
	if (!rh_take()) {
		return EBUSY;
	}
	int error = EIO;
	uint32_t address = 0;
	if (rh_poisoned) {
		printf("UMI RPMH: previous uncertain transaction; refusing further access\n");
		goto out;
	}
	error = rh_map();
	if (!error) {
		error = rh_lookup(res, &address);
	}
	if (!error) {
		error = rh_send(address, mv, true);
	}
out:
	if (error) {
		printf("UMI RPMH: enable failed errno=%d\n", error);
	}
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

/* Exact UMI supplies from the merged stock DT, not a generic regulator API.
 * ACTIVE votes are held until reset; no SLEEP/WAKE votes or shared-rail disable.
 * Called only by the explicit PCIe diagnostic, with the endpoint held in reset.
 */
int
umi_rpmh_wifi_power(void)
{
	static const struct { const char *resource; unsigned mv; } rails[] = {
		{ "smpa4", 1800 }, /* WLAN IO */
		{ "smpa6", 950 },  /* WLAN AON */
		{ "smpa5", 1900 }, /* WLAN RFA1 */
		{ "smpc8", 1350 }, /* WLAN RFA2 */
		{ "ldoa9", 1200 }, /* PCIe vreg-1p8: DT actually requests 1.2 V */
		{ "ldoa5", 880 },  /* PCIe vreg-0p9 */
	};
	if (!rh_take()) return EBUSY;
	int error = EIO;
	uint32_t addresses[sizeof(rails) / sizeof(rails[0])];
	if (rh_poisoned) goto out;
	error = rh_map();
	/* Validate every resource before starting the first power transaction. */
	for (unsigned i = 0; !error && i < sizeof(rails) / sizeof(rails[0]); ++i)
		error = rh_lookup(rails[i].resource, &addresses[i]);
	for (unsigned i = 0; !error && i < sizeof(rails) / sizeof(rails[0]); ++i) {
		printf("UMI RPMH: Wi-Fi/PCIe %s minimum=%u mV\n", rails[i].resource, rails[i].mv);
		error = rh_send(addresses[i], rails[i].mv, false);
	}
out:
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

/* QCA6390 BT rails from the UMI stock DT; all are shared with WLAN. */
int
umi_rpmh_bluetooth_power(void)
{
	static const struct { const char *resource; unsigned mv; } rails[] = {
		{ "smpa6", 950 },  /* AON */
		{ "smpa5", 1900 }, /* RFA1 */
		{ "smpc8", 1350 }, /* RFA2 */
		{ "ldoa16", 3025 },/* ASD, minimum of stock 3025-3300 mV range */
	};
	if (!rh_take()) return EBUSY;
	int error = EIO;
	uint32_t addresses[sizeof(rails) / sizeof(rails[0])];
	if (rh_poisoned) goto out;
	error = rh_map();
	for (unsigned i = 0; !error && i < sizeof(rails) / sizeof(rails[0]); ++i)
		error = rh_lookup(rails[i].resource, &addresses[i]);
	for (unsigned i = 0; !error && i < sizeof(rails) / sizeof(rails[0]); ++i) {
		printf("UMI RPMH: Bluetooth %s minimum=%u mV\n", rails[i].resource, rails[i].mv);
		error = rh_send(addresses[i], rails[i].mv, false);
	}
out:
	__atomic_store_n(&rh_lock, 0, __ATOMIC_RELEASE);
	return error;
}

#undef printf

/* ---- PCIe0 bootstrap (umi_pcie.c) ---- */
/* Xiaomi Mi 10 PCIe0 bootstrap. Register values and PHY data are from the
 * merged UMI stock DT and Kona register definitions. This diagnostic stops
 * with QCA6390 memory decoding enabled and bus mastering disabled.
 */
#include "umi_pcie.h"
#include <sys/errno.h>
#include "umi_pcie_phy.h"

#define GCC  0x00100000u
#define GPIO 0x0f900000u /* Kona NORTH tile: TLMM base + 0x900000. */
#define PARF 0x01c00000u
#define PHY  0x01c06000u
#define DBI  0x60000000u
#define ATU  0x60001000u
#define CONF 0x60100000u
#define BAR  0x60300000u
#define BIT(n) (1u << (n))
#define TRY(expr) do { error = (expr); if (error) goto fail; } while (0)

static uint32_t rd(struct umi_pcie *p, uint32_t addr)
{
	return p->io->read32(p->io->context, addr);
}
static void wr(struct umi_pcie *p, uint32_t addr, uint32_t value)
{
	p->io->write32(p->io->context, addr, value);
}
static void pause_us(struct umi_pcie *p, unsigned us)
{
	p->io->delay_us(p->io->context, us);
}
static void report(struct umi_pcie *p, const char *name, uint32_t value)
{
	if (p->io->report) p->io->report(p->io->context, name, value);
}
static int update(struct umi_pcie *p, uint32_t addr, uint32_t clear, uint32_t set)
{
	uint32_t value = rd(p, addr);
	if (value == UINT32_MAX) return EIO;
	wr(p, addr, (value & ~clear) | set);
	return 0;
}
static int wait_bits(struct umi_pcie *p, uint32_t addr, uint32_t mask,
    uint32_t wanted, unsigned timeout_us)
{
	uint32_t value = 0;
	for (unsigned us = 0; us < timeout_us; us += 10) {
		value = rd(p, addr);
		if (value == UINT32_MAX) return EIO;
		if ((value & mask) == wanted) return 0;
		pause_us(p, 10);
	}
	report(p, "poll timeout address", addr);
	report(p, "poll timeout value", value);
	return ETIMEDOUT;
}
static int gpio_output(struct umi_pcie *p, unsigned pin, bool high, uint32_t config)
{
	/* Set output latch before output-enable/mux to avoid a reset glitch. */
	int error = update(p, GPIO + pin * 0x1000 + 4, BIT(1), high ? BIT(1) : 0);
	if (error) return error;
	return update(p, GPIO + pin * 0x1000, 0x3ff, config | BIT(9));
}
static int source_xo(struct umi_pcie *p, uint32_t cmd)
{
	/* 19.2 MHz XO, divide by 1. This is the stock Gen1/Gen2 refgen rate. */
	int error = update(p, cmd + 4, 0x371f, 1);
	if (error) return error;
	error = update(p, cmd, 0, 1);
	return error ? error : wait_bits(p, cmd, 1, 0, 10000);
}
static int branch(struct umi_pcie *p, uint32_t offset)
{
	int error = update(p, GCC + offset, 0, 1);
	return error ? error : wait_bits(p, GCC + offset, BIT(31), 0, 10000);
}
static int clocks(struct umi_pcie *p)
{
	int error;
	/* GDSC status is checked before accessing the PCIe controller/PHY. */
	TRY(update(p, GCC + 0x6b004, 7, 0));
	pause_us(p, 1);
	TRY(wait_bits(p, GCC + 0x6b004, BIT(31), BIT(31), 10000));
	TRY(source_xo(p, GCC + 0x6b038));
	TRY(source_xo(p, GCC + 0x6f014));
	TRY(branch(p, 0x8c004)); /* QCA6390 reference clock/LDO. */
	TRY(branch(p, 0x6f02c));
	TRY(branch(p, 0x9000c));
	TRY(branch(p, 0x8d058));
	/* The AXI and PIPE clocks must not retain memory/peripheral state. */
	TRY(update(p, GCC + 0x6b01c, 0x6000, 0));
	/* Force diagnostic AHB/SLV clocks on. In HWCG mode the halt bit can
	 * assert merely because the bus is idle, so it is not a readiness test. */
	TRY(update(p, GCC + 0x6b014, 0x6002, 0));
	TRY(update(p, GCC + 0x6b024, BIT(1), 0));
	TRY(update(p, GCC + 0x6b02c, 0x6000, 0));
	TRY(update(p, GCC + 0x52008, 0, 0x2f)); /* All PCIe0 votes except PIPE. */
	static const uint32_t gates[] = {0x6b010, 0x6b014, 0x6b01c, 0x6b024, 0x6b028};
	for (unsigned i = 0; i < sizeof(gates) / sizeof(gates[0]); i++)
		TRY(wait_bits(p, GCC + gates[i], BIT(31), 0, 10000));
	static const uint32_t resets[] = {0x6b000, 0x6c01c};
	for (unsigned i = 0; i < sizeof(resets) / sizeof(resets[0]); i++) {
		TRY(update(p, GCC + resets[i], 0, 1));
		pause_us(p, 1000);
		TRY(update(p, GCC + resets[i], 1, 0));
	}
	return 0;
fail:
	return error;
}
static int outbound(struct umi_pcie *p, unsigned index, uint32_t type,
    uint32_t start, uint32_t end, uint32_t target)
{
	uint32_t a = ATU + index * 0x200;
	wr(p, a + 4, 0);
	wr(p, a, type);
	wr(p, a + 8, start);
	wr(p, a + 12, 0);
	wr(p, a + 16, end);
	wr(p, a + 20, target);
	wr(p, a + 24, 0);
	wr(p, a + 4, BIT(31));
	return wait_bits(p, a + 4, BIT(31), BIT(31), 1000);
}

void umi_pcie_quiesce(struct umi_pcie *p)
{
	if (!p || !p->io) return;
	if (p->msi_cap) {
		uint32_t cap = rd(p, CONF + p->msi_cap);
		if (cap != UINT32_MAX) wr(p, CONF + p->msi_cap, cap & ~BIT(16));
		p->msi_cap = 0;
	}
	/* Stop protected firmware DMA before asserting reset. Enumeration alone
	 * never enables bus mastering. Shared power/clock votes remain held. */
	if (p->dma_enabled) {
		uint32_t command = rd(p, CONF + 4);
		if (command != UINT32_MAX) wr(p, CONF + 4, (command & 0xffff) & ~4u);
		wr(p, DBI + 4, 2);
		p->dma_enabled = false;
	}
	(void)gpio_output(p, 79, false, 1);
	pause_us(p, 1000); /* PERST propagation before the SMMU can be restored. */
	(void)gpio_output(p, 20, false, 3 | (7u << 6));
	p->enumerated = false;
}

int umi_pcie_enumerate(struct umi_pcie *p, const struct umi_pcie_io *io)
{
	if (!p || !io || !io->read32 || !io->write32 || !io->power_on || !io->delay_us)
		return EINVAL;
	if (p->io) return EBUSY;
	p->io = io;
	int error;
	TRY(gpio_output(p, 79, false, 1));
	pause_us(p, 1000);
	TRY(io->power_on(io->context));
	/* UMI stock pinctrl: CLKREQ mux1/pull-up; WAKE input/pull-up. */
	TRY(update(p, GPIO + 80 * 0x1000, 0x3ff, 7));
	TRY(update(p, GPIO + 81 * 0x1000, 0x3ff, 3));
	TRY(gpio_output(p, 20, true, 3 | (7u << 6)));
	pause_us(p, 1000);
	TRY(clocks(p));
	report(p, "power and clocks ready", rd(p, GCC + 0x6b004));
	wr(p, PARF + 0x1000, 4); /* Root complex. */
	TRY(update(p, PARF + 0x40, 1, 0));
	wr(p, PARF + 0x350, 0);
	wr(p, PARF, 0x365e);
	TRY(update(p, PARF + 0x174, 0, BIT(4)));
	wr(p, PARF + 0x22c, 0); /* No unhandled PCIe interrupts during enumeration. */
	wr(p, PARF + 0x358, 0x04000000);
	TRY(update(p, PARF + 0x1a8, 0, BIT(31)));
	for (unsigned i = 0; i < sizeof(umi_pcie_phy) / sizeof(umi_pcie_phy[0]); i++) {
		wr(p, PHY + umi_pcie_phy[i].offset, umi_pcie_phy[i].value);
		if (umi_pcie_phy[i].delay_us) pause_us(p, umi_pcie_phy[i].delay_us);
	}
	pause_us(p, 1000);
	TRY(update(p, GCC + 0x52008, 0, BIT(4))); /* PIPE: vendor skips halt polling. */
	TRY(wait_bits(p, PHY + 0x814, BIT(6), 0, 100000));
	report(p, "PHY ready", rd(p, PHY + 0x814));
	pause_us(p, 10000); /* UMI DT ep-latency=10 ms. */
	TRY(gpio_output(p, 79, true, 1));
	pause_us(p, 1000);
	TRY(update(p, DBI + 0x80c, 0x1f00, 0x100));
	wr(p, DBI + 0x8a8, 0x20);
	TRY(update(p, DBI + 0x890, BIT(0), 0));
	TRY(update(p, DBI + 0x8bc, 0, BIT(0)));
	wr(p, DBI + 0x154, 0x55555555);
	TRY(update(p, DBI + 0x8bc, BIT(0), 0));
	TRY(update(p, DBI + 0xa0, 0xf, 2)); /* Gen2 x1: stock UMI link rate. */
	/* Write only the control half of the PCIe capability (upper half is W1C). */
	uint32_t control = rd(p, DBI + 0x78);
	if (control == UINT32_MAX) { error = EIO; goto fail; }
	wr(p, DBI + 0x78, (control & 0xffff) & ~0x7000u);
	TRY(update(p, PARF + 0x1b0, 0, BIT(8)));
	TRY(wait_bits(p, DBI + 0xf28, BIT(10), BIT(10), 100000));
	TRY(wait_bits(p, DBI + 0x80, BIT(29), BIT(29), 100000));
	report(p, "link status", rd(p, DBI + 0x80));
	wr(p, DBI + 0x18, 0x00010100); /* Primary 0, secondary/subordinate 1. */
	wr(p, DBI + 0x20, 0x60306030); /* 1 MiB non-prefetchable bridge window. */
	wr(p, DBI + 0xb40, 0x14); /* AUX 19.2 MHz. */
	TRY(outbound(p, 0, 4, CONF, CONF + 0xfff, 0x01000000)); /* CFG0, 01:00.0 */
	uint32_t id = 0;
	for (unsigned i = 0; i < 1000; i++) {
		id = rd(p, CONF);
		if (id == 0x110117cb) break;
		pause_us(p, 1000);
	}
	report(p, "endpoint PCI ID", id);
	if (id != 0x110117cb) { error = ENODEV; goto fail; }
	uint32_t command = rd(p, CONF + 4), bar = rd(p, CONF + 0x10);
	if (command == UINT32_MAX || bar == UINT32_MAX || (bar & 1) ||
	    ((bar >> 1) & 3) == 1 || ((bar >> 1) & 3) == 3) {
		error = EIO; goto fail;
	}
	/* QCA6390's known 1 MiB BAR; never enable DMA before installing its SMMU. */
	wr(p, CONF + 4, ((command & 0xffff) & ~7u) | BIT(10));
	if (rd(p, CONF + 4) & 4) { error = EIO; goto fail; }
	/* The SID table can contain uninitialized values after reset.
	 * Initialize this owned, single-endpoint controller like the stock driver,
	 * after checking QCA6390 identity and disabling endpoint bus mastering. */
	for (unsigned i = 0; i < 256; i++) {
		wr(p, PARF + 0x2000 + 4 * i, 0);
		if (rd(p, PARF + 0x2000 + 4 * i) != 0) { error = EIO; goto fail; }
	}
	report(p, "BDF-to-SID table initialized, DMA disabled", 256);
	wr(p, CONF + 0x10, BAR | (bar & 15));
	if ((bar & 6) == 4) wr(p, CONF + 0x14, 0);
	TRY(outbound(p, 1, 0, BAR, BAR + 0xfffff, BAR));
	wr(p, DBI + 4, 2); /* Root bridge memory decode only. */
	wr(p, CONF + 4, ((command & 0xffff) & ~7u) | 2 | BIT(10));
	report(p, "endpoint command", rd(p, CONF + 4));
	report(p, "endpoint BAR0", rd(p, CONF + 0x10));
	if ((rd(p, CONF + 4) & 7) != 2 || (rd(p, CONF + 0x10) & ~15u) != BAR) {
		error = EIO; goto fail;
	}
	uint32_t version = rd(p, BAR + 8);
	report(p, "MHI version (DMA disabled)", version);
	if (version != 0x01000000) {
		report(p, "MHI register length", rd(p, BAR));
		report(p, "MHI control", rd(p, BAR + 0x38));
		report(p, "MHICFG", rd(p, BAR + 0x10));
		report(p, "channel doorbells", rd(p, BAR + 0x18));
		report(p, "event doorbells", rd(p, BAR + 0x20));
		report(p, "BHI offset", rd(p, BAR + 0x28));
		report(p, "BHIE offset", rd(p, BAR + 0x2c));
		if (rd(p, BAR + 0x28) == 0x100) {
			report(p, "BHI major version", rd(p, BAR + 0x104));
			report(p, "BHI execution environment", rd(p, BAR + 0x128));
		}
	}
	/* Captured on real UMI PBL: MHIVER has a placeholder, BHI is readable. */
	bool cold_pbl = version == 0xdeadbeef && rd(p, BAR) == 0x100 &&
	    rd(p, BAR + 0x18) == 0x300 && rd(p, BAR + 0x20) == 0x700 &&
	    rd(p, BAR + 0x28) == 0x100 && rd(p, BAR + 0x2c) == 0x224 &&
	    rd(p, BAR + 0x104) == 1 && rd(p, BAR + 0x128) == 0;
	if (version != 0x01000000 && !cold_pbl) { error = ENODEV; goto fail; }
	if (cold_pbl) report(p, "QCA6390 cold PBL signature validated", 1);
	p->enumerated = true;
	return 0;
fail:
	p->failed = true;
	report(p, "enumeration failed errno", (uint32_t)error);
	umi_pcie_quiesce(p);
	return error;
}

int umi_pcie_enable_dma(struct umi_pcie *p)
{
	if (!p || !p->io || !p->enumerated || p->failed) return ENODEV;
	if (p->dma_enabled) return EALREADY;
	/* Kona hashes the two BDF bytes (bus 1, devfn 0) using CRC-8/0x07.
	 * SID table contains the low byte; PCIe0 supplies the wired 0x1c00 base. */
	uint8_t hash = 0;
	const uint8_t bdf[] = {1, 0};
	for (unsigned i = 0; i < sizeof(bdf); i++) {
		hash ^= bdf[i];
		for (unsigned b = 0; b < 8; b++) hash = (hash << 1) ^ ((hash & 0x80) ? 7 : 0);
	}
	uint32_t route = PARF + 0x2000 + 4 * hash;
	uint32_t old = rd(p, route), wanted = 0x01000100;
	report(p, "BDF-to-SID route address", route);
	report(p, "BDF-to-SID previous route", old);
	if (old != 0 && old != wanted) return EBUSY;
	wr(p, route, wanted);
	if (rd(p, route) != wanted) return EIO;
	uint32_t command = rd(p, CONF + 4);
	if (command == UINT32_MAX || (command & 7) != 2) return EIO;
	/* SM8250 defaults to BDF-to-SID bypass. A table alone does not route
	 * requests through the owned context; explicitly enable translation. */
	report(p, "BDF-to-SID configuration before", rd(p, PARF + 0x2c00));
	int error = update(p, PARF + 0x2c00, 1, 0);
	if (error || (rd(p, PARF + 0x2c00) & 1)) return EIO;
	report(p, "BDF-to-SID configuration after", rd(p, PARF + 0x2c00));
	wr(p, DBI + 4, 6); /* Allow protected endpoint transactions upstream. */
	wr(p, CONF + 4, (command & 0xffff) | 4);
	p->dma_enabled = true; /* Quiesce must clear it even if readback fails. */
	if ((rd(p, CONF + 4) & 7) != 6) return EIO;
	report(p, "protected DMA stream", 0x1c01);
	return 0;
}

int umi_pcie_prepare_radio(struct umi_pcie *p)
{
	if (!p || !p->io || !p->enumerated || p->failed) return ENODEV;
	if (p->dma_enabled) return EBUSY;
	/* UMI DT sets qcom,set-wlaon-pwr-ctrl. CNSS clears SHUTDOWN_EN and
	 * VDD4BLOW_SW_EN in WLAON_QFPROM_PWR_CTRL before the first MHI request.
	 * This disables those bits; it never enables fuse programming. */
	uint32_t saved_window = rd(p, BAR + 0x310c);
	if (saved_window == UINT32_MAX || saved_window == 0xdeadbeef) return EIO;
	wr(p, BAR + 0x310c, 0x4000003f); /* Internal 0x01f80000 window. */
	int error = EIO;
	if ((rd(p, BAR + 0x310c) & 0x4000003f) == 0x4000003f) {
		uint32_t power = rd(p, BAR + 0x8031c);
		report(p, "WLAON power control before", power);
		if (power != UINT32_MAX && power != 0xdeadbeef) {
			wr(p, BAR + 0x8031c, power & ~5u);
			uint32_t now = rd(p, BAR + 0x8031c);
			report(p, "WLAON power control after", now);
			if (now == (power & ~5u)) error = 0;
		}
	}
	wr(p, BAR + 0x310c, saved_window);
	return error;
}

int umi_pcie_setup_mhi_msi(struct umi_pcie *p, uint64_t address, uint32_t data)
{
	if (!p || !p->io || !p->enumerated || p->failed) return ENODEV;
	if (p->dma_enabled || p->msi_cap) return EBUSY;
	if ((address & 3) || data > 0xffff || (data & 31)) return EINVAL;
	uint32_t cap = rd(p, CONF + 0x34) & 0xff;
	uint64_t seen = 0;
	for (unsigned i = 0; i < 48 && cap; i++) {
		if (cap < 0x40 || cap > 0xfc || (cap & 3) || (seen & (1ull << (cap / 4)))) return EINVAL;
		seen |= 1ull << (cap / 4);
		uint32_t header = rd(p, CONF + cap);
		if (header == UINT32_MAX) return EIO;
		if ((header & 0xff) == 5) {
			uint32_t control = header >> 16;
			bool wide = (control & 0x80) != 0;
			if (((control >> 1) & 7) < 5 || !(control & 0x100)) return ENOTSUP;
			if (!wide && address > UINT32_MAX) return ERANGE;
			uint32_t msg = cap + (wide ? 12 : 8), mask = msg + 4;
			if (mask > 0xfc) return EINVAL;
			wr(p, CONF + cap, header & ~BIT(16));
			wr(p, CONF + mask, UINT32_MAX);
			wr(p, CONF + cap + 4, (uint32_t)address);
			if (wide) wr(p, CONF + cap + 8, (uint32_t)(address >> 32));
			wr(p, CONF + msg, data);
			wr(p, CONF + mask, 0xfffffff8); /* UMI MHI owns vectors 0, 1 and 2. */
			wr(p, CONF + cap, (header & ~(0x71u << 16)) | (0x51u << 16));
			p->msi_cap = cap;
			if (!(rd(p, CONF + cap) & BIT(16))) return EIO;
			report(p, "MHI MSI address low", (uint32_t)address);
			report(p, "MHI MSI data", data);
			return 0;
		}
		cap = (header >> 8) & 0xff;
	}
	return ENODEV;
}


/* ---- MHI transport (umi_mhi.c) ---- */
/* QCA6390's BHI/BHIE firmware transfer, with UMI's bounded DMA aperture.
 * Register layout was checked against the running UMI Android MHI controller.
 * This is a transport component: it does not turn on rails, initialize PCIe,
 * select an ath11k chip or expose a network interface by itself.
 */
#include "umi_mhi.h"
#include <sys/errno.h>
#include <libkern/libkern.h>

#define SEGMENT_SIZE (512u * 1024u)
#define IMAGE_LIMIT (16u * 1024u * 1024u)
#define DMA_START 0xa0000000ull
#define DMA_END   0xb0000000ull
#define POLLS 20000u
#define MHI_CHANNELS 128u
#define IPCR_TX_CHANNEL 20u
#define IPCR_RX_CHANNEL 21u
#define IPCR_EVENT_RING 1u
#define IPCR_RING_ELEMENTS 32u
#define IPCR_RX_BUFFERS (IPCR_RING_ELEMENTS - 1u)
#define IPCR_BUFFER_SIZE 8192u
#define QRTR_HELLO_SIZE 52u
#define MHI_COMMAND_POLLS 5000u

static void
dma_write_barrier(void)
{
#if defined(__aarch64__)
	__asm__ volatile("dmb oshst" ::: "memory");
#else
	/* Host software model; the kernel target always uses the outer-shareable barrier. */
	__atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

static void
dma_read_barrier(void)
{
#if defined(__aarch64__)
	__asm__ volatile("dmb oshld" ::: "memory");
#else
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
#endif
}

static bool
span(uint32_t base, uint32_t length, uint32_t limit)
{
	return !(base & 3) && base <= limit && length <= limit - base;
}

static uint32_t
read_reg(const struct umi_mhi *host, uint32_t offset)
{
	return host->io->read32(host->io->context, offset);
}

static void
write_reg(struct umi_mhi *host, uint32_t offset, uint32_t value)
{
	host->io->write32(host->io->context, offset, value);
}

static void
write_address(struct umi_mhi *host, uint32_t offset, uint64_t address)
{
	/* No doorbell is rung until both halves and the size have been written. */
	write_reg(host, offset + 4, (uint32_t)(address >> 32));
	write_reg(host, offset, (uint32_t)address);
}

static uint64_t
words_address(const uint32_t *words, unsigned index)
{
	return words[index] | (uint64_t)words[index + 1] << 32;
}

static void
words_set_address(uint32_t *words, unsigned index, uint64_t address)
{
	words[index] = (uint32_t)address;
	words[index + 1] = (uint32_t)(address >> 32);
}

static uint64_t
ring_next(uint64_t base, size_t length, uint64_t pointer)
{
	pointer += 16;
	return pointer == base + length ? base : pointer;
}

static bool
ring_pointer_valid(uint64_t base, size_t length, uint64_t pointer)
{
	return pointer >= base && pointer < base + length && !((pointer - base) & 15);
}

static void
mhi_report(struct umi_mhi *host, const char *stage, uint32_t value)
{
	if (host->io->report) host->io->report(host->io->context, stage, value);
}

int
umi_mhi_probe(struct umi_mhi *host, const struct umi_mhi_io *io)
{
	if (!host || !io || !io->read32 || !io->write32 || !io->allocate ||
	    !io->sync_for_device || !io->delay_us || io->bar_size < 4096) return EINVAL;
	if (host->io) return EBUSY;
	uint32_t version = io->read32(io->context, 8);
	uint32_t length = io->read32(io->context, 0);
	if (length < 0xa8 || length > io->bar_size) return ENODEV;
	uint32_t bhi = io->read32(io->context, 0x28);
	uint32_t bhie = io->read32(io->context, 0x2c);
	uint32_t channels = io->read32(io->context, 0x18);
	uint32_t events = io->read32(io->context, 0x20);
	/* Check every aperture before a caller can issue any firmware transfer. */
	if (bhi < length || bhie < length || channels < length || events < length ||
	    !span(bhi, 0x34, io->bar_size) || !span(bhie, 0x7c, io->bar_size) ||
	    !span(channels, 128 * 8, io->bar_size) || !span(events, 3 * 8, io->bar_size)) return EINVAL;
	if (io->read32(io->context, bhi + 4) != 1) return ENODEV;
	/* Real UMI PBL leaves MHIVER at the reserved-register sentinel. Its
	 * complete BHI layout is readable before the mission-mode version appears. */
	bool cold_pbl = version == 0xdeadbeef && length == 0x100 &&
	    bhi == 0x100 && bhie == 0x224 && channels == 0x300 && events == 0x700 &&
	    io->read32(io->context, bhi + 0x28) == 0;
	if (version != 0x01000000 && !cold_pbl) return ENODEV;
	host->io = io;
	host->bhi = bhi;
	host->bhie = bhie;
	host->channel_db = channels;
	host->event_db = events;
	host->sequence = 1;
	mhi_report(host, "MHI version", version);
	return 0;
}

int
umi_mhi_execution_environment(const struct umi_mhi *host, uint32_t *environment)
{
	if (!host || !host->io || !environment) return EINVAL;
	uint32_t ee = read_reg(host, host->bhi + 0x28);
	if (ee > 7) return EIO;
	*environment = ee;
	return 0;
}

static int
allocate(struct umi_mhi *host, size_t size, struct umi_mhi_dma *dma)
{
	int error = host->io->allocate(host->io->context, size, dma);
	if (error) return error;
	if (!dma->bytes || ((uintptr_t)dma->bytes & 7) || dma->size < size || (dma->address & 4095) ||
	    dma->address < DMA_START || dma->address >= DMA_END ||
	    dma->size > DMA_END - dma->address) return EINVAL;
	return 0;
}

static int
wait_transfer(struct umi_mhi *host, uint32_t status_offset, uint32_t sequence, bool check_sequence)
{
	uint32_t status = 0;
	for (unsigned i = 0; i < POLLS; i++) {
		status = read_reg(host, status_offset);
		if (status == UINT32_MAX || (status >> 30) == 3) break;
		if ((status >> 30) == 2 && (!check_sequence || (status & 0x3fffffff) == sequence)) {
			mhi_report(host, "firmware transfer complete", status);
			return 0;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	host->poisoned = true;
	mhi_report(host, "firmware transfer failed; DMA retained until endpoint reset", status);
	return status == UINT32_MAX || (status >> 30) == 3 ? EIO : ETIMEDOUT;
}

/* MHI context fields are 4-byte aligned, including the 64-bit ring pointers.
 * Explicit words avoid unaligned 64-bit accesses through an uncached mapping.
 */
static void
context_address(uint32_t *context, unsigned word, uint64_t value)
{
	context[word] = (uint32_t)value;
	context[word + 1] = (uint32_t)(value >> 32);
}

static void
setup_stock_channel_contexts(struct umi_mhi *host)
{
	/* Match Linux mhi_init_ctxt(): publish the static UMI channel metadata
	 * before the controller enters M0 and starts AMSS. Dynamic ring addresses
	 * and ENABLED state are filled when the IPCR client starts after mission.
	 */
	static const struct { unsigned channel, direction; } stock_channels[] = {
		{ 0, 1 }, { 1, 2 }, { 4, 1 }, { 5, 2 },
		{ IPCR_TX_CHANNEL, 1 }, { IPCR_RX_CHANNEL, 2 },
	};
	for (unsigned i = 0; i < sizeof(stock_channels) / sizeof(stock_channels[0]); i++) {
		uint32_t *context = (uint32_t *)host->channels.bytes +
		    stock_channels[i].channel * 11;
		context[0] = 2u << 8; /* disabled, stock burst mode 2, pollcfg 0 */
		context[1] = stock_channels[i].direction;
		context[2] = IPCR_EVENT_RING;
	}
}

int
umi_mhi_prepare_ready(struct umi_mhi *host)
{
	if (!host || !host->io) return EINVAL;
	if (host->poisoned) return EIO;
	if (host->channels.bytes || host->contexts_ready) return EALREADY;
	if (!host->sbl_sent) return EBUSY;
	/* BHI completion can precede both the SBL EE and READY/reset transition. */
	uint32_t status = 0, control = 0, ee = 0;
	bool ready = false;
	int error;
	for (unsigned i = 0; i < POLLS; i++) {
		status = read_reg(host, 0x48);
		control = read_reg(host, 0x38);
		error = umi_mhi_execution_environment(host, &ee);
		if (error || status == UINT32_MAX || control == UINT32_MAX || (status & 4)) {
			host->poisoned = true;
			return EIO;
		}
		if ((ee == 0 || ee == 1) && (status & 1) && !(control & 2) &&
		    ((status >> 8) & 0xff) == 1) {
			ready = true;
			break;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	if (!ready) {
		host->poisoned = true;
		mhi_report(host, "READY timeout; SBL DMA retained until endpoint reset", status);
		return ETIMEDOUT;
	}
	uint32_t config = read_reg(host, 0x10);
	if (config == UINT32_MAX) { host->poisoned = true; return EIO; }
	struct umi_mhi_dma *tables[] = { &host->channels, &host->events, &host->commands,
	    &host->command_ring, &host->event_ring[0], &host->event_ring[1], &host->event_ring[2] };
	const size_t sizes[] = { 128 * 44, 3 * 44, 44, 128 * 16, 32 * 16, 256 * 16, 32 * 16 };
	for (unsigned i = 0; i < sizeof(tables) / sizeof(tables[0]); i++) {
		error = allocate(host, sizes[i], tables[i]);
		if (error) return error;
		memset(tables[i]->bytes, 0, tables[i]->size);
	}
	setup_stock_channel_contexts(host);
	const unsigned elements[] = { 32, 256, 32 }, vectors[] = { 1, 2, 0 };
	for (unsigned i = 0; i < 3; i++) {
		uint32_t *context = (uint32_t *)host->events.bytes + i * 11;
		uint64_t base = host->event_ring[i].address;
		uint64_t length = elements[i] * 16;
		context[0] = i == 2 ? 1u << 16 : 0; /* stock interrupt moderation */
		context[1] = 1;                   /* valid software event ring */
		context[2] = vectors[i];
		context_address(context, 3, base);
		context_address(context, 5, length);
		context_address(context, 7, base);
		context_address(context, 9, base + length - 16);
	}
	uint32_t *command = host->commands.bytes;
	context_address(command, 3, host->command_ring.address);
	context_address(command, 5, 128 * 16);
	context_address(command, 7, host->command_ring.address);
	context_address(command, 9, host->command_ring.address);
	for (unsigned i = 0; i < sizeof(tables) / sizeof(tables[0]); i++)
		host->io->sync_for_device(host->io->context, tables[i]);
	for (unsigned i = 0; i < 3; i++) {
		host->event_consumer[i] = host->event_ring[i].address;
		host->event_wp[i] = host->event_ring[i].address +
		    sizes[4 + i] - 16;
	}
	host->command_wp = host->command_ring.address;
	write_address(host, 0x58, host->channels.address);
	write_address(host, 0x60, host->events.address);
	write_address(host, 0x68, host->commands.address);
	write_address(host, 0x80, DMA_START);
	write_address(host, 0x88, DMA_END);
	write_address(host, 0x98, DMA_START);
	write_address(host, 0xa0, DMA_END);
	write_reg(host, 0x10, (config & 0xffff) | (3u << 16));
	dma_write_barrier();
	/* Publish free event entries while READY, before requesting M0. */
	for (unsigned e = 0; e < 3; e++)
		write_address(host, host->event_db + e * 8,
		    host->event_ring[e].address + elements[e] * 16 - 16);
	write_reg(host, 0x38, (control & ~0xff00u) | 0x200); /* request M0 */
	for (unsigned i = 0; i < POLLS; i++) {
		status = read_reg(host, 0x48);
		if (status == UINT32_MAX || (status & 4)) break;
		if (((status >> 8) & 0xff) == 2) {
			/* The stock host initializes the device-wake doorbell to zero and
			 * only asserts it to leave M2. We are already in M0, so keep it clear. */
			host->contexts_ready = true;
			mhi_report(host, "MHI contexts installed; M0", status);
			return 0;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	host->poisoned = true;
	mhi_report(host, "M0 failed; DMA retained until endpoint reset", status);
	return status == UINT32_MAX || (status & 4) ? EIO : ETIMEDOUT;
}

static int
check_download(struct umi_mhi *host, const void *image, size_t size, uint32_t wanted_ee)
{
	if (!host || !host->io || !image || !size || size > IMAGE_LIMIT) return EINVAL;
	if (host->poisoned) return EIO;
	uint32_t ee;
	int error = umi_mhi_execution_environment(host, &ee);
	if (error) return error;
	if (ee == 2 || ee == 4) return EALREADY;
	return ee == wanted_ee ? 0 : EBUSY;
}

int
umi_mhi_download_sbl(struct umi_mhi *host, const void *image, size_t size)
{
	int error = check_download(host, image, size, 0); /* PBL */
	if (error) return error;
	if (host->sbl.bytes || host->sbl_sent) return EALREADY;
	size_t length = size < SEGMENT_SIZE ? size : SEGMENT_SIZE;
	error = allocate(host, length, &host->sbl);
	if (error) return error;
	memcpy(host->sbl.bytes, image, length);
	host->io->sync_for_device(host->io->context, &host->sbl);
	uint32_t sequence = host->sequence++;
	write_reg(host, host->bhi + 0x20, 0); /* polling, vector zero */
	write_reg(host, host->bhi + 0x2c, 0); /* discard previous completion */
	write_address(host, host->bhi + 8, host->sbl.address);
	write_reg(host, host->bhi + 0x10, (uint32_t)length);
	dma_write_barrier();
	write_reg(host, host->bhi + 0x18, sequence);
	error = wait_transfer(host, host->bhi + 0x2c, sequence, false);
	if (!error) host->sbl_sent = true;
	return error;
}

int
umi_mhi_download_amss(struct umi_mhi *host, const void *image, size_t size)
{
	int error = check_download(host, image, size, 1); /* SBL */
	if (error) return error;
	if (!host->sbl_sent || !host->contexts_ready) return EBUSY;
	/* SBL firmware download needs the host's READY/context/M0 setup first. */
	if (((read_reg(host, 0x48) >> 8) & 0xff) != 2) return EBUSY;
	if (host->image.bytes || host->vectors.bytes || host->amss_sent) return EALREADY;
	/* The full image is segmented, not just the bytes after the initial SBL. */
	uint32_t count = (uint32_t)((size + SEGMENT_SIZE - 1) / SEGMENT_SIZE);
	error = allocate(host, size, &host->image);
	if (error) return error;
	error = allocate(host, count * 16u, &host->vectors);
	if (error) return error;
	memcpy(host->image.bytes, image, size);
	uint64_t *vectors = host->vectors.bytes;
	for (uint32_t i = 0; i < count; i++) {
		size_t offset = (size_t)i * SEGMENT_SIZE;
		size_t length = size - offset;
		if (length > SEGMENT_SIZE) length = SEGMENT_SIZE;
		/* ARM64 UMI is little endian, as are the MHI vector entries. */
		vectors[2 * i] = host->image.address + offset;
		vectors[2 * i + 1] = length;
	}
	host->io->sync_for_device(host->io->context, &host->image);
	host->io->sync_for_device(host->io->context, &host->vectors);
	uint32_t sequence = host->sequence++;
	write_address(host, host->bhie + 0x2c, host->vectors.address);
	write_reg(host, host->bhie + 0x34, count * 16u);
	dma_write_barrier();
	write_reg(host, host->bhie + 0x3c, sequence);
	error = wait_transfer(host, host->bhie + 0x44, sequence, true);
	if (!error) host->amss_sent = true;
	return error;
}

int
umi_mhi_wait_mission(struct umi_mhi *host)
{
	if (!host || !host->io) return EINVAL;
	if (host->poisoned) return EIO;
	if (!host->amss_sent) return EBUSY;
	uint32_t ee = 0;
	for (unsigned i = 0; i < POLLS; i++) {
		int error = umi_mhi_execution_environment(host, &ee);
		if (error || (ee != 1 && ee != 2 && ee != 4)) {
			host->poisoned = true;
			return EIO;
		}
		if (ee == 2 || ee == 4) {
			mhi_report(host, "firmware mission environment", ee);
			return 0;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	host->poisoned = true;
	mhi_report(host, "mission environment timeout; DMA retained until endpoint reset", ee);
	return ETIMEDOUT;
}

/* Recycle event entries in the same format as the Linux MHI host. Device RP
 * lives in each event context; host WP is advanced after consuming entries.
 */
static int
service_event_ring(struct umi_mhi *host, unsigned ring, uint64_t command,
	int *command_cc, unsigned *received)
{
	if (ring >= 3 || !host->event_ring[ring].bytes) return EINVAL;
	static const size_t ring_lengths[] = { 32u * 16u, 256u * 16u, 32u * 16u };
	uint32_t *context = (uint32_t *)host->events.bytes + ring * 11;
	uint64_t base = host->event_ring[ring].address;
	size_t length = ring_lengths[ring];
	uint64_t producer = words_address(context, 7);
	if (!ring_pointer_valid(base, length, producer)) return EIO;
	unsigned processed = 0;
	while (host->event_consumer[ring] != producer && processed < length / 16) {
		uint64_t current = host->event_consumer[ring];
		size_t offset = (size_t)(current - base);
		volatile uint32_t *event = (volatile uint32_t *)
		    ((volatile uint8_t *)host->event_ring[ring].bytes + offset);
		dma_read_barrier();
		uint64_t pointer = event[0] | (uint64_t)event[1] << 32;
		uint32_t dword0 = event[2], dword1 = event[3];
		unsigned type = (dword1 >> 16) & 0xff;
		unsigned code = dword0 >> 24;
		if (ring == 0 && type == 0x21 && pointer == command && command_cc)
			*command_cc = (int)code;
		if (type == 0x20 || type == 0x21 || type == 0x40 ||
		    (type != 0x22 && ring == 0)) {
			mhi_report(host, "MHI control event type/code", (type << 24) | code);
			mhi_report(host, "MHI control event data", dword1);
		}
		if (ring == IPCR_EVENT_RING && type == 0x22 &&
		    ((dword1 >> 24) & 0xff) == IPCR_TX_CHANNEL) {
			if (!host->ipcr_tx_pending || pointer !=
			    host->ipcr_tx_ring.address + (uint64_t)host->ipcr_tx_slot * 16u) {
				mhi_report(host, "IPCR TX completion descriptor mismatch", (uint32_t)pointer);
				return EIO;
			}
			mhi_report(host, "IPCR TX completion code/bytes", (code << 24) | (dword0 & 0xffff));
			host->ipcr_tx_pending = false;
			host->ipcr_tx_done = code == 2; /* transfer EOT, unlike command CC_SUCCESS=1 */
			if (code != 2) return EIO;
		}
		if (ring == IPCR_EVENT_RING && type == 0x22 &&
		    ((dword1 >> 24) & 0xff) == IPCR_RX_CHANNEL) {
			uint32_t length_done = dword0 & 0xffff;
			if (pointer < host->ipcr_rx_ring.address ||
			    pointer >= host->ipcr_rx_ring.address + host->ipcr_rx_ring.size ||
			    ((pointer - host->ipcr_rx_ring.address) & 15)) {
				mhi_report(host, "IPCR RX completion descriptor out of range",
				    (uint32_t)pointer);
				return EIO;
			}
			unsigned tre_slot = (unsigned)((pointer - host->ipcr_rx_ring.address) / 16);
			const volatile uint32_t *completed_tre = (const volatile uint32_t *)
			    ((const volatile uint8_t *)host->ipcr_rx_ring.bytes + tre_slot * 16u);
			dma_read_barrier();
			uint64_t buffer = completed_tre[0] |
			    (uint64_t)completed_tre[1] << 32;
			if (buffer < host->ipcr_rx_buffers.address ||
			    buffer >= host->ipcr_rx_buffers.address + host->ipcr_rx_buffers.size ||
			    ((buffer - host->ipcr_rx_buffers.address) % IPCR_BUFFER_SIZE) ||
			    length_done > IPCR_BUFFER_SIZE) return EIO;
			unsigned slot = (unsigned)((buffer - host->ipcr_rx_buffers.address) /
			    IPCR_BUFFER_SIZE);
			const volatile uint8_t *packet_bytes =
			    (const volatile uint8_t *)host->ipcr_rx_buffers.bytes +
			    (size_t)slot * IPCR_BUFFER_SIZE;
			if (host->ipcr_waiting_response && length_done >= 35 &&
			    packet_bytes[0] == 1 && packet_bytes[4] == 1 &&
			    packet_bytes[32] == 2 &&
			    ((uint16_t)packet_bytes[33] | (uint16_t)packet_bytes[34] << 8) ==
			    host->ipcr_wait_transaction)
				host->ipcr_response_done = true;
			if (host->io->qrtr_packet)
				host->io->qrtr_packet(host->io->context,
				    (const void *)(uintptr_t)packet_bytes, length_done);
			if (received) ++*received;
			mhi_report(host, "IPCR RX completion code/bytes", (code << 24) | length_done);
			/* Repost the completed payload buffer at the producer end of the RX ring. */
			uint64_t next = host->ipcr_rx_wp;
			size_t rx_offset = (size_t)(next - host->ipcr_rx_ring.address);
			volatile uint32_t *tre = (volatile uint32_t *)
			    ((volatile uint8_t *)host->ipcr_rx_ring.bytes + rx_offset);
			tre[0] = (uint32_t)buffer;
			tre[1] = (uint32_t)(buffer >> 32);
			tre[2] = IPCR_BUFFER_SIZE;
			tre[3] = (2u << 16) | (1u << 9); /* transfer, interrupt on EOT */
			host->ipcr_rx_wp = ring_next(host->ipcr_rx_ring.address,
			    IPCR_RING_ELEMENTS * 16u, next);
			uint32_t *channel = (uint32_t *)host->channels.bytes + IPCR_RX_CHANNEL * 11;
			words_set_address(channel, 9, host->ipcr_rx_wp);
			host->io->sync_for_device(host->io->context, &host->ipcr_rx_ring);
			write_address(host, host->channel_db + IPCR_RX_CHANNEL * 8,
			    host->ipcr_rx_wp);
		}
		host->event_consumer[ring] = ring_next(base, length, current);
		host->event_wp[ring] = ring_next(base, length, host->event_wp[ring]);
		processed++;
	}
	if (processed == length / 16 && host->event_consumer[ring] != producer)
		return ELOOP;
	if (processed) {
		words_set_address(context, 9, host->event_wp[ring]);
		host->io->sync_for_device(host->io->context, &host->events);
		write_address(host, host->event_db + ring * 8, host->event_wp[ring]);
	}
	return 0;
}

static int
send_nop(struct umi_mhi *host)
{
	uint64_t base = host->command_ring.address;
	size_t length = 128u * 16u;
	uint64_t command = host->command_wp;
	if (!ring_pointer_valid(base, length, command)) return EINVAL;
	volatile uint32_t *tre = (volatile uint32_t *)
	    ((volatile uint8_t *)host->command_ring.bytes + (size_t)(command - base));
	tre[0] = tre[1] = tre[2] = 0;
	tre[3] = 1u << 16; /* MHI_CMD_NOP */
	uint64_t next = ring_next(base, length, command);
	uint32_t *context = host->commands.bytes;
	words_set_address(context, 9, next);
	host->io->sync_for_device(host->io->context, &host->command_ring);
	host->io->sync_for_device(host->io->context, &host->commands);
	dma_write_barrier();
	write_address(host, 0x70, next);
	int completion = -1;
	for (unsigned i = 0; i < MHI_COMMAND_POLLS; i++) {
		for (unsigned ring = 0; ring < 3; ring++) {
			int error = service_event_ring(host, ring, command, &completion, NULL);
			if (error) { host->poisoned = true; return error; }
		}
		if (completion >= 0) {
			host->command_wp = next;
			mhi_report(host, "MHI NOP completion code", completion);
			if (completion == 1) return 0;
			host->poisoned = true;
			return EIO;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	mhi_report(host, "MHI NOP timed out", read_reg(host, 0x48));
	host->poisoned = true;
	return ETIMEDOUT;
}

static int
start_channel(struct umi_mhi *host, unsigned channel)
{
	uint64_t base = host->command_ring.address;
	size_t length = 128u * 16u;
	uint64_t command = host->command_wp;
	if (!ring_pointer_valid(base, length, command)) return EINVAL;
	volatile uint32_t *tre = (volatile uint32_t *)
	    ((volatile uint8_t *)host->command_ring.bytes + (size_t)(command - base));
	tre[0] = tre[1] = tre[2] = 0;
	tre[3] = (channel << 24) | (18u << 16); /* START_CHAN */
	uint64_t next = ring_next(base, length, command);
	uint32_t *context = host->commands.bytes;
	words_set_address(context, 9, next);
	host->io->sync_for_device(host->io->context, &host->command_ring);
	host->io->sync_for_device(host->io->context, &host->commands);
	dma_write_barrier();
	mhi_report(host, "MHI status before channel start", read_reg(host, 0x48));
	mhi_report(host, "MHI control before channel start", read_reg(host, 0x38));
	mhi_report(host, "MHI EE before channel start", read_reg(host, host->bhi + 0x28));
	mhi_report(host, "MHI command ring base low", (uint32_t)base);
	mhi_report(host, "MHI command ring new WP low", (uint32_t)next);
	write_address(host, 0x70, next);
	int completion = -1;
	for (unsigned i = 0; i < MHI_COMMAND_POLLS; i++) {
		for (unsigned ring = 0; ring < 3; ring++) {
			int error = service_event_ring(host, ring, command, &completion, NULL);
			if (error) { host->poisoned = true; return error; }
		}
		if (completion >= 0) {
			host->command_wp = next;
			if (completion == 1) {
				mhi_report(host, "MHI channel started", channel);
				return 0;
			}
			mhi_report(host, "MHI channel start completion code", (channel << 16) | completion);
			host->poisoned = true;
			return EIO;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	host->poisoned = true;
	mhi_report(host, "MHI channel start timed out", channel);
	uint32_t *command_context = host->commands.bytes;
	uint32_t *channel_context = (uint32_t *)host->channels.bytes + channel * 11;
	uint32_t *control_event = host->events.bytes;
	mhi_report(host, "MHI status after channel timeout", read_reg(host, 0x48));
	mhi_report(host, "MHI control after channel timeout", read_reg(host, 0x38));
	mhi_report(host, "MHI command RP low", command_context[7]);
	mhi_report(host, "MHI command WP low", command_context[9]);
	mhi_report(host, "MHI channel state/type/ring", (channel_context[0] & 0xffff) |
	    (channel_context[1] << 16));
	mhi_report(host, "MHI channel WP low", channel_context[9]);
	mhi_report(host, "MHI control event RP low", control_event[7]);
	uint64_t event_base = host->event_ring[0].address;
	uint64_t event_current = host->event_consumer[0];
	if (event_current >= event_base && event_current < event_base + 32u * 16u) {
		volatile uint32_t *pending = (volatile uint32_t *)
		    ((volatile uint8_t *)host->event_ring[0].bytes +
		    (size_t)(event_current - event_base));
		dma_read_barrier();
		mhi_report(host, "MHI pending command event pointer low", pending[0]);
		mhi_report(host, "MHI pending command event dword0", pending[2]);
		mhi_report(host, "MHI pending command event dword1", pending[3]);
	}
	return ETIMEDOUT;
}

static void
setup_ipcr_channel(struct umi_mhi *host, unsigned channel, unsigned direction,
	const struct umi_mhi_dma *ring, uint64_t write_pointer)
{
	uint32_t *context = (uint32_t *)host->channels.bytes + channel * 11;
	memset(context, 0, 11 * sizeof(*context));
	context[0] = 1u | (2u << 8); /* ENABLED, burst mode disabled */
	context[1] = direction;
	context[2] = IPCR_EVENT_RING;
	words_set_address(context, 3, ring->address);
	words_set_address(context, 5, IPCR_RING_ELEMENTS * 16u);
	words_set_address(context, 7, ring->address);
	words_set_address(context, 9, write_pointer);
}

int
umi_mhi_start_ipcr(struct umi_mhi *host)
{
	if (!host || !host->io) return EINVAL;
	if (host->poisoned) return EIO;
	if (!host->contexts_ready || !host->amss_sent) return EBUSY;
	if (host->ipcr_started || host->ipcr_tx_ring.bytes || host->ipcr_tx_buffers.bytes ||
	    host->ipcr_rx_ring.bytes || host->ipcr_rx_buffers.bytes) return EALREADY;
	uint32_t ee;
	int error = umi_mhi_execution_environment(host, &ee);
	if (error || (ee != 2 && ee != 4)) return error ? error : EBUSY;
	error = allocate(host, IPCR_RING_ELEMENTS * 16u, &host->ipcr_tx_ring);
	if (!error) error = allocate(host, IPCR_RING_ELEMENTS * IPCR_BUFFER_SIZE,
	    &host->ipcr_tx_buffers);
	if (!error) error = allocate(host, IPCR_RING_ELEMENTS * 16u, &host->ipcr_rx_ring);
	if (!error) error = allocate(host, IPCR_RX_BUFFERS * IPCR_BUFFER_SIZE,
	    &host->ipcr_rx_buffers);
	if (error) return error;
	memset(host->ipcr_tx_ring.bytes, 0, host->ipcr_tx_ring.size);
	memset(host->ipcr_tx_buffers.bytes, 0, host->ipcr_tx_buffers.size);
	memset(host->ipcr_rx_ring.bytes, 0, host->ipcr_rx_ring.size);
	memset(host->ipcr_rx_buffers.bytes, 0, host->ipcr_rx_buffers.size);
	setup_ipcr_channel(host, IPCR_TX_CHANNEL, 1, &host->ipcr_tx_ring,
	    host->ipcr_tx_ring.address);
	host->ipcr_tx_wp = host->ipcr_tx_ring.address;
	host->ipcr_rx_wp = host->ipcr_rx_ring.address;
	setup_ipcr_channel(host, IPCR_RX_CHANNEL, 2, &host->ipcr_rx_ring,
	    host->ipcr_rx_wp);
	host->io->sync_for_device(host->io->context, &host->ipcr_tx_ring);
	host->io->sync_for_device(host->io->context, &host->ipcr_tx_buffers);
	host->io->sync_for_device(host->io->context, &host->ipcr_rx_ring);
	host->io->sync_for_device(host->io->context, &host->ipcr_rx_buffers);
	host->io->sync_for_device(host->io->context, &host->channels);
	dma_write_barrier();
	/* Retire M0 and EE notifications before the channel client starts, as the
	 * stock MHI control-event worker does before it creates the IPCR device.
	 */
	for (unsigned ring = 0; ring < 3; ring++) {
		error = service_event_ring(host, ring, UINT64_MAX, NULL, NULL);
		if (error) { host->poisoned = true; return error; }
	}
	error = send_nop(host);
	if (error) return error;
	/* Match the stock driver: start UL first, then DL, and queue DL buffers
	 * after START completion so the device sees an empty channel initially.
	 */
	error = start_channel(host, IPCR_TX_CHANNEL);
	if (!error) error = start_channel(host, IPCR_RX_CHANNEL);
	if (error) { host->poisoned = true; return error; }
	for (unsigned i = 0; i < IPCR_RX_BUFFERS; i++) {
		uint32_t *tre = (uint32_t *)host->ipcr_rx_ring.bytes + i * 4;
		uint64_t buffer = host->ipcr_rx_buffers.address + (uint64_t)i * IPCR_BUFFER_SIZE;
		tre[0] = (uint32_t)buffer;
		tre[1] = (uint32_t)(buffer >> 32);
		tre[2] = IPCR_BUFFER_SIZE;
		tre[3] = (2u << 16) | (1u << 9); /* transfer, interrupt on EOT */
	}
	host->ipcr_rx_wp = host->ipcr_rx_ring.address + IPCR_RX_BUFFERS * 16u;
	uint32_t *rx_context = (uint32_t *)host->channels.bytes + IPCR_RX_CHANNEL * 11;
	words_set_address(rx_context, 9, host->ipcr_rx_wp);
	host->io->sync_for_device(host->io->context, &host->ipcr_rx_ring);
	host->io->sync_for_device(host->io->context, &host->channels);
	dma_write_barrier();
	write_address(host, host->channel_db + IPCR_RX_CHANNEL * 8,
	    host->ipcr_rx_wp);
	host->ipcr_started = true;
	return 0;
}

int
umi_mhi_poll_ipcr(struct umi_mhi *host, unsigned timeout_ms, unsigned *received)
{
	if (!host || !host->io || !received) return EINVAL;
	if (host->poisoned) return EIO;
	if (!host->ipcr_started) return EBUSY;
	if (!timeout_ms || timeout_ms > 10000) return EINVAL;
	*received = 0;
	for (unsigned i = 0; i < timeout_ms; i++) {
		for (unsigned ring = 0; ring < 3; ring++) {
			int error = service_event_ring(host, ring, UINT64_MAX, NULL, received);
			if (error) { host->poisoned = true; return error; }
		}
		host->io->delay_us(host->io->context, 1000);
	}
	if (*received) mhi_report(host, "IPCR receive events", *received);
	return 0;
}

static int send_qrtr_packet(struct umi_mhi *host, const void *packet, size_t length, unsigned timeout_ms,
	uint16_t expected_transaction, bool may_go_unanswered);

int
umi_mhi_send_qrtr_packet(struct umi_mhi *host, const void *packet,
	size_t length, unsigned timeout_ms, uint16_t expected_transaction)
{
	return send_qrtr_packet(host, packet, length, timeout_ms, expected_transaction, false);
}

int
umi_mhi_send_qrtr_packet_unanswered(struct umi_mhi *host, const void *packet,
	size_t length, unsigned timeout_ms, uint16_t expected_transaction)
{
	return send_qrtr_packet(host, packet, length, timeout_ms, expected_transaction, true);
}

static int
send_qrtr_packet(struct umi_mhi *host, const void *packet,
	size_t length, unsigned timeout_ms, uint16_t expected_transaction, bool may_go_unanswered)
{
	if (!host || !host->io) return EINVAL;
	if (host->poisoned) return EIO;
	if (!host->ipcr_started) return EBUSY;
	if (host->ipcr_tx_pending || !packet || !length ||
	    length > IPCR_BUFFER_SIZE || !timeout_ms || timeout_ms > 15000) return EINVAL;
	uint64_t ring_base = host->ipcr_tx_ring.address;
	uint64_t command = host->ipcr_tx_wp;
	if (!ring_pointer_valid(ring_base, IPCR_RING_ELEMENTS * 16u, command)) return EINVAL;
	unsigned slot = (unsigned)((command - ring_base) / 16u);
	uint64_t buffer_address = host->ipcr_tx_buffers.address +
	    (uint64_t)slot * IPCR_BUFFER_SIZE;
	memcpy((uint8_t *)host->ipcr_tx_buffers.bytes +
	    (size_t)slot * IPCR_BUFFER_SIZE, packet, length);
	volatile uint32_t *tre = (volatile uint32_t *)
	    ((volatile uint8_t *)host->ipcr_tx_ring.bytes + (size_t)(command - ring_base));
	tre[0] = (uint32_t)buffer_address;
	tre[1] = (uint32_t)(buffer_address >> 32);
	tre[2] = (uint32_t)length;
	tre[3] = (2u << 16) | (1u << 9); /* transfer, interrupt on EOT */
	uint64_t next = ring_next(ring_base, IPCR_RING_ELEMENTS * 16u, command);
	uint32_t *context = (uint32_t *)host->channels.bytes + IPCR_TX_CHANNEL * 11;
	words_set_address(context, 9, next);
	host->ipcr_tx_slot = slot;
	host->ipcr_tx_wp = next;
	host->ipcr_tx_pending = true;
	host->ipcr_tx_done = false;
	host->ipcr_waiting_response = expected_transaction != UINT16_MAX;
	host->ipcr_wait_transaction = expected_transaction;
	host->ipcr_response_done = !host->ipcr_waiting_response;
	host->io->sync_for_device(host->io->context, &host->ipcr_tx_buffers);
	host->io->sync_for_device(host->io->context, &host->ipcr_tx_ring);
	host->io->sync_for_device(host->io->context, &host->channels);
	dma_write_barrier();
	write_address(host, host->channel_db + IPCR_TX_CHANNEL * 8u, next);
	unsigned received = 0;
	for (unsigned i = 0; i < timeout_ms; i++) {
		for (unsigned ring = 0; ring < 3; ring++) {
			int error = service_event_ring(host, ring, UINT64_MAX, NULL, &received);
			if (error) { host->poisoned = true; return error; }
		}
		if (host->ipcr_tx_done && host->ipcr_response_done) {
			host->ipcr_waiting_response = false;
			mhi_report(host, "QRTR packet transmitted", (uint32_t)buffer_address);
			return 0;
		}
		host->io->delay_us(host->io->context, 1000);
	}
	host->poisoned = true;
	mhi_report(host, "QRTR packet timeout; status", read_reg(host, 0x48));
	if (may_go_unanswered) {
		/* (the caller asked for that: no answer is an answer -- taken by the device or not, said here) */
		mhi_report(host, "QRTR packet unanswered, taken by the device", host->ipcr_tx_done ? 1u : 0u);
		host->ipcr_waiting_response = false;
		return ENETRESET;
	}
	return ETIMEDOUT;
}

int
umi_mhi_send_qrtr_hello(struct umi_mhi *host)
{
	uint32_t hello[13] = {
		1u, 2u, 1u, 0xfffffffeu, 0u, 20u, 0xffffffffu, 0xfffffffeu,
		2u, 0u, 0u, 0u, 0u,
	};
	return umi_mhi_send_qrtr_packet(host, hello, QRTR_HELLO_SIZE, 5000,
	    UINT16_MAX);
}


/* ---- QCA6390 boot and QRTR over MHI (umi_wifi.c) ---- */
/* Xiaomi Mi 10 QCA6390 / PCIe0 bring-up. Addresses are from UMI's DTB.
 * umi_wifi_step=1 is a read-only survey of always-accessible GCC and TLMM.
 * It deliberately does not read the powered-down PCIe or radio aperture.
 * umi_wifi_step=2 explicitly powers and enumerates PCIe0, without enabling DMA.
 */
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>             /* (wifi_idle's wait: assert_wait_timeout, clear_wait) */
#include <os/atomic_private.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include "umi_pcie.h"
#include "umi_mhi.h"
#include <sys/board/input.h>
#include <sys/board/lx.h>
#include <sys/board/qrtr.h>
#include <mach/vm_param.h>

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern void hakios_tl(const char *, ...) __printflike(1, 2);
extern void loader_return(void);
extern int umi_rpmh_wifi_power(void);
extern int hakios_wifi_umi_smmu_test(void);
bool umi_wifi_init(void);

/* diagnostic only (umi_wifi_step<10): the common WLFW stand-in is not used by the QCA6390 boot path */
static bool hakios_wlfw_query(unsigned step) { (void)step; return false; }

#define UMI_QRTR_SERVICE_MAX 16u
#define UMI_QRTR_LOOKUP_MAX 4u
#define UMI_QRTR_PORT_FIRST 0x400u
#define UMI_QRTR_HEADER_SIZE 32u
#define UMI_QRTR_PACKET_MAX 8192u
#define UMI_QRTR_NODE_APPS 1u
#define UMI_QRTR_PORT_CTRL 0xfffffffeu
#define UMI_QRTR_NODE_BCAST 0xffffffffu

struct umi_qrtr_service {
	bool valid;
	uint32_t service, version, instance, node, port;
};

struct umi_qrtr_lookup {
	bool valid;
	uint32_t service, version, instance;
};

struct hakios_qrtr_port {
	uint32_t number;
	bool active;
	hakios_qrtr_receive_t receive;
	hakios_qrtr_server_t server;
	void *context;
	struct umi_qrtr_lookup lookups[UMI_QRTR_LOOKUP_MAX];
};

struct umi_qrtr_state {
	struct umi_mhi *mhi;
	uint32_t next_port;
	bool resume_pending;
	uint32_t resume_local_node, resume_local_port, resume_remote_node, resume_remote_port;
	struct hakios_qrtr_port port;
	struct umi_qrtr_service services[UMI_QRTR_SERVICE_MAX];
};

static struct umi_qrtr_state umi_qrtr;
static uint8_t umi_qrtr_tx_packet[UMI_QRTR_PACKET_MAX];
static LCK_GRP_DECLARE(umi_wifi_lck_grp, "umi-wifi");
static LCK_MTX_DECLARE(umi_mhi_lock, &umi_wifi_lck_grp);
static bool umi_poll_wanted, umi_poll_finished;
/*
 * (11-22, WEEK-1121 P2) what the IPC router's poll has received, and the messages of ours sent: the poll thread
 * ("umi-ipcr", ~885 wakes a second on an idle phone in the census of 11-21) looks every wifi_idle=N ms instead of
 * every millisecond once ten looks in a row found nothing and nothing was sent; a send wakes it at once.
 */
static volatile uint32_t umi_poll_received, umi_poll_kicks;
/*
 * (the K40's, 2026-11-25, WEEK-1121 N24) boot-arg umi_wifi_irq=2: MHI's own interrupts -- its event rings raise
 * vectors 1, 2 and 0 (umi_mhi.c), the three umi_pcie_setup_mhi_msi leaves unmasked, at the GIC's SPIs from the
 * radio's first -- wake the IPC router's poll thread, which then waits up to UMI_MHI_IRQ_WAIT_MS when quiet instead
 * of wifi_idle's N ms (~356 wakes a second at rest with wifi_idle=4). 1 is the rings' interrupts only (hakios.lx.c,
 * lx_bus.c); absent / 0 / 1: the IPC router looked at as before.
 */
#define UMI_MHI_IRQ_WAIT_MS     1000
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid),
    void *context);
extern void gic_v3_spi_unmask(uint32_t intid);
static bool umi_mhi_irq_on;
static volatile uint32_t umi_mhi_irqs;
static struct umi_pcie *umi_active_pcie;
static bool umi_normal_session, umi_service_wanted, umi_service_finished = true;

/*
 * (2026-12-08, TODO 11) The radio stayed down this boot -- 12-07, 1 in ~20 cold boots: the cold-boot calibration
 * ("the firmware is asked for mode 7") never ended, and ath11k's own warning came at ~96 s, inside the loader log's
 * dropped middle. Said once a minute (at most 120 times) with the driver's error and its last told line, so it lands
 * in the kept tail. A diagnostic: on by default; only after a failed start of a normal session.
 */
static thread_call_t umi_down_call;
static int umi_down_error;
static uint64_t umi_down_at_ns;
static unsigned umi_down_said;

static void
umi_down_again(void)
{
	uint64_t deadline;

	clock_interval_to_deadline(60, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(umi_down_call, deadline);
}

static void
umi_down_say(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	char last[200];
	uint64_t at = 0;
	size_t n = hakios_wifi_last_tell(last, sizeof(last), &at);

	while (n > 0 && last[n - 1] == '\n') {
		last[--n] = 0;
	}
	hakios_tl("UMI Wi-Fi: DOWN this boot (%u): the driver's start returned %d at %llu s; its last word, at %llu s: %s\n",
	    ++umi_down_said, umi_down_error, umi_down_at_ns / NSEC_PER_SEC, at / NSEC_PER_SEC, n > 0 ? last : "(none)");
	if (umi_down_said < 120) {
		umi_down_again();
	}
}
static struct {
	unsigned type;
	unsigned long size;
	unsigned long long address;
	void *memory;
} umi_firmware_memory[] = {
	{ 1, 0x5e0000, 0xa1000000, NULL },
	{ 4, 0xd8000, 0xa1600000, NULL },
	{ 3, 0x411bc, 0xa1880000, NULL },
};

int
lx_os_radio_firmware_memory(unsigned type, unsigned long size, void **memory, unsigned long long *address)
{
	for (unsigned i = 0; i < sizeof(umi_firmware_memory) / sizeof(umi_firmware_memory[0]); i++) {
		if (umi_firmware_memory[i].type != type) continue;
		if (umi_firmware_memory[i].size != size || !umi_firmware_memory[i].memory) return EINVAL;
		*memory = umi_firmware_memory[i].memory;
		*address = umi_firmware_memory[i].address;
		return 0;
	}
	return ENODEV;
}

static uint32_t
umi_qrtr_get_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
	    (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void
umi_qrtr_put_le32(uint8_t *p, uint32_t value)
{
	p[0] = (uint8_t)value;
	p[1] = (uint8_t)(value >> 8);
	p[2] = (uint8_t)(value >> 16);
	p[3] = (uint8_t)(value >> 24);
}

static bool
umi_qrtr_matches(const struct umi_qrtr_lookup *lookup, const struct umi_qrtr_service *service)
{
	return lookup->valid && lookup->service == service->service &&
	    (!lookup->version || lookup->version == service->version) &&
	    (!lookup->instance || lookup->instance == service->instance);
}

/* RX callbacks only record confirmations: sending here would reenter MHI's
 * event-ring consumer before it has retired the received packet. */
static int
umi_qrtr_flush_resume(void)
{
	for (unsigned i = 0; umi_qrtr.resume_pending && i < 4; i++) {
		uint8_t packet[52] = {0};
		umi_qrtr_put_le32(packet, 1);
		umi_qrtr_put_le32(packet + 4, 7); /* RESUME_TX */
		umi_qrtr_put_le32(packet + 8, umi_qrtr.resume_local_node);
		umi_qrtr_put_le32(packet + 12, umi_qrtr.resume_local_port);
		umi_qrtr_put_le32(packet + 20, 20);
		umi_qrtr_put_le32(packet + 24, umi_qrtr.resume_remote_node);
		umi_qrtr_put_le32(packet + 28, umi_qrtr.resume_remote_port);
		umi_qrtr_put_le32(packet + 32, 7);
		umi_qrtr_put_le32(packet + 36, umi_qrtr.resume_local_node);
		umi_qrtr_put_le32(packet + 40, umi_qrtr.resume_local_port);
		umi_qrtr.resume_pending = false;
		int error = umi_mhi_send_qrtr_packet(umi_qrtr.mhi, packet, sizeof(packet),
		    5000, UINT16_MAX);
		if (error) return error;
		hakios_tl("UMI Wi-Fi: QRTR RESUME_TX sent\n");
	}
	return umi_qrtr.resume_pending ? ELOOP : 0;
}

static void
umi_qrtr_notify(const struct umi_qrtr_service *service, bool arrived)
{
	struct hakios_qrtr_port *port = &umi_qrtr.port;
	if (!port->active || port->server == NULL) return;
	for (unsigned i = 0; i < UMI_QRTR_LOOKUP_MAX; i++) {
		if (umi_qrtr_matches(&port->lookups[i], service)) {
			port->server(port->context, arrived, service->service, service->version,
			    service->instance, service->node, service->port);
		}
	}
}

static void
umi_qrtr_packet(void *context, const void *packet_data, size_t length)
{
	struct umi_qrtr_state *state = context;
	const uint8_t *packet = packet_data;
	if (state != &umi_qrtr || length < UMI_QRTR_HEADER_SIZE ||
	    umi_qrtr_get_le32(packet) != 1) return;
	uint32_t type = umi_qrtr_get_le32(packet + 4);
	uint32_t src_node = umi_qrtr_get_le32(packet + 8);
	uint32_t src_port = umi_qrtr_get_le32(packet + 12);
	uint32_t size = umi_qrtr_get_le32(packet + 20);
	uint32_t dst_port = umi_qrtr_get_le32(packet + 28);
	if (size > length - UMI_QRTR_HEADER_SIZE) return;
	const uint8_t *payload = packet + UMI_QRTR_HEADER_SIZE;
	if (type == 1 && size >= 7) {
		uint16_t message = (uint16_t)payload[3] | (uint16_t)payload[4] << 8;
		uint16_t qmi_size = (uint16_t)payload[5] | (uint16_t)payload[6] << 8;
		if (qmi_size <= size - 7 && (payload[0] == 2 || payload[0] == 4 ||
		    message == 0x20 || message == 0x34))
			hakios_tl("UMI Wi-Fi: QMI RX type=%u message=%#x transaction=%u length=%u\n",
			    payload[0], message, (unsigned)payload[1] | (unsigned)payload[2] << 8,
			    qmi_size);
	}
	if (type == 4 && size >= 20 && umi_qrtr_get_le32(payload) == 4) {
		uint32_t instance = umi_qrtr_get_le32(payload + 8);
		struct umi_qrtr_service service = {
			.valid = true,
			.service = umi_qrtr_get_le32(payload + 4),
			.version = instance & 0xff,
			.instance = instance >> 8,
			.node = umi_qrtr_get_le32(payload + 12),
			.port = umi_qrtr_get_le32(payload + 16),
		};
		unsigned slot = UMI_QRTR_SERVICE_MAX;
		for (unsigned i = 0; i < UMI_QRTR_SERVICE_MAX; i++) {
			if (umi_qrtr.services[i].valid &&
			    umi_qrtr.services[i].service == service.service &&
			    umi_qrtr.services[i].instance == service.instance &&
			    umi_qrtr.services[i].node == service.node &&
			    umi_qrtr.services[i].port == service.port) {
				slot = i;
				break;
			}
			if (slot == UMI_QRTR_SERVICE_MAX && !umi_qrtr.services[i].valid) slot = i;
		}
		if (slot < UMI_QRTR_SERVICE_MAX) {
			umi_qrtr.services[slot] = service;
			umi_qrtr_notify(&service, true);
		}
		return;
	}
	if (type == 5 && size >= 20 && umi_qrtr_get_le32(payload) == 5) {
		uint32_t service_id = umi_qrtr_get_le32(payload + 4);
		uint32_t instance = umi_qrtr_get_le32(payload + 8);
		uint32_t node = umi_qrtr_get_le32(payload + 12);
		uint32_t port_id = umi_qrtr_get_le32(payload + 16);
		for (unsigned i = 0; i < UMI_QRTR_SERVICE_MAX; i++) {
			struct umi_qrtr_service *service = &umi_qrtr.services[i];
			if (service->valid && service->service == service_id &&
			    service->instance == (instance >> 8) && service->node == node &&
			    service->port == port_id) {
				struct umi_qrtr_service gone = *service;
				service->valid = false;
				umi_qrtr_notify(&gone, false);
			}
		}
		return;
	}
	if (type == 3) {
		for (unsigned i = 0; i < UMI_QRTR_SERVICE_MAX; i++) {
			if (umi_qrtr.services[i].valid && umi_qrtr.services[i].node == src_node) {
				struct umi_qrtr_service gone = umi_qrtr.services[i];
				umi_qrtr.services[i].valid = false;
				umi_qrtr_notify(&gone, false);
			}
		}
		return;
	}
	if (type == 1 && dst_port == umi_qrtr.port.number &&
	    umi_qrtr.port.active && umi_qrtr.port.receive != NULL) {
		umi_qrtr.port.receive(umi_qrtr.port.context, src_node, src_port,
		    payload, size);
		if (umi_qrtr_get_le32(packet + 16)) {
			umi_qrtr.resume_local_node = umi_qrtr_get_le32(packet + 24);
			umi_qrtr.resume_local_port = dst_port;
			umi_qrtr.resume_remote_node = src_node;
			umi_qrtr.resume_remote_port = src_port;
			umi_qrtr.resume_pending = true;
		}
	}
}

static struct hakios_qrtr_port *
umi_qrtr_open(hakios_qrtr_receive_t receive, hakios_qrtr_server_t server, void *context)
{
	struct hakios_qrtr_port *port = &umi_qrtr.port;
	lck_mtx_lock(&umi_mhi_lock);
	if (port->active || receive == NULL) {
		lck_mtx_unlock(&umi_mhi_lock);
		return NULL;
	}
	memset(port, 0, sizeof(*port));
	port->active = true;
	port->number = umi_qrtr.next_port++;
	port->receive = receive;
	port->server = server;
	port->context = context;
	lck_mtx_unlock(&umi_mhi_lock);
	return port;
}

static int
umi_qrtr_send_locked(struct hakios_qrtr_port *port, uint32_t node, uint32_t dst_port,
	const void *data, size_t length)
{
	if (port != &umi_qrtr.port || !port->active || umi_qrtr.mhi == NULL ||
	    data == NULL || length > UMI_QRTR_PACKET_MAX - UMI_QRTR_HEADER_SIZE) return EMSGSIZE;
	int error = umi_qrtr_flush_resume();
	if (error) return error;
	size_t padded = (length + 3u) & ~(size_t)3u;
	size_t frame_length = UMI_QRTR_HEADER_SIZE + padded;
	memset(umi_qrtr_tx_packet, 0, frame_length);
	umi_qrtr_put_le32(umi_qrtr_tx_packet, 1); /* QRTR v1 */
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 4, 1); /* DATA */
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 8, UMI_QRTR_NODE_APPS);
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 12, port->number);
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 20, (uint32_t)length);
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 24, node);
	umi_qrtr_put_le32(umi_qrtr_tx_packet + 28, dst_port);
	memcpy(umi_qrtr_tx_packet + UMI_QRTR_HEADER_SIZE, data, length);
	if (length >= 7 && ((const uint8_t *)data)[0] == 0) {
		const uint8_t *qmi = data;
		uint16_t message = (uint16_t)qmi[3] | (uint16_t)qmi[4] << 8;
		uint16_t qmi_size = (uint16_t)qmi[5] | (uint16_t)qmi[6] << 8;
		if (qmi_size <= length - 7 && (message == 0x20 || message == 0x34)) {
			hakios_tl("UMI Wi-Fi: QMI TX message=%#x transaction=%u length=%u\n",
			    message, (unsigned)qmi[1] | (unsigned)qmi[2] << 8, qmi_size);
			for (size_t at = 7; at + 3 <= 7 + qmi_size;) {
				uint8_t tag = qmi[at];
				uint16_t tlv_size = (uint16_t)qmi[at + 1] | (uint16_t)qmi[at + 2] << 8;
				if (tlv_size > 7 + qmi_size - at - 3) break;
				uint32_t value = 0;
				for (size_t byte = 0; byte < tlv_size && byte < 4; byte++)
					value |= (uint32_t)qmi[at + 3 + byte] << (byte * 8);
				hakios_tl("UMI Wi-Fi: QMI TX TLV tag=%#x length=%u value=%#x\n",
				    tag, tlv_size, value);
				at += 3 + tlv_size;
			}
		}
	}
	uint16_t transaction = UINT16_MAX;
	if (length >= 3 && ((const uint8_t *)data)[0] == 0)
		transaction = (uint16_t)((const uint8_t *)data)[1] |
		    (uint16_t)((const uint8_t *)data)[2] << 8;
	/*
	 * (2026-11-23) The firmware asked for mode "off" (QMI_WLANFW_WLAN_MODE_REQ 0x22, mode TLV 1 = 4) never answers here:
	 * the run's end waited the whole 10 s for it, every time ("failed to send wlan mode request (mode 4): -60", Wi-Fi off
	 * ~11 s). Linux's ath11k counts a mode "off" whose service went away as done. Boot-arg wifi_off_wait=N (1..10000):
	 * wait N ms for that answer, then say ENETRESET (hakios.qmi.c ends the transaction with -ENETRESET, ath11k: "WLFW
	 * service is dis-connected", done). 0, the default: the full 10 s, as before.
	 */
	const uint8_t *q = data;
	if (length >= 14 && q[0] == 0 && ((uint16_t)q[3] | (uint16_t)q[4] << 8) == 0x22 && q[7] == 0x01 &&
	    ((uint16_t)q[8] | (uint16_t)q[9] << 8) == 4 && ((uint32_t)q[10] | (uint32_t)q[11] << 8 |
	    (uint32_t)q[12] << 16 | (uint32_t)q[13] << 24) == 4) {
		uint32_t off_wait = 300;        /* (2026-11-26, 精简) the default; wifi_off_wait=0: as long as the driver waits */

		PE_parse_boot_argn("wifi_off_wait", &off_wait, sizeof(off_wait));
		if (off_wait != 0) {
			off_wait = off_wait > 10000 ? 10000 : off_wait;
			hakios_tl("UMI Wi-Fi: mode \"off\" asked: its answer waited for at most %u ms (wifi_off_wait)\n", off_wait);
			return umi_mhi_send_qrtr_packet_unanswered(umi_qrtr.mhi, umi_qrtr_tx_packet, frame_length, off_wait,
			    transaction);
		}
	}
	error = umi_mhi_send_qrtr_packet(umi_qrtr.mhi, umi_qrtr_tx_packet,
	    frame_length, 10000, transaction);
	return error ? error : umi_qrtr_flush_resume();
}

static int
umi_qrtr_send(struct hakios_qrtr_port *port, uint32_t node, uint32_t dst_port,
	const void *data, size_t length)
{
	lck_mtx_lock(&umi_mhi_lock);
	int error = umi_qrtr_send_locked(port, node, dst_port, data, length);
	lck_mtx_unlock(&umi_mhi_lock);
	umi_poll_kicks++;               /* (the answer is looked for at once: wifi_idle's long wait ends) */
	wakeup(&umi_poll_wanted);
	return error;
}

static int
umi_qrtr_lookup_locked(struct hakios_qrtr_port *port, uint32_t service, uint32_t version,
	uint32_t instance)
{
	if (port != &umi_qrtr.port || !port->active) return EINVAL;
	unsigned slot;
	for (slot = 0; slot < UMI_QRTR_LOOKUP_MAX; slot++)
		if (!port->lookups[slot].valid) break;
	if (slot == UMI_QRTR_LOOKUP_MAX) return ENOSPC;
	port->lookups[slot] = (struct umi_qrtr_lookup) {
		.valid = true, .service = service, .version = version, .instance = instance,
	};
	for (unsigned i = 0; i < UMI_QRTR_SERVICE_MAX; i++)
		if (port->server != NULL && umi_qrtr.services[i].valid &&
		    umi_qrtr_matches(&port->lookups[slot],
		    &umi_qrtr.services[i]))
			port->server(port->context, true, umi_qrtr.services[i].service,
			    umi_qrtr.services[i].version, umi_qrtr.services[i].instance,
			    umi_qrtr.services[i].node, umi_qrtr.services[i].port);
	return 0;
}

static int
umi_qrtr_lookup(struct hakios_qrtr_port *port, uint32_t service, uint32_t version, uint32_t instance)
{
	lck_mtx_lock(&umi_mhi_lock);
	int error = umi_qrtr_lookup_locked(port, service, version, instance);
	lck_mtx_unlock(&umi_mhi_lock);
	return error;
}

static int
umi_qrtr_poll_locked(struct hakios_qrtr_port *port, uint32_t timeout_ms)
{
	unsigned received = 0;
	if (port != &umi_qrtr.port || !port->active || umi_qrtr.mhi == NULL)
		return EINVAL;
	int error = umi_mhi_poll_ipcr(umi_qrtr.mhi, timeout_ms, &received);
	umi_poll_received += received;
	return error ? error : umi_qrtr_flush_resume();
}

static int
umi_qrtr_poll(struct hakios_qrtr_port *port, uint32_t timeout_ms)
{
	lck_mtx_lock(&umi_mhi_lock);
	int error = umi_qrtr_poll_locked(port, timeout_ms);
	lck_mtx_unlock(&umi_mhi_lock);
	return error;
}

/* In interrupt context: one of MHI's vectors -- the poll thread is told (as a send of ours tells it). */
static void
umi_mhi_irq_arrived(__unused void *context, __unused uint32_t intid)
{
	os_atomic_inc(&umi_mhi_irqs, relaxed);
	os_atomic_inc(&umi_poll_kicks, relaxed);
	thread_wakeup((event_t)&umi_poll_wanted);
}

static void
umi_mhi_irq_attach(void)
{
	uint32_t want = 0, data = 0, spi = 0;
	unsigned long long address = 0;

	(void)PE_parse_boot_argn("umi_wifi_irq", &want, sizeof(want));
	if (want < 2 || !hakios_wifi_radio_msi(&address, &data, &spi)) {
		return;
	}
	for (unsigned v = 0; v < 3; v++) {
		if (gic_v3_spi_attach(spi + v, true, umi_mhi_irq_arrived, NULL) != KERN_SUCCESS) {
			hakios_tl("UMI Wi-Fi: umi_wifi_irq=2: MHI's vector %u (SPI %u) cannot be attached: the IPC router is looked at "
			    "as before\n", v, spi + v);
			return;
		}
		gic_v3_spi_unmask(spi + v);
	}
	umi_mhi_irq_on = true;
	hakios_tl("UMI Wi-Fi: umi_wifi_irq=2: MHI's interrupts (vectors 0-2, SPIs %u-%u) wake the IPC router's thread; it "
	    "waits up to %u ms when quiet\n", spi, spi + 2, UMI_MHI_IRQ_WAIT_MS);
}

static void
umi_wifi_poll_thread(__unused void *argument)
{
	/* boot-arg wifi_idle=N (1..500): N ms between looks after ten quiet ones; 0 / absent: every 1 ms, the old way */
	uint32_t idle_ms = 0, quiet = 0, seen = umi_poll_received, kicks = umi_poll_kicks;

	(void)PE_parse_boot_argn("wifi_idle", &idle_ms, sizeof(idle_ms));
	idle_ms = idle_ms > 500 ? 500 : idle_ms;
	if (idle_ms != 0) {
		hakios_tl("UMI Wi-Fi: the IPC router is looked at %u ms apart after ten quiet looks (wifi_idle)\n", idle_ms);
	}
	while (os_atomic_load(&umi_poll_wanted, acquire)) {
		int error = umi_qrtr_poll(&umi_qrtr.port, 1);
		if (error && error != EINVAL && error != EBUSY) {
			hakios_tl("UMI Wi-Fi: background MHI polling failed: %d\n", error);
			break;
		}
		bool busy = umi_poll_received != seen || umi_poll_kicks != kicks;

		seen = umi_poll_received;
		kicks = umi_poll_kicks;
		quiet = busy ? 0 : quiet + 1;
		if ((idle_ms != 0 || umi_mhi_irq_on) && quiet >= 10) {
			/*
			 * (11-24) wifi_idle's long wait, armed first and then looked at: a send of ours (umi_qrtr_send) between
			 * the look above and the sleep ends it before it begins, where msleep without a mutex slept through it.
			 */
			assert_wait_timeout((event_t)&umi_poll_wanted, THREAD_UNINT, umi_mhi_irq_on ? UMI_MHI_IRQ_WAIT_MS : idle_ms,
			    NSEC_PER_MSEC);
			if (umi_poll_kicks != kicks || umi_poll_received != seen ||
			    !os_atomic_load(&umi_poll_wanted, acquire)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				(void)thread_block(THREAD_CONTINUE_NULL);
			}
			continue;
		}
		struct timespec pause = { .tv_sec = 0,
			.tv_nsec = (long)(idle_ms != 0 && quiet >= 10 ? idle_ms : 1) * NSEC_PER_MSEC };
		msleep(&umi_poll_wanted, NULL, PZERO, "umi-ipcr", &pause);
	}
	os_atomic_store(&umi_poll_finished, true, release);
}

static void
umi_qrtr_close(struct hakios_qrtr_port *port)
{
	lck_mtx_lock(&umi_mhi_lock);
	if (port == &umi_qrtr.port) memset(port, 0, sizeof(*port));
	lck_mtx_unlock(&umi_mhi_lock);
}

static const struct hakios_qrtr_ops umi_qrtr_ops = {
	.open = umi_qrtr_open, .send = umi_qrtr_send,
	.lookup = umi_qrtr_lookup, .close = umi_qrtr_close,
};

static uint32_t
umi_wifi_read(vm_offset_t base, uint32_t offset)
{
	uint32_t value;
	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (base + offset) : "memory");
	return value;
}

static bool
umi_wifi_is_umi(void)
{
	const struct hakios_board *board = hakios_board();

	return board != NULL && board->wifi.radio_model == 1;
}

bool
umi_wifi_is_board(void)
{
	return umi_wifi_is_umi();
}

bool
umi_wifi_normal_session(void)
{
	return umi_normal_session;
}

bool
umi_wifi_radio_running(void)
{
	lck_mtx_lock(&umi_mhi_lock);
	bool running = umi_qrtr.mhi && umi_qrtr.mhi->ipcr_started && !umi_qrtr.mhi->poisoned;
	lck_mtx_unlock(&umi_mhi_lock);
	return running;
}

static bool
umi_wifi_survey(void)
{
	static const struct { const char *name; uint32_t offset; } clocks[] = {
		{ "pcie0_reset", 0x6b000 }, { "pcie0_gdsc", 0x6b004 },
		{ "pcie0_clock_votes", 0x52008 }, { "pcie0_slv_q2a", 0x6b010 },
		{ "pcie0_slv_axi", 0x6b014 }, { "pcie0_mstr_axi", 0x6b01c },
		{ "pcie0_cfg_ahb", 0x6b024 }, { "pcie0_aux", 0x6b028 },
		{ "pcie0_pipe", 0x6b02c }, { "pcie0_aux_cmd", 0x6b038 },
		{ "pcie0_aux_cfg", 0x6b03c }, { "pcie0_phy_reset", 0x6c01c },
		{ "pcie0_phy_refgen", 0x6f02c },
	};
	static const struct { const char *name; uint32_t pin; } pins[] = {
		{ "wlan_enable", 20 }, { "bluetooth_enable", 21 },
		{ "pcie0_perst", 79 }, { "pcie0_clkreq", 80 },
		{ "pcie0_wake", 81 }, { "wlan_sw_ctrl", 124 },
	};
	vm_offset_t gcc = ml_io_map(0x00100000, 0x80000);
	vm_offset_t gpio = ml_io_map(0x0f900000, 0x80000);
	if (!gcc || !gpio) {
		hakios_tl("UMI Wi-Fi: GCC/TLMM mapping failed\n");
		return false;
	}
	hakios_tl("UMI Wi-Fi: QCA6390 on PCIe0; read-only GCC/TLMM survey\n");
	for (unsigned i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		hakios_tl("UMI Wi-Fi: GCC %s (%#x) = %#x\n", clocks[i].name,
		    0x00100000 + clocks[i].offset, umi_wifi_read(gcc, clocks[i].offset));
	}
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		hakios_tl("UMI Wi-Fi: GPIO%u %s cfg=%#x io=%#x\n", pins[i].pin, pins[i].name,
		    umi_wifi_read(gpio, pins[i].pin * 0x1000),
		    umi_wifi_read(gpio, pins[i].pin * 0x1000 + 4));
	}
	return true;
}

static struct {
	uint32_t address, size;
	vm_offset_t mapping;
} umi_pcie_regions[] = {
	{ 0x00100000, 0xa0000, 0 }, /* GCC, including the PCIe TBU clock. */
	{ 0x0f900000, 0x80000, 0 }, /* Kona NORTH GPIO tile. */
	{ 0x01c00000, 0x3000, 0 },  /* PARF */
	{ 0x01c06000, 0x1000, 0 },  /* PHY */
	{ 0x60000000, 0x1000, 0 },  /* DBI + ELBI */
	{ 0x60001000, 0x1000, 0 },  /* unrolled outbound iATU */
	{ 0x60100000, 0x1000, 0 },  /* endpoint configuration */
	{ 0x60300000, 0x100000, 0 }, /* QCA6390 BAR, including its register window */
};

static vm_offset_t
umi_pcie_register(uint32_t address)
{
	if (address & 3) return 0;
	for (unsigned i = 0; i < sizeof(umi_pcie_regions) / sizeof(umi_pcie_regions[0]); i++) {
		uint32_t offset = address - umi_pcie_regions[i].address;
		if (offset <= umi_pcie_regions[i].size - 4)
			return umi_pcie_regions[i].mapping + offset;
	}
	hakios_tl("UMI PCIe: unmapped register %#x\n", address);
	return 0;
}

static uint32_t
umi_pcie_read(void *context, uint32_t address)
{
	(void)context;
	vm_offset_t reg = umi_pcie_register(address);
	if (!reg) return UINT32_MAX;
	uint32_t value = *(volatile uint32_t *)reg;
	__asm__ volatile("dmb oshld" ::: "memory");
	return value;
}

static void
umi_pcie_write(void *context, uint32_t address, uint32_t value)
{
	(void)context;
	vm_offset_t reg = umi_pcie_register(address);
	if (!reg) return;
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)reg = value;
	__asm__ volatile("dsb osh" ::: "memory");
}

static int
umi_pcie_power(void *context)
{
	int error;

	(void)context;
	hakios_rpmh_lock();
	error = umi_rpmh_wifi_power();
	hakios_rpmh_unlock();
	return error;
}

static void
umi_pcie_delay(void *context, unsigned us)
{
	(void)context;
	delay(us);
}

static void
umi_pcie_report(void *context, const char *stage, uint32_t value)
{
	(void)context;
	hakios_tl("UMI PCIe: %s = %#x\n", stage, value);
}

/* PCIe's TBU clocks are on at this point. Inspect ownership before choosing
 * any DMA context; this survey never changes the global SMMU or its streams. */
static void
umi_wifi_smmu_survey(void)
{
	vm_offset_t smmu = ml_io_map(0x15000000, 0x2000);
	if (!smmu) return;
	uint32_t scr0 = umi_wifi_read(smmu, 0);
	uint32_t idr0 = umi_wifi_read(smmu, 0x20);
	uint32_t idr1 = umi_wifi_read(smmu, 0x24);
	hakios_tl("UMI Wi-Fi: SMMU survey SCR0=%#x IDR0=%#x IDR1=%#x\n", scr0, idr0, idr1);
	if (scr0 == UINT32_MAX || idr0 == UINT32_MAX || idr1 == UINT32_MAX) return;
	unsigned count = idr0 & 0xff, free = 0, covering = 0;
	for (unsigned i = 0; i < count && i < 256; i++) {
		uint32_t smr = umi_wifi_read(smmu, 0x800 + 4 * i);
		uint32_t s2cr = umi_wifi_read(smmu, 0xc00 + 4 * i);
		if (!(smr & (1u << 31))) {
			++free;
			continue;
		}
		uint32_t stream = smr & 0x7fff, mask = (smr >> 16) & 0x7fff;
		if (((stream ^ 0x1c01) & ~mask) == 0) {
			++covering;
			hakios_tl("UMI Wi-Fi: SMMU existing endpoint owner SMR%u=%#x S2CR=%#x\n", i, smr, s2cr);
		}
	}
	hakios_tl("UMI Wi-Fi: SMMU stream=0x1c01 free matches=%u existing owners=%u contexts=%u\n",
	    free, covering, idr1 & 0xff);
}

static uint32_t
umi_mhi_read(void *context, uint32_t offset)
{
	(void)context;
	return offset <= 0xffc && !(offset & 3) ? umi_pcie_read(NULL, 0x60300000 + offset) : UINT32_MAX;
}

static void
umi_mhi_write(void *context, uint32_t offset, uint32_t value)
{
	(void)context;
	if (offset <= 0xffc && !(offset & 3)) umi_pcie_write(NULL, 0x60300000 + offset, value);
}

static int
umi_mhi_allocate(void *context, size_t size, struct umi_mhi_dma *dma)
{
	(void)context;
	unsigned long long address = 0;
	if (size > 16u * 1024u * 1024u) return EINVAL;
	dma->size = round_page(size);
	dma->bytes = lx_os_radio_memory(dma->size, &address);
	dma->address = address;
	return dma->bytes ? 0 : ENOMEM;
}

static void
umi_mhi_sync(void *context, const struct umi_mhi_dma *dma)
{
	(void)context;
	(void)dma;
	/* lx_os_radio_memory returns the uncached alias after cleaning the
	 * original cached allocation. Publish writes before ringing a doorbell. */
	__asm__ volatile("dsb osh" ::: "memory");
	if (dma->size == 512u * 1024u) {
		const volatile uint8_t *bytes = dma->bytes;
		uint32_t hash = 2166136261u;
		for (size_t i = 0; i < dma->size; i++) hash = (hash ^ bytes[i]) * 16777619u;
		hakios_tl("UMI Wi-Fi: uncached SBL buffer FNV32=%#x prefix=%02x%02x%02x%02x\n",
		    hash, bytes[0], bytes[1], bytes[2], bytes[3]);
	}
}

struct umi_fw_test { struct umi_pcie *pcie; unsigned step; };

void
umi_wifi_radio_reset(void)
{
	lck_mtx_lock(&umi_mhi_lock);
	if (umi_active_pcie && umi_qrtr.mhi) {
		umi_pcie_quiesce(umi_active_pcie);
		umi_qrtr.mhi->ipcr_started = false;
		for (unsigned i = 0; i < UMI_QRTR_SERVICE_MAX; i++) {
			if (!umi_qrtr.services[i].valid) continue;
			struct umi_qrtr_service service = umi_qrtr.services[i];
			umi_qrtr.services[i].valid = false;
			umi_qrtr_notify(&service, false);
		}
		umi_qrtr.resume_pending = false;
		hakios_tl("UMI Wi-Fi: endpoint reset; firmware and CAL allocations retained\n");
	}
	lck_mtx_unlock(&umi_mhi_lock);
}

int
umi_wifi_radio_boot(void)
{
	lck_mtx_lock(&umi_mhi_lock);
	struct umi_mhi *mhi = umi_qrtr.mhi;
	struct umi_pcie *pcie = umi_active_pcie;
	int error = ENXIO;
	if (!mhi || !pcie) goto out;
	if (mhi->ipcr_started && !mhi->poisoned) { error = 0; goto out; }
	const struct umi_mhi_io *mhi_io = mhi->io;
	const struct umi_pcie_io *pcie_io = pcie->io;
	if (!mhi_io || !pcie_io) goto out;
	memset(pcie, 0, sizeof(*pcie));
	error = umi_pcie_enumerate(pcie, pcie_io);
	if (error) goto out;
	memset(mhi, 0, sizeof(*mhi));
	error = umi_mhi_probe(mhi, mhi_io);
	if (!error) error = umi_pcie_prepare_radio(pcie);
	unsigned long long msi_address = 0;
	uint32_t data = 0, spi = 0;
	if (!error && !hakios_wifi_radio_msi(&msi_address, &data, &spi)) error = ENOMEM;
	if (!error) error = umi_pcie_setup_mhi_msi(pcie, msi_address, data);
	if (!error) error = umi_pcie_enable_dma(pcie);
	uint64_t size = 0;
	const uint8_t *firmware = hakios_wifi_driver_file("amss.bin", &size);
	if (!error && (!firmware || size < 512u * 1024u)) error = ENOENT;
	if (!error) error = umi_mhi_download_sbl(mhi, firmware, size);
	if (!error) error = umi_mhi_prepare_ready(mhi);
	if (!error) error = umi_mhi_download_amss(mhi, firmware, size);
	if (!error) error = umi_mhi_wait_mission(mhi);
	if (!error) error = umi_mhi_start_ipcr(mhi);
	if (!error) error = umi_mhi_send_qrtr_hello(mhi);
	if (error) umi_pcie_quiesce(pcie);
	hakios_tl("UMI Wi-Fi: post-calibration firmware restart returned %d\n", error);
out:
	lck_mtx_unlock(&umi_mhi_lock);
	return error;
}

static int
umi_wifi_firmware_diagnostic(void *context)
{
	struct umi_fw_test *test = context;
	struct umi_pcie *pcie = test->pcie;
	umi_active_pcie = pcie;
	memset(&umi_qrtr, 0, sizeof(umi_qrtr));
	umi_qrtr.next_port = UMI_QRTR_PORT_FIRST;
	const struct umi_mhi_io io = {
		.context = &umi_qrtr,
		.bar_size = 4096, .read32 = umi_mhi_read, .write32 = umi_mhi_write,
		.allocate = umi_mhi_allocate, .sync_for_device = umi_mhi_sync,
		.delay_us = umi_pcie_delay, .report = umi_pcie_report,
		.qrtr_packet = umi_qrtr_packet,
	};
	struct umi_mhi mhi = {0};
	umi_qrtr.mhi = &mhi;
	uint64_t size = 0;
	const uint8_t *firmware = hakios_wifi_driver_file("amss.bin", &size);
	if (firmware && size >= 512u * 1024u) {
		uint32_t hash = 2166136261u;
		for (size_t i = 0; i < 512u * 1024u; i++) hash = (hash ^ firmware[i]) * 16777619u;
		hakios_tl("UMI Wi-Fi: firmware size=%llu SBL source FNV32=%#x prefix=%02x%02x%02x%02x\n",
		    size, hash, firmware[0], firmware[1], firmware[2], firmware[3]);
	}
	int error = !firmware || size < 512u * 1024u ? ENOENT : umi_mhi_probe(&mhi, &io);
	if (!error) error = umi_pcie_prepare_radio(pcie);
	if (!error) {
		unsigned long long msi_address = 0;
		uint32_t data = 0, spi = 0;
		if (!hakios_wifi_radio_msi(&msi_address, &data, &spi)) error = ENOMEM;
		else error = umi_pcie_setup_mhi_msi(pcie, msi_address, data);
	}
	if (!error) error = umi_pcie_enable_dma(pcie);
	if (!error) error = umi_mhi_download_sbl(&mhi, firmware, size);
	if (!error && test->step >= 5) error = umi_mhi_prepare_ready(&mhi);
	if (!error && test->step >= 6) error = umi_mhi_download_amss(&mhi, firmware, size);
	if (!error && test->step >= 6) error = umi_mhi_wait_mission(&mhi);
	if (!error && test->step >= 7) error = umi_mhi_start_ipcr(&mhi);
	unsigned received = 0;
	if (!error && test->step >= 7) error = umi_mhi_send_qrtr_hello(&mhi);
	if (!error && test->step >= 7) error = umi_mhi_poll_ipcr(&mhi, 3000, &received);
	if (test->step >= 7)
		hakios_tl("UMI Wi-Fi: QRTR/IPCR channel diagnostic errno=%d receive_events=%u\n",
		    error, received);
	if (!error && test->step >= 7) {
		hakios_qmi_set_transport(&umi_qrtr_ops);
		if (test->step >= 10) {
			for (unsigned i = 0; i < sizeof(umi_firmware_memory) / sizeof(umi_firmware_memory[0]); i++) {
				umi_firmware_memory[i].memory = lx_os_radio_memory_at(umi_firmware_memory[i].size,
				    umi_firmware_memory[i].address);
				if (!umi_firmware_memory[i].memory) { error = ENOMEM; break; }
			}
			os_atomic_store(&umi_poll_finished, false, relaxed);
			os_atomic_store(&umi_poll_wanted, true, release);
			if (!error) umi_mhi_irq_attach();
			if (!error) error = lx_os_thread("umi-ipcr", umi_wifi_poll_thread, NULL);
			if (!error) {
				error = hakios_lx_start();
				if (!error && umi_normal_session) {
					extern void hakios_wifi_join_file(void);

					hakios_tl("UMI Wi-Fi: station ready for iOS Wi-Fi requests\n");
					/* the network of fw/network (wifi-fw/network: name, passphrase), if the image has one */
					hakios_wifi_join_file();
					while (os_atomic_load(&umi_service_wanted, acquire) &&
					    !os_atomic_load(&umi_poll_finished, acquire)) {
						struct timespec pause = { .tv_sec = 0, .tv_nsec = 100 * NSEC_PER_MSEC };
						msleep(&umi_service_wanted, NULL, PZERO, "umi-wifi", &pause);
					}
					hakios_lx_stop();
				}
				os_atomic_store(&umi_poll_wanted, false, release);
				wakeup(&umi_poll_wanted);       /* (wifi_idle: it may be in a long wait) */
				while (!os_atomic_load(&umi_poll_finished, acquire)) {
					struct timespec pause = { .tv_sec = 0, .tv_nsec = NSEC_PER_MSEC };
					msleep(&umi_poll_finished, NULL, PZERO, "umi-ipcr-end", &pause);
				}
			}
			hakios_tl("UMI Wi-Fi: ath11k diagnostic returned %d\n", error);
			if (error != 0 && umi_normal_session && umi_down_call == NULL &&
			    (umi_down_call = thread_call_allocate(umi_down_say, NULL)) != NULL) {
				umi_down_error = error;
				absolutetime_to_nanoseconds(mach_absolute_time(), &umi_down_at_ns);
				umi_down_again();
			}
		} else {
			bool queried = hakios_wlfw_query(test->step);
			hakios_tl("UMI Wi-Fi: QCA6390 WLFW step %u %s\n", test->step,
			    queried ? "completed" : "failed");
			if (!queried) error = EIO;
		}
		hakios_qmi_set_transport(NULL);
	}
	hakios_qmi_set_transport(NULL);
	umi_qrtr.mhi = NULL;
	uint32_t ee = UINT32_MAX;
	if (mhi.io && pcie->enumerated) (void)umi_mhi_execution_environment(&mhi, &ee);
	if (error && mhi.io && pcie->enumerated) {
		hakios_tl("UMI Wi-Fi: BHI error=%#x debug=%#x/%#x/%#x\n",
		    umi_mhi_read(NULL, mhi.bhi + 0x30), umi_mhi_read(NULL, mhi.bhi + 0x34),
		    umi_mhi_read(NULL, mhi.bhi + 0x38), umi_mhi_read(NULL, mhi.bhi + 0x3c));
	}
	hakios_tl("UMI Wi-Fi: firmware diagnostic step=%u errno=%d EE=%#x (buffers retained until reset)\n",
	    test->step, error, ee);
	/* The SMMU owner requires reset propagation before restoring translation. */
	umi_pcie_quiesce(pcie);
	umi_active_pcie = NULL;
	return error;
}

static int umi_wifi_pcie_diagnostic(unsigned step);

static void
umi_wifi_service_thread(__unused void *argument)
{
	int error = umi_wifi_pcie_diagnostic(10);
	hakios_tl("UMI Wi-Fi: service stopped, errno=%d\n", error);
	os_atomic_store(&umi_service_finished, true, release);
}

void
umi_wifi_stop(void)
{
	os_atomic_store(&umi_service_wanted, false, release);
	wakeup(&umi_service_wanted);
	for (unsigned i = 0; i < 400 && !os_atomic_load(&umi_service_finished, acquire); i++) {
		struct timespec pause = { .tv_sec = 0, .tv_nsec = 100 * NSEC_PER_MSEC };
		msleep(&umi_service_finished, NULL, PZERO, "umi-wifi-end", &pause);
	}
	if (!os_atomic_load(&umi_service_finished, acquire) && umi_active_pcie)
		umi_pcie_quiesce(umi_active_pcie); /* SMMU restoration follows after other cores stop. */
}

/* The panic path cannot take a mutex held by a stopped kernel thread. */
void
umi_wifi_quiesce(void)
{
	os_atomic_store(&umi_service_wanted, false, release);
	if (umi_active_pcie) umi_pcie_quiesce(umi_active_pcie);
	hakios_wifi_umi_smmu_quiesce();
}

static int
umi_wifi_pcie_diagnostic(unsigned step)
{
	for (unsigned i = 0; i < sizeof(umi_pcie_regions) / sizeof(umi_pcie_regions[0]); i++) {
		umi_pcie_regions[i].mapping = ml_io_map(umi_pcie_regions[i].address, umi_pcie_regions[i].size);
		if (!umi_pcie_regions[i].mapping) return ENOMEM;
	}
	const struct umi_pcie_io io = {
		.read32 = umi_pcie_read, .write32 = umi_pcie_write,
		.power_on = umi_pcie_power, .delay_us = umi_pcie_delay, .report = umi_pcie_report,
	};
	struct umi_pcie host = {0};
	hakios_tl("UMI Wi-Fi: PCIe enumeration diagnostic; DMA stays disabled\n");
	int error = umi_pcie_enumerate(&host, &io);
	if (!error) {
		umi_pcie_report(NULL, "MHICFG", umi_pcie_read(NULL, 0x60300010));
		umi_pcie_report(NULL, "BHI offset", umi_pcie_read(NULL, 0x60300028));
		umi_pcie_report(NULL, "BHIE offset", umi_pcie_read(NULL, 0x6030002c));
		umi_wifi_smmu_survey();
		if (step == 3) error = hakios_wifi_umi_smmu_test();
		if (step >= 4) {
			struct umi_fw_test test = { .pcie = &host, .step = step };
			error = hakios_wifi_umi_smmu_run(umi_wifi_firmware_diagnostic, &test);
		}
	}
	umi_pcie_quiesce(&host);
	return error;
}

/* Return true for UMI even when disabled: never enter HK's WPSS path. */
bool
umi_wifi_init(void)
{
	uint32_t step = 0, back = 0, enabled = 0;
	if (!umi_wifi_is_umi()) {
		return false;
	}
	PE_parse_boot_argn("umi_wifi_step", &step, sizeof(step));
	PE_parse_boot_argn("umi_wifi_return", &back, sizeof(back));
	PE_parse_boot_argn("wifi", &enabled, sizeof(enabled));
	if (!step && enabled == 1) {
		umi_normal_session = true;
		os_atomic_store(&umi_service_finished, false, relaxed);
		os_atomic_store(&umi_service_wanted, true, release);
		hakios_lx_net_early();
		int error = lx_os_thread("umi-wifi", umi_wifi_service_thread, NULL);
		if (error) {
			os_atomic_store(&umi_service_finished, true, release);
			os_atomic_store(&umi_service_wanted, false, release);
		}
		hakios_tl("UMI Wi-Fi: background startup requested, errno=%d\n", error);
		return true;
	}
	if (step == 1 && back == 1) {
		hakios_tl("UMI Wi-Fi: survey %s; returning to loader\n", umi_wifi_survey() ? "passed" : "failed");
		loader_return();
	} else if (step >= 2 && step <= 10 && back == 1) {
		int error = umi_wifi_pcie_diagnostic(step);
		hakios_tl("UMI Wi-Fi: PCIe diagnostic errno=%d; endpoint reset; returning to loader\n", error);
		loader_return();
	} else if (step || enabled) {
		hakios_tl("UMI Wi-Fi: QCA6390 requires the UMI PCIe/MHI driver; diagnostic: umi_wifi_step=1 umi_wifi_return=1\n");
	}
	return true;
}

#endif /* HAKIOS_LX_QCA6390_INC */
