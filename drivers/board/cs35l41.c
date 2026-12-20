/*
 * The two Cirrus CS35L41 speaker amplifiers on alioth: a read-only probe.
 *
 * Their I2C bus is bit-banged on the SoC's pins (board: cs35l41 { } sda, scl), both chips share a
 * reset line, and each has its own interrupt. This file only pulses the reset and reads the chip
 * ID and revision of each amplifier: nothing is written to them but the reset pin, and that is put
 * back as it was found. boot-arg cs35l41=1 asks for it.
 *
 * The register protocol is 32-bit big-endian: the register address is written, then four bytes of
 * data are read back (Documentation/alioth-speaker.md, include/board/cs35l41.h).
 *
 * sound.c asks for it again once the MI2S port runs (hakios_cs35l41_probe): the amplifiers' bit clock
 * is their master clock, and without it they do not answer on I2C.
 */
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/audio.h>
#include <sys/board/cs35l41.h>
#include <sys/board/input.h>            /* hakios_spmi_lock(): one transfer at a time with the other PMIC drivers */

#include "kernel.h"
#include "board.h"
#include "log.h"

HAKIOS_DEFINE_SAY(true)

#include "mmio.h"
#include "time.h"
#include "spmi.h"
#include "cmd_db.h"                    /* the RPMh resources of the amplifiers' supplies, by name */
#include "rpmh.h"                      /* ... and the request that switches them */
#include "qcom_cc.h"                   /* the GCC votes for the serial engine's clocks */
#include "qcom_vreg.h"                 /* a PMIC regulator's registers, for the survey of them */
#include "geni_i2c.h"                  /* ... and the I2C engine itself, when the bit-bang is not believed */

#define wait_ms(ms)             hakios_wait_ms((ms), false)

static vm_offset_t tlmm;
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

static struct i2c_gpio bus;
#include "i2c_gpio.h"

static uint32_t reset_cfg, reset_io;
static bool quiet;                     /* a retry's NACKs are not each said */

/* the two chips' shared reset: low, then high, as the phone's own driver leaves it */
static void
reset_release(void)
{
	uint32_t reset = hakios_board()->cs35l41.reset;

	reset_cfg = rd(GPIO_CFG(reset));
	reset_io = rd(GPIO_IO(reset));
	say("cs35l41: reset gpio%u as found: config %#x, level %#x; low, then high\n", reset, reset_cfg, reset_io);
	wr(GPIO_IO(reset), 0);
	wr(GPIO_CFG(reset), CFG_DRIVE_MA(8) | CFG_OUTPUT);      /* an output (bit 9), no pull, 8 mA */
	wait_ms(10);
	wr(GPIO_IO(reset), 2);
	wait_ms(100);                                  /* the chip's OTP boot is shorter than this, but it NACKs for a while */
	say("cs35l41: reset gpio%u now: config %#x, level %#x (out %u, in %u)\n", reset, rd(GPIO_CFG(reset)),
	    rd(GPIO_IO(reset)), rd(GPIO_IO(reset)) >> 1 & 1u, rd(GPIO_IO(reset)) & 1u);
}

static void
reset_restore(void)
{
	uint32_t reset = hakios_board()->cs35l41.reset;

	wr(GPIO_IO(reset), 0);
	wait_ms(1);
	wr(GPIO_CFG(reset), reset_cfg);
	wr(GPIO_IO(reset), reset_io & 2);
}

/* START, the address byte, then the acknowledgement bit, SDA said as it is sampled at each of the nine:
 * the chip pulling the ninth low is an acknowledgement, a ninth high is none. */
static void
i2c_trace(uint8_t address)
{
	char seen[10];

	if (!i2c_gpio_take(&bus)) {
		say("cs35l41: the trace of %#x: the bus is not at rest (gpio%u %u, gpio%u %u)\n", address, bus.sda,
		    i2c_gpio_level(bus.sda), bus.scl, i2c_gpio_level(bus.scl));
		return;
	}
	i2c_gpio_start(&bus);
	for (int i = 7; i >= 0; i--) {
		seen[7 - i] = i2c_gpio_bit(&bus, (uint8_t)(address << 1) >> i & 1) ? '1' : '0';
	}
	seen[8] = i2c_gpio_bit(&bus, true) ? '1' : '0';
	seen[9] = 0;
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	say("cs35l41: the address %#x bit by bit, SDA as sampled: %s (the last is the acknowledgement)\n", address, seen);
}

/* one 32-bit register of one amplifier, read; false if it did not answer, saying where */
static bool
read32(uint8_t address, uint32_t reg, uint32_t *value)
{
	static bool bus_said;
	uint32_t got = 0;
	const char *phase = "the address";
	bool answered;

	if (!i2c_gpio_take(&bus)) {
		say("cs35l41: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u): not touched\n", bus.sda,
		    i2c_gpio_level(bus.sda), bus.scl, i2c_gpio_level(bus.scl));
		return false;
	}
	if (!bus_said) {
		bus_said = true;
		say("cs35l41: the I2C pins taken: gpio%u was config %#x level %#x, gpio%u was config %#x level %#x; now %#x/%#x\n",
		    bus.sda, bus.found_cfg[0], bus.found_io[0], bus.scl, bus.found_cfg[1], bus.found_io[1],
		    rd(GPIO_CFG(bus.sda)), rd(GPIO_CFG(bus.scl)));
	}
	i2c_gpio_start(&bus);
	answered = i2c_gpio_write(&bus, (uint8_t)(address << 1));
	for (int shift = 24; answered && shift >= 0; shift -= 8) {
		phase = "a register byte";
		answered = i2c_gpio_write(&bus, (uint8_t)(reg >> shift));
	}
	if (answered) {
		i2c_gpio_start(&bus);
		phase = "the address again (a read)";
		answered = i2c_gpio_write(&bus, (uint8_t)(address << 1 | 1));
	}
	for (unsigned i = 0; answered && i < 4; i++) {
		phase = "the data";
		got = got << 8 | i2c_gpio_read(&bus, i < 3);
	}
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	if (!answered && !quiet) {
		say("cs35l41: %#x: no answer to %s (gpio%u reads %u, gpio%u reads %u)\n", address, phase, bus.sda,
		    i2c_gpio_level(bus.sda), bus.scl, i2c_gpio_level(bus.scl));
	}
	*value = got;
	return answered;
}

/* ---- the amplifiers' start -------------------------------------------------------------------- */
/* As Linux's include/sound/cs35l41.h names them, and as the working mainline alioth config has them. */
#define CS35L41_SP_FORMAT        0x00004808u
#define CS35L41_SP_RX_WL         0x00004840u
#define CS35L41_GLOBAL_CLK_CTRL  0x00002c0cu
#define CS35L41_PLL_CLK_CTRL     0x00002c04u
#define CS35L41_DAC_PCM1_SRC     0x00004c00u
#define CS35L41_SP_FRAME_RX_SLOT 0x00004820u
#define CS35L41_BSTCVRT_COEFF    0x00003810u
#define CS35L41_BSTCVRT_SLOPE_LBST 0x00003814u
#define CS35L41_BSTCVRT_PEAK_CUR 0x00003808u
#define CS35L41_VPBR_CFG         0x00006404u
#define CS35L41_PWR_CTRL1        0x00002014u
#define CS35L41_PWR_CTRL2        0x00002018u
#define CS35L41_IRQ1_STATUS1     0x00010010u
#define CS35L41_AMP_DIG_VOL_CTRL 0x00006000u
#define CS35L41_AMP_OUT_MUTE    0x00002024u
#define CS35L41_AMP_GAIN_CTRL   0x00006c04u
#define CS35L41_PUP_DONE         0x01000000u
/* the protection DSP's window, as the 16.5 port (xiongnemo's hakios-alioth) has it */
#define CS35L41_HALO_BASE       0x02800000u
#define CS35L41_DSP_BASE        0x02b80000u
#define CS35L41_DSP_BOOT_CTRL   0x02bc1000u
#define CS35L41_MBOX_CMD        0x00013020u
#define CS35L41_MBOX_STATE      0x00013004u
#define CS35L41_IRQ2_STATUS2    0x00010814u
#define CS35L41_IRQ1_STATUS2    0x00010014u
#define CS35L41_IRQ2_MASK2      0x00010914u

/* one 32-bit register of one amplifier written (4 bytes of address, then 4 of data) */
static bool
write32(uint8_t address, uint32_t reg, uint32_t value)
{
	uint8_t bytes[8] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg,
		(uint8_t)(value >> 24), (uint8_t)(value >> 16), (uint8_t)(value >> 8), (uint8_t)value };
	bool answered;

	if (!i2c_gpio_take(&bus)) {
		return false;
	}
	i2c_gpio_start(&bus);
	answered = i2c_gpio_write(&bus, (uint8_t)(address << 1));
	for (unsigned i = 0; answered && i < sizeof(bytes); i++) {
		answered = i2c_gpio_write(&bus, bytes[i]);
	}
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	return answered;
}

static bool
amp_update(uint8_t address, uint32_t reg, uint32_t mask, uint32_t value)
{
	uint32_t old = 0;

	return read32(address, reg, &old) && write32(address, reg, (old & ~mask) | (value & mask));
}

/* ---- the protection firmware (HALO v3 and WMDR), as the 16.5 port loads it --------------------- */
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

static uint32_t amp_halo_xm[2], amp_cspl_xm[2], amp_halo_fw_version[2];
static bool amp_fw_loaded[2], amp_calibrated[2], amp_cal_ok;
static uint32_t amp_volume = 320;       /* -40 dB at the output's start, ramped from there */

static uint32_t
amp_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint32_t
amp_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* A burst of 32-bit registers: the address, then 'length' bytes, written or read. */
static bool
amp_bytes(uint8_t address, uint32_t reg, uint8_t *values, uint32_t length, bool write)
{
	bool answered;

	if (length == 0 || length > 60 || (length & 3) || (reg & 3) || !i2c_gpio_take(&bus)) {
		return false;
	}
	i2c_gpio_start(&bus);
	answered = i2c_gpio_write(&bus, (uint8_t)(address << 1));
	for (int shift = 24; answered && shift >= 0; shift -= 8) {
		answered = i2c_gpio_write(&bus, (uint8_t)(reg >> shift));
	}
	if (!write && answered) {
		i2c_gpio_start(&bus);
		answered = i2c_gpio_write(&bus, (uint8_t)(address << 1 | 1));
	}
	for (uint32_t i = 0; answered && i < length; i++) {
		if (write) {
			answered = i2c_gpio_write(&bus, values[i]);
		} else {
			values[i] = i2c_gpio_read(&bus, i + 1 < length);
		}
	}
	i2c_gpio_stop(&bus);
	i2c_gpio_give_back(&bus);
	return answered;
}

/* DSP memory, in chunks, every one read back before the next: what the 16.5 port does after its
 * misframed reads; a chunk that does not read back as written is written again, twice at most. */
static bool
amp_memory(uint8_t address, uint32_t reg, const uint8_t *data, uint32_t length)
{
	uint8_t chunk[60], readback[60];

	for (uint32_t done = 0; done < length;) {
		uint32_t n = length - done;

		if (n > sizeof(chunk)) {
			n = sizeof(chunk);
		}
		memcpy(chunk, data + done, n);
		for (unsigned attempt = 0;; attempt++) {
			bool wrote, read;
			uint32_t at = 0;

			wrote = amp_bytes(address, reg + done, chunk, n, true);
			read = wrote && amp_bytes(address, reg + done, readback, n, false);
			if (read && memcmp(chunk, readback, n) == 0) {
				break;
			}
			if (attempt < 2) {
				continue;
			}
			while (read && at < n && chunk[at] == readback[at]) {
				at++;
			}
			if (!wrote || !read) {
				say("cs35l41: %#x: DSP memory at %#x: the %s was not answered\n", address, reg + done,
				    wrote ? "read back" : "write");
			} else {
				say("cs35l41: %#x: DSP memory at %#x: byte %u read back %#x, written %#x\n", address,
				    reg + done, at, readback[at], chunk[at]);
			}
			return false;
		}
		done += n;
		wait_ms(1);
	}
	return true;
}

/* The memory windows of the DSP: no firmware record may address the amplifier's controls. */
static bool
amp_region(uint32_t type, uint32_t offset, uint32_t length, bool coeff, uint32_t *reg)
{
	uint32_t base, limit, scale;

	switch (type) {
	case 0x10: base = 0x03800000; limit = 0x4fec; scale = 5; break;
	case 0x11: base = 0x02000000; limit = 0x2ff4; scale = 3; break;
	case 0x12: base = 0x02c00000; limit = 0x17f4; scale = 3; break;
	case 5:    base = 0x02800000; limit = 0x3ff8; scale = 4; break;
	case 6:    base = 0x03400000; limit = 0x1ff8; scale = 4; break;
	default: return false;
	}
	uint64_t at = (uint64_t)offset * scale;

	if (type == 0x11 || type == 0x12) {
		at &= ~3ull;
	}
	if ((type == 0x10 && length % 20) || ((type == 0x11 || type == 0x12) && length % 12)) {
		return false;
	}
	if (coeff) {
		at = offset;           /* WMDR's offset is already in bytes */
	}
	if ((at & 3) || (length & 3) || length == 0 || at > limit || length > limit - at) {
		return false;
	}
	*reg = base + (uint32_t)at;
	return true;
}

struct amp_algorithm { uint32_t id, xm, ym; };

/* The per-unit speaker resistance, if the image has it: fw/ or fw/cs35l41/, 4 bytes little-endian,
 * 2000..30000 (milliohms). Android keeps it on /mnt/vendor/persist; a kit pulls it into fw-audio. */
static bool
amp_calibration(unsigned which, uint32_t *resistance, const char **where)
{
	static const char *const dirs[] = { "fw", "fw/cs35l41" };
	const char *name = which == 0 ? "cs35l41_cal_right.bin" : "cs35l41_cal.bin";

	*resistance = 0;
	*where = "fallback";
	for (unsigned d = 0; d < sizeof(dirs) / sizeof(dirs[0]); d++) {
		uint64_t size = 0;
		const uint8_t *data = hakios_image_file(dirs[d], name, &size, NULL);

		if (data == NULL) {
			continue;
		}
		if (size != 4) {
			say("cs35l41: %s/%s: %llu bytes, not the 4 of a calibration: not used\n", dirs[d], name,
			    (unsigned long long)size);
			return false;
		}
		uint32_t r = amp_le32(data);

		say("cs35l41: %s/%s: R=%u\n", dirs[d], name, r);
		if (r < 2000 || r > 30000) {
			say("cs35l41: %s/%s: R=%u is outside 2000..30000: not used\n", dirs[d], name, r);
			return false;
		}
		*resistance = r;
		*where = dirs[d];
		return true;
	}
	say("cs35l41: no %s in fw/ nor fw/cs35l41/\n", name);
	return false;
}

/* The Rev B2 errata sequence and the boost limits the 16.5 port's board set-up writes (its OTP
 * trims are not ported yet): Xiaomi's Cirrus driver has the patch, and the limits are from the
 * UMI device tree (1 uH, 15 uF, 4000 mA peak). */
static bool
amp_board_setup(uint8_t address)
{
	static const struct { uint32_t reg, value; } patch[] = {
		{ 0x00000040, 0x5555 }, { 0x00000040, 0xaaaa }, { 0x00004100, 0 }, { 0x00004310, 0 },
		{ 0x00004400, 0 }, { 0x0000381c, 0x51 }, { 0x02bc20e0, 0 }, { 0x02bc2020, 0 },
		{ 0x00004854, 0x01010000 }, { 0x00000040, 0xcccc }, { 0x00000040, 0x3333 },
	};

	for (unsigned i = 0; i < sizeof(patch) / sizeof(patch[0]); i++) {
		if (!write32(address, patch[i].reg, patch[i].value)) {
			return false;
		}
	}
	return amp_update(address, 0x00003810, 0xffff, 0x2424) &&
	    amp_update(address, 0x00003814, 0xff03, 0x7500) &&
	    amp_update(address, 0x00003808, 0x7f, 0x40) &&
	    amp_update(address, 0x0000201c, 0x1000, 0x1000) &&
	    write32(address, 0x00006404, 0x0200530e);
}

/* The HALO firmware and the WMDR tuning of one amplifier into its DSP memory: every region
 * validated first, then written and read back, then the tuning; the core is left stopped. */
static bool
amp_preload(unsigned which)
{
	uint8_t address = hakios_board()->cs35l41.address[which];
	uint64_t size = 0, coeff_size = 0;
	const uint8_t *fw = NULL, *coeff;
	const char *coeff_name = which == 0 ? "cs35l41-dsp1-spk-prot-RCV-revb2.bin" : "cs35l41-dsp1-spk-prot-revb2.bin";

	for (unsigned retry = 0; retry < 10 && fw == NULL; retry++) {
		fw = hakios_image_file("fw", "cs35l41-dsp1-spk-prot-revb2.wmfw", &size, NULL);
		if (fw == NULL) {
			wait_ms(100);
		}
	}
	coeff = hakios_image_file("fw", coeff_name, &coeff_size, NULL);
	if (!fw || size < 40 || size > 128 * 1024 || memcmp(fw, "WMFW", 4) || amp_le32(fw + 4) != 40 ||
	    fw[10] != 4 || fw[11] != 3 || !coeff || coeff_size < 16 || coeff_size > 64 * 1024 ||
	    memcmp(coeff, "WMDR", 4) || amp_le32(coeff + 4) != 16 || coeff[11] != 1) {
		say("cs35l41: %#x: missing or unsupported HALO v3 / WMDR v1 firmware\n", address);
		return false;
	}
	/* Validate the whole WMFW before touching the chip. */
	unsigned regions = 0;

	for (uint64_t p = 40; p < size;) {
		if (size - p < 8) {
			return false;
		}
		uint32_t hdr = amp_le32(fw + p), length = amp_le32(fw + p + 4), reg;
		uint32_t type = hdr >> 24;

		if (length > size - p - 8) {
			return false;
		}
		if (type == 0xf2 || type == 0xfe || type == 0xff) {
			/* control descriptions and text, never register writes */
		} else if (!amp_region(type, hdr & 0xffffff, length, false, &reg)) {
			say("cs35l41: %#x: invalid firmware memory record type %#x offset %#x length %u\n", address, type,
			    hdr & 0xffffff, length);
			return false;
		} else {
			regions++;
		}
		p += 8 + length;
	}
	uint32_t value;

	if (!regions || !read32(address, 0x0001001cu, &value) || !(value & 2) ||
	    !read32(address, 0x00010018u, &value) || (value & 0x80000000u) ||
	    !read32(address, CS35L41_PWR_CTRL1, &value) || (value & 1u) ||
	    !write32(address, CS35L41_DSP_BOOT_CTRL, 0) || !read32(address, CS35L41_DSP_BOOT_CTRL, &value) ||
	    value != 0) {
		say("cs35l41: %#x: the OTP, core or power state is not what a firmware load needs\n", address);
		return false;
	}
	say("cs35l41: %#x: loading %u HALO memory regions, with full readback\n", address, regions);
	for (uint64_t p = 40; p < size;) {
		uint32_t hdr = amp_le32(fw + p), length = amp_le32(fw + p + 4), reg;

		if (amp_region(hdr >> 24, hdr & 0xffffff, length, false, &reg)) {
			if (!amp_memory(address, reg, fw + p + 8, length)) {
				return false;
			}
			say("cs35l41: %#x: verified %u firmware bytes at %#x\n", address, length, reg);
		}
		p += 8 + length;
	}
	uint8_t header[40];

	if (!amp_bytes(address, CS35L41_HALO_BASE, header, sizeof(header), false)) {
		return false;
	}
	uint32_t algorithms = amp_be32(header + 36), fw_id = amp_be32(header + 12);
	struct amp_algorithm alg[17];

	if ((amp_be32(header + 4) >> 16) != 3 || algorithms > 16) {
		say("cs35l41: %#x: unexpected HALO algorithm header (block %#x, count %u)\n", address,
		    amp_be32(header + 4), algorithms);
		return false;
	}
	alg[0] = (struct amp_algorithm){ fw_id, amp_be32(header + 20), amp_be32(header + 28) };
	for (uint32_t i = 0; i < algorithms; i++) {
		uint8_t entry[24];

		if (!amp_bytes(address, CS35L41_HALO_BASE + 0x28 + i * 24, entry, sizeof(entry), false)) {
			return false;
		}
		alg[i + 1] = (struct amp_algorithm){ amp_be32(entry), amp_be32(entry + 8), amp_be32(entry + 16) };
	}
	for (uint32_t i = 0; i <= algorithms; i++) {
		if (alg[i].xm > 4082 || alg[i].ym > 2046) {
			return false;
		}
	}
	amp_halo_xm[which] = CS35L41_HALO_BASE + 4 * alg[0].xm;
	amp_halo_fw_version[which] = amp_be32(header + 16);
	for (uint32_t i = 1; i <= algorithms; i++) {
		if (alg[i].id == 0xcd) {
			amp_cspl_xm[which] = CS35L41_HALO_BASE + 4 * alg[i].xm;
		}
	}
	say("cs35l41: %#x: HALO firmware %#x version %#x, %u algorithms\n", address, fw_id,
	    amp_halo_fw_version[which], algorithms);
	/* Two passes: every coefficient record is validated before any tuning is applied. */
	for (unsigned pass = 0; pass < 2; pass++) {
		for (uint64_t p = 16; p < coeff_size;) {
			uint32_t reg = 0;

			if (coeff_size - p < 20) {
				return false;
			}
			uint32_t offset = coeff[p] | (uint32_t)coeff[p + 1] << 8;
			uint32_t type = coeff[p + 2] | (uint32_t)coeff[p + 3] << 8;
			uint32_t id = amp_le32(coeff + p + 4), length = amp_le32(coeff + p + 16);

			if (length > coeff_size - p - 20) {
				return false;
			}
			if (type != 0xfc00 && type != 0xfe00 && type != 0xff00) {
				uint32_t a;

				for (a = 0; a <= algorithms && alg[a].id != id; a++) {
				}
				if (a > algorithms) {
					say("cs35l41: %#x: coefficient algorithm %#x missing\n", address, id);
					return false;
				}
				uint32_t base = type == 5 || type == 0x11 ? alg[a].xm : alg[a].ym;
				uint64_t at = (uint64_t)base * (type == 5 || type == 6 ? 4 : 3);

				if (type == 0x11 || type == 0x12) {
					at &= ~3ull;
				}
				at += offset;
				if (at > 0xffffffffu || !amp_region(type, (uint32_t)at, length, true, &reg)) {
					return false;
				}
				if (pass) {
					if (!amp_memory(address, reg, coeff + p + 20, length)) {
						return false;
					}
					say("cs35l41: %#x: verified %u tuning bytes at %#x\n", address, length, reg);
				}
			}
			p = (p + 20 + length + 3) & ~3ull;
			if (p > coeff_size) {
				return false;
			}
		}
	}
	say("cs35l41: %#x: the protection firmware and %s are in DSP memory; the core is stopped\n", address, coeff_name);
	return true;
}

/* The HALO mailbox: the command written, its acknowledgement and the state it leaves. */
static bool
amp_mailbox(uint8_t address, uint32_t cmd, uint32_t expected)
{
	uint32_t status = 0;
	bool ack = false;

	if (!write32(address, CS35L41_IRQ2_STATUS2, 1u << 20) ||
	    !write32(address, CS35L41_IRQ1_STATUS2, 1u << 21) ||
	    !amp_update(address, CS35L41_IRQ2_MASK2, 1u << 20, 0) ||
	    !write32(address, CS35L41_MBOX_CMD, cmd)) {
		return false;
	}
	for (unsigned i = 0; i < 30; i++) {
		wait_ms(1);
		if (!read32(address, CS35L41_IRQ1_STATUS2, &status)) {
			break;
		}
		if (status & (1u << 21)) {
			ack = true;
			break;
		}
	}
	(void)write32(address, CS35L41_IRQ1_STATUS2, 1u << 21);
	(void)amp_update(address, CS35L41_IRQ2_MASK2, 1u << 20, 1u << 20);
	if (!read32(address, CS35L41_MBOX_STATE, &status)) {
		return false;
	}
	say("cs35l41: %#x HALO mailbox cmd %u: ack=%u state=%u (expected %u)\n", address, cmd, ack, status, expected);
	return ack && status == expected;
}

/* The DSP started: the ASP configured for the running MI2S (16-bit RX, 48 kHz, PLL from SCLK at
 * 1.536 MHz), the HALO core's bank geometry and boot, then the heartbeat and the protection
 * error word read. GLOBAL_EN stays 0: the host owns it, and the firmware prepares AMP_EN. */
static bool
amp_dsp_boot(unsigned which)
{
	uint8_t address = hakios_board()->cs35l41.address[which];

	if (!write32(address, CS35L41_AMP_DIG_VOL_CTRL, 0x2004) ||
	    !amp_update(address, CS35L41_GLOBAL_CLK_CTRL, 0x1f, 3) ||
	    !amp_update(address, CS35L41_SP_FORMAT, 0xff000755u, 0x10000200) ||
	    !amp_update(address, CS35L41_SP_RX_WL, 0x3f, 16) ||
	    !amp_update(address, CS35L41_SP_FRAME_RX_SLOT, 0x3f3f, which == 1 ? 1 : 0x100) ||
	    !write32(address, 0x00004c40, 8) || !write32(address, 0x00004c44, 8) ||
	    !amp_update(address, 0x00004800, 0x30000, 0x10000) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 0x800, 0x800) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 0x7e0, 0x1b << 5) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 0x10, 0) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 7, 0) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 0x800, 0) ||
	    !amp_update(address, CS35L41_PLL_CLK_CTRL, 0x10010, 0x10010)) {
		say("cs35l41: %#x: a register of the ASP or PLL set-up did not answer\n", address);
		return false;
	}
	uint32_t xm_bank, ym_bank, xm_size, ym_size;

	if (!read32(address, 0x025e0038, &xm_bank) || !read32(address, 0x025e003c, &ym_bank) ||
	    !read32(address, 0x025e0010, &xm_size) || !read32(address, 0x025e0018, &ym_size) ||
	    !xm_bank || !ym_bank || xm_size % xm_bank || ym_size % ym_bank ||
	    xm_size / xm_bank == 0 || xm_size / xm_bank > 31 || ym_size / ym_bank == 0 || ym_size / ym_bank > 31) {
		say("cs35l41: %#x: invalid HALO memory-bank geometry\n", address);
		return false;
	}
	say("cs35l41: %#x HALO geometry: XM %u/%u, YM %u/%u\n", address, xm_size, xm_bank, ym_size, ym_bank);
	for (unsigned i = 0; i < 8; i++) {
		if (!amp_update(address, CS35L41_DSP_BASE + 0x80 + 8 * i, 0x1f, 1) ||
		    !amp_update(address, CS35L41_DSP_BASE + 0x280 + 8 * i, 0x1f, 1)) {
			return false;
		}
	}
	/* Clear HALO stream arbitration before its firmware owns it. */
	for (unsigned i = 0; i < 6; i++) {
		for (unsigned j = 0; j < 3; j++) {
			if (!write32(address, CS35L41_DSP_BASE + 0x45000 + 16 * i + 4 * j, 0)) {
				return false;
			}
		}
	}
	for (unsigned i = 0; i < 8; i++) {
		if (!write32(address, CS35L41_DSP_BASE + 0x45200 + 8 * i, 0xfc) ||
		    !write32(address, CS35L41_DSP_BASE + 0x45400 + 8 * i, 0xfc) ||
		    !write32(address, CS35L41_DSP_BASE + 0x45600 + 16 * i, 0xfc) ||
		    !write32(address, CS35L41_DSP_BASE + 0x45604 + 16 * i, 0)) {
			return false;
		}
	}
	if (!write32(address, CS35L41_DSP_BASE + 0x46020, 0xffffff) ||
	    !write32(address, CS35L41_DSP_BASE + 0x46008, 0) ||
	    !write32(address, CS35L41_DSP_BASE + 0x43140, 0x5555) ||
	    !write32(address, CS35L41_DSP_BASE + 0x43140, 0xaaaa) ||
	    !write32(address, CS35L41_DSP_BASE + 0x43000, (1u << (xm_size / xm_bank)) - 1) ||
	    !write32(address, CS35L41_DSP_BASE + 0x43004, (1u << (ym_size / ym_bank)) - 1)) {
		return false;
	}
	static const uint32_t restricted[] = {
		0x43008, 0x4300c, 0x43014, 0x43018, 0x4301c, 0x43020, 0x43024, 0x4302c,
		0x43030, 0x43034, 0x43038, 0x4303c, 0x43044, 0x43048, 0x4304c, 0x43050, 0x43054, 0x4305c,
	};
	for (unsigned i = 0; i < sizeof(restricted) / sizeof(restricted[0]); i++) {
		if (!write32(address, CS35L41_DSP_BASE + restricted[i], 0)) {
			return false;
		}
	}
	/* The speaker's resistance for the protection: no per-unit calibration file is in the image,
	 * so the 16.5 port's fallback. (The OTP trims are not ported yet.) */
	{
		uint32_t xm = amp_cspl_xm[which], resistance = 8392;
		const char *where = "fallback";
		bool unit = amp_calibration(which, &resistance, &where);

		if (!unit) {
			resistance = 8392;
		}
		if (!xm ||
		    !amp_update(address, xm + 7 * 4, 0xffffff, resistance) ||
		    !amp_update(address, xm + 9 * 4, 0xffffff, 1) ||
		    !amp_update(address, xm + 10 * 4, 0xffffff, resistance + 1) ||
		    !write32(address, 0x00004c50, 0x28) || !write32(address, 0x00004c54, 0x21) ||
		    !write32(address, 0x00004c58, 0x3a) || !write32(address, 0x00004c5c, 0x3b)) {
			return false;
		}
		uint32_t cal_r = 0, cal_status = 0, cal_checksum = 0, cal_selected = 0, cal_set = 0;

		(void)read32(address, xm + 7 * 4, &cal_r);
		(void)read32(address, xm + 9 * 4, &cal_status);
		(void)read32(address, xm + 10 * 4, &cal_checksum);
		(void)read32(address, xm + 11 * 4, &cal_selected);
		(void)read32(address, xm + 12 * 4, &cal_set);
		amp_calibrated[which] = unit && cal_selected == resistance && cal_checksum == resistance + 1;
		say("cs35l41: %#x: calibration %s (%s) R=%u; CAL_R %#x CAL_STATUS %#x CAL_CHECKSUM %#x CAL_R_SELECTED %#x CAL_SET_STATUS %#x: %s\n",
		    address, unit ? "per-unit" : "fallback", where, resistance, cal_r, cal_status, cal_checksum,
		    cal_selected, cal_set, amp_calibrated[which] ? "accepted" : "NOT accepted (the volume ceiling stays at -30 dB)");
	}
	if (!write32(address, CS35L41_DSP_BASE + 0x43140, 0) || !write32(address, CS35L41_DSP_BOOT_CTRL, 1)) {
		return false;
	}
	wait_ms(30);
	uint32_t power, amp;

	if (!read32(address, CS35L41_PWR_CTRL1, &power) || !read32(address, CS35L41_PWR_CTRL2, &amp)) {
		return false;
	}
	say("cs35l41: %#x after HALO start: global power %#x, amplifier power %#x\n", address, power, amp);
	if (power & 1u) {
		return false;
	}
	uint32_t heartbeat1 = 0, heartbeat2 = 0, cspl_state = 0, cspl_error = 0;
	uint32_t halo_xm = amp_halo_xm[which], cspl_xm = amp_cspl_xm[which];

	if (!halo_xm || !cspl_xm || !read32(address, halo_xm + 4, &heartbeat1)) {
		return false;
	}
	wait_ms(20);
	if (!read32(address, halo_xm + 4, &heartbeat2) || !read32(address, cspl_xm + 8, &cspl_state) ||
	    !read32(address, cspl_xm + 12, &cspl_error)) {
		return false;
	}
	say("cs35l41: %#x HALO heartbeat %u -> %u; CSPL state %u, error %#x\n", address, heartbeat1, heartbeat2,
	    cspl_state, cspl_error);
	if (amp_halo_fw_version[which] == 0xd00) {
		/* K11A firmware: no mailbox while GLOBAL_EN is 0; it brings the amplifier up itself */
		bool ran = (amp & 0xffff) == 0x3321 && cspl_error == 0;

		say("cs35l41: %#x K11A protection firmware %s (amplifier power %#x, CSPL error %#x); the mailbox is tried at start\n",
		    address, ran ? "running" : "NOT PROVEN", amp, cspl_error);
		return cspl_error == 0;         /* (start() proves the mailbox; a mismatch is said, not fatal) */
	}
	return amp_mailbox(address, 1, 1) && amp_mailbox(address, 2, 0);
}

/* The protected output started: the analog mute kept while power comes up, the DAC from the
 * protection DSP, GLOBAL_EN and the mailbox, then -20 dB and the mute released. */
static bool
amp_output_start(unsigned which)
{
	uint8_t address = hakios_board()->cs35l41.address[which];

	if (!amp_update(address, CS35L41_AMP_OUT_MUTE, 0x10, 0x10) ||
	    !write32(address, CS35L41_AMP_DIG_VOL_CTRL, 0x2004) ||
	    !write32(address, CS35L41_DAC_PCM1_SRC, 0x32) ||         /* the DAC from the protection DSP */
	    !amp_update(address, 0x00006c04, 0x3e0, 18u << 5) ||
	    !amp_update(address, 0x0000201c, 0x100010, 0x100010) ||
	    !write32(address, CS35L41_IRQ1_STATUS1, 0xffffffffu) ||
	    !write32(address, 0x00000040, 0x5555) || !write32(address, 0x00000040, 0xaaaau) ||
	    !write32(address, 0x00002084, 0x002f1aa0) ||
	    !write32(address, 0x00000040, 0xccccu) || !write32(address, 0x00000040, 0x3333u) ||
	    !amp_update(address, CS35L41_PWR_CTRL1, 1, 1)) {
		say("cs35l41: %#x: a register of the output start did not answer\n", address);
		return false;
	}
	wait_ms(2);
	if (!amp_mailbox(address, 2, 0)) {
		return false;
	}
	if (!amp_update(address, CS35L41_AMP_DIG_VOL_CTRL, 0x3fff, cs35l41_volume_code(320)) ||
	    !amp_update(address, CS35L41_AMP_OUT_MUTE, 0x10, 0)) {       /* -40 dB, unmuted */
		return false;
	}
	amp_volume = 320;
	say("cs35l41: %#x: the protected output started (GLOBAL_EN 1, mailbox 2, -40 dB, unmuted)\n", address);
	return true;
}

/* Before the tone: the status words cleared (W1C). The masks are read, not changed: they are what
 * the chip considers an error, and the defaults mask the unnamed status bits. */
static void
amp_irq_prepare(uint8_t address)
{
	uint32_t mask[4] = { 0 };

	for (uint32_t reg = 0x00010010u; reg <= 0x0001001cu; reg += 4) {
		(void)write32(address, reg, 0xffffffffu);
	}
	for (unsigned w = 0; w < 4; w++) {
		(void)read32(address, 0x00010110u + 4 * w, &mask[w]);
	}
	say("cs35l41: %#x: IRQ1 statuses cleared (W1C); masks left as they are: %#x %#x %#x %#x "
	    "(the real errors: STATUS1 & 0x800281c0, STATUS3 bit 31 OTP, CSPL error)\n", address,
	    mask[0], mask[1], mask[2], mask[3]);
}

/* ---- the sound's path: one set-up, guarded ------------------------------------------------------ */

static bool amp_playback_ready;      /* the firmware is loaded */
static bool amp_output_on;          /* GLOBAL_EN is on and the output is unmuted */

/*
 * The firmware once: the Rev B2/board set-up, the HALO firmware and WMDR tuning, the DSP boot. The
 * output is not started here. On a failure the amplifiers are reset and the next playback tries it
 * all again.
 */
static bool
amp_fw_load(void)
{
	const struct hakios_board *board = hakios_board();
	bool ok = true;

	if (amp_playback_ready) {
		say("cs35l41: prepare: the protection firmware is already loaded\n");
		return true;
	}
	for (unsigned i = 0; i < 2 && ok; i++) {
		ok = amp_board_setup(board->cs35l41.address[i]) && amp_preload(i) && amp_dsp_boot(i);
	}
	if (!ok) {
		say("cs35l41: the firmware did not finish; both amplifiers are reset\n");
		reset_release();
		wait_ms(100);
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		amp_fw_loaded[i] = true;
	}
	amp_cal_ok = amp_calibrated[0] && amp_calibrated[1];
	amp_playback_ready = true;
	say("cs35l41: the protection firmware of both amplifiers is loaded (calibration %s); the output starts at playback\n",
	    amp_cal_ok ? "accepted: the -12 dB ceiling" : "not accepted: the -30 dB ceiling");
	return true;
}

bool
hakios_cs35l41_prepare(void)
{
	uint32_t on = 0;

	if (!PE_parse_boot_argn("cs35l41", &on, sizeof(on)) || on == 0 ||
	    !hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41)) {
		return false;
	}
	say("cs35l41: prepare: the protection firmware, once\n");
	return amp_fw_load();
}

/* The digital volume, ramped 6 dB a step: never louder than -12 dB, never quieter than -60 dB.
 * Without an explicit sound_below: -12 dB with an accepted calibration, else -30 dB. */
bool
hakios_cs35l41_volume(uint32_t below)
{
	uint32_t given = 0, target = below;

	if (!amp_playback_ready || !amp_output_on) {
		return false;
	}
	if (!PE_parse_boot_argn("sound_below", &given, sizeof(given))) {
		target = amp_cal_ok ? 96 : 240;
	}
	if (target < 96) {
		target = 96;
	}
	if (target > 480) {
		target = 480;
	}
	if (target != below) {
		say("cs35l41: the volume asked -%u.%03u dB; the safe range gives -%u.%03u dB\n", below / 8,
		    below % 8 * 125, target / 8, target % 8 * 125);
	}
	while (amp_volume != target) {
		uint32_t next = amp_volume;

		if (next > target) {
			next = next - target > 48 ? next - 48 : target;
		} else {
			next = target - next > 48 ? next + 48 : target;
		}
		for (unsigned i = 0; i < 2; i++) {
			if (!amp_update(hakios_board()->cs35l41.address[i], CS35L41_AMP_DIG_VOL_CTRL, 0x3fff,
			    cs35l41_volume_code(next))) {
				say("cs35l41: %#x: the volume did not answer\n", hakios_board()->cs35l41.address[i]);
				return false;
			}
		}
		amp_volume = next;
		wait_ms(10);
		if (!hakios_cs35l41_healthy()) {
			return false;
		}
	}
	say("cs35l41: the digital volume of both: -%u.%03u dB (%#x)\n", target / 8, target % 8 * 125,
	    cs35l41_volume_code(target));
	return true;
}

bool
hakios_cs35l41_healthy(void)
{
	if (!amp_playback_ready) {
		return false;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = hakios_board()->cs35l41.address[i];
		uint32_t status = 0, error = 0;

		if (!read32(address, 0x00010090u, &status) || !amp_cspl_xm[i] ||
		    !read32(address, amp_cspl_xm[i] + 12, &error)) {
			return false;
		}
		if (status & 0x800281c0u) {
			say("cs35l41: %#x: hardware protection: IRQ1_RAW_STATUS1=%#x, faults=%#x\n", address, status,
			    status & 0x800281c0u);
			return false;
		}
		if (error != 0) {
			say("cs35l41: %#x: protection DSP error=%#x, IRQ1_RAW_STATUS1=%#x\n", address, error, status);
			return false;
		}
	}
	return true;
}

bool
hakios_cs35l41_start(void)
{
	const struct hakios_board *board = hakios_board();

	if (!amp_playback_ready) {
		return false;
	}
	if (amp_output_on) {
		say("cs35l41: start: the output is already on\n");
		return true;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (!amp_output_start(i)) {
			say("cs35l41: %#x: the output did not start\n", board->cs35l41.address[i]);
			hakios_cs35l41_quiesce();
			return false;
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		amp_irq_prepare(board->cs35l41.address[i]);
	}
	amp_output_on = true;
	say("cs35l41: both protected outputs run; the volume ramps from -40 dB\n");
	return true;
}

void
hakios_cs35l41_stop(void)
{
	if (!amp_playback_ready || !amp_output_on) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = hakios_board()->cs35l41.address[i];

		(void)write32(address, CS35L41_AMP_DIG_VOL_CTRL, 0x2004);
		(void)amp_update(address, CS35L41_AMP_OUT_MUTE, 0x10, 0x10);
	}
	wait_ms(5);
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = hakios_board()->cs35l41.address[i];

		(void)amp_mailbox(address, 1, 1);
		(void)amp_update(address, CS35L41_PWR_CTRL1, 1, 0);
	}
	amp_output_on = false;
	say("cs35l41: outputs muted, mailbox 1, GLOBAL_EN off; the protection firmware remains loaded\n");
}

void
hakios_cs35l41_suspend(void)
{
	hakios_cs35l41_stop();
}

void
hakios_cs35l41_resume(void)
{
	if (!amp_playback_ready) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = hakios_board()->cs35l41.address[i];
		uint32_t id = 0, status = 0;

		if (!read32(address, CS35L41_DEVID_REG, &id) || id != CS35L41_CHIP_ID ||
		    !read32(address, 0x0001001cu, &status) || !(status & 2)) {
			say("cs35l41: resume: %#x does not answer as before (ID %#x, OTP %#x): the firmware is loaded again at the next playback\n",
			    address, id, status);
			amp_playback_ready = false;
			amp_output_on = false;
			amp_fw_loaded[0] = amp_fw_loaded[1] = false;
			return;
		}
	}
	amp_output_on = false;
	say("cs35l41: resume: both amplifiers answer, OTP ready; the firmware stays loaded and the output starts at the next playback\n");
}

void
hakios_cs35l41_quiesce(void)
{
	if (!amp_playback_ready) {
		return;
	}
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = hakios_board()->cs35l41.address[i];

		(void)amp_update(address, CS35L41_AMP_OUT_MUTE, 0x10, 0x10);
		(void)amp_update(address, CS35L41_PWR_CTRL1, 1, 0);
	}
	amp_output_on = false;
	say("cs35l41: outputs muted and GLOBAL_EN off at once (no mailbox wait)\n");
}

uint32_t
hakios_cs35l41_monitor(bool tell)
{
	if (tell && amp_playback_ready) {
		say("cs35l41: the protection DSP watches the speakers itself: no monitor of ours\n");
	}
	return 0;
}

/* The amplifier started, as mainline alioth has it working: I2S slave, 16-bit RX, 48 kHz, the PLL from
 * SCLK at 1.536 MHz, the DAC from ASP RX1 on the two slots; its boost's limits; GLOBAL_EN and AMP_EN;
 * PUP_DONE waited for (it NACKs until then) and cleared; 0 dB. */
static bool
amp_start(uint8_t address)
{
	uint32_t status = 0;

	if (!amp_update(address, CS35L41_SP_FORMAT, 0xff000711u, 16u << 24 | 2u << 8) ||
	    !amp_update(address, CS35L41_SP_RX_WL, 0x3fu, 16) ||
	    !amp_update(address, CS35L41_GLOBAL_CLK_CTRL, 0x1fu, 3) ||            /* 48 kHz */
	    !write32(address, CS35L41_PLL_CLK_CTRL, 0x370) ||                     /* refclk 0x1b = 1.536 MHz, SCLK, on */
	    !write32(address, CS35L41_DAC_PCM1_SRC, 8) ||                         /* ASP RX1 */
	    !write32(address, CS35L41_SP_FRAME_RX_SLOT, 0x100) ||
	    !write32(address, CS35L41_BSTCVRT_COEFF, 0x2424) ||
	    !write32(address, CS35L41_BSTCVRT_SLOPE_LBST, 0x7500) ||
	    !write32(address, CS35L41_BSTCVRT_PEAK_CUR, 0x40) ||
	    !write32(address, CS35L41_VPBR_CFG, 0x0200530e) ||
	    !write32(address, CS35L41_PWR_CTRL1, 1) ||                            /* GLOBAL_EN */
	    !write32(address, CS35L41_PWR_CTRL2, 0x21)) {                         /* AMP_EN */
		say("cs35l41: %#x: a register of the start did not answer\n", address);
		return false;
	}
	for (unsigned i = 0; i < 100; i++) {
		if (read32(address, CS35L41_IRQ1_STATUS1, &status) && (status & CS35L41_PUP_DONE)) {
			break;
		}
		wait_ms(1);
	}
	say("cs35l41: %#x: IRQ1_STATUS1 %#x: the amplifier %s\n", address, status,
	    (status & CS35L41_PUP_DONE) ? "IS UP (PUP_DONE)" : "did not come up in 100 ms");
	if (status & CS35L41_PUP_DONE) {
		uint32_t pwr1 = 0, pwr2 = 0, mute = 0, vol = 0, fmt = 0, pll = 0, dac = 0, irq = 0;

		(void)write32(address, CS35L41_IRQ1_STATUS1, CS35L41_PUP_DONE);         /* cleared */
		(void)write32(address, CS35L41_AMP_DIG_VOL_CTRL, 0x8000);               /* 0 dB, HPF on (Linux's unmute) */
		(void)read32(address, CS35L41_PWR_CTRL1, &pwr1);
		(void)read32(address, CS35L41_PWR_CTRL2, &pwr2);
		(void)read32(address, CS35L41_AMP_OUT_MUTE, &mute);
		(void)read32(address, CS35L41_AMP_DIG_VOL_CTRL, &vol);
		(void)read32(address, CS35L41_SP_FORMAT, &fmt);
		(void)read32(address, CS35L41_PLL_CLK_CTRL, &pll);
		(void)read32(address, CS35L41_DAC_PCM1_SRC, &dac);
		(void)read32(address, CS35L41_IRQ1_STATUS1, &irq);
		say("cs35l41: %#x after PUP: PWR_CTRL1 %#x, PWR_CTRL2 %#x, OUT_MUTE %#x, VOL %#x, SP_FORMAT %#x, PLL %#x, DAC_SRC %#x, IRQ1 %#x\n",
		    address, pwr1, pwr2, mute, vol, fmt, pll, dac, irq);
		if (mute & 1u) {
			(void)write32(address, CS35L41_AMP_OUT_MUTE, mute & ~1u);
			(void)read32(address, CS35L41_AMP_OUT_MUTE, &mute);
			say("cs35l41: %#x: the output unmuted: OUT_MUTE %#x\n", address, mute);
		}
	}
	return (status & CS35L41_PUP_DONE) != 0;
}

/* After the tone: what the amplifiers latch of it -- the PLL, clock and data errors show in IRQ1's words. */
void
hakios_cs35l41_after_tone(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;

	if (!PE_parse_boot_argn("cs35l41", &on, sizeof(on)) || on == 0 || !hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41)) {
		return;
	}
	bus.sda = board->cs35l41.sda;
	bus.scl = board->cs35l41.scl;
	bus.careful = true;
	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = board->cs35l41.address[i];
		uint32_t s1 = 0, s2 = 0, s3 = 0, s4 = 0, mute = 0, vol = 0;
		uint32_t pwr1 = 0, pwr2 = 0, gain = 0, dac = 0, pcm1 = 0, pcm2 = 0, asp = 0;

		if (!read32(address, CS35L41_IRQ1_STATUS1, &s1)) {
			say("cs35l41: after the tone, %#x does not answer\n", address);
			continue;
		}
		(void)read32(address, 0x00010014u, &s2);
		(void)read32(address, 0x00010018u, &s3);
		(void)read32(address, 0x0001001cu, &s4);
		(void)read32(address, CS35L41_AMP_OUT_MUTE, &mute);
		(void)read32(address, CS35L41_AMP_DIG_VOL_CTRL, &vol);
		(void)read32(address, CS35L41_PWR_CTRL1, &pwr1);
		(void)read32(address, CS35L41_PWR_CTRL2, &pwr2);
		(void)read32(address, CS35L41_AMP_GAIN_CTRL, &gain);
		(void)read32(address, CS35L41_DAC_PCM1_SRC, &dac);
		(void)read32(address, 0x00004c40u, &pcm1);
		(void)read32(address, 0x00004c44u, &pcm2);
		(void)read32(address, 0x00004800u, &asp);
		say("cs35l41: after the tone, %#x: IRQ1 %#x %#x %#x %#x, OUT_MUTE %#x, VOL %#x, PWR_CTRL1 %#x, PWR_CTRL2 %#x, AMP_GAIN %#x, DAC_SRC %#x, PCM1 %#x, PCM2 %#x, ASP_CTRL %#x\n",
		    address, s1, s2, s3, s4, mute, vol, pwr1, pwr2, gain, dac, pcm1, pcm2, asp);
		/* the frame sync monitor and the ASP configuration read back: did it see frames, and is it what we set? */
		{
			uint32_t fs_mon = 0, rx_wl = 0, rx_slot = 0, sp_format = 0;

			(void)read32(address, 0x00002d10u, &fs_mon);
			(void)read32(address, CS35L41_SP_RX_WL, &rx_wl);
			(void)read32(address, CS35L41_SP_FRAME_RX_SLOT, &rx_slot);
			(void)read32(address, CS35L41_SP_FORMAT, &sp_format);
			say("cs35l41: after the tone, %#x: FS_MON0 %#x, SP_RX_WL %#x, SP_FRAME_RX_SLOT %#x, SP_FORMAT %#x\n",
			    address, fs_mon, rx_wl, rx_slot, sp_format);
		}
		if (amp_fw_loaded[i] && amp_halo_xm[i] != 0 && amp_cspl_xm[i] != 0) {
			uint32_t heartbeat = 0, cspl_state = 0, cspl_error = 0;

			(void)read32(address, amp_halo_xm[i] + 4, &heartbeat);
			(void)read32(address, amp_cspl_xm[i] + 8, &cspl_state);
			(void)read32(address, amp_cspl_xm[i] + 12, &cspl_error);
			say("cs35l41: after the tone, %#x: HALO heartbeat %u, CSPL state %u, protection error %#x\n",
			    address, heartbeat, cspl_state, cspl_error);
		}
		/* the raw words and the masks: a status bit whose mask bit is 0 is no error of the driver's */
		{
			uint32_t raw[4] = { 0 }, mask[4] = { 0 };

			for (unsigned w = 0; w < 4; w++) {
				(void)read32(address, 0x00010090u + 4 * w, &raw[w]);
				(void)read32(address, 0x00010110u + 4 * w, &mask[w]);
			}
			say("cs35l41: after the tone, %#x: IRQ1 raw %#x %#x %#x %#x, mask %#x %#x %#x %#x (unmasked: %#x %#x %#x %#x)\n",
			    address, raw[0], raw[1], raw[2], raw[3], mask[0], mask[1], mask[2], mask[3], raw[0] & ~mask[0],
			    raw[1] & ~mask[1], raw[2] & ~mask[2], raw[3] & ~mask[3]);
			/* what is expected after a started firmware, and the real error bits */
			say("cs35l41: after the tone, %#x: named IRQ1 bits: PUP_DONE %u, OTP_BOOT_DONE %u, PLL_LOCK %u "
			    "(expected 1 1 1); faults STATUS1 & 0x800281c0 = %#x (0 = none: AMP_SHORT %u, TEMP_ERR %u, "
			    "TEMP_WARN %u, BST_SHORT %u, BST_DCM_UVP %u, BST_OVP %u); OTP_BOOT_ERR %u; the other bits are "
			    "status, masked by default\n", address, raw[0] >> 24 & 1u, raw[3] >> 1 & 1u, raw[2] >> 1 & 1u,
			    raw[0] & 0x800281c0u, raw[0] >> 31 & 1u, raw[0] >> 17 & 1u, raw[0] >> 15 & 1u,
			    raw[0] >> 8 & 1u, raw[0] >> 7 & 1u, raw[0] >> 6 & 1u, raw[2] >> 31 & 1u);
		}
	}
}

#define CS35L41_OTP_STATUS     0x0001001cu     /* bit 1: the OTP boot is done (the 16.5 driver waits on it) */

/* each amplifier's chip ID and revision, said; `when` goes before it ("after the boost enable, ").
 * True if at least one amplifier answered. */
static bool
probe_amps(const char *when)
{
	const struct hakios_board *board = hakios_board();
	bool any = false;

	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = board->cs35l41.address[i];
		uint32_t id = 0, revision = 0, status = 0;
		unsigned waited;
		bool answered = false;

		/* A chip just out of reset NACKs while its OTP boots (about 100 ms): ask again for 300 ms */
		for (waited = 0; waited < 300 && !answered; waited += 10) {
			quiet = true;
			answered = read32(address, CS35L41_DEVID_REG, &id);
			quiet = false;
			if (!answered) {
				wait_ms(10);
			}
		}
		if (!answered) {
			say("cs35l41: %sthe amplifier %#x did not answer in 300 ms: it may be unpowered, or held in reset\n", when,
			    address);
			continue;
		}
		any = true;
		say("cs35l41: %sthe amplifier %#x answered after %u ms\n", when, address, waited);
		/* the OTP boot done, before the first real register: what Linux and the 16.5 driver wait on */
		for (waited = 0; waited < 100; waited++) {
			if (read32(address, CS35L41_OTP_STATUS, &status) && (status & 2)) {
				break;
			}
			wait_ms(1);
		}
		say("cs35l41: %sthe amplifier %#x: OTP/core ready %s (0x1001c %#x after %u ms)\n", when, address,
		    (status & 2) ? "yes" : "NOT SAID", status, waited);
		if (!read32(address, CS35L41_REVID_REG, &revision)) {
			say("cs35l41: %sthe amplifier %#x answered with ID %#x, but not its revision\n", when, address, id);
			continue;
		}
		say("cs35l41: %sthe amplifier %#x: chip ID %#x%s, revision %#x%s\n", when, address, id,
		    id == CS35L41_CHIP_ID ? " (CS35L41)" : " (NOT the CS35L41's)", revision,
		    revision == CS35L41_REVISION_B2 ? " (B2)" : "");
	}
	return any;
}

/* The board's pull-ups: a line let go with no pull of ours reads high only if something outside pulls it up. */
static void
bus_lines(void)
{
	unsigned pins[2] = { bus.sda, bus.scl };

	for (unsigned i = 0; i < 2; i++) {
		uint32_t cfg = rd(GPIO_CFG(pins[i])), io = rd(GPIO_IO(pins[i]));

		wr(GPIO_CFG(pins[i]), 0);               /* a plain input, no pull */
		(void) rd(GPIO_CFG(pins[i]));
		spin_us(10);
		say("cs35l41: gpio%u as found: config %#x level %#x; with no pull of ours: level %#x\n", pins[i], cfg, io,
		    rd(GPIO_IO(pins[i])));
		wr(GPIO_CFG(pins[i]), cfg);
		wr(GPIO_IO(pins[i]), io & 2);
	}
}

/* The tree's spkr_*_sd_n lines (board: cs35l41 { } enables): Android's active state is an output, high, 16 mA, no
 * pull; the boot chain leaves them pulled down. Driven high here and left so (the amplifiers play from here on). */
static void
speaker_enables_on(void)
{
	const struct hakios_board *board = hakios_board();

	for (unsigned i = 0; i < board->cs35l41.enable_count; i++) {
		uint8_t pin = board->cs35l41.enables[i];

		say("cs35l41: speaker enable gpio%u as found: config %#x, level %#x; driven high\n", pin, rd(GPIO_CFG(pin)),
		    rd(GPIO_IO(pin)));
		gpio_output(pin, true, PULL_NONE, 16);
		wait_ms(1);
		say("cs35l41: speaker enable gpio%u now: config %#x, level %#x\n", pin, rd(GPIO_CFG(pin)), rd(GPIO_IO(pin)));
	}
}

/* Every SPMI channel that looks like a PMIC regulator, read only: its type and subtype, its set point, its
 * mode, whether it is enabled and whether it says ready. The amplifiers' VA (PM8150 SMPS4, 1.8 V) is among
 * them (mainline alioth: VA-supply = vreg_s4a_1p8, VP-supply = vph_pwr), so whether it is on is no guess. */
static void
regulators_look(void)
{
	struct hakios_spmi arb;

	if (!hakios_spmi_map(&arb)) {
		say("cs35l41: no SPMI arbiter to look at (spmi { })\n");
		return;
	}
	for (uint32_t n = 0; n < arb.channels; n++) {
		uint32_t map = hakios_spmi_channel_map(&arb, n);
		vm_offset_t obs;
		uint8_t head[2] = { 0, 0 }, status = 0, set[7] = { 0 };
		const char *problem;

		if (map == 0) {
			continue;
		}
		obs = hakios_spmi_observer(&arb, n);
		hakios_spmi_lock();
		problem = hakios_spmi_read(obs, PMIC_VREG_TYPE, head, 2);
		if (problem == NULL && (head[0] == PMIC_TYPE_BUCK || head[0] == PMIC_TYPE_LDO || head[0] == PMIC_TYPE_FTS ||
		    head[0] == PMIC_TYPE_ULT_LDO || head[0] == PMIC_TYPE_ULT_BUCK)) {
			(void)hakios_spmi_read(obs, PMIC_VREG_STATUS1, &status, 1);
			(void)hakios_spmi_read(obs, PMIC_VREG_VSET_LB, set, sizeof(set));
		} else {
			head[0] = 0;
		}
		hakios_spmi_unlock();
		if (head[0] != 0) {
			say("cs35l41: SPMI %#x: regulator %#x/%#x: %u mV, mode %#x, %s, %s\n", SPMI_ID_OF(map), head[0], head[1],
			    (uint32_t)set[0] | (uint32_t)set[1] << 8, set[5], (set[6] & PMIC_VREG_ON) ? "ENABLED" : "off",
			    (status & PMIC_VREG_READY) ? "ready" : "not ready");
		}
	}
}

/* The interrupt lines as the tree wires them: an input with a pull-up. A line still low then is held down
 * by something (the amplifier saying it has something to say, or not letting go). */
static void
interrupts_look(void)
{
	const struct hakios_board *board = hakios_board();

	for (unsigned i = 0; i < 2; i++) {
		uint8_t pin = board->cs35l41.interrupt[i];
		uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

		wr(GPIO_CFG(pin), CFG_PULL_UP);          /* an input, with a pull-up */
		(void) rd(GPIO_CFG(pin));
		spin_us(10);
		say("cs35l41: interrupt gpio%u as found: config %#x level %#x; as an input with a pull-up: level %#x\n", pin, cfg, io,
		    rd(GPIO_IO(pin)));
		wr(GPIO_CFG(pin), cfg);
		wr(GPIO_IO(pin), io & 2);
	}
}

/* Which strap addresses answer at all (the tree has 0x40 and 0x41), and the interrupt pins. */
static void
addresses_and_interrupts(void)
{
	for (uint8_t address = 0x40; address <= 0x43; address++) {
		uint32_t id = 0;

		if (read32(address, CS35L41_DEVID_REG, &id)) {
			say("cs35l41: address %#x answers: chip ID %#x\n", address, id);
		}
	}
}

/* The amplifiers' supplies: VA is the PM8150's SMPS4 (1.8 V: "smpa4" in RPMh's command database), VP the
 * battery's VPH_PWR (always on). Android's audio overlay switches S4A; the boot chain may have left it on,
 * and asking for the same changes nothing -- a rail that was off is on then. */
static void
s4a_on(void)
{
	static const struct cmd_db_header *db;
	static vm_offset_t rsc;                /* the sequencer, mapped (it is registers: a physical address faults) */
	uint16_t levels[16];
	unsigned count = 0;
	uint32_t base, addresses[3], values[3];
	const char *problem;

	if (hakios_board()->rpmh.cmd_db == 0 || hakios_board()->rpmh.cmd_db_size == 0 ||
	    hakios_board()->rpmh.rsc == 0) {
		say("cs35l41: the SoC file has no RPMh command database or sequencer: SMPS4 is not asked for\n");
		return;
	}
	if (db == NULL) {
		db = (const struct cmd_db_header *)ml_io_map_wcomb(hakios_board()->rpmh.cmd_db, hakios_board()->rpmh.cmd_db_size);
	}
	if (rsc == 0) {
		rsc = ml_io_map(hakios_board()->rpmh.rsc, 0x10000);
	}
	if (rsc == 0) {
		say("cs35l41: the RPMh sequencer at %#x cannot be mapped\n", hakios_board()->rpmh.rsc);
		return;
	}
	base = hakios_cmd_db_levels(db, hakios_board()->rpmh.cmd_db_size, "smpa4", levels, 16, &count);
	if (base == 0) {
		say("cs35l41: RPMh has no \"smpa4\" (the amplifiers' 1.8 V)\n");
		return;
	}
	addresses[0] = base + 0x0; values[0] = 1800;      /* VRM_VOLTAGE */
	addresses[1] = base + 0x4; values[1] = 1;         /* VRM_ENABLE */
	addresses[2] = base + 0x8; values[2] = 6;         /* VRM_MODE: PMIC5_SMPS_MODE_AUTO */
	problem = hakios_rpmh_send_shared(rsc, hakios_board()->rpmh.tcs_offset, addresses, values, 3, false);
	say("cs35l41: PM8150 SMPS4 (smpa4 at %#x) asked for 1800 mV, on, auto: %s\n", base, problem ? problem : "RPMh said done");
}

void
hakios_cs35l41_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;

	if (!PE_parse_boot_argn("cs35l41", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41)) {
		say("cs35l41: disabled: this board's board.dts lists no \"speaker-cs35l41\"\n");
		return;
	}
	if (board->pins.tlmm == 0) {
		say("cs35l41: disabled: the SoC file does not say where the pins are (pins { })\n");
		return;
	}
	tlmm = ml_io_map(board->pins.tlmm, TLMM_SIZE);
	bus.sda = board->cs35l41.sda;
	bus.scl = board->cs35l41.scl;
	bus.careful = true;
	say("cs35l41: probe: I2C on gpio%u/%u, shared reset gpio%u; amplifiers %#x and %#x\n", bus.sda, bus.scl,
	    board->cs35l41.reset, board->cs35l41.address[0], board->cs35l41.address[1]);
	reset_release();
	probe_amps("");
	for (unsigned i = 0; i < board->cs35l41.enable_count; i++) {
		uint8_t pin = board->cs35l41.enables[i];

		say("cs35l41: speaker enable gpio%u as the boot chain left it: config %#x, level %#x\n", pin, rd(GPIO_CFG(pin)),
		    rd(GPIO_IO(pin)));
	}
	{
		/* read only: which SPMI channels are SID 2's, and their GPIO register block's first words */
		struct hakios_spmi arb;
		unsigned seen = 0;
		int boost = -1;

		if (!hakios_spmi_map(&arb)) {
			say("cs35l41: no SPMI arbiter to look at (spmi { })\n");
		} else {
			say("cs35l41: SPMI %u channels, version %#x: looking at slave 2\n", arb.channels, arb.version);
			for (uint32_t n = 0; n < arb.channels; n++) {
				uint32_t map = hakios_spmi_channel_map(&arb, n);
				uint8_t v40 = 0, v44 = 0, v46 = 0;
				const char *p40, *p44, *p46;

				if (map == 0) {
					continue;
				}
				if (SPMI_ID_OF(map) == 0x2c5) {
					boost = (int)n;
				}
				hakios_spmi_lock();
				p40 = hakios_spmi_read(hakios_spmi_observer(&arb, n), 0x40, &v40, 1);
				p44 = hakios_spmi_read(hakios_spmi_observer(&arb, n), 0x44, &v44, 1);
				p46 = hakios_spmi_read(hakios_spmi_observer(&arb, n), 0x46, &v46, 1);
				hakios_spmi_unlock();
				if (v40 != 0 || v44 != 0 || v46 != 0) {
					say("cs35l41: SPMI channel %u id %#x owner %u: 0x40 %#x%s, 0x44 %#x%s, 0x46 %#x%s\n", n, SPMI_ID_OF(map),
					    hakios_spmi_channel_owner(&arb, n), v40, p40 ? p40 : "", v44, p44 ? p44 : "", v46, p46 ? p46 : "");
					seen++;
				}
			}
			say("cs35l41: %u channels with a non-zero GPIO block, of all the SPMI channels\n", seen);
			if (boost >= 0) {
				/* PM8150B GPIO5, vdd_boost_vreg: output, high (the SPMI GPIO block of camera.c). It is
				 * the haptics' boost: the amplifiers' supplies are PM8150 S4A and VPH_PWR. */
				vm_offset_t obs = hakios_spmi_observer(&arb, (uint32_t)boost), write = hakios_spmi_map_write(&arb, (uint32_t)boost);
				uint8_t b40 = 0, b44 = 0, b46 = 0, a40 = 0, a44 = 0, a46 = 0;
				const char *w40 = "no write channel", *w44 = "no write channel";

				if (write != 0) {
					hakios_spmi_lock();
					(void)hakios_spmi_read(obs, 0x40, &b40, 1);
					(void)hakios_spmi_read(obs, 0x44, &b44, 1);
					(void)hakios_spmi_read(obs, 0x46, &b46, 1);
					w40 = hakios_spmi_write(write, 0x40, 0x1);
					w44 = hakios_spmi_write(write, 0x44, 0x80);
					(void)hakios_spmi_read(obs, 0x40, &a40, 1);
					(void)hakios_spmi_read(obs, 0x44, &a44, 1);
					(void)hakios_spmi_read(obs, 0x46, &a46, 1);
					hakios_spmi_unlock();
				}
				say("cs35l41: PM8150B GPIO5 (channel %d): before 0x40 %#x 0x44 %#x 0x46 %#x; writes %s/%s; after 0x40 %#x 0x44 %#x 0x46 %#x\n",
				    boost, b40, b44, b46, w40 ? w40 : "ok", w44 ? w44 : "ok", a40, a44, a46);
			}
		}
	}
	/* the amplifiers again, now that their boost enable is high */
	wait_ms(10);
	probe_amps("after the boost enable, ");
	reset_restore();
}

/* PM8150B GPIO5, vdd_boost_vreg in the tree (SPMI slave 2, peripheral 0x2c5): output, high. It is the
 * haptics' boost, not the amplifiers': theirs are PM8150 S4A (1.8 V, VA) and VPH_PWR (VP), always-on rails
 * the boot chain leaves on. Set as Android's always-on regulator leaves it. */
static void
boost_on(void)
{
	struct hakios_spmi arb;
	int boost = -1;

	if (!hakios_spmi_map(&arb)) {
		say("cs35l41: no SPMI arbiter (spmi { }): the boost enable is not looked at\n");
		return;
	}
	for (uint32_t n = 0; n < arb.channels; n++) {
		uint32_t map = hakios_spmi_channel_map(&arb, n);

		if (map != 0 && SPMI_ID_OF(map) == 0x2c5) {
			boost = (int)n;
			break;
		}
	}
	if (boost < 0) {
		say("cs35l41: no SPMI channel for PM8150B GPIO5: the boost enable is not looked at\n");
		return;
	}
	{
		vm_offset_t obs = hakios_spmi_observer(&arb, (uint32_t)boost), write = hakios_spmi_map_write(&arb, (uint32_t)boost);
		uint8_t b40 = 0, b44 = 0, a40 = 0, a44 = 0;
		const char *w40 = "no write channel", *w44 = "no write channel";

		hakios_spmi_lock();
		(void)hakios_spmi_read(obs, 0x40, &b40, 1);
		(void)hakios_spmi_read(obs, 0x44, &b44, 1);
		if (write != 0) {
			w40 = hakios_spmi_write(write, 0x40, 0x1);
			w44 = hakios_spmi_write(write, 0x44, 0x80);
		}
		(void)hakios_spmi_read(obs, 0x40, &a40, 1);
		(void)hakios_spmi_read(obs, 0x44, &a44, 1);
		hakios_spmi_unlock();
		say("cs35l41: PM8150B GPIO5 (channel %d, the haptics' boost, not the amplifiers' supply): was 0x40 %#x 0x44 %#x; writes %s/%s; now 0x40 %#x 0x44 %#x\n",
		    boost, b40, b44, w40 ? w40 : "ok", w44 ? w44 : "ok", a40, a44);
	}
}

/* ---- the serial engine (GENI I2C) ------------------------------------------------------------- */

/*
 * The engine's clock and its group's, voted for in GCC (soc: clocks { gcc }; the offsets and vote bits are
 * the board's: cs35l41 { } clocks, vote-register, votes, from tools/qupclocks.py gcc-sm8250.c 0 3).
 */
#define GCC_SIZE                0x100000UL
#define CLOCK_OFF               (1u << 31)

static vm_offset_t gcc;
static struct hakios_cc gcc_cc = { .name = "gcc" };
static struct hakios_cc_journal gcc_journal;
static struct hakios_geni_i2c geni;

/* The engine's clock root: clk-rcg2's ROOT_EN (bit 1 of CMD_RCGR), ROOT_OFF (bit 31) cleared. A root the boot
 * chain left off gives the branch nothing to pass, however its CBCR reads (probe12: it was off). */
static void
rcg_root_on(void)
{
	uint32_t cmd = rd(gcc + hakios_board()->cs35l41.se_clock + 0x04);

	say("cs35l41: the serial engine's RCG command was %#x (root %s)\n", cmd,
	    (cmd & 0x80000000u) ? "off" : (cmd & 2u) ? "on" : "neither said");
	if ((cmd & 0x80000000u) || !(cmd & 2u)) {
		wr(gcc + hakios_board()->cs35l41.se_clock + 0x04, (cmd & ~0x80000000u) | 2u);
		say("cs35l41: the RCG root enabled: command now %#x\n", rd(gcc + hakios_board()->cs35l41.se_clock + 0x04));
	}
}

static bool
se_clocks_on(void)
{
	const struct hakios_board *board = hakios_board();
	const struct hakios_cc_rcg xo = { .source = 0, .halves = 2 };   /* the crystal, undivided */
	uint32_t group = 0, engine;

	if (board->clocks.gcc == 0 || board->cs35l41.serial_engine == 0 || board->cs35l41.se_clock == 0) {
		say("cs35l41: the board names no serial engine or clocks: the I2C engine is not used\n");
		return false;
	}
	for (unsigned i = 0; i < 4; i++) {
		group |= 1u << board->cs35l41.vote[i];
	}
	engine = 1u << board->cs35l41.vote[4];
	if (gcc == 0) {
		gcc = ml_io_map(board->clocks.gcc, GCC_SIZE);
	}
	if (gcc == 0) {
		say("cs35l41: the clock controller at %#x cannot be mapped\n", board->clocks.gcc);
		return false;
	}
	gcc_cc.base = gcc;
	say("cs35l41: before the votes: %#x reads %#x; SE3 RCG %#x/%#x, SE4's %#x/%#x\n", board->cs35l41.vote_register,
	    rd(gcc + board->cs35l41.vote_register), rd(gcc + board->cs35l41.se_clock), rd(gcc + board->cs35l41.se_clock + 0x04),
	    board->touch.se_clock != 0 ? rd(gcc + board->touch.se_clock) : 0,
	    board->touch.se_clock != 0 ? rd(gcc + board->touch.se_clock + 0x04) : 0);
	(void)hakios_cc_votes_on(&gcc_journal, &gcc_cc, board->cs35l41.vote_register, group, "qup wrapper");
	/* the engine's rate from us, not its preset table, and the crystal undivided: 19.2 MHz */
	wr(gcc + board->cs35l41.se_clock + 0x18, rd(gcc + board->cs35l41.se_clock + 0x18) & ~1u);
	rcg_root_on();
	if (!hakios_cc_rcg_set(&gcc_journal, &gcc_cc, board->cs35l41.se_clock + 0x04, &xo, 8, "se")) {
		say("cs35l41: the serial engine's rate generator does not take its configuration\n");
		return false;
	}
	{
		struct hakios_cc_rcg now = { 0 };
		uint32_t khz = hakios_cc_rcg_get(&gcc_cc, board->cs35l41.se_clock + 0x04, 8, 19200, &now);

		say("cs35l41: the serial engine's RCG reads back: source %u, %u halves, m %u n %u: %u kHz (19.2 MHz wanted)\n",
		    now.source, now.halves, now.m, now.n, khz);
	}
	(void)hakios_cc_votes_on(&gcc_journal, &gcc_cc, board->cs35l41.vote_register, engine, "se");
	/* the root again, now that the branch is voted for: clk-rcg2.c waits for ROOT_OFF to clear, and it may
	 * only do that for a clock that has a consumer */
	for (unsigned i = 0; i < 5; i++) {
		uint32_t cmd = rd(gcc + board->cs35l41.se_clock + 0x04);

		if (!(cmd & 0x80000000u)) {
			break;
		}
		wr(gcc + board->cs35l41.se_clock + 0x04, (cmd & ~0x80000000u) | 2u);
		spin_us(100);
	}
	say("cs35l41: after the votes: %#x reads %#x (SE3's bit %u: %u); SE3 RCG %#x/%#x, SE4's %#x/%#x\n",
	    board->cs35l41.vote_register, rd(gcc + board->cs35l41.vote_register), board->cs35l41.vote[4],
	    (rd(gcc + board->cs35l41.vote_register) >> board->cs35l41.vote[4]) & 1u,
	    rd(gcc + board->cs35l41.se_clock), rd(gcc + board->cs35l41.se_clock + 0x04),
	    board->touch.se_clock != 0 ? rd(gcc + board->touch.se_clock) : 0,
	    board->touch.se_clock != 0 ? rd(gcc + board->touch.se_clock + 0x04) : 0);
	/* the SE3 vote by itself, written and read back: the register is shared, and a write that does not
	 * stick would leave the branch running only by what somebody else asked for */
	wr(gcc + board->cs35l41.vote_register, rd(gcc + board->cs35l41.vote_register) | 1u << board->cs35l41.vote[4]);
	say("cs35l41: the SE3 vote written again: %#x reads %#x; its CBCR %#x, RCG command %#x\n",
	    board->cs35l41.vote_register, rd(gcc + board->cs35l41.vote_register), rd(gcc + board->cs35l41.se_clock),
	    rd(gcc + board->cs35l41.se_clock + 0x04));
	for (unsigned i = 0; i < 1000; i++) {
		if (hakios_cc_cbcr_ready(rd(gcc + board->cs35l41.m_ahb_clock)) &&
		    hakios_cc_cbcr_ready(rd(gcc + board->cs35l41.s_ahb_clock)) &&
		    !(rd(gcc + board->cs35l41.se_clock) & CLOCK_OFF)) {
			/* the wrapper's two core clocks (gcc-sm8250.c: halt 0x23008 and 0x23000, the same votes) */
			say("cs35l41: the serial engine's clocks are on: m_ahb %#x s_ahb %#x se %#x; qup core 2x %#x, core %#x\n",
			    rd(gcc + board->cs35l41.m_ahb_clock), rd(gcc + board->cs35l41.s_ahb_clock),
			    rd(gcc + board->cs35l41.se_clock), rd(gcc + 0x23008), rd(gcc + 0x23000));
			return true;
		}
		spin_us(10);
	}
	say("cs35l41: the serial engine's clocks stay off: %#x %#x %#x\n", rd(gcc + board->cs35l41.m_ahb_clock),
	    rd(gcc + board->cs35l41.s_ahb_clock), rd(gcc + board->cs35l41.se_clock));
	return false;
}

/* the engine's registers mapped; false, and said, if they cannot be */
static bool
geni_map(void)
{
	const struct hakios_board *board = hakios_board();

	geni.se.name = "the amplifiers' I2C engine";
	if (geni.se.base == 0) {
		geni.se.base = ml_io_map(board->cs35l41.serial_engine, GENI_SE_SIZE);
	}
	if (geni.se.base == 0) {
		say("cs35l41: the serial engine at %#x cannot be mapped\n", board->cs35l41.serial_engine);
		return false;
	}
	return true;
}

/* the engine set up for I2C at 100 kHz; false, and said, if it is not */
static bool
geni_setup(void)
{
	const char *wrong;

	geni.source_hz = 19200000;      /* the rate se_clocks_on() set */
	geni.clock_select = 0;
	wrong = hakios_geni_i2c_setup(&geni, 100000);
	if (wrong != NULL) {
		say("cs35l41: the I2C engine is not set up: %s\n", wrong);
		return false;
	}
	return true;
}

/*
 * Trying to unstick the sequencer with writes that are safe in themselves, saying the status after each: the
 * command's own control (disable, cancel, abort, nothing), the command word zeroed, every interrupt cleared,
 * and the two configuration registers forced to their other values and back. If one of them clears the
 * active command, its line in the log says which.
 */
static void
geni_unstick(void)
{
	static const struct { const char *what; uint16_t reg; uint32_t value; } steps[] = {
		{ "M_CMD_CTRL disable", GENI_SE_M_CMD_CTRL, 1u << 0 },
		{ "M_CMD_CTRL cancel", GENI_SE_M_CMD_CTRL, 1u << 2 },
		{ "M_CMD_CTRL abort", GENI_SE_M_CMD_CTRL, 1u << 1 },
		{ "M_CMD_CTRL nothing", GENI_SE_M_CMD_CTRL, 0 },
		{ "M_CMD0 zeroed", GENI_SE_M_CMD0, 0 },
		{ "M_IRQ_CLEAR all", GENI_SE_M_IRQ_CLEAR, 0xffffffffu },
		{ "FORCE_DEFAULT 0", GENI_SE_FORCE_DEFAULT, 0 },
		{ "FORCE_DEFAULT 1", GENI_SE_FORCE_DEFAULT, 1 },
		{ "OUTPUT_CTRL 0", GENI_SE_OUTPUT_CTRL, 0 },
		{ "OUTPUT_CTRL 0x7f", GENI_SE_OUTPUT_CTRL, 0x7f },
		{ "CGC_CTRL 0", GENI_SE_CGC_CTRL, 0 },
		{ "CGC_CTRL 0x7f", GENI_SE_CGC_CTRL, 0x7f },
	};

	/* the recovery Linux's driver does on a timeout, first: cancel, then abort, then the status cleared */
	hakios_geni_se_wr(&geni.se, GENI_SE_M_CMD_CTRL, 1u << 2);
	spin_us(50);
	say("cs35l41: after the cancel       : status %#x, M_CMD0 %#x, M_IRQ %#x\n", hakios_geni_se_rd(&geni.se, GENI_SE_STATUS),
	    hakios_geni_se_rd(&geni.se, GENI_SE_M_CMD0), hakios_geni_se_rd(&geni.se, GENI_SE_M_IRQ_STATUS));
	hakios_geni_se_wr(&geni.se, GENI_SE_M_CMD_CTRL, 1u << 1);
	spin_us(50);
	say("cs35l41: after the abort        : status %#x, M_CMD0 %#x, M_IRQ %#x\n", hakios_geni_se_rd(&geni.se, GENI_SE_STATUS),
	    hakios_geni_se_rd(&geni.se, GENI_SE_M_CMD0), hakios_geni_se_rd(&geni.se, GENI_SE_M_IRQ_STATUS));
	hakios_geni_se_wr(&geni.se, GENI_SE_M_IRQ_CLEAR, 0xffffffffu);
	hakios_geni_se_wr(&geni.se, GENI_SE_M_CMD_CTRL, 0);
	for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
		hakios_geni_se_wr(&geni.se, steps[i].reg, steps[i].value);
		spin_us(20);
		say("cs35l41: after %-20s: status %#x, M_CMD0 %#x, M_IRQ %#x\n", steps[i].what,
		    hakios_geni_se_rd(&geni.se, GENI_SE_STATUS), hakios_geni_se_rd(&geni.se, GENI_SE_M_CMD0),
		    hakios_geni_se_rd(&geni.se, GENI_SE_M_IRQ_STATUS));
	}
}

/* Every register of an engine worth seeing, by name: the same list for SE3 (ours) and SE4 (the touch
 * controller's, a working engine) makes the difference plain. The FIFOs' data registers are not read. */
static void
engine_registers(const char *who, vm_offset_t base)
{
	static const struct { uint16_t offset; const char *name; } regs[] = {
		{ 0x020, "force default" }, { 0x024, "output ctrl" }, { 0x028, "cgc ctrl" },
		{ 0x040, "status" }, { 0x048, "M clk cfg" }, { 0x04c, "S clk cfg" },
		{ 0x064, "IF disable" }, { 0x068, "fw revision" }, { 0x07c, "clk sel" }, { 0x084, "cfg seq start" },
		{ 0x254, "byte gran" }, { 0x258, "DMA mode en" }, { 0x260, "TX pack0" }, { 0x264, "TX pack1" },
		{ 0x26c, "I2C TX len" }, { 0x270, "I2C RX len" }, { 0x278, "I2C SCL counters" },
		{ 0x284, "RX pack0" }, { 0x288, "RX pack1" },
		{ 0x600, "M cmd0" }, { 0x604, "M cmd ctrl" }, { 0x610, "M IRQ status" }, { 0x614, "M IRQ en" },
		{ 0x630, "S cmd0" }, { 0x634, "S cmd ctrl" }, { 0x640, "S IRQ status" }, { 0x644, "S IRQ en" },
		{ 0x800, "TX FIFO status" }, { 0x804, "RX FIFO status" }, { 0x80c, "TX watermark" },
		{ 0x810, "RX watermark" }, { 0x814, "RX RFR watermark" },
		{ 0x908, "IOS" }, { 0x910, "M GP length" }, { 0x914, "S GP length" },
		{ 0xe1c, "IRQ en" }, { 0xe24, "HW param 0" }, { 0xe28, "HW param 1" },
		/* the top-level block (the research names these; Linux's geni-se.h does not): the clock select, the
		 * DMA interface, the FIFO interface */
		{ 0x2000, "clk ctrl" }, { 0x2004, "DMA IF en" }, { 0x2008, "FIFO IF disable" },
		{ 0x200c, "top 200c" }, { 0x2010, "top 2010" }, { 0x2014, "top 2014" },
	};

	for (unsigned i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		say("cs35l41: %s +%#04x %-18s %#x\n", who, regs[i].offset, regs[i].name, rd(base + regs[i].offset));
	}
}

/* the engine's firmware: its revision said, and whether it speaks I2C (protocol 3) */
static bool
fw_ok(void)
{
	uint32_t revision = hakios_geni_se_rd(&geni.se, GENI_SE_FW_REVISION_RO);

	say("cs35l41: the engine's firmware revision %#x: protocol %u%s\n", revision, revision >> 8 & 0xff,
	    (revision >> 8 & 0xff) == GENI_SE_I2C ? " (I2C)" : " (not I2C)");
	return (revision >> 8 & 0xff) == GENI_SE_I2C;
}

/* the engine's own view, said: its status, the lines it sees (GENI_IOS: [0] and [1] the I2C inputs), its
 * interrupts, the command and the FIFOs */
static void
geni_dump(const char *when)
{
	const struct hakios_geni_se *se = &geni.se;

	say("cs35l41: the I2C engine %s: status %#x, IOS %#x, M_IRQ status %#x en %#x, M_CMD0 %#x, M_CMD_CTRL %#x, TX %#x RX %#x\n", when,
	    hakios_geni_se_rd(se, GENI_SE_STATUS), hakios_geni_se_rd(se, GENI_SE_IOS),
	    hakios_geni_se_rd(se, GENI_SE_M_IRQ_STATUS), hakios_geni_se_rd(se, GENI_SE_M_IRQ_EN),
	    hakios_geni_se_rd(se, GENI_SE_M_CMD0), hakios_geni_se_rd(se, GENI_SE_M_CMD_CTRL),
	    hakios_geni_se_rd(se, GENI_SE_TX_FIFO_STATUS), hakios_geni_se_rd(se, GENI_SE_RX_FIFO_STATUS));
	say("cs35l41: ... its set-up registers: force default %#x, output ctrl %#x, cgc ctrl %#x, IF disable %#x, fw revision %#x, clk sel %#x, M clk cfg %#x, SCL counters %#x\n",
	    hakios_geni_se_rd(se, GENI_SE_FORCE_DEFAULT), hakios_geni_se_rd(se, GENI_SE_OUTPUT_CTRL),
	    hakios_geni_se_rd(se, GENI_SE_CGC_CTRL), hakios_geni_se_rd(se, GENI_SE_IF_DISABLE_RO),
	    hakios_geni_se_rd(se, GENI_SE_FW_REVISION_RO), hakios_geni_se_rd(se, GENI_SE_CLK_SEL),
	    hakios_geni_se_rd(se, GENI_SE_M_CLK_CFG), hakios_geni_se_rd(se, GENI_I2C_SCL_COUNTERS));
}

/*
 * Which function of the two pins the engine sees the bus through: with the engine idle, GENI_IOS says what
 * its inputs are, and the right function has both lines high (the board's pull-ups). 1 is what the touch
 * controller's engine uses; every function is looked at, and 0 (a plain GPIO) is the fallback.
 */
static unsigned
pin_function_scan(void)
{
	unsigned best = 0;

	for (unsigned f = 0; f <= 7; f++) {
		uint32_t ios;

		gpio_configure(bus.sda, f, PULL_NONE, 2, false);
		gpio_configure(bus.scl, f, PULL_NONE, 2, false);
		spin_us(10);
		ios = hakios_geni_se_rd(&geni.se, GENI_SE_IOS);
		say("cs35l41: gpio%u/%u in function %u: the engine sees IOS %#x (both I2C inputs high: %u)\n", bus.sda, bus.scl, f,
		    ios, (ios & 3) == 3);
		if (best == 0 && (ios & 3) == 3) {
			best = f;
		}
	}
	gpio_configure(bus.sda, 0, PULL_NONE, 2, false);
	gpio_configure(bus.scl, 0, PULL_NONE, 2, false);
	return best;
}

/* A command of the engine that moves no data: an address only (4), a bus clear (6, the nine clocks of a
 * stuck bus), a stop on the bus (7). Its interrupt status is said, and the engine's own state after it: a
 * status that stays 0 with the sequencer still active is a sequencer that does not run. */
static void
geni_try(const char *what, uint32_t opcode)
{
	const struct hakios_geni_se *se = &geni.se;
	uint32_t irq = 0;

	hakios_geni_se_wr(se, GENI_SE_M_IRQ_CLEAR, 0xffffffff);
	hakios_geni_se_wr(se, GENI_SE_M_CMD0, opcode << 27 | 0x40u << 9);
	for (unsigned waited = 0; waited < 20000; waited += 10) {
		irq = hakios_geni_se_rd(se, GENI_SE_M_IRQ_STATUS);
		if (irq != 0) {
			break;
		}
		spin_us(10);
	}
	say("cs35l41: the I2C engine, %s: M_IRQ %#x, status %#x, IOS %#x, M_CMD0 %#x\n", what, irq,
	    hakios_geni_se_rd(se, GENI_SE_STATUS), hakios_geni_se_rd(se, GENI_SE_IOS), hakios_geni_se_rd(se, GENI_SE_M_CMD0));
	hakios_geni_se_wr(se, GENI_SE_M_IRQ_CLEAR, irq);
}

/* A command watched from the moment it is written: what the engine's lines (IOS), its interrupt status and its
 * own status ever were over a few milliseconds. A sequencer that runs drives the lines and ends with an
 * interrupt; one that does not leaves IOS as it was and M_IRQ at 0. */
static void
geni_watch(const char *what, uint32_t opcode, uint32_t params)
{
	const struct hakios_geni_se *se = &geni.se;
	uint32_t ios_seen = 0, irq_seen = 0, status_seen = 0;

	hakios_geni_se_wr(se, GENI_SE_M_IRQ_CLEAR, 0xffffffff);
	hakios_geni_se_wr(se, GENI_SE_M_CMD0, opcode << 27 | params);
	for (unsigned i = 0; i < 4000; i++) {
		ios_seen |= hakios_geni_se_rd(se, GENI_SE_IOS);
		irq_seen |= hakios_geni_se_rd(se, GENI_SE_M_IRQ_STATUS);
		status_seen |= hakios_geni_se_rd(se, GENI_SE_STATUS);
		spin_us(1);
	}
	say("cs35l41: %s: over 2 ms, IOS ever %#x, M_IRQ ever %#x, status ever %#x; now status %#x, M_CMD0 %#x\n", what,
	    ios_seen, irq_seen, status_seen, hakios_geni_se_rd(se, GENI_SE_STATUS), hakios_geni_se_rd(se, GENI_SE_M_CMD0));
	hakios_geni_se_wr(se, GENI_SE_M_IRQ_CLEAR, irq_seen);
}

/* one 32-bit register of one amplifier, read through the I2C engine (4 bytes of address, then 4 of data) */
static bool
geni_read32(uint8_t address, uint32_t reg, uint32_t *value)
{
	uint8_t reg_bytes[4] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg };
	uint8_t data[4] = { 0 };
	struct hakios_geni_i2c_msg msgs[2] = { { address, false, reg_bytes, 4 }, { address, true, data, 4 } };

	if (hakios_geni_i2c_transfer(&geni, msgs, 2) != NULL) {
		return false;
	}
	*value = (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 | (uint32_t)data[2] << 8 | data[3];
	return true;
}

/* each amplifier's chip ID and revision, read through the I2C engine; true if one answered */
static bool
probe_amps_geni(const char *when)
{
	const struct hakios_board *board = hakios_board();
	bool any = false;

	for (unsigned i = 0; i < 2; i++) {
		uint8_t address = board->cs35l41.address[i];
		uint32_t id = 0, revision = 0;

		if (!geni_read32(address, CS35L41_DEVID_REG, &id)) {
			say("cs35l41: %sthe amplifier %#x did not answer\n", when, address);
			continue;
		}
		any = true;
		if (!geni_read32(address, CS35L41_REVID_REG, &revision)) {
			say("cs35l41: %sthe amplifier %#x answered with ID %#x, but not its revision\n", when, address, id);
			continue;
		}
		say("cs35l41: %sthe amplifier %#x: chip ID %#x%s, revision %#x%s\n", when, address, id,
		    id == CS35L41_CHIP_ID ? " (CS35L41)" : " (NOT the CS35L41's)", revision,
		    revision == CS35L41_REVISION_B2 ? " (B2)" : "");
	}
	return any;
}

/*
 * The amplifiers again, once the sound's MI2S port runs (sound.c calls this after afe_on()): their bit
 * clock is what they lock to, and without it they do not answer on I2C. The reset is released and left
 * released (they play from here on), and the boost enable is asked for again.
 */
void
hakios_cs35l41_probe(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;

	if (!PE_parse_boot_argn("cs35l41", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SPEAKER_CS35L41) || board->pins.tlmm == 0) {
		return;
	}
	if (tlmm == 0) {
		tlmm = ml_io_map(board->pins.tlmm, TLMM_SIZE);
	}
	bus.sda = board->cs35l41.sda;
	bus.scl = board->cs35l41.scl;
	bus.careful = true;
	say("cs35l41: the MI2S port runs: probing the amplifiers again, with their bit clock\n");
	bus_lines();
	speaker_enables_on();
	s4a_on();
	wait_ms(10);
	regulators_look();             /* the PMICs' regulators as they are, read only */
	boost_on();
	reset_release();
	wait_ms(400);                  /* half a second after the reset is released, before the first byte */
	interrupts_look();             /* the interrupt pins as the tree wires them, before the bus is tried */
	i2c_trace(board->cs35l41.address[0]);
	i2c_trace(board->cs35l41.address[1]);
	/* The amplifiers: with cs35l41_fw=1 the protected path is set up here (the probe's way); without
	 * it the sound's own prepare sets it up once, when the port is to play (sound=3 or 4). */
	{
		uint32_t fw = 0;

		if (PE_parse_boot_argn("cs35l41_fw", &fw, sizeof(fw)) && fw != 0) {
			if (!hakios_cs35l41_prepare() || !hakios_cs35l41_start()) {
				say("cs35l41: the firmware path did not finish: a reset, then the simple start\n");
				reset_release();
				wait_ms(100);
				(void)amp_start(board->cs35l41.address[0]);
				(void)amp_start(board->cs35l41.address[1]);
			}
		} else {
			say("cs35l41: no cs35l41_fw=1: the amplifiers are left to the sound's prepare\n");
		}
	}
	{
		/* The pins' roles are the board's word (sda 119, scl 120): the SE3 group names them in no order, so
		 * the other way round is tried too, as is a slower clock for the bus's rise time. */
		static const struct { bool swapped; unsigned half_bit_us; const char *what; } tries[] = {
			{ false, 0,  "with the bit clock, " },
			{ true,  0,  "with the bit clock, the two lines swapped, " },
			{ false, 20, "with the bit clock at 25 kHz, " },
			{ true,  20, "with the bit clock at 25 kHz, the two lines swapped, " },
			{ false, 100, "with the bit clock at 5 kHz, " },
			{ true,  100, "with the bit clock at 5 kHz, the two lines swapped, " },
		};
		unsigned sda = bus.sda, scl = bus.scl;
		bool answered = false;

		for (unsigned i = 0; i < sizeof(tries) / sizeof(tries[0]) && !answered; i++) {
			bus.sda = tries[i].swapped ? scl : sda;
			bus.scl = tries[i].swapped ? sda : scl;
			bus.half_bit_us = tries[i].half_bit_us;
			answered = probe_amps(tries[i].what);
		}
		bus.sda = sda;
		bus.scl = scl;
		bus.half_bit_us = 0;
	}
	addresses_and_interrupts();
	/* and the real engine, if the bit-bang was not believed: its clocks, the pins to its function, I2C set up */
	/* (the bit-bang above is the path the 16.5 port used; the engine below is only looked at now) */
	if (se_clocks_on() && geni_map()) {
		bool ok = fw_ok();

		if (ok) {
			/* the working engine beside ours, read only: SE4 is the touch controller's */
			const struct hakios_board *b = hakios_board();

			engine_registers("SE3", geni.se.base);
			if (b->touch.serial_engine != 0 && b->touch.se_clock != 0 &&
			    !(rd(gcc + b->touch.se_clock) & CLOCK_OFF)) {
				vm_offset_t se4 = ml_io_map(b->touch.serial_engine, GENI_SE_SIZE);

				if (se4 != 0) {
					engine_registers("SE4 (touch)", se4);
				}
			} else {
				say("cs35l41: SE4's clock is off (touch not started): its registers are not read\n");
			}
		}
		if (ok) {
			unsigned f = pin_function_scan();

			say("cs35l41: the SE3 branch CBCR %#x, SE4's %#x\n", rd(gcc + board->cs35l41.se_clock),
			    rd(gcc + board->touch.se_clock));
			if (f != 0) {
				gpio_configure(bus.sda, f, PULL_NONE, 2, false);
				gpio_configure(bus.scl, f, PULL_NONE, 2, false);
				say("cs35l41: gpio%u/%u given to the serial engine (function %u)\n", bus.sda, bus.scl, f);
				if (geni_setup()) {
					geni_unstick();
					geni_dump("before the first command");
					geni_watch("a stop on the bus", 7, 0);
					geni_watch("an address only at 0x40", 4, 0x40u << 9);
					geni_try("an address only at 0x40", 4);
					geni_try("a bus clear", 6);
					(void)probe_amps_geni("through the I2C engine, ");
					geni_dump("after it");
					for (uint8_t address = 0x40; address <= 0x43; address++) {
						uint32_t id = 0;

						if (geni_read32(address, CS35L41_DEVID_REG, &id)) {
							say("cs35l41: through the I2C engine, address %#x answers: chip ID %#x\n", address, id);
						}
					}
					hakios_geni_i2c_release(&geni);
				}
			}
		} else {
			say("cs35l41: the engine's firmware does not come back; nothing more is tried through it\n");
		}
	}
}
