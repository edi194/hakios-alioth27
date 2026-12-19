/*
 * A read-only look at the charger's parts: the BQ2597x charge pump (0x66) on qupv3_se15 (i2c@884000;
 * GPIO44 data and GPIO45 clock), the LN8282 (0x55) and the wireless receiver's IDTP9415 (0x3b) on
 * qupv3_se16 (i2c@888000; GPIO48 data and GPIO49 clock) -- the pins from the phone's tree (its
 * pinctrl: qup15 and qup16) -- and SMB5, the main charger in PM8150B, over SPMI.  Nothing is written to
 * any of them: the device ID, the status and fault registers and the ADC's words are read and said in
 * the log, and whether each address answers at all.
 *
 * The I2C buses are driven by hand (board/i2c_gpio.h) rather than by the serial engines: a few reads
 * need no clock setup or firmware check, and each bus's pins are given back as they were found.  Their
 * configuration as the boot chain left it (function, pull, drive, level) is said first.
 *
 * chgprobe=1: the look is made; without it nothing is touched.
 */
#include <kern/clock.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

#include "mmio.h"
#include "time.h"

static vm_offset_t tlmm;

#define HAKIOS_TLMM             tlmm
#include "tlmm.h"                    /* a pin's two registers, and the four things done with them */
#include "i2c_gpio.h"                /* the two lines, a bit, a byte, the bus taken and given back */
#include "spmi.h"                    /* the PMIC arbiter: a peripheral's channel, one transfer */

/* the buses' pins (the phone's tree) */
#define SE15_SDA                44
#define SE15_SCL                45
#define SE16_SDA                48
#define SE16_SCL                49

HAKIOS_DEFINE_SAY(true)

static void
say_pin(unsigned pin, const char *when)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));
	uint32_t pull = cfg & 3;

	say("charging: gpio%u %s: function %u, pull %s, drive %u mA, %s, level %u\n", pin, when, (cfg >> 2) & 15,
	    pull == PULL_UP ? "up" : pull == PULL_DOWN ? "down" : pull == PULL_KEEPER ? "keeper" : "none",
	    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) != 0 ? (io & 2 ? "drives high" : "drives low") : "input",
	    io & 1);
}

/* One device read from FROM on, COUNT registers, on the bus of its pins; the bus taken and given back. */
static void
say_i2c_registers(unsigned sda, unsigned scl, uint8_t address, uint8_t from, unsigned count, const char *what)
{
	struct i2c_gpio bus = { .sda = sda, .scl = scl };
	uint8_t values[16];
	char hex[16 * 3 + 1];
	unsigned at = 0;

	if (count > sizeof(values)) {
		count = sizeof(values);
	}
	bzero(values, sizeof(values));
	if (!i2c_gpio_take(&bus)) {
		say("charging: 0x%02x (%s): the bus on gpio%u/%u is not at rest (data %u, clock %u): not read\n", address,
		    what, sda, scl, i2c_gpio_level(sda), i2c_gpio_level(scl));
		return;
	}
	if (!i2c_gpio_read_regs(&bus, address, from, values, count)) {
		say("charging: 0x%02x (%s): does not answer (no address or register acknowledge)\n", address, what);
		i2c_gpio_give_back(&bus);
		return;
	}
	for (unsigned i = 0; i < count; i++) {
		at += (unsigned)snprintf(hex + at, sizeof(hex) - at, "%02x ", values[i]);
	}
	say("charging: 0x%02x (%s) answers: 0x%02x..0x%02x: %s\n", address, what, from, from + count - 1, hex);
	i2c_gpio_give_back(&bus);
}

/* ---- SMB5, the main charger in PM8150B, read through the SPMI arbiter (buttons' lock is shared) -------- */

static struct hakios_spmi arb;

struct smb5_part {
	const char *name;
	uint16_t id;                    /* slave << 8 | peripheral (PM8150B is SPMI slave 2) */
	int channel;
	bool ours;                      /* we may write it (nothing is written) */
};

static struct smb5_part smb5_parts[] = {
	{ "CHGR", 0x0210 },             /* the charger itself (CHGR_BASE 0x1000) */
	{ "DCDC", 0x0211 },             /* the buck-boost (DCDC_BASE 0x1100) */
	{ "USBIN", 0x0213 },             /* the USB input (USBIN_BASE 0x1300) */
	{ "TYPEC", 0x0215 },             /* the Type-C block (TYPEC_BASE 0x1500) */
};

/* One register of a peripheral, read; said with its name. */
static void
say_smb5(struct smb5_part *p, uint8_t reg, const char *what)
{
	uint8_t value = 0;
	const char *problem;

	if (p->channel < 0) {
		say("charging: SMB5 %s 0x%02x (%s): no channel for it (not on this PMIC?)\n", p->name, reg, what);
		return;
	}
	hakios_spmi_lock();
	problem = hakios_spmi_read(hakios_spmi_observer(&arb, (uint32_t)p->channel), reg, &value, 1);
	hakios_spmi_unlock();
	if (problem != NULL) {
		say("charging: SMB5 %s 0x%02x (%s): %s\n", p->name, reg, what, problem);
	} else {
		say("charging: SMB5 %s 0x%02x (%s): 0x%02x\n", p->name, reg, what, value);
	}
}

static struct smb5_part *
smb5_part(const char *name)
{
	for (unsigned i = 0; i < sizeof(smb5_parts) / sizeof(smb5_parts[0]); i++) {
		if (strcmp(smb5_parts[i].name, name) == 0) {
			return &smb5_parts[i];
		}
	}
	return NULL;
}

static void
smb5_look(void)
{
	struct smb5_part *p;

	if (hakios_board()->spmi.core == 0) {
		say("charging: the SoC file does not say where the PMIC arbiter is: SMB5 not read\n");
		return;
	}
	if (!hakios_spmi_map(&arb)) {
		say("charging: the PMIC arbiter is not mapped: SMB5 not read\n");
		return;
	}
	for (unsigned i = 0; i < sizeof(smb5_parts) / sizeof(smb5_parts[0]); i++) {
		smb5_parts[i].channel = hakios_spmi_find(&arb, smb5_parts[i].id, &smb5_parts[i].ours);
		say("charging: SPMI %s (%#x): channel %d, %s\n", smb5_parts[i].name, smb5_parts[i].id,
		    smb5_parts[i].channel, smb5_parts[i].channel < 0 ? "not found" : smb5_parts[i].ours ? "ours" : "another's (read only)");
	}
	if ((p = smb5_part("CHGR")) != NULL) {
		say_smb5(p, 0x06, "battery charger status 1");
		say_smb5(p, 0x07, "battery charger status 2");
		say_smb5(p, 0x0b, "battery charger status 5");
		say_smb5(p, 0x0d, "battery charger status 7");
		say_smb5(p, 0x42, "charging enable command");
		say_smb5(p, 0x61, "fast charge current (battery)");
		say_smb5(p, 0x70, "float voltage");
		say_smb5(p, 0x90, "JEITA enable");
		say_smb5(p, 0x94, "JEITA hot threshold, MSB");
		say_smb5(p, 0x95, "JEITA hot threshold, LSB");
		say_smb5(p, 0x96, "JEITA warm threshold, MSB");
		say_smb5(p, 0x97, "JEITA warm threshold, LSB");
	}
	if ((p = smb5_part("DCDC")) != NULL) {
		say_smb5(p, 0x06, "ICL max status");
		say_smb5(p, 0x07, "ICL status");
		say_smb5(p, 0x08, "AICL ICL status");
		say_smb5(p, 0x0a, "AICL status");
		say_smb5(p, 0x0b, "power path status");
	}
	if ((p = smb5_part("USBIN")) != NULL) {
		say_smb5(p, 0x07, "APSD status");
		say_smb5(p, 0x08, "APSD result (the adapter type)");
		say_smb5(p, 0x09, "QC change status (5/9/12 V)");
		say_smb5(p, 0x40, "USBIN command IL (suspend)");
		say_smb5(p, 0x62, "USBIN options 1 (HVDCP autonomous)");
		say_smb5(p, 0x70, "USBIN current limit");
		say_smb5(p, 0x80, "USBIN AICL options");
	}
	if ((p = smb5_part("TYPEC")) != NULL) {
		say_smb5(p, 0x06, "Type-C sink status");
		say_smb5(p, 0x08, "Type-C source status");
		say_smb5(p, 0x09, "Type-C state machine");
		say_smb5(p, 0x0b, "Type-C misc status");
	}
}

void
hakios_charging_init(void)
{
	uint32_t on = 0;

	if (!PE_parse_boot_argn("chgprobe", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (hakios_board()->pins.tlmm == 0) {
		say("charging: the SoC file does not say where the pins are: the I2C parts not looked at\n");
	} else {
		tlmm = ml_io_map(hakios_board()->pins.tlmm, TLMM_SIZE);
		say_pin(SE15_SDA, "as the boot chain left it (SE15 data)");
		say_pin(SE15_SCL, "as the boot chain left it (SE15 clock)");
		say_pin(SE16_SDA, "as the boot chain left it (SE16 data)");
		say_pin(SE16_SCL, "as the boot chain left it (SE16 clock)");
		/* the BQ2597x charge pump (qupv3_se15): its registers as the vendor driver names them (bq2597x_charger.c) */
		say_i2c_registers(SE15_SDA, SE15_SCL, 0x66, 0x13, 1, "BQ2597x device ID");
		say_i2c_registers(SE15_SDA, SE15_SCL, 0x66, 0x0a, 1, "BQ2597x status");
		say_i2c_registers(SE15_SDA, SE15_SCL, 0x66, 0x0d, 2, "BQ2597x status and flags");
		say_i2c_registers(SE15_SDA, SE15_SCL, 0x66, 0x16, 16, "BQ2597x ADC words (IBUS, VBUS, VAC, VOUT, VBAT, IBAT ...)");
		say_i2c_registers(SE15_SDA, SE15_SCL, 0x66, 0x26, 8, "BQ2597x ADC words, the rest");
		/* the charge pump's neighbours (qupv3_se16) */
		say_i2c_registers(SE16_SDA, SE16_SCL, 0x55, 0x00, 8, "LN8282");
		say_i2c_registers(SE16_SDA, SE16_SCL, 0x3b, 0x00, 8, "IDTP9415, the wireless receiver");
		say_pin(SE15_SDA, "given back (SE15 data)");
		say_pin(SE15_SCL, "given back (SE15 clock)");
		say_pin(SE16_SDA, "given back (SE16 data)");
		say_pin(SE16_SCL, "given back (SE16 clock)");
	}
	smb5_look();
}
