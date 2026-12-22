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
 * chgprobe=1: the look is made; 2: and a look every 5 s after it, its figures in one line each time
 * (usbpd's negotiation, the charger's state), until the run ends; 3: and the PD PHY's own configuration
 * and status registers, and the Type-C block's, are said too -- read only, the RX buffer never (reading
 * it takes a message out).
 *
 * chgapsd=1: after the look, one write -- CMD_APSD's rerun bit (USBIN 0x1341, bit 0), as Android's
 * smb5 driver writes it when it re-runs the port's detection -- and the APSD figures before and after
 * it (status, BC1.2 result: SDP, CDP or DCP; input current limit, ICL, PD PHY).  Nothing else is
 * written, and no current limit is overridden.  Without chgprobe nothing is touched.
 */
#include <kern/clock.h>
#include <kern/thread.h>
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
	{ "PDPHY", 0x0217 },             /* the USB PD PHY (pm8150b.dtsi: qcom,usb-pdphy@1700) */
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
smb5_look(uint32_t on)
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
		if (on >= 3) {
			say_smb5(p, 0x07, "Type-C sink debug accessory status");
			say_smb5(p, 0x0d, "Type-C legacy cable status");
			say_smb5(p, 0x0f, "Type-C uUSB status");
		}
	}
	if (on >= 3 && (p = smb5_part("PDPHY")) != NULL) {
		/*
		 * The PD PHY's registers of mainline's qcom_pmic_typec_pdphy.c: what is read here is read only, and
		 * the RX buffer (0x80) is not read -- taking a frame out of it would be a change.
		 */
		say_smb5(p, 0x40, "PD PHY message config (data/power role, spec revision)");
		say_smb5(p, 0x42, "PD PHY TX size");
		say_smb5(p, 0x44, "PD PHY TX control");
		say_smb5(p, 0x46, "PD PHY enable control");
		say_smb5(p, 0x48, "PD PHY RX size");
		say_smb5(p, 0x4a, "PD PHY RX status");
		say_smb5(p, 0x4b, "PD PHY RX acknowledge");
		say_smb5(p, 0x4c, "PD PHY frame filter");
		say_smb5(p, 0x4e, "PD PHY BIST mode");
	}
}

/* ---- the same figures again and again (chgprobe=2), one line each time -------------------------------- */

static int
smb5_value(struct smb5_part *p, uint8_t reg)
{
	uint8_t value = 0;
	const char *problem;

	if (p == NULL || p->channel < 0) {
		return -1;
	}
	hakios_spmi_lock();
	problem = hakios_spmi_read(hakios_spmi_observer(&arb, (uint32_t)p->channel), reg, &value, 1);
	hakios_spmi_unlock();
	return problem == NULL ? value : -1;
}

/* One register of a peripheral, written (the arbiter's write mapping of its channel). */
static bool
smb5_write(struct smb5_part *p, uint8_t reg, uint8_t value)
{
	const char *problem;
	vm_offset_t channel;

	if (p == NULL || p->channel < 0) {
		return false;
	}
	/*
	 * The write channel's registers are mapped BEFORE the bus's spin lock is taken: ml_io_map() takes a
	 * lock that can sleep, and a lock taken with preemption disabled panics (it did, on 22 December).
	 */
	channel = hakios_spmi_map_write(&arb, (uint32_t)p->channel);
	hakios_spmi_lock();
	problem = hakios_spmi_write(channel, reg, value);
	hakios_spmi_unlock();
	if (problem != NULL) {
		say("charging: SMB5 %s 0x%02x <- 0x%02x: NOT WRITTEN: %s\n", p->name, reg, value, problem);
		return false;
	}
	return true;
}

static const char *
charger_state_name(unsigned status)
{
	switch (status & 7) {
	case 0: return "trickle";
	case 1: return "pre";
	case 2: return "fullon";
	case 3: return "fast";
	case 4: return "taper";
	case 5: return "terminate";
	case 6: return "inhibit";
	default: return "disable";
	}
}

/* the adapter as APSD says it (smb5-lib.c's table and smb5-reg.h's bits) */
static const char *
adapter_name(unsigned bit)
{
	if ((bit & 0x48) == 0x48) return "HVDCP3";
	if ((bit & 0x28) == 0x28) return "HVDCP2";
	switch (bit) {
	case 0x01: return "SDP";
	case 0x02: return "OCP";
	case 0x04: return "CDP";
	case 0x08: return "DCP";
	case 0x10: return "FLOAT";
	default: return "unknown";
	}
}

static const char *
qc_name(unsigned status)
{
	if (status & 4) return "12 V";
	if (status & 2) return "9 V";
	if (status & 1) return "5 V";
	return "none";
}

/* The figures of one APSD state: what the port is, and what follows from it. */
static void
say_apsd(const char *when)
{
	struct smb5_part *chgr = smb5_part("CHGR"), *dcdc = smb5_part("DCDC"), *usbin = smb5_part("USBIN"), *pdphy = smb5_part("PDPHY");
	int cmd = smb5_value(usbin, 0x41), status = smb5_value(usbin, 0x07), result = smb5_value(usbin, 0x08);
	int raw10 = smb5_value(usbin, 0x10), limit = smb5_value(usbin, 0x70);
	int icl = smb5_value(dcdc, 0x07), icl_max = smb5_value(dcdc, 0x06), aicl = smb5_value(dcdc, 0x0a);
	int state = smb5_value(chgr, 0x06), enable = smb5_value(chgr, 0x42);
	int msgcfg = smb5_value(pdphy, 0x40), pden = smb5_value(pdphy, 0x46);

	say("charging: APSD %s: cmd 0x1341 %d, status 0x1307 %#x, result 0x1308 %#x (%s), usbin 0x1310 %#x, "
	    "limit 0x1370 %d, ICL %d of %d (aicl %#x), charger state %d enable %d, PD PHY config %#x enable %#x\n",
	    when, cmd, status, result, result < 0 ? "?" : adapter_name((unsigned)result), raw10, limit, icl, icl_max,
	    aicl, state, enable, msgcfg, pden);
}

/*
 * Phase 1: one write, CMD_APSD's rerun bit (0x1341 bit 0), and the APSD figures before and after it.
 * The bit is read first and the rest of the register kept.  No current limit is touched.
 */
static void
apsd_rerun(void)
{
	struct smb5_part *usbin = smb5_part("USBIN");
	int cmd, status = -1;
	unsigned slept = 0;

	say_apsd("before");
	if (usbin == NULL || usbin->channel < 0) {
		say("charging: APSD is not asked again: no USBIN channel\n");
		return;
	}
	cmd = smb5_value(usbin, 0x41);
	if (cmd < 0) {
		cmd = 0;
	}
	say("charging: APSD rerun: CMD_APSD 0x1341 <- 0x%02x\n", cmd | 1);
	if (!smb5_write(usbin, 0x41, (uint8_t)(cmd | 1))) {
		say("charging: APSD is not asked again: the write did not take\n");
		say_apsd("after (unchanged)");
		return;
	}
	say("charging: APSD rerun: written; the done bit watched for 2500 ms\n");
	{
		int last = -1;

		for (slept = 0; slept < 2500; slept += 100) {
			sleep_ms(100);
			status = smb5_value(usbin, 0x07);
			if (status != last) {
				say("charging: APSD rerun: after %u ms, status 0x%x\n", slept + 100, status);
				last = status;
			}
			if (status >= 0 && (status & 1)) {
				slept += 100;
				break;
			}
		}
	}
	say("charging: APSD rerun: the done bit %s after %u ms (status %#x)\n",
	    status >= 0 && (status & 1) ? "CAME" : "did NOT come", slept, status);
	say_apsd("after");
}

/* One line of what the charger and the pump say now: read-only, as everything here. */
static void
say_now(uint64_t since_us)
{
	struct i2c_gpio bus = { .sda = SE15_SDA, .scl = SE15_SCL };
	struct smb5_part *chgr = smb5_part("CHGR"), *dcdc = smb5_part("DCDC"), *usbin = smb5_part("USBIN");
	uint8_t vbus[2] = { 0, 0 }, vbat[2] = { 0, 0 }, ibus[2] = { 0, 0 }, ibat[2] = { 0, 0 };
	unsigned vbus_mv = 0, vbat_mv = 0, ibus_ma = 0, ibat_ma = 0;
	int status, enable, icl, icl_max, apsd, qc, fcc;

	if (i2c_gpio_take(&bus)) {
		if (i2c_gpio_read_regs(&bus, 0x66, 0x18, vbus, 2)) vbus_mv = (unsigned)(vbus[0] << 8 | vbus[1]);
		if (i2c_gpio_read_regs(&bus, 0x66, 0x1e, vbat, 2)) vbat_mv = (unsigned)(vbat[0] << 8 | vbat[1]);
		if (i2c_gpio_read_regs(&bus, 0x66, 0x16, ibus, 2)) ibus_ma = (unsigned)(ibus[0] << 8 | ibus[1]);
		if (i2c_gpio_read_regs(&bus, 0x66, 0x20, ibat, 2)) ibat_ma = (unsigned)(ibat[0] << 8 | ibat[1]);
		i2c_gpio_give_back(&bus);
	}
	status = smb5_value(chgr, 0x06);
	enable = smb5_value(chgr, 0x42);
	fcc = smb5_value(chgr, 0x61);
	icl = smb5_value(dcdc, 0x07);
	icl_max = smb5_value(dcdc, 0x06);
	apsd = smb5_value(usbin, 0x08);
	qc = smb5_value(usbin, 0x09);
	say("charging: +%llu ms: %s (%d), enable %d, adapter %s (%d), QC %s (%d), ICL %d of %d, FCC %d "
	    "(50 mA a step), BQ2597x: VBUS %u mV, VBAT %u mV, IBUS %u mA, IBAT %u mA\n",
	    (unsigned long long)(since_us / 1000), status < 0 ? "?" : charger_state_name((unsigned)status), status,
	    enable, apsd < 0 ? "?" : adapter_name((unsigned)apsd), apsd, qc < 0 ? "?" : qc_name((unsigned)qc), qc,
	    icl, icl_max, fcc, vbus_mv, vbat_mv, ibus_ma, ibat_ma);
}

static void
charging_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t began = now_us();

	for (unsigned look = 0; look < 120; look++) {
		sleep_ms(5000);
		say_now(now_us() - began);
	}
	thread_terminate(current_thread());
}

void
hakios_charging_init(void)
{
	uint32_t on = 0, apsd = 0;

	if (!PE_parse_boot_argn("chgprobe", &on, sizeof(on)) || on == 0) {
		return;
	}
	/* chgapsd=1: the one APSD rerun write (apsd_rerun), after the look */
	(void)PE_parse_boot_argn("chgapsd", &apsd, sizeof(apsd));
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
	smb5_look(on);
	if (apsd) {
		apsd_rerun();
	}
	if (on >= 2) {
		thread_t thread;

		if (kernel_thread_start(charging_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
		}
	}
}
