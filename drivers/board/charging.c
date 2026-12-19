/*
 * A read-only look at the charger's parts on I2C: the BQ2597x charge pump (0x66), the LN8282 (0x55)
 * and the wireless receiver's IDTP9415 (0x3b) on qupv3_se16 (i2c@888000; GPIO48 data and GPIO49
 * clock, from the phone's tree).  Nothing is written to them: the device ID, the status and fault
 * registers and the ADC's words are read and said in the log, and whether each address answers at all.
 *
 * The bus is driven by hand (board/i2c_gpio.h) rather than by the serial engine: a few reads need no
 * clock setup or firmware check, and the pins are given back as they were found.  Their configuration
 * as the boot chain left it (function, pull, drive, level) is said first.
 *
 * chgprobe=1: the look is made; without it nothing is touched.
 */
#include <kern/clock.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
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

/* qupv3_se16_i2c's pins (the phone's tree: gpio48 data, gpio49 clock, function qup16) */
#define PIN_SDA                 48
#define PIN_SCL                 49

HAKIOS_DEFINE_SAY(true)

static void
say_pins(const char *when)
{
	const struct {
		unsigned pin;
		const char *what;
	} pins[] = { { PIN_SDA, "data" }, { PIN_SCL, "clock" } };

	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		uint32_t cfg = rd(GPIO_CFG(pins[i].pin)), io = rd(GPIO_IO(pins[i].pin));
		uint32_t pull = cfg & 3;

		say("charging: gpio%u (%s) %s: function %u, pull %s, drive %u mA, %s, level %u\n", pins[i].pin,
		    pins[i].what, when, (cfg >> 2) & 15,
		    pull == PULL_UP ? "up" : pull == PULL_DOWN ? "down" : pull == PULL_KEEPER ? "keeper" : "none",
		    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) != 0 ? (io & 2 ? "drives high" : "drives low") : "input",
		    io & 1);
	}
}

static void
say_registers(const struct i2c_gpio *bus, uint8_t address, uint8_t from, unsigned count)
{
	uint8_t values[16];
	char hex[16 * 3 + 1];
	unsigned at = 0;

	if (count > sizeof(values)) {
		count = sizeof(values);
	}
	bzero(values, sizeof(values));
	if (!i2c_gpio_read_regs(bus, address, from, values, count)) {
		say("charging: 0x%02x does not answer (no address or register acknowledge)\n", address);
		return;
	}
	for (unsigned i = 0; i < count; i++) {
		at += (unsigned)snprintf(hex + at, sizeof(hex) - at, "%02x ", values[i]);
	}
	say("charging: 0x%02x answers: 0x%02x..0x%02x: %s\n", address, from, from + count - 1, hex);
}

void
hakios_charging_init(void)
{
	struct i2c_gpio bus;
	uint32_t on = 0;

	if (!PE_parse_boot_argn("chgprobe", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (hakios_board()->pins.tlmm == 0) {
		say("charging: the SoC file does not say where the pins are: nothing looked at\n");
		return;
	}
	tlmm = ml_io_map(hakios_board()->pins.tlmm, TLMM_SIZE);
	say_pins("as the boot chain left it");
	bus.sda = PIN_SDA;
	bus.scl = PIN_SCL;
	if (!i2c_gpio_take(&bus)) {
		unsigned clocks = 0;

		if (!i2c_gpio_unwedge(&bus, &clocks)) {
			say("charging: the I2C bus is not at rest (data %u, clock %u): nothing looked at\n",
			    i2c_gpio_level(PIN_SDA), i2c_gpio_level(PIN_SCL));
			return;
		}
		say("charging: the bus was held; %u clocks freed it\n", clocks);
	}
	/* the BQ2597x charge pump: its device ID, status and flags, then the ADC's words (bq2597x_charger.c) */
	say_registers(&bus, 0x66, 0x13, 1);          /* DEV_ID */
	say_registers(&bus, 0x66, 0x0a, 1);          /* status */
	say_registers(&bus, 0x66, 0x0d, 2);          /* status, flags */
	say_registers(&bus, 0x66, 0x16, 16);         /* IBUS, VBUS, VAC, VOUT, VBAT, IBAT ... ADC words */
	say_registers(&bus, 0x66, 0x26, 8);          /* ... and the rest */
	say_registers(&bus, 0x55, 0x00, 8);          /* LN8282: who answers, and its first registers */
	say_registers(&bus, 0x3b, 0x00, 8);          /* IDTP9415, the wireless receiver */
	i2c_gpio_give_back(&bus);
	say_pins("given back");
}
