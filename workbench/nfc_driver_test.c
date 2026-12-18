/*
 * The NFC controller's driver (drivers/board/nfc.c), run as a host program against the model of the
 * SoC's pins with the chip's I2C bus on them and a model of the SN100U's NCI side (sn100u_model.h).
 * What is tested: that nothing happens without the boot argument, that a board without the feature is
 * refused, that a chip that never answers leaves its enable low and the bus's pins as it found them,
 * that an answering chip's handshake is read and decoded, and that the reader activates a card and
 * exchanges an APDU with it.
 *
 *   nfc_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <unistd.h>

#include "fakekernel.h"

static unsigned sda_pin = 120, scl_pin = 121, ven_pin = 122;
#define I2C_DEVICE_SDA          sda_pin
#define I2C_DEVICE_SCL          scl_pin
#define I2C_DEVICE_ADDRESS      0x28
#include "i2c_device_model.h"
#include "sn100u_model.h"

extern char log_text[];

#define AS_FOUND        (1u << 2 | 3u)          /* the bus's pins: the serial engine's function, pulled up */

uint32_t
hakios_test_rd(vm_offset_t address)
{
	i2c_device_looked_at(address);
	return tlmm_model_rd(address);
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	tlmm_model_wr(address, value);
}

vm_offset_t
ml_io_map(vm_offset_t phys, vm_size_t size __unused)
{
	return phys;
}

void hakios_nfc_init(void);
void hakios_nfc_quiesce(void);

#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/nfc.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)
#define WAIT_FOR(cond, ms) do { for (int waited = 0; !(cond) && waited < (ms); waited += 5) usleep(5000); } while (0)

/* the pins where the board says they are, the chip's bus at rest */
static void
phone(const char *name)
{
	board = name;
	fake_delay_divisor = 5;
	tlmm_model_at(hakios_board() != NULL ? hakios_board()->pins.tlmm : 0);
	if (hakios_board() != NULL) {
		sda_pin = hakios_board()->nfc.sda;
		scl_pin = hakios_board()->nfc.scl;
		ven_pin = hakios_board()->nfc.ven;
	}
	model.cfg[I2C_DEVICE_SDA] = model.cfg[I2C_DEVICE_SCL] = AS_FOUND;
	model.after_write = changed;
	lines();
	device.was_sda = device.was_scl = true;
}

static bool
ven_low(void)
{
	return !((model.cfg[ven_pin] & 1u << 9) && (model.io[ven_pin] & 2));
}

/* without its boot argument: nothing */
static void
off_by_default(void)
{
	phone("phone-keys");
	boot_args = "";
	hakios_nfc_init();
	usleep(20000);
	CHECK(model.writes == 0 && !logged("nfc:"), "nothing written, nothing said: %s", log_text);
}

/* a board that does not list the feature: refused */
static void
not_listed(void)
{
	phone("phone-video");
	boot_args = "nfc=1";
	hakios_nfc_init();
	usleep(20000);
	CHECK(logged("lists no \"nfc-sn100u\""), "refused: %s", log_text);
	CHECK(model.writes == 0, "nothing written");
}

/* nfc=1: the chip does not answer its address; the enable is low at the end */
static void
absent_chip(void)
{
	phone("phone-keys");
	boot_args = "nfc=1";
	device.absent = true;
	hakios_nfc_init();
	WAIT_FOR(logged("nfc: done"), 5000);
	CHECK(logged("nfc=1: the NFC chip's handshake"), "the level is said: %s", log_text);
	CHECK(logged("did not acknowledge"), "no answer said: %s", log_text);
	CHECK(ven_low(), "VEN is left low");
	CHECK(model.cfg[I2C_DEVICE_SDA] == AS_FOUND && model.cfg[I2C_DEVICE_SCL] == AS_FOUND, "the bus's pins are as they were found");
	hakios_nfc_quiesce();
}

/* nfc=1: the chip acknowledges but never raises IRQ: no answer, and the enable is low at the end */
static void
silent_chip(void)
{
	phone("phone-keys");
	boot_args = "nfc=1";
	device.absent = false;
	hakios_nfc_init();
	WAIT_FOR(logged("nfc: done"), 5000);
	CHECK(logged("no CORE_RESET_RSP"), "no answer said: %s", log_text);
	CHECK(ven_low(), "VEN is left low");
}


/* nfc=1: the chip answers: the handshake's packets are read and decoded, and the chip is off at the end */
static void
chip_answers(void)
{
	phone("phone-keys");
	sn100u_attach(hakios_board()->nfc.interrupt);
	boot_args = "nfc=1";
	hakios_nfc_init();
	WAIT_FOR(logged("nfc: done"), 5000);
	CHECK(logged("CORE_INIT OK"), "the interfaces decoded: %s", log_text);
	CHECK(logged("chip type 0xa4 (SN100 B)"), "the chip's type: %s", log_text);
	CHECK(logged("firmware 0a.24"), "its firmware: %s", log_text);
	CHECK(sn100u.resets == 1 && sn100u.inits == 1, "%u resets, %u inits", sn100u.resets, sn100u.inits);
	CHECK(ven_low(), "VEN is left low (level 1)");
	CHECK(device.driven_high == 0, "a bus line was driven high %u times", device.driven_high);
}

/* nfc=2: the reader; a card in the field is activated and answers an APDU */
static void
reader(void)
{
	struct hakios_nfc_wait w;
	struct hakios_nfc_xfer x;

	phone("phone-keys");
	sn100u_attach(hakios_board()->nfc.interrupt);
	sn100u.card = true;
	boot_args = "nfc=2";
	hakios_nfc_init();
	WAIT_FOR(logged("THE READER IS UP"), 5000);
	CHECK(logged("THE READER IS UP"), "the reader came up: %s", log_text);

	memset(&w, 0, sizeof(w));
	w.timeout_ms = 1000;
	CHECK(reader_wait(&w) == 0, "a card is waited for: %s", log_text);
	CHECK(w.card.tech == HAKIOS_NFC_ISO_DEP_A && w.card.id_length == 4 && w.card.id[0] == 0x08,
	    "the card's identity: tech %#x, %u-byte id", w.card.tech, w.card.id_length);

	memset(&x, 0, sizeof(x));
	x.timeout_ms = 1000;
	x.command[0] = 0x00; x.command[1] = 0xa4; x.command[2] = 0x04; x.command[3] = 0x00;
	x.command_length = 4;
	CHECK(reader_xfer(&x) == 0, "the APDU is exchanged (status %u)", x.status);
	CHECK(x.answer_length == 2 && x.answer[0] == 0x90 && x.answer[1] == 0x00, "the answer: %u bytes",
	    x.answer_length);
	CHECK(sn100u.exchanges == 1, "%u exchanges", sn100u.exchanges);

	rf_off();
	CHECK(sn100u.deactivated, "the field is off at the end");
}

/* nfc=3: the most is 2, so the reader comes up as for 2 */
static void
level_clamped(void)
{
	phone("phone-keys");
	sn100u_attach(hakios_board()->nfc.interrupt);
	boot_args = "nfc=3";
	hakios_nfc_init();
	WAIT_FOR(logged("THE READER IS UP"), 5000);
	CHECK(logged("THE READER IS UP"), "nfc=3 is taken as 2 (the most): %s", log_text);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "off_by_default", off_by_default }, { "not_listed", not_listed },
		{ "absent_chip", absent_chip }, { "silent_chip", silent_chip },
		{ "chip_answers", chip_answers }, { "reader", reader }, { "level_clamped", level_clamped },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			if (freopen("/dev/null", "w", stdout) == NULL) {
				return 2;
			}
			scenarios[i].run();
			fprintf(stderr, "%-20s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}