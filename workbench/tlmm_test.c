/*
 * The SoC's pins as the part drivers share them (drivers/board/tlmm.h), against a
 * model of the pin controller: what is written into a pin's configuration, that an output has its
 * level before it drives, and that only the pin asked for is touched.
 *
 *   tlmm_test SCENARIO
 */
#include "fakekernel.h"

#include "tlmm_model.h"
#include "board/board.h"

/* the board board/tlmm.h asks where a pin's block is: none (every pin in tlmm's), or one with its pins in blocks */
static const struct hakios_board *pins_board;
const struct hakios_board *hakios_board(void) { return pins_board; }

static uint32_t rd(vm_offset_t address) { return tlmm_model_rd(address); }
static void wr(vm_offset_t address, uint32_t value) { tlmm_model_wr(address, value); }

#define KERNEL 1
static vm_offset_t tlmm;
#define HAKIOS_TLMM tlmm
#include "board/tlmm.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static void
pins_at(uint32_t base)
{
	tlmm_model_at(base);
	tlmm = base;
}

static unsigned
others_touched(unsigned pin)
{
	unsigned touched = 0;

	for (unsigned i = 0; i < PINS; i++) {
		touched += i != pin && (model.cfg[i] != 0 || model.io[i] != 0);
	}
	return touched;
}

/* a pin handed to one of the SoC's own functions: pull, function, drive strength, not an output */
static void
a_function(void)
{
	pins_at(0x0f100000);
	gpio_configure(52, 1, PULL_NONE, 6, false);
	CHECK(model.cfg[52] == (1u << 2 | 2u << 6), "function 1, 6 mA: %#x", model.cfg[52]);
	gpio_configure(81, 0, PULL_UP, 8, false);
	CHECK(model.cfg[81] == (3u | 3u << 6), "a GPIO pulled up, 8 mA: %#x", model.cfg[81]);
	gpio_configure(7, 3, PULL_DOWN, 2, false);
	CHECK(model.cfg[7] == (1u | 3u << 2), "function 3 pulled down, 2 mA: %#x", model.cfg[7]);
	gpio_configure(255, 0, PULL_KEEPER, 16, false);
	CHECK(model.cfg[255] == (2u | 7u << 6), "the last pin, a keeper, 16 mA: %#x", model.cfg[255]);
	CHECK(model.writes == 4 && model.elsewhere == 0, "four writes, each to its pin (%u, %u elsewhere)", model.writes, model.elsewhere);
}

/* an output: its level is set before it drives, and stays what was asked */
static void
an_output(void)
{
	pins_at(0x0f100000);
	gpio_output(105, false, PULL_UP, 8);
	CHECK(model.cfg[105] == (3u | 3u << 6 | 1u << 9) && (model.io[105] & 2) == 0, "low, an output: %#x, %#x", model.cfg[105], model.io[105]);
	CHECK(model.drove_wrong == 0, "the level was there before the pin drove");
	gpio_set(105, true);
	CHECK((model.io[105] & 2) != 0, "then high");
	gpio_output(107, true, PULL_NONE, 2);
	CHECK((model.io[107] & 2) != 0 && (model.cfg[107] & 1u << 9), "another, high from the start");
	CHECK(others_touched(105) == 1 && model.elsewhere == 0, "only those two pins");
}

/* an input: what is outside, whatever was last written to its level */
static void
an_input(void)
{
	pins_at(0x0f100000);
	gpio_configure(81, 0, PULL_UP, 8, false);
	model.input[81] = true;
	CHECK(gpio_get(81), "high outside");
	model.input[81] = false;
	CHECK(!gpio_get(81), "low outside");
	gpio_set(81, true);
	CHECK(!gpio_get(81), "the level written is not what is read");
	CHECK(others_touched(81) == 0 && model.elsewhere == 0, "only that pin");
}

/* a chip whose pins are elsewhere */
static void
another_soc(void)
{
	pins_at(0x01000000);
	gpio_output(3, true, PULL_NONE, 2);
	CHECK((model.io[3] & 2) && (model.cfg[3] & 1u << 9) && model.elsewhere == 0, "pin 3 of the pins at 0x01000000");
	CHECK(GPIO_CFG(3) == 0x01003000 && GPIO_IO(3) == 0x01003004, "its two registers: %#lx, %#lx", (unsigned long)GPIO_CFG(3),
	    (unsigned long)GPIO_IO(3));
}

/*
 * A pin controller in blocks (sm8250: west, south and north; the SoC file's tiles and tile-of, as Linux's
 * pinctrl-sm8250.c has them): a pin's registers are 0x1000 n into its own block, the mapping reaches from tlmm to the
 * end of the last block, and a pin in no range -- or every pin, with no board or a board without blocks -- is in
 * tlmm's, as before. (The Redmi K40's touch screen: its bus on GPIO 8-11, north; its reset and interrupt on 33 and 39, south.)
 */
static void
in_blocks(void)
{
	static const struct hakios_board sm8250 = {
		.pins = { .tlmm = 0x0f100000, .tiles = { 0x0f100000, 0x0f500000, 0x0f900000 }, .tile_ranges = 12,
			  .tile_of = { { 0, 3, 1 }, { 4, 23, 2 }, { 24, 27, 1 }, { 28, 31, 2 }, { 32, 65, 1 }, { 66, 68, 2 },
				       { 69, 76, 1 }, { 77, 84, 2 }, { 85, 91, 1 }, { 92, 124, 2 }, { 125, 132, 1 }, { 133, 179, 0 } } },
	};
	static const struct hakios_board one_block = { .pins = { .tlmm = 0x0f100000 } };

	tlmm = 0x0f100000;
	pins_board = NULL;
	CHECK(TLMM_SIZE == 0x100000 && GPIO_CFG(33) == 0x0f121000, "no board: one block, %#lx", (unsigned long)TLMM_SIZE);
	pins_board = &one_block;
	CHECK(TLMM_SIZE == 0x100000 && GPIO_CFG(8) == 0x0f108000, "no blocks given: one block, %#lx", (unsigned long)TLMM_SIZE);

	pins_board = &sm8250;
	CHECK(TLMM_SIZE == 0x900000, "from the west block to the end of the north one: %#lx", (unsigned long)TLMM_SIZE);
	CHECK(GPIO_CFG(8) == 0x0f908000 && GPIO_IO(11) == 0x0f90b004, "GPIO 8-11 north: %#lx, %#lx", (unsigned long)GPIO_CFG(8),
	    (unsigned long)GPIO_IO(11));
	CHECK(GPIO_CFG(33) == 0x0f521000 && GPIO_CFG(39) == 0x0f527000, "GPIO 33 and 39 south: %#lx, %#lx", (unsigned long)GPIO_CFG(33),
	    (unsigned long)GPIO_CFG(39));
	CHECK(GPIO_CFG(0) == 0x0f500000 && GPIO_CFG(4) == 0x0f904000 && GPIO_CFG(132) == 0x0f584000 && GPIO_CFG(133) == 0x0f185000 &&
	    GPIO_CFG(179) == 0x0f1b3000, "each range's ends in their blocks");
	CHECK(GPIO_CFG(200) == 0x0f1c8000, "a pin in no range: tlmm's, %#lx", (unsigned long)GPIO_CFG(200));

	/* what a driver does through them: the touch screen's reset driven high, in the south block alone */
	tlmm_model_at(0x0f500000);
	gpio_output(33, true, PULL_NONE, 2);
	CHECK((model.cfg[33] & 1u << 9) && (model.io[33] & 2) && model.drove_wrong == 0 && model.elsewhere == 0,
	    "GPIO 33 an output, high: %#x, %#x", model.cfg[33], model.io[33]);
	CHECK(others_touched(33) == 0, "only that pin");
	pins_board = NULL;
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "a_function", a_function }, { "an_output", an_output }, { "an_input", an_input }, { "another_soc", another_soc },
		{ "in_blocks", in_blocks },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-20s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
