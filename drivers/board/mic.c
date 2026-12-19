/*
 * The microphones on a WCD938x codec, through the audio DSP. The codec's reset pin is the board's
 * mic { }, the LPASS blocks the SoC file's lpass { }. The numbers below were found on the first phone,
 * from Android's own live device tree, its mixer paths (fw-audio/android/) and the vendor's open kernel (techpack/audio: asoc/codecs/bolero/, asoc/codecs/wcd938x/,
 * soc/swr-mstr-ctrl.c, soc/pinctrl-lpi.c, dsp/q6afe.c, asoc/codecs/audio-ext-clk-up.c). Nothing
 * here happens unless boot-arg mic=N asks for it, with adsp=1 (board/adsp.c), which calls
 * hakios_mic_dsp_up() once the DSP's audio services are up.
 *
 * The main microphone under Android (mixer paths "handset-mic" = "amic1", "audio-record"): the
 * analog microphone at ADC1 of the WCD938x codec, whose samples go over SoundWire (the TX master
 * of the LPASS's digital codec, "bolero") into decimator 1 of the TX macro, out of it through the
 * codec DMA interface TX_CDC_DMA_TX_3, the AFE's port, into a stream that is read (ASM). Before any
 * of it: the LPASS's own clocks, which the DSP gives out (Android's audio-ref-clk nodes):
 *   lpass_core_hw_vote   AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, block 3 ("LPASS_HW_MACRO")
 *   lpass_audio_hw_vote  the same, block 4 ("LPASS_HW_DCODEC")
 *   tx_core_clk          AFE clock 0x30c at 19.2 MHz (qcom,codec-lpass-clk-id, -ext-clk-freq)
 *   tx_npl_clk           AFE clock 0x30d at 19.2 MHz
 * Without them the macros' registers are not to be touched at all: an access to a block without
 * its clock may hang the bus.
 *
 *   mic=1    a look: the votes and the two clocks asked for, then -- only if all four were given --
 *            the registers of the TX and VA macros, of the TX SoundWire master, of the LPASS pins
 *            the master uses and of the codec's reset pin read (nothing written to any of them);
 *            then the clocks and the votes given back
 *   mic=2    ... and the codec brought up far enough to answer on SoundWire, nothing of it set:
 *            its supplies as the boot chain leaves them (L18B and BoB are on: the codec answers; nothing
 *            of the PMICs is touched), its reset released (GPIO83 low 20 us, then high, 16 mA:
 *            msm-cdc-pinctrl's two states), the master's pins to their active state (LPASS GPIOs
 *            0, 1, 2, 14: function 1, 2 mA, slew rate 1; the clock without a pull, the data with a
 *            keeper), the TX macro's clocks as tx_macro_tx_va_mclk_enable() starts them (bolero's
 *            "fs-gen-sequence" in the VA macro, FREQ_MCLK, MCLK_CONTROL, FS_CNT_CONTROL, the
 *            SoundWire clock with a reset), the master started as swrm_runtime_resume() and
 *            swrm_master_init() start it (the frame 50 rows x 2 columns, auto-enumeration, its
 *            interrupts' masks), the codec's TX device waited for (ID 0x000d01170223, the tree's
 *            wcd938x-tx-slave) and its chip ID read over SoundWire. Then all of it undone, in reverse:
 *            the codec back in reset, the pins and registers as they were found
 *   mic=3    ... and the main microphone listened to for mic_secs seconds (default 10, at most 600)
 *            the way Android records from it: the codec set up as wcd938x_bind() and
 *            wcd938x_init_reg() set it up (its interrupts as edges, the mic biases' 2750 mV, its
 *            bias and sleep registers); the DSP's side (a stream read through our memory, ASM
 *            session 2; a device path for recording, ADM; the codec DMA port TX_CDC_DMA_TX_3, AFE
 *            port 0xB037, 48 kHz, 16 bits, one channel: decimator 1); the TX macro's decimator 1 fed
 *            from SWR_MIC0 (the mixer controls "TX DEC1 MUX" SWR_MIC, "TX SMIC MUX1" SWR_MIC0, and
 *            tx_macro_enable_dec()); "MIC BIAS1" and ADC1 in "low power" mode, "ADC1 Volume" 6 (Xiaomi's
 *            mixer paths); the SoundWire port with the bus as Android has it for its handset
 *            microphones (see datapath_on()); then the decimator unmuted after 200 ms and its
 *            filter settled after 300 ms, as tx-macro's delayed work does. Each second's level goes
 *            to the log; with rec_sound=N rec_sound_mic=1 the samples go into the recording that
 *            ./bench sound fetches. Every register write is read back (a few registers that read 0
 *            whatever is written, as on Android, are said so); any mismatch or a DSP command
 *            refused stops it all. Tests: mic_input=0 (decimator 1 fed from ZERO: exact silence),
 *            mic_adc=0 (ADC1 left off), mic_test=1 (no mic bias), mic_test=2 (ADC1's input held),
 *            mic_main=1 (the bus and ports of Android's one-microphone tables: a tone, not the room),
 *            mic_tap=1 with haptic=5 (the vibration motor from 2 s to 3 s of listening, once in a run:
 *            the motor's 175.5 Hz in the samples)
 *
 * What is asked for is given back at the end, and before the DSP is shut down (hakios_mic_dsp_down()).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <kern/kalloc.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "time.h"

static LCK_GRP_DECLARE(mic_lock_group, "hakios-mic");
static LCK_MTX_DECLARE(mic_lock, &mic_lock_group);      /* what is asked for, and given back */

static uint32_t level;
static uint32_t path_step;              /* boot-arg mic_step=1..3 (a test): stop mic=2 after that part of the path */
static volatile bool running;
static volatile bool stopping;          /* the run ends (hakios_mic_dsp_down()) */

static int say(const char *format, ...) __printflike(1, 2);

/*
 * Every line is kept as well, and all of them said again at the run's end (hakios_mic_quiesce()):
 * the log of a run keeps its beginning and its end, and this happens in between.
 */
#define KEPT_LINES              400
static char kept[KEPT_LINES][168];
static unsigned kept_count;

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	for (const char *c = line; *c != 0; c++) {
		loader_log_putc(*c);
	}
	printf("%s", line);
	strlcpy(kept[kept_count++ % KEPT_LINES], line, sizeof(kept[0]));
	return length;
}

/*
 * The step the bring-up is at, watched from a thread call (as adreno's watch is): a step that does not
 * come back -- a register access the bus never answers, a lock nobody gives back, a wait with no end --
 * leaves the log silent, and the thread in it cannot say so itself. Fixed text only, with a count of the
 * steps taken: the watcher reads them while they are written.
 */
#define WATCH_MS        10000
static const char *volatile at_step;
static volatile uint32_t step_count;
static uint64_t step_began;
static thread_call_t watch_call;

static void
step(const char *what)
{
	at_step = what;
	step_began = mach_absolute_time();
	step_count++;
	if (what != NULL) {
		say("mic: step: %s\n", what);
	}
}

static void
watch_again(void)
{
	uint64_t interval;

	nanoseconds_to_absolutetime((uint64_t)WATCH_MS * NSEC_PER_MSEC, &interval);
	thread_call_enter_delayed(watch_call, mach_absolute_time() + interval);
}

static void
watch_tick(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused)
{
	static const char *said;
	static uint32_t said_count;
	const char *at = at_step;
	uint64_t now = mach_absolute_time(), ns = 0;

	if (at != NULL && now > step_began) {
		absolutetime_to_nanoseconds(now - step_began, &ns);
		if (ns >= (uint64_t)WATCH_MS * NSEC_PER_MSEC && (at != said || step_count != said_count)) {
			said = at;
			said_count = step_count;
			say("mic: WATCHDOG: at \"%s\" for %llu ms: that step has not come back (a register access, a lock, a wait)\n", at,
			    ns / NSEC_PER_MSEC);
		}
	}
	if (running && !stopping) {
		watch_again();
	}
}

/* A line that says all went as it should: not said again in Darwin's later recordings (mic=4), where it is the same each time. */
static bool quiet;
#define note(...)       do { if (!quiet) { say(__VA_ARGS__); } } while (0)

void
hakios_mic_quiesce(void)
{
	if (kept_count == 0) {
		return;
	}
	for (const char *c = "mic: what happened in this run, again:\n"; *c != 0; c++) {
		loader_log_putc(*c);
	}
	for (unsigned i = kept_count > KEPT_LINES ? kept_count - KEPT_LINES : 0; i < kept_count; i++) {
		loader_log_putc('>');
		loader_log_putc(' ');
		const char *line = kept[i % KEPT_LINES];
		size_t length = strlen(line);

		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		if (length == 0 || line[length - 1] != '\n') {
			loader_log_putc('\n');
		}
	}
}

#define HAKIOS_MMIO_EXACT
#include "mmio.h"
#include "cmd_db.h"
#include "rpmh.h"

static bool broken;                     /* a write that did not read back: nothing more is written, all is undone */
static char last_write[120] = "nothing written";

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	value = rd(b->base + offset);
	note("mic: %s %s (%#x) = %#x\n", b->name, name, b->phys + offset, value);
	return value;
}

/*
 * A register written (and read back, unless `check' is 0: some bits clear themselves). A write that
 * does not read back as written (in the bits of `check') stops the bring-up.
 */
static bool
put(struct block *b, const char *name, uint32_t offset, uint32_t value, uint32_t check)
{
	uint32_t back;

	if (broken) {
		return false;
	}
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	snprintf(last_write, sizeof(last_write), "%#x to %s %s (%#x)", value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
	back = rd(b->base + offset);
	if ((back & check) != (value & check)) {
		say("mic: %s %s (%#x) <- %#x, but it reads %#x: STOPPING HERE\n", b->name, name, b->phys + offset, value, back);
		broken = true;
		return false;
	}
	note("mic: %s %s (%#x) <- %#x%s\n", b->name, name, b->phys + offset, value, check ? ", reads back" : "");
	return true;
}

/* only the bits of `mask' changed */
static bool
put_bits(struct block *b, const char *name, uint32_t offset, uint32_t mask, uint32_t value)
{
	uint32_t now;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	now = rd(b->base + offset);
	return put(b, name, offset, (now & ~mask) | (value & mask), mask);
}

/* ---- the DSP: votes and clocks ------------------------------------------------------------------- */

#define APR_SVC_AFE                             4
#define APR_BASIC_RSP_RESULT                    0x000110e8u
#define APR_WAIT_MS                             1000
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u
#define AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST       0x000100f4u
#define AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST   0x000100f5u
#define AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST     0x000100f6u
#define LPASS_HW_MACRO_BLOCK                    3
#define LPASS_HW_DCODEC_BLOCK                   4
#define CLOCK_TX_CORE                           0x30c
#define CLOCK_TX_NPL                            0x30d
#define CLOCK_HZ                                19200000
#define CLOCK_COUPLE_NO                         1

static bool unanswered;                 /* the last command() had no answer (the DSP may have done it all the same) */

/*
 * The DSP did not answer a request whose answer carries the handle it is given back with (a vote, our
 * memory's map, a device path): if it was done, it cannot be undone. Nothing more is asked of the DSP
 * for the microphone until the run ends, so that no more of it is left held.
 */
static bool dsp_held;

static void
held(const char *what)
{
	say("mic: %s: NO ANSWER; if the DSP did it, it cannot be given back without the answer's handle: the microphone "
	    "stays off until the run ends\n", what);
	dsp_held = true;
	broken = true;
}

static bool
command(const char *what, uint8_t service, uint32_t opcode, const void *payload, uint32_t length, uint32_t wanted,
    struct hakios_apr_answer *answer)
{
	struct hakios_apr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	unanswered = !hakios_adsp_apr(service, 0, 0, opcode, payload, length, APR_WAIT_MS, answer);
	if (unanswered) {
		say("mic: %s (opcode %#x): NO ANSWER\n", what, opcode);
		return false;
	}
	if (answer->opcode == APR_BASIC_RSP_RESULT && answer->words[0] == opcode) {
		if (answer->words[1] == 0) {
			note("mic: %s: done\n", what);
		} else {
			say("mic: %s: REFUSED: %s\n", what, hakios_apr_status_name(answer->words[1]));
		}
		return answer->words[1] == 0 && wanted == 0;
	}
	if (wanted != 0 && answer->opcode == wanted) {
		return true;
	}
	say("mic: %s: an answer not expected: opcode %#x, %u bytes: %#x %#x\n", what, answer->opcode, answer->length,
	    answer->words[0], answer->words[1]);
	return false;
}

struct afe_param {
	uint32_t module, param;
	uint16_t size, reserved;
} __attribute__((packed));

struct afe_clock_set {
	uint32_t version, id, hz;
	uint16_t attribute, root;
	uint32_t enable;
} __attribute__((packed));

static bool
afe_service_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	uint32_t *head = (uint32_t *)packet;
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	head[0] = (uint32_t)sizeof(*p) + size;          /* payload size; address 0 and handle 0: in band */
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, AFE_SVC_CMD_SET_PARAM, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

static bool
afe_clock(const char *what, uint32_t id, bool on)
{
	struct afe_clock_set clock = { 1, id, CLOCK_HZ, CLOCK_COUPLE_NO, 0, on };

	return afe_service_param(what, AFE_MODULE_CLOCK_SET, AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
}

static uint32_t vote_handle[5];
static bool voted[5], core_clock, npl_clock;

static bool
vote(uint32_t block, const char *client)
{
	struct {
		uint32_t block;
		char client[8];
	} __attribute__((packed)) request = { block, { 0 } };
	struct hakios_apr_answer answer;
	char what[80];

	strlcpy(request.client, client, sizeof(request.client));
	snprintf(what, sizeof(what), "the LPASS's vote for block %u (\"%s\")", block, client);
	if (!command(what, APR_SVC_AFE, AFE_CMD_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, &request, sizeof(request),
	    AFE_CMD_RSP_REMOTE_LPASS_CORE_HW_VOTE_REQUEST, &answer)) {
		if (unanswered) {
			held(what);
		}
		return false;
	}
	vote_handle[block] = answer.words[0];
	voted[block] = true;
	say("mic: %s: given, handle %u\n", what, vote_handle[block]);
	return true;
}

static void
devote(uint32_t block)
{
	uint32_t request[2] = { block, vote_handle[block] };
	char what[64];

	if (!voted[block]) {
		return;
	}
	snprintf(what, sizeof(what), "the LPASS's vote for block %u, given back", block);
	(void)command(what, APR_SVC_AFE, AFE_CMD_REMOTE_LPASS_CORE_HW_DEVOTE_REQUEST, request, sizeof(request), 0, NULL);
	voted[block] = false;
}

static bool
clocks_on(void)
{
	if (!vote(LPASS_HW_MACRO_BLOCK, "LPASS_HW_MACRO") || !vote(LPASS_HW_DCODEC_BLOCK, "LPASS_HW_DCODEC")) {
		return false;
	}
	/*
	 * Each clock taken before it is asked for: one the DSP did not answer for may be on all the same,
	 * and is turned off with the rest (an off for one that is not on is refused, and no harm)
	 */
	core_clock = true;
	if (!afe_clock("the TX macro's core clock (0x30c) at 19.2 MHz, on", CLOCK_TX_CORE, true)) {
		return false;
	}
	npl_clock = true;
	return afe_clock("the TX macro's NPL clock (0x30d) at 19.2 MHz, on", CLOCK_TX_NPL, true);
}

static void
clocks_off(void)
{
	if (npl_clock) {
		(void)afe_clock("the TX macro's NPL clock, off", CLOCK_TX_NPL, false);
		npl_clock = false;
	}
	if (core_clock) {
		(void)afe_clock("the TX macro's core clock, off", CLOCK_TX_CORE, false);
		core_clock = false;
	}
	devote(LPASS_HW_DCODEC_BLOCK);
	devote(LPASS_HW_MACRO_BLOCK);
}

/* ---- the blocks, read ------------------------------------------------------------------------------ */

/* (where each is: the SoC file's lpass { }, at the start) */
static struct block tx_macro = { "the TX macro", 0, 0x1000 };
static struct block va_macro = { "the VA macro", 0, 0x1000 };
static struct block tx_swr = { "the TX SoundWire master", 0, 0x2000 };
static struct block tx_hctl = { "the TX SoundWire master's HCTL", 0, 0x1000 };        /* the page of its register ... */
#define HCTL                    (hakios_board()->lpass.tx_swr_hctl & 0xfffu)            /* ... and where in it that is */
static struct block lpi = { "the LPASS pins", 0, 0x10000 };
static struct block tlmm = { "the pin controller", 0, 0x100000 };       /* where: the SoC file's pins { }, at the start */
#define HAKIOS_TLMM tlmm.base
#include "tlmm.h"                       /* a pin's offset, in the tile the SoC file puts it in */
/* the TX SoundWire's pins (the SoC file's lpass { } swr-tx-pins): the clock without a pull, the data lines pulled down */
#define SWR_PINS                (hakios_board()->lpass.swr_tx_pin_count)
#define SWR_PIN(i)              ((unsigned)hakios_board()->lpass.swr_tx_pins[i])
#define SWR_SLEW_BIT(i)         ((unsigned)hakios_board()->lpass.swr_tx_slew[i])
#define SWR_PULL(i)             ((i) == 0 ? 0u : 2u)

/* The codec's reset: which of the SoC's pins it is on is the board's mic { } (the codec node's reset-gpios). */
#define RESET_PIN               ((uint32_t)hakios_board()->mic.codec_reset)
#define TLMM_CFG_RESET          ((uint32_t)tlmm_pin_offset(RESET_PIN))
#define TLMM_IO_RESET           (TLMM_CFG_RESET + 4u)

/* "gpio83 " and what is said of it (for one line at a time: the text is the last asked for) */
static const char *
reset_name(const char *what)
{
	static char name[64];

	snprintf(name, sizeof(name), "gpio%u %s", RESET_PIN, what);
	return name;
}

static void
look(void)
{
	static const struct { const char *name; uint32_t offset; } tx[] = {
		{ "MCLK_CONTROL", 0x000 }, { "FS_CNT_CONTROL", 0x004 }, { "SWR_CONTROL", 0x008 }, { "TOP_CFG0", 0x080 },
		{ "SWR_CTRL", 0x088 }, { "FREQ_MCLK", 0x090 }, { "SWR_AMIC0_CTL", 0x0d0 }, { "SWR_AMIC1_CTL", 0x0d4 },
	}, va[] = {
		{ "MCLK_CONTROL", 0x000 }, { "FS_CNT_CONTROL", 0x004 }, { "TOP_CFG0", 0x080 },
	}, swr[] = {
		{ "COMP_HW_VERSION", 0x000 }, { "COMP_CFG", 0x004 }, { "COMP_STATUS", 0x014 }, { "COMP_PARAMS", 0x100 },
		{ "COMP_MASTER_ID", 0x104 }, { "INTERRUPT_STATUS", 0x200 }, { "ENUMERATOR_CFG", 0x500 },
		{ "ENUMERATOR_STATUS", 0x504 }, { "MCP_FRAME_CTRL_BANK0", 0x101c }, { "MCP_BUS_CTRL", 0x1044 },
		{ "MCP_CFG", 0x1048 }, { "MCP_STATUS", 0x104c }, { "MCP_SLV_STATUS", 0x1090 },
	};
	for (size_t i = 0; i < sizeof(tx) / sizeof(tx[0]); i++) {
		(void)get(&tx_macro, tx[i].name, tx[i].offset);
	}
	for (size_t i = 0; i < sizeof(va) / sizeof(va[0]); i++) {
		(void)get(&va_macro, va[i].name, va[i].offset);
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		char name[48];

		snprintf(name, sizeof(name), "gpio%u config (SoundWire TX)", SWR_PIN(i));
		(void)get(&lpi, name, 0x1000 * SWR_PIN(i));
		snprintf(name, sizeof(name), "gpio%u in/out", SWR_PIN(i));
		(void)get(&lpi, name, 0x1000 * SWR_PIN(i) + 4);
	}
	(void)get(&tlmm, reset_name("config (the codec's reset)"), TLMM_CFG_RESET);
	(void)get(&tlmm, reset_name("in/out"), TLMM_IO_RESET);
	/* (last: the master is a block of its own, and not yet known; with its version above 1.5.1 the votes are all it needs) */
	for (size_t i = 0; i < sizeof(swr) / sizeof(swr[0]); i++) {
		(void)get(&tx_swr, swr[i].name, swr[i].offset);
	}
	(void)get(&tx_hctl, "HCTL", HCTL);
}

/*
 * The codec's supplies as Android switches them (its audio overlay: cdc-vdd-rxtx, cdc-vddio and
 * cdc-vdd-buck on S4A at 1.8 V, cdc-vdd-mic-bias on BOB at 3.296 V): their RPMh resources are looked
 * up in the command database and asked for -- voltage, enable, an automatic mode. The boot chain may
 * have left them on; asking for the same changes nothing, and a rail that was off is then on.
 */
#define VRM_VOLTAGE             0x0
#define VRM_ENABLE              0x4
#define VRM_MODE                0x8
#define VRM_MODE_AUTO           6               /* PMIC5_SMPS_MODE_AUTO and PMIC5_BOB_MODE_AUTO */

#ifndef FAKEKERNEL_H
static const struct cmd_db_header *supply_db;

static uint32_t
supply_resource(const char *name)
{
	uint16_t levels[16];
	unsigned count = 0;

	if (supply_db == NULL) {
		supply_db = (const struct cmd_db_header *)ml_io_map_wcomb(hakios_board()->rpmh.cmd_db,
		    hakios_board()->rpmh.cmd_db_size);
	}
	return hakios_cmd_db_levels(supply_db, hakios_board()->rpmh.cmd_db_size, name, levels, 16, &count);
}

static bool
codec_supplies(void)
{
	static const struct { const char *name; uint32_t mv; } wanted[] = {
		{ "smpa4", 1800 },      /* S4A: vdd-rxtx, vddio, vdd-buck */
		{ "bobc1", 3296 },      /* BOB: the microphone bias */
	};
	uint32_t addresses[6], values[6];
	unsigned n = 0;
	const char *problem;
	static vm_offset_t rsc;         /* the sequencer, mapped (it is registers: a physical address faults) */

	step("the codec's supplies (S4A and BOB, as Android switches them)");
	if (rsc == 0) {
		rsc = ml_io_map(hakios_board()->rpmh.rsc, 0x10000);
	}
	if (rsc == 0) {
		say("mic: the RPMh sequencer at %#x cannot be mapped\n", hakios_board()->rpmh.rsc);
		return false;
	}
	for (size_t i = 0; i < sizeof(wanted) / sizeof(wanted[0]); i++) {
		uint32_t base = supply_resource(wanted[i].name);

		if (base == 0) {
			say("mic: RPMh has no \"%s\" (the codec's supply)\n", wanted[i].name);
			continue;
		}
		say("mic: RPMh has \"%s\" at %#x: %u mV, on\n", wanted[i].name, base, wanted[i].mv);
		addresses[n] = base + VRM_VOLTAGE;
		values[n++] = wanted[i].mv;
		addresses[n] = base + VRM_ENABLE;
		values[n++] = 1;
		addresses[n] = base + VRM_MODE;
		values[n++] = VRM_MODE_AUTO;
	}
	if (n == 0) {
		return false;
	}
	problem = hakios_rpmh_send_shared(rsc, hakios_board()->rpmh.tcs_offset, addresses, values, n, false);
	say("mic: the supplies asked for (%u writes): %s\n", n, problem ? problem : "RPMh said done");
	return problem == NULL;
}
#endif /* !FAKEKERNEL_H */

/* ---- the codec's reset, the master's pins ------------------------------------------------------------ */

static uint32_t found_reset_cfg, found_reset_io;
static bool reset_taken;

static bool
reset_release(void)
{
	if (tlmm.base == 0) {
		tlmm.base = ml_io_map(tlmm.phys, tlmm.size);
	}
	found_reset_cfg = rd(tlmm.base + TLMM_CFG_RESET);
	found_reset_io = rd(tlmm.base + TLMM_IO_RESET);
	reset_taken = true;
	/* the sleep state: gpio, 16 mA, no pull, output low; 20 us; the active state: output high */
	if (!put(&tlmm, reset_name("out (the codec's reset)"), TLMM_IO_RESET, 0, 2) ||
	    !put(&tlmm, reset_name("config: gpio, 16 mA, no pull, output"), TLMM_CFG_RESET, 0x3c0, 0x3ff)) {
		return false;
	}
	spin_us(30);
	if (!put(&tlmm, reset_name("out: high (the codec out of reset)"), TLMM_IO_RESET, 2, 2)) {
		return false;
	}
	spin_us(30);
	return true;
}

static void
reset_restore(void)
{
	if (!reset_taken) {
		return;
	}
	broken = false;         /* (putting back is done whatever went before) */
	(void)put(&tlmm, reset_name("out: low (the codec in reset)"), TLMM_IO_RESET, 0, 2);
	(void)put(&tlmm, reset_name("config, as it was found"), TLMM_CFG_RESET, found_reset_cfg, 0x3ff);
	(void)put(&tlmm, reset_name("out, as it was found"), TLMM_IO_RESET, found_reset_io & 2, 2);
	reset_taken = false;
}

static struct block lpi_slew = { "the LPASS pins' slew rates", 0, 0x1000 };     /* where: the SoC file's lpass { } */
static uint32_t found_pin_cfg[4], found_pin_dir[4], found_slew, slew_mask;   /* (the slew bits the pins have) */
static bool pins_taken;

/* where each block is: the SoC file's pins { } and lpass { } */
static void
blocks_from_board(void)
{
	tlmm.phys = hakios_board()->pins.tlmm;
	tlmm.size = (uint32_t)tlmm_size();      /* from the west block to the last one the SoC file names */
	tx_macro.phys = hakios_board()->lpass.tx_macro;
	va_macro.phys = hakios_board()->lpass.va_macro;
	tx_swr.phys = hakios_board()->lpass.tx_swr;
	tx_hctl.phys = hakios_board()->lpass.tx_swr_hctl & ~0xfffu;
	lpi.phys = hakios_board()->lpass.lpi;
	lpi_slew.phys = hakios_board()->lpass.lpi_slew;
}

static bool
pins_on(void)
{
	uint32_t slew;

	if (lpi.base == 0) {
		lpi.base = ml_io_map(lpi.phys, lpi.size);
	}
	if (lpi_slew.base == 0) {
		lpi_slew.base = ml_io_map(lpi_slew.phys, lpi_slew.size);
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		found_pin_cfg[i] = rd(lpi.base + 0x1000 * SWR_PIN(i));
		found_pin_dir[i] = rd(lpi.base + 0x1000 * SWR_PIN(i) + 4);
	}
	found_slew = rd(lpi_slew.base);
	pins_taken = true;
	slew = found_slew;
	for (unsigned i = 0; i < SWR_PINS; i++) {
		slew = (slew & ~(3u << SWR_SLEW_BIT(i))) | (1u << SWR_SLEW_BIT(i));
		slew_mask |= 3u << SWR_SLEW_BIT(i);
	}
	if (!put(&lpi_slew, "slew rates: 1 for the SoundWire's pins", 0, slew, slew_mask)) {
		return false;
	}
	for (unsigned i = 0; i < SWR_PINS; i++) {
		/* [1:0] pull, [5:2] function, [8:6] drive (mA / 2 - 1), [9] output: function 1, 2 mA, not an output */
		uint32_t cfg = (found_pin_cfg[i] & ~0x3ffu) | SWR_PULL(i) | 1u << 2;

		if (!put(&lpi, i == 0 ? "the SoundWire TX clock's pin" : "a SoundWire TX data pin", 0x1000 * SWR_PIN(i), cfg, 0x3ff) ||
		    !put(&lpi, "its direction: in", 0x1000 * SWR_PIN(i) + 4, 0, 2)) {
			return false;
		}
	}
	return true;
}

static void
pins_restore(void)
{
	if (!pins_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < SWR_PINS; i++) {
		(void)put(&lpi, "a pin, as it was found", 0x1000 * SWR_PIN(i), found_pin_cfg[i], 0x3ff);
		(void)put(&lpi, "its direction, as it was found", 0x1000 * SWR_PIN(i) + 4, found_pin_dir[i], 2);
	}
	(void)put(&lpi_slew, "slew rates, as they were found", 0, found_slew, slew_mask);
	pins_taken = false;
}

/* ---- the TX macro's clocks, the SoundWire master ----------------------------------------------------- */

#define TX_MCLK_CONTROL         0x000
#define TX_FS_CNT_CONTROL       0x004
#define TX_SWR_CONTROL          0x008
#define TX_FREQ_MCLK            0x090
#define VA_MCLK_CONTROL         0x000
#define VA_FS_CNT_CONTROL       0x004
#define VA_TOP_CFG0             0x080

#define SWRM_COMP_CFG                   0x0004
#define SWRM_COMP_SW_RESET              0x0008
#define SWRM_COMP_STATUS                0x0014
#define SWRM_INTERRUPT_EN               0x0204
#define SWRM_INTERRUPT_CLEAR            0x0208
#define SWRM_CPU1_INTERRUPT_EN          0x0210
#define SWRM_CMD_FIFO_WR_CMD            0x0300
#define SWRM_CMD_FIFO_RD_CMD            0x0304
#define SWRM_CMD_FIFO_CMD               0x0308
#define SWRM_CMD_FIFO_STATUS            0x030c
#define SWRM_CMD_FIFO_CFG               0x0314
#define SWRM_CMD_FIFO_RD_FIFO           0x0318
#define SWRM_ENUMERATOR_CFG             0x0500
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_1(m) (0x0530 + 0x8 * (m))
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_2(m) (0x0534 + 0x8 * (m))
#define SWRM_MCP_FRAME_CTRL_BANK0       0x101c
#define SWRM_MCP_BUS_CTRL               0x1044
#define SWRM_MCP_CFG                    0x1048
#define SWRM_MCP_SLV_STATUS             0x1090
#define SWRM_INTERRUPT_STATUS_MASK      0x1fdfd
#define SWR_BUS_HZ                      9600000         /* MCLK_FREQ: FREQ_MCLK 1 is 9.6 MHz */
#define SWR_ROWS                        50
#define SWR_COLUMNS                     2
#define SWR_FRAME_SYNC_HZ               4000
#define CODEC_TX_ID                     0x000d01170223ull       /* the tree's wcd938x-tx-slave */
#define SWRS_SCP_INT_STATUS_MASK_1      0x41

static bool tx_clocks_taken, master_taken, hctl_taken;
static uint32_t found_hctl;
static uint8_t read_id = 0;

static bool
tx_clocks_on(void)
{
	tx_clocks_taken = true;
	/* bolero_clk_rsc_fs_gen_request(): the tree's qcom,fs-gen-sequence, register, mask, value */
	return put_bits(&va_macro, "MCLK_CONTROL (fs-gen)", VA_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen)", VA_FS_CNT_CONTROL, 0x03, 0x03) &&
	       put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen)", VA_FS_CNT_CONTROL, 0x03, 0x01) &&
	       put_bits(&va_macro, "TOP_CFG0 (fs-gen)", VA_TOP_CFG0, 0x02, 0x02) &&
	       /*
	        * tx_macro_mclk_enable(): "9.6 MHz MCLK" -- written as Android writes it; on the phone it reads
	        * 0 back whether the macro's clock runs or not (Android never reads it)
	        */
	       put(&tx_macro, "FREQ_MCLK: 9.6 MHz (it reads 0 back whatever is written)", TX_FREQ_MCLK, 1, 0) &&
	       put_bits(&tx_macro, "MCLK_CONTROL: on", TX_MCLK_CONTROL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "FS_CNT_CONTROL: on", TX_FS_CNT_CONTROL, 0x01, 0x01) &&
	       /* tx_macro_tx_va_mclk_enable(): the SoundWire clock, with the first reset */
	       put_bits(&tx_macro, "SWR_CONTROL: reset", TX_SWR_CONTROL, 0x02, 0x02) &&
	       put_bits(&tx_macro, "SWR_CONTROL: clock on", TX_SWR_CONTROL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "SWR_CONTROL: reset over", TX_SWR_CONTROL, 0x02, 0x00);
}

static void
tx_clocks_off(void)
{
	if (!tx_clocks_taken) {
		return;
	}
	broken = false;
	(void)put_bits(&tx_macro, "SWR_CONTROL: clock off", TX_SWR_CONTROL, 0x01, 0x00);
	(void)put_bits(&tx_macro, "FS_CNT_CONTROL: off", TX_FS_CNT_CONTROL, 0x01, 0x00);
	(void)put_bits(&tx_macro, "MCLK_CONTROL: off", TX_MCLK_CONTROL, 0x01, 0x00);
	(void)put(&tx_macro, "FREQ_MCLK: as at reset", TX_FREQ_MCLK, 0, 0);
	(void)put_bits(&va_macro, "TOP_CFG0 (fs-gen off)", VA_TOP_CFG0, 0x02, 0x00);
	(void)put_bits(&va_macro, "FS_CNT_CONTROL (fs-gen off)", VA_FS_CNT_CONTROL, 0x03, 0x00);
	(void)put_bits(&va_macro, "MCLK_CONTROL (fs-gen off)", VA_MCLK_CONTROL, 0x01, 0x00);
	tx_clocks_taken = false;
}

static uint32_t
swr_rd(uint32_t offset)
{
	if (tx_swr.base == 0) {
		tx_swr.base = ml_io_map(tx_swr.phys, tx_swr.size);
	}
	return rd(tx_swr.base + offset);
}

static bool
master_on(void)
{
	uint32_t ssp = SWR_BUS_HZ * 2 / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ), cfg;
	uint32_t version = swr_rd(0);           /* COMP_HW_VERSION */
	bool linked = false;

	master_taken = true;
	/* "SW workaround to gate hw_ctl for SWR version >= 1.6": alioth's master is 1.5.1 (0x1050001), without HCTL */
	if (version >= 0x1060000) {
		if (tx_hctl.base == 0) {
			tx_hctl.base = ml_io_map(tx_hctl.phys, tx_hctl.size);
		}
		found_hctl = rd(tx_hctl.base + HCTL);
		hctl_taken = true;
		if (!put(&tx_hctl, "HCTL: bit 1 cleared", HCTL, found_hctl & ~2u, 0x3)) {
			return false;
		}
		spin_us(505);
	} else {
		say("mic: the SoundWire master is version %#x: no HCTL workaround (that is for 1.6 and later)\n", version);
	}
	/* swrm_runtime_resume(): the reset written twice, as it does */
	if (!put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) || !put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) ||
	    !put(&tx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 1, 0)) {
		return false;
	}
	/* swrm_master_init() */
	cfg = (swr_rd(SWRM_MCP_CFG) & ~0x3e0000u) | 0x1fu << 17;
	if (!put(&tx_swr, "MCP_FRAME_CTRL_BANK0: 50 rows, 2 columns", SWRM_MCP_FRAME_CTRL_BANK0, 1u << 3 | 0u | (ssp - 1) << 16,
	    0xffffffff) ||
	    !put(&tx_swr, "ENUMERATOR_CFG: auto", SWRM_ENUMERATOR_CFG, 1, 1) ||
	    !put(&tx_swr, "MCP_CFG: 31 pings", SWRM_MCP_CFG, cfg, 0x3e0000) ||
	    !put(&tx_swr, "CMD_FIFO_CFG: 3 retries", SWRM_CMD_FIFO_CFG, 3, 0xff) ||
	    !put(&tx_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 2, 0) ||
	    !put(&tx_swr, "COMP_CFG: interrupts as pulses", SWRM_COMP_CFG, 2, 0) ||
	    !put(&tx_swr, "INTERRUPT_CLEAR", SWRM_INTERRUPT_CLEAR, 0xffffffff, 0) ||
	    !put(&tx_swr, "INTERRUPT_EN", SWRM_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&tx_swr, "CPU1_INTERRUPT_EN", SWRM_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) ||
	    !put(&tx_swr, "COMP_CFG: on", SWRM_COMP_CFG, 3, 0)) {
		return false;
	}
	for (int i = 0; i < 100 && !linked; i++) {
		linked = swr_rd(SWRM_COMP_STATUS) & 1;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic: the SoundWire link %s (COMP_STATUS %#x)\n", linked ? "IS UP" : "DID NOT COME UP", swr_rd(SWRM_COMP_STATUS));
	if (!linked) {
		return false;
	}
	return put(&tx_swr, "CMD_FIFO_CFG: | 0x80000000", SWRM_CMD_FIFO_CFG, swr_rd(SWRM_CMD_FIFO_CFG) | 0x80000000u, 0);
}

static void
master_off(void)
{
	if (!master_taken) {
		return;
	}
	broken = false;
	(void)put(&tx_swr, "COMP_CFG: off", SWRM_COMP_CFG, 0, 0);
	(void)put(&tx_swr, "INTERRUPT_EN: none", SWRM_INTERRUPT_EN, 0, 0);
	(void)put(&tx_swr, "CPU1_INTERRUPT_EN: none", SWRM_CPU1_INTERRUPT_EN, 0, 0);
	(void)put(&tx_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0);
	if (hctl_taken) {
		(void)put(&tx_hctl, "HCTL, as it was found", HCTL, found_hctl, 0x3);
		hctl_taken = false;
	}
	master_taken = false;
}

/* A command to a device on the bus (SWR_REG_VAL_PACK): a register written. */
static bool
swr_write(uint8_t device, uint16_t reg, uint8_t value, uint8_t id)
{
	uint32_t command = reg | (uint32_t)id << 16 | (uint32_t)device << 20 | (uint32_t)value << 24;

	for (int i = 0; i < 20 && ((swr_rd(SWRM_CMD_FIFO_STATUS) >> 8) & 0x1f) >= 16; i++) {
		spin_us(500);
	}
	snprintf(last_write, sizeof(last_write), "SoundWire: device %u register %#x <- %#x", device, reg, value);
	wr(tx_swr.base + SWRM_CMD_FIFO_WR_CMD, command);
	spin_us(155);
	return true;
}

/* ... and one read: false if the answer does not come (or is not this command's) */
static bool
swr_read(uint8_t device, uint16_t reg, uint8_t *value)
{
	uint32_t answer = 0;

	read_id = read_id < 14 ? read_id + 1 : 0;
	wr(tx_swr.base + SWRM_CMD_FIFO_RD_CMD, reg | (uint32_t)read_id << 16 | (uint32_t)device << 20 | 1u << 24);
	spin_us(255);
	for (int tries = 0; tries < 4; tries++) {
		for (int i = 0; i < 20 && ((swr_rd(SWRM_CMD_FIFO_STATUS) >> 16) & 0x1f) == 0; i++) {
			spin_us(500);
		}
		answer = swr_rd(SWRM_CMD_FIFO_RD_FIFO);
		if (((answer >> 8) & 0xf) == read_id) {
			*value = (uint8_t)answer;
			return true;
		}
		spin_us(505);
	}
	say("mic: SoundWire: device %u register %#x: no answer (fifo %#x, last %#x)\n", device, reg, swr_rd(SWRM_CMD_FIFO_STATUS),
	    answer);
	return false;
}

static uint8_t codec_device;

/* the codec's TX device, enumerated: its device number, 0 if it did not show up */
static uint8_t
codec_wait(void)
{
	for (int waited = 0; waited < 200; waited++) {
		for (uint8_t d = 1; d <= 11; d++) {
			uint64_t id = (uint64_t)swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 | swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));
			uint32_t status = (swr_rd(SWRM_MCP_SLV_STATUS) >> (2 * d)) & 3;

			if ((id & 0xffffffffffffull) == CODEC_TX_ID && (status == 1 || status == 2)) {
				say("mic: the codec's TX device is device %u on the bus (ID %#llx, status %u) after %d ms\n", d,
				    id & 0xffffffffffffull, status, waited);
				return d;
			}
		}
		sleep_ms(1);
	}
	say("mic: the codec's TX device did not show up; the master has seen:\n");
	for (uint8_t d = 1; d <= 11; d++) {
		uint64_t id = (uint64_t)swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d)) << 32 | swr_rd(SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));

		if (id != 0) {
			say("mic:   device %u: ID %#llx\n", d, id);
		}
	}
	say("mic:   slave status %#x\n", swr_rd(SWRM_MCP_SLV_STATUS));
	return 0;
}

static void
codec_look(void)
{
	static const struct { const char *name; uint16_t reg; } regs[] = {
		{ "DIGITAL_CHIP_ID0", 0x3401 }, { "DIGITAL_CHIP_ID1", 0x3402 }, { "DIGITAL_CHIP_ID2", 0x3403 },
		{ "DIGITAL_CHIP_ID3", 0x3404 }, { "SCP DEVICE_ID_0", 0x0050 }, { "SCP DEVICE_ID_1", 0x0051 },
	};

	for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint8_t value;

		if (swr_read(codec_device, regs[i].reg, &value)) {
			say("mic: the codec's %s (%#x) = %#x\n", regs[i].name, regs[i].reg, value);
		}
	}
}

/* ---- mic=3: the codec set up as Android sets it up for the main microphone ----------------------------- */

#define WCD_ANA_BIAS                    0x3001
#define WCD_ANA_TX_CH1                  0x300e
#define WCD_ANA_TX_CH2                  0x300f
#define WCD_ANA_TX_CH4                  0x3011
#define WCD_ANA_MICB1                   0x3022
#define WCD_ANA_MICB2                   0x3023
#define WCD_ANA_MICB3                   0x3025
#define WCD_ANA_MICB4                   0x3026
#define WCD_BIAS_VBG_FINE_ADJ           0x3029
#define WCD_MICB1_TEST_CTL_1            0x306b
#define WCD_MICB1_TEST_CTL_2            0x306c
#define WCD_MICB2_TEST_CTL_1            0x306e
#define WCD_MICB2_TEST_CTL_2            0x306f
#define WCD_MICB3_TEST_CTL_1            0x3071
#define WCD_MICB3_TEST_CTL_2            0x3072
#define WCD_MICB4_TEST_CTL_1            0x3074
#define WCD_MICB4_TEST_CTL_2            0x3075
#define WCD_TX_3_4_TEST_BLK_EN2         0x308f
#define WCD_HPH_REFBUFF_UHQA_CTL        0x30dd
#define WCD_HPH_SURGE_HPHLR_SURGE_EN    0x30e2
#define WCD_SLEEP_CTL                   0x3103
#define WCD_LDORXTX_CONFIG              0x312a
#define WCD_HPH_NEW_INT_RDAC_GAIN_CTL   0x3132
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_L  0x3140
#define WCD_HPH_NEW_INT_RDAC_HD2_CTL_R  0x3141
#define WCD_TXFE_ICTRL_STG2MAIN_ULP     0x31df
#define WCD_TXFE_ICTRL_STG2CASC_ULP     0x31e1
#define WCD_SWR_TX_CLK_RATE             0x3405
#define WCD_CDC_ANA_CLK_CTL             0x3408
#define WCD_CDC_DIG_CLK_CTL             0x3409
#define WCD_CDC_TX_ANA_MODE_0_1         0x3410
#define WCD_CDC_ANA_TX_CLK_CTL          0x3417
#define WCD_CDC_REQ_CTL                 0x3457
#define WCD_CDC_DMIC_CTL                0x345b
#define WCD_INTR_LEVEL_0                0x3474
#define WCD_EFUSE_REG_30                0x34ce
#define WCD_TX_REQ_FB_CTL_0             0x34d0
#define WCD_TX_NEW_AMIC_MUX_CFG         0x3127
#define WCD_CDC_TX_ANA_MODE_2_3         0x3411
#define SWRS_SCP_CONTROL                0x0044
#define SWRS_SCP_FRAME_CTRL_BANK(m)     (0x0060 + 0x10 * (m))
#define SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(m) (0x00e0 + 0x10 * (m))
#define SWRS_DP_CHANNEL_ENABLE_BANK(n, m) (0x120 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_SAMPLE_CONTROL_1_BANK(n, m) (0x122 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_SAMPLE_CONTROL_2_BANK(n, m) (0x123 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_OFFSET_CONTROL_1_BANK(n, m) (0x124 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_OFFSET_CONTROL_2_BANK(n, m) (0x125 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_LANE_CONTROL_BANK(n, m) (0x128 + 0x100 * (n) + 0x10 * (m))
#define SWRS_DP_BLOCK_CTRL1(n)          (0x103 + 0x100 * (n))     /* the port's word length, bits - 1 (not banked) */
#define SWRS_DP_PREPARE_STATUS(n)       (0x104 + 0x100 * (n))     /* the port's prepare handshake (not banked) */
#define SWRS_DP_PREPARE_CTRL(n)         (0x105 + 0x100 * (n))
#define SWRM_MCP_STATUS                 0x104c
#define SWRM_INTERRUPT_STATUS           0x0200
#define SWRM_MCP_FRAME_CTRL_BANK(m)     (0x101c + 0x40 * (m))
#define SWRM_DP_PORT_CTRL_BANK(n, m)    (0x1024 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_PORT_CTRL_2_BANK(n, m)  (0x1028 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_PORT_HCTRL_BANK(n, m)   (0x1034 + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_SAMPLECTRL2_BANK(n, m)  (0x103c + 0x100 * (n) + 0x40 * (m))
#define SWRM_DP_BLOCK_CTRL_1(n)         (0x112c + 0x100 * ((n) - 1))   /* the master's word length, bits - 1 (not banked) */

static uint8_t write_id;

/* a register of the codec's (device codec_device on the bus) written and, unless `check' is 0, read back */
static bool
codec_put(uint16_t reg, uint8_t value, uint8_t check)
{
	uint8_t back = 0;

	if (broken) {
		return false;
	}
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, reg, value, write_id);
	if (check == 0) {
		note("mic: the codec's 0x%04x <- 0x%02x\n", reg, value);
		return true;
	}
	if (!swr_read(codec_device, reg, &back) || (back & check) != (value & check)) {
		say("mic: the codec's 0x%04x <- 0x%02x, but it reads 0x%02x: STOPPING HERE\n", reg, value, back);
		broken = true;
		return false;
	}
	note("mic: the codec's 0x%04x <- 0x%02x, reads back\n", reg, value);
	return true;
}

static bool
codec_bits(uint16_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0;

	if (broken || !swr_read(codec_device, reg, &now)) {
		broken = true;
		return false;
	}
	return (now & mask) == (value & mask) || codec_put(reg, (uint8_t)((now & ~mask) | (value & mask)), mask);
}

/* a command to all devices on the bus (device 15, command id 15: Android's broadcasts) */
static void
broadcast(uint16_t reg, uint8_t value)
{
	swr_write(0xf, reg, value, 0xf);
	note("mic: SoundWire, to all: 0x%04x <- 0x%02x\n", reg, value);
	sleep_ms(10);           /* ("10 ms for the broadcast to complete", swrm_cmd_fifo_wr_cmd()) */
}

/* to all devices, with an ordinary command id (swrm_cmd_fifo_wr_cmd(..., 0xF, 0x00, ...)) */
static void
to_all(uint16_t reg, uint8_t value)
{
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(0xf, reg, value, write_id);
	note("mic: SoundWire, to all: 0x%04x <- 0x%02x\n", reg, value);
}

/* wcd938x_bind(), wcd938x_set_micbias_data(), wcd938x_init_reg() */
static bool
codec_init(void)
{
	uint8_t efuse = 0;
	/* the tree's qcom,cdc-micbias1..4-mv: 2750 mV, (2750 - 1000) / 50 */
	const uint8_t vout = (2750 - 1000) / 50;

	if (!codec_put(WCD_INTR_LEVEL_0, 0, 0xff) || !codec_put(WCD_INTR_LEVEL_0 + 1, 0, 0xff) ||
	    !codec_put(WCD_INTR_LEVEL_0 + 2, 0, 0xff) ||
	    !codec_bits(WCD_ANA_MICB1, 0x3f, vout) || !codec_bits(WCD_ANA_MICB2, 0x3f, vout) ||
	    !codec_bits(WCD_ANA_MICB3, 0x3f, vout) || !codec_bits(WCD_ANA_MICB4, 0x3f, vout) ||
	    !codec_bits(WCD_SLEEP_CTL, 0x0e, 0x0e) || !codec_bits(WCD_SLEEP_CTL, 0x80, 0x80)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_SLEEP_CTL, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(1);
	if (!codec_bits(WCD_LDORXTX_CONFIG, 0x10, 0x00) || !codec_bits(WCD_BIAS_VBG_FINE_ADJ, 0xf0, 0x80) ||
	    !codec_bits(WCD_ANA_BIAS, 0x80, 0x80) || !codec_bits(WCD_ANA_BIAS, 0x40, 0x40)) {
		return false;
	}
	sleep_ms(10);
	if (!codec_bits(WCD_ANA_BIAS, 0x40, 0x00) || !codec_bits(WCD_HPH_NEW_INT_RDAC_GAIN_CTL, 0xf0, 0x00) ||
	    !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_L, 0x1f, 0x15) || !codec_bits(WCD_HPH_NEW_INT_RDAC_HD2_CTL_R, 0x1f, 0x15) ||
	    !codec_bits(WCD_HPH_REFBUFF_UHQA_CTL, 0xc0, 0x80) || !codec_bits(WCD_CDC_DMIC_CTL, 0x02, 0x02) ||
	    !codec_bits(WCD_TXFE_ICTRL_STG2CASC_ULP, 0xff, 0x14) || !codec_bits(WCD_TXFE_ICTRL_STG2MAIN_ULP, 0x1f, 0x08) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0, 0xff, 0x55) || !codec_bits(WCD_TX_REQ_FB_CTL_0 + 1, 0xff, 0x44) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0 + 2, 0xff, 0x11) || !codec_bits(WCD_TX_REQ_FB_CTL_0 + 3, 0xff, 0x00) ||
	    !codec_bits(WCD_TX_REQ_FB_CTL_0 + 4, 0xff, 0x00) ||
	    !codec_bits(WCD_MICB1_TEST_CTL_1, 0xe0, 0xe0) || !codec_bits(WCD_MICB2_TEST_CTL_1, 0xe0, 0xe0) ||
	    !codec_bits(WCD_MICB3_TEST_CTL_1, 0xe0, 0xe0) || !codec_bits(WCD_MICB4_TEST_CTL_1, 0xe0, 0xe0) ||
	    !codec_bits(WCD_TX_3_4_TEST_BLK_EN2, 0x01, 0x00) || !swr_read(codec_device, WCD_EFUSE_REG_30, &efuse) ||
	    !codec_bits(WCD_SLEEP_CTL, 0x0e, (uint8_t)((efuse & 0x07) << 1)) ||
	    !codec_bits(WCD_HPH_SURGE_HPHLR_SURGE_EN, 0xc0, 0x00)) {
		return false;
	}
	say("mic: the codec is set up as wcd938x_init_reg() sets it up (efuse 30: %#x)\n", efuse);
	return true;
}

/*
 * The bus and ADC1's data port as Android has them while the phone records from its handset
 * microphones (the HAL's "handset-mic" = "handset-dmic-endfire": ADC1, the main microphone, and
 * ADC4, the top one, both in "low power" mode). With two ADCs on, wcd938x_codec_enable_adc() asks
 * for twice an ADC's 4.8 MHz, 9.6 MHz, and swr-mstr-ctrl adds its ports' rates up to the same: the
 * bus at 9.6 MHz (MCLK / 1), the frame 50 rows x 16 columns, the codec's TX clock rate "9.6 MHz".
 * The ports then come from the 9.6 MHz tables: the codec's (the tree's qcom,swr-phy-dev-addr makes
 * swrm_get_device_frame_shape() use swrdev_frame_params_9p6MHz: tx_wcd_9p6MHz TX1 { si 3, offsets
 * 0 0, lane 1 }) and the master's (sm_port_map_shima, usecase 0: tx_frame_params_shima TX1 { si 7,
 * offsets 0 0, lane 1 }). ADC1 alone is all that is on here; its port is the codec's port 0 (its
 * DP1), channel 1, to the master's port 1, channel 1. Written into the bank not in use, then the
 * banks switched, then the other bank.
 *
 * Android's tables for ADC1 alone (the "main-mic" path: a 4.8 MHz bus, si 7 on both sides) carry
 * half of what ADC1 makes in "low power" mode: what comes out of the decimator is then a loud,
 * clipped tone at about the bus clock / 560, whatever the microphone hears (mic_main=1 shows it).
 */
static uint8_t bank_now;
static uint32_t adc_on = 1;             /* boot-arg mic_adc=0 (a test): ADC1 and its mic bias left off, the port alone */
static uint32_t main_timing;            /* boot-arg mic_main=1 (a test): the bus and ports of Android's one-microphone tables */
static uint32_t tap;                    /* boot-arg mic_tap=1 (a test): the vibration motor (haptic=5) runs from 2 s to 3 s of listening */
static uint32_t scan;                   /* boot-arg mic_scan=N (a test): 1 SMIC MUX1's input changes every second (SWR_MIC0..7), 2 the master's DP1 sample interval (0..15) */
static uint32_t mic_channels = 1;       /* boot-arg mic_channels=N: 1 (the default) or 2, as Android's handset-mic path has TX_CDC_DMA_TX_3 */
static uint32_t bit_width = 16;         /* boot-arg mic_bits=N: 16 (the default) or 32 -- the ADC's low bits are below a 16-bit stream's */
static uint32_t afe_channel = 1;        /* boot-arg mic_afe_ch=N: the AFE port's channel (1, which gave periods; 0 a test with decimator 0) */
static uint32_t master_port = 1;        /* boot-arg mic_master_port=N: the SoundWire master port the codec's DP1 is on (Android's mapping: <2 3 4 5>, port 2) */
static uint32_t smic_input = 1;         /* boot-arg mic_input=N: the TX SMIC MUX's input (1 SWR_MIC0, Android's; 2 SWR_MIC1, ADC2's; 0 ZERO, a test) */
#define MIC_CHANNELS (mic_channels > 1 ? 2u : 1u)
static uint32_t test_bits;              /* boot-arg mic_test=N (tests): 1 no mic bias, 2 the ADC's input held (HPF init) */
static uint32_t adc2;                   /* boot-arg mic_adc2=1 (a test): ADC2 (and MIC BIAS2) set up as ADC1 is, its data on SWR_MIC1 */
static uint32_t adc4;                   /* boot-arg mic_adc4=1 (a test): ADC4 (the top microphone, MIC BIAS4, DP2) up, for decimator 0 */
static uint32_t hdr12;                  /* boot-arg mic_hdr12=1 (a test): AMIC1 through the HDR12 mux (0x3127 bit 4), the other input route */
static uint32_t both;                   /* boot-arg mic_both=1 (a test): both decimators up -- DEC1 from ADC1, DEC0 from ADC4 -- as Android's two-microphone path */
static uint32_t trace;                  /* boot-arg mic_trace=N (a test): every period's peak and mean said, the first 120 (N 1) or all (N 2) */
static uint32_t bias_test;              /* boot-arg mic_bias_test=1 (a test): MIC BIAS1 off and on again at 2 s and 3 s, ADC1's volume 20 and 6 at 4 s and 5 s */
static uint32_t bias_sweep;             /* boot-arg mic_bias_sweep=1 (a test): MIC BIAS1's output 0, 10, 20, 35 at 2..5 s, off at 6 s, on again at 7 s */
static uint32_t supplies;               /* boot-arg mic_supplies=1 (a test): S4A and BOB asked for, the codec's supplies */
static uint32_t adc_volume = 6;         /* boot-arg mic_adc_vol=N: the ADC's analog gain, 0 to 20 (Xiaomi's path: 6; 20, the most, a test) */
/*
 * The ADC's mode, ADC_MODE_VAL (wcd938x.c): 1 HIFI, 2 LO_HIF, 3 NORMAL, 5 LP, 9 ULP1, 0xB ULP2. The mixer
 * paths set no "ADC1 Mode", so Android runs the driver's default: INVALID, which wcd938x_get_adc_mode()
 * turns into NORMAL (3), with the SWR TX clock at 9.6 MHz. 5 (LP, 4.8 MHz) is what this driver had.
 */
static uint32_t adc_mode = 5;
static uint32_t adc_rate = 1;           /* the SWR TX clock rate for that mode: 0 9.6 MHz, 1 4.8, 3 2.4, 5 1.2, 6 0.6 */
/*
 * TOP_CLK_CFG (0x3407), which the vendor sets from the DSP's clock notification
 * (BOLERO_WCD_EVT_CLK_NOTIFY: bits 0x06 = (rate >> 16) << 1): 4 for 9.6 or 19.2 MHz, 2 for 4.8. 0 leaves it.
 */
static uint32_t top_clk;

/*
 * The codec's DP1 prepare status, read only: the WCD938x prepares its ports itself (simple_ch_prep_sm
 * in Linux's SoundWire core, which for such a slave writes no PREPARECTRL and waits for nothing).
 * On the phone the status reads 0; nothing waits for it.
 */
static void
codec_port_prepare_state(void)
{
	uint8_t status = 0;

	if (swr_read(codec_device, SWRS_DP_PREPARE_STATUS(0), &status)) {
		note("mic: the codec's DP1 prepare status: %#x (simple_ch_prep_sm: nothing waits for it)\n", status);
	}
}

static bool
port_config(uint8_t bank, bool first)
{
	/*
	 * TX1 as kona-port-config.h has it (tx_frame_params_default, TX_MACRO use case 0, the fields
	 * { si, off1, off2, hstart, hstop, wd_len, bp_mode, bgp_ctrl, lane }): si 1, offset1 1, offset2 0,
	 * lane 0 -- the same numbers the vendor writes into the codec's DP registers and the master's.
	 * mic_main=1 keeps the pair it was made with (si 7, offsets 0 0, lane 1).
	 */
	uint8_t codec_interval = main_timing ? 7 : 1;
	uint32_t master_interval = main_timing ? 7 : 1;
	uint32_t offset1 = main_timing ? 0 : 1, offset2 = 0, lane = main_timing ? 1 : 0;
	/* as many SoundWire channels as the AFE port has (Android's handset-mic has two: ADC1 and ADC4's) */
	uint8_t codec_channels = smic_input == 2 ? 0x02 : 0x01;   /* (SWR_MIC1 is ADC2's channel) */
	uint32_t master_channels = codec_channels;
	uint32_t second_port = master_port + 1 <= 7 ? master_port + 1 : 7;   /* the codec's DP2 */


	/* the codec's side (swrm_apply_port_config() first: the devices' clock halved in that bank) */
	if (first) {
		uint8_t found = 0;

		to_all(SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(bank), 0x01);
		codec_port_prepare_state();
		/*
		 * The port's word length: 16 bits -- the field is bits - 1, as Linux's SoundWire core writes it
		 * (SDW_DPN_BLOCKCTRL1_WDLEN). It is not a banked register, so once. Left at reset it is 0: one bit
		 * a sample, and the rest of every sample lost.
		 */
		write_id = write_id < 14 ? write_id + 1 : 0;
		if (!swr_read(codec_device, SWRS_DP_BLOCK_CTRL1(0), &found)) {
			return false;
		}
		swr_write(codec_device, SWRS_DP_BLOCK_CTRL1(0), (uint8_t)((found & ~0x3fu) | (16 - 1)), write_id);
		note("mic: the codec's DP1 word length: 16 bits (it was %#x)\n", found);
	}
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(0, bank), codec_channels, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(0, bank), codec_interval, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_SAMPLE_CONTROL_2_BANK(0, bank), 0, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(0, bank), offset1, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_2_BANK(0, bank), offset2, write_id);
	write_id = write_id < 14 ? write_id + 1 : 0;
	swr_write(codec_device, SWRS_DP_LANE_CONTROL_BANK(0, bank), lane, write_id);
	note("mic: the codec's data port 1, bank %u: channels %#x on, sample interval %u, offsets %u %u, lane %u\n", bank,
	    codec_channels, codec_interval, offset1, offset2, lane);
	if (adc4) {
		/* the top microphone: DP2, channel 1 (BIT(1) of the codec's 3/4 port), as TX2's table has it: si 1, offsets 0, lane 1 */
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(1, bank), 0x02, write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(1, bank), 1, write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_SAMPLE_CONTROL_2_BANK(1, bank), 0, write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(1, bank), 0, write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_OFFSET_CONTROL_2_BANK(1, bank), 0, write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, SWRS_DP_LANE_CONTROL_BANK(1, bank), 1, write_id);
		note("mic: the codec's data port 2, bank %u: channel 2 on (ADC4), interval 1, offsets 0 0, lane 1\n", bank);
	}
	/* the master's port 1 */
	if (!put(&tx_swr, "DP_PORT_CTRL (port 1): channels, offsets, interval", SWRM_DP_PORT_CTRL_BANK(master_port, bank),
	    master_channels << 24 | offset2 << 16 | offset1 << 8 | master_interval, 0xffffffff) ||
	    !put(&tx_swr, "DP_SAMPLECTRL2 (port 1)", SWRM_DP_SAMPLECTRL2_BANK(master_port, bank), master_interval >> 8, 0xff) ||
	    !put(&tx_swr, "DP_PORT_CTRL_2 (port 1): lane", SWRM_DP_PORT_CTRL_2_BANK(master_port, bank), lane, 0xff) ||
	    /* (it reads 0 back on the phone whatever is written; Android writes it and never reads it) */
	    !put(&tx_swr, "DP_PORT_HCTRL (port 1): hstop 15, hstart 0", SWRM_DP_PORT_HCTRL_BANK(master_port, bank), 0xf0, 0) ||
	    /* the master's word length too: 16 bits (the field is bits - 1; not banked, so once) */
	    /* (only the first master port takes a word length: port 2 reads 0 back whatever is written) */
	    (first && master_port == 1 && !put_bits(&tx_swr, "DP_BLOCK_CTRL_1 (the master port): 16-bit words",
	        SWRM_DP_BLOCK_CTRL_1(master_port), 0x3f, 16 - 1))) {
		return false;
	}
	if (adc4) {
		if (!put(&tx_swr, "DP_PORT_CTRL (port 2): channel 2, offsets 0 0, interval 1", SWRM_DP_PORT_CTRL_BANK(second_port, bank),
		    0x02u << 24 | 0u << 16 | 0u << 8 | 1u, 0xffffffff) ||
		    !put(&tx_swr, "DP_SAMPLECTRL2 (port 2)", SWRM_DP_SAMPLECTRL2_BANK(second_port, bank), 0, 0xff) ||
		    !put(&tx_swr, "DP_PORT_CTRL_2 (port 2): lane 1", SWRM_DP_PORT_CTRL_2_BANK(second_port, bank), 1, 0xff) ||
		    !put(&tx_swr, "DP_PORT_HCTRL (port 2): hstop 15, hstart 0", SWRM_DP_PORT_HCTRL_BANK(second_port, bank), 0xf0, 0)) {
			return false;
		}
		if (first) {
			/*
			 * TX2's word length is not set (kona-port-config.h has wd_len 0xFF for it), and port 2
			 * does not take it anyway (it reads 0 back): read and said, not written, and no stop.
			 */
			(void)get(&tx_swr, "DP_BLOCK_CTRL_1 (port 2), read only", SWRM_DP_BLOCK_CTRL_1(2));
		}
	}
	return true;
}

static bool
datapath_on(void)
{
	/*
	 * The codec's TX clock rate for the ADC's mode (wcd938x_get_clk_rate(): LP 4.8 MHz, NORMAL 9.6,
	 * ULP1 1.2, ULP2 0.6), in both banks, the low nibble of one and the high of the other.
	 */
	uint8_t current = 0, bank, rate = (uint8_t)adc_rate;
	uint32_t frame;

	step("the SoundWire banks and port 1");

	/* wcd938x_codec_enable_adc(): the codec's TX clock rate in the bank about to be used */
	if (!swr_read(codec_device, SWRS_SCP_CONTROL, &current)) {
		return false;
	}
	bank = (current & 0x40) ? 0 : 1;
	if (!codec_bits(WCD_SWR_TX_CLK_RATE, bank ? 0xf0 : 0x0f, (uint8_t)(bank ? rate << 4 : rate))) {
		return false;
	}
	/* swrm_slvdev_datapath_control() */
	bank = (swr_rd(SWRM_MCP_STATUS) & 1) ? 0 : 1;
	if (!put(&tx_swr, "CPU1_INTERRUPT_EN", SWRM_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_STATUS_MASK, 0) || !port_config(bank, true)) {
		return false;
	}
	/*
	 * 50 rows, 16 columns; the bus at 9.6 MHz: MCLK / 1, "ssp period" 9.6 MHz x 2 / (50 x 16 x 4000) = 6
	 * (mic_main=1: 4.8 MHz, MCLK / 2, 3)
	 */
	frame = (swr_rd(SWRM_MCP_FRAME_CTRL_BANK(bank)) & ~0xff07ffu) | 1u << 3 | 7u | (main_timing ? 1u : 0u) << 8 |
	    (main_timing ? 3u - 1 : 6u - 1) << 16;
	if (!put(&tx_swr, main_timing ? "MCP_FRAME_CTRL (the bank to come): 50 x 16, MCLK / 2" :
	    "MCP_FRAME_CTRL (the bank to come): 50 x 16, MCLK / 1", SWRM_MCP_FRAME_CTRL_BANK(bank), frame, 0xff07ff)) {
		return false;
	}
	broadcast(SWRS_SCP_FRAME_CTRL_BANK(bank), 1u << 3 | 7u);       /* (enable_bank_switch(): the switch itself) */
	bank_now = (swr_rd(SWRM_MCP_STATUS) & 1);
	say("mic: the banks switched: the master is in bank %u now (asked for %u)\n", bank_now, bank);
	if (bank_now != bank || !port_config(bank ? 0 : 1, false)) {
		return false;
	}
	/* and the codec's rate in the other bank */
	if (!codec_bits(WCD_SWR_TX_CLK_RATE, bank ? 0x0f : 0xf0, (uint8_t)(bank ? rate : rate << 4))) {
		return false;
	}
	{
		uint8_t rate_now = 0;

		if (swr_read(codec_device, WCD_SWR_TX_CLK_RATE, &rate_now)) {
			say("mic: the codec's TX clock rate (0x%04x) is left %#x (mode %u: %s)\n", WCD_SWR_TX_CLK_RATE, rate_now,
			    adc_mode, adc_rate == 0 ? "9.6 MHz" : adc_rate == 1 ? "4.8 MHz" : adc_rate == 5 ? "1.2 MHz" :
			    adc_rate == 6 ? "0.6 MHz" : "2.4 MHz");
		}
	}
	/* (what the codec's port says it is set to, both banks; its interrupts) */
	for (uint8_t b = 0; b < 2; b++) {
		uint8_t v[6] = { 0 };

		(void)swr_read(codec_device, SWRS_DP_CHANNEL_ENABLE_BANK(0, b), &v[0]);
		(void)swr_read(codec_device, SWRS_DP_SAMPLE_CONTROL_1_BANK(0, b), &v[1]);
		(void)swr_read(codec_device, SWRS_DP_OFFSET_CONTROL_1_BANK(0, b), &v[2]);
		(void)swr_read(codec_device, SWRS_DP_LANE_CONTROL_BANK(0, b), &v[3]);
		(void)swr_read(codec_device, SWRS_SCP_FRAME_CTRL_BANK(b), &v[4]);
		(void)swr_read(codec_device, SWRS_SCP_HOST_CLK_DIV2_CTL_BANK(b), &v[5]);
		note("mic: the codec's DP1, bank %u: channels %#x, interval %u, offset %u, lane %u; frame %#x, div2 %#x\n", b, v[0], v[1],
		    v[2], v[3], v[4], v[5]);
	}
	{
		uint8_t status = 0, control = 0, dp_int = 0, dp_ctl = 0;

		(void)swr_read(codec_device, 0x0040, &status);
		(void)swr_read(codec_device, SWRS_SCP_CONTROL, &control);
		(void)swr_read(codec_device, 0x0100, &dp_int);
		(void)swr_read(codec_device, 0x0102, &dp_ctl);
		note("mic: the codec's SCP int status %#x, control/status %#x; DP1 int status %#x, port control %#x; the master's DP1 "
		    "interrupt status %#x\n", status, control, dp_int, dp_ctl, swr_rd(0x1100));
		dp_ctl = 0;
		if (swr_read(codec_device, SWRS_DP_BLOCK_CTRL1(0), &dp_ctl)) {
			note("mic: the codec's DP1 word length reads back as %u bits\n", (dp_ctl & 0x3f) + 1);
			if ((dp_ctl & 0x3f) != 16 - 1) {
				uint8_t again = 0;

				write_id = write_id < 14 ? write_id + 1 : 0;
				swr_write(codec_device, SWRS_DP_BLOCK_CTRL1(0), (uint8_t)((dp_ctl & ~0x3fu) | (16 - 1)), write_id);
				if (swr_read(codec_device, SWRS_DP_BLOCK_CTRL1(0), &again)) {
					say("mic: the codec's DP1 word length was written again after the banks: it reads %u bits\n",
					    (again & 0x3f) + 1);
				}
			}
		}
	}
	return true;
}

/*
 * What the codec's TX side is left with, said: for a run where the data is silent, which register is
 * not as wanted (a mute, a clock, the mode) is then in the log.
 */
static void
codec_state(void)
{
	static const struct { const char *name; uint16_t reg; } regs[] = {
		{ "ANA_BIAS", 0x3001 }, { "ANA_TX_CH1 (ADC1)", 0x300e }, { "ANA_TX_CH2", 0x300f },
		{ "ANA_MICB1", 0x3022 }, { "SWR_TX_CLK_RATE", 0x3405 }, { "CDC_ANA_CLK_CTL", 0x3408 },
		{ "CDC_DIG_CLK_CTL", 0x3409 }, { "TX_ANA_MODE_0_1", 0x3410 }, { "CDC_ANA_TX_CLK_CTL", 0x3417 },
		{ "CDC_REQ_CTL", 0x3457 }, { "TX_MODE_DBG_EN", 0x347f }, { "TX_MODE_DBG_0_1", 0x3480 },
		{ "TX_MODE_DBG_2_3", 0x3481 }, { "LB_IN_SEL_CTL", 0x3482 }, { "LOOP_BACK_MODE", 0x3483 },
		{ "SWR_HM_TEST_TX_0", 0x3486 }, { "TX_DATA_EDGE_CTL", 0x349f }, { "DP1 INT", 0x100 },
		{ "DP1 INTMASK", 0x101 }, { "DP1 PORTCTRL", 0x102 }, { "DP1 BLOCKCTRL1", 0x103 },
		{ "DP1 PREPARESTATUS", 0x104 }, { "DP1 SAMPLECTRL1", 0x122 }, { "DP1 OFFSETCTRL1", 0x124 },
		{ "DP1 LANECTRL", 0x128 }, { "LDORXTX INT BIAS", 0x31c5 }, { "LDORXTX INT STATUS", 0x31ca },
		{ "INTR STATUS 0", 0x3471 }, { "INTR STATUS 1", 0x3472 }, { "INTR STATUS 2", 0x3473 },
		{ "TX COM ADC VCM", 0x3078 }, { "TX 1/2 TEST EN", 0x307f }, { "TX 1/2 ADC IB", 0x3080 },
		{ "TX 1/2 TEST CTL", 0x3082 }, { "TX 1/2 TEST BLK EN1", 0x3083 }, { "TX 1/2 SAR1 ERR", 0x3086 },
		{ "TOP CLK CFG", 0x3407 }, { "SWR RST EN", 0x340a }, { "CDC PATH MODE", 0x340b },
		{ "CDC TX RST", 0x3456 }, { "CDC RST", 0x3458 }, { "CDC TX0 CTL", 0x3453 }, { "CDC TX1 CTL", 0x3454 },
	};

	step("the codec's TX registers, as they are left");
	for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
		uint8_t value = 0;

		if (swr_read(codec_device, regs[i].reg, &value)) {
			say("mic: the codec's %s (%#04x) = %#x\n", regs[i].name, regs[i].reg, value);
		}
	}
}

static bool adc2_on(void);
static bool adc4_on(void);

/* "MIC BIAS1" (wcd938x_micbias_control(MICB_ENABLE)), then ADC1's request (wcd938x_enable_req()) in "low power" mode */
static bool
adc1_on(void)
{
	uint8_t volume = 0;

	step(adc2 ? "the codec's MIC BIAS1 and ADC1, then ADC2" : "the codec's MIC BIAS1 and ADC1");
	/*
	 * "ADC1 Volume" is a control of 0 to 20 (wcd938x.c's SOC_SINGLE_TLV): 20 is the end of its range, not a
	 * value to write; 6 is what Xiaomi's mixer path sets. What it holds now is said, so the log shows both.
	 */
	if (swr_read(codec_device, WCD_ANA_TX_CH1, &volume)) {
		say("mic: the codec's ADC1 Volume (0x%04x) as found: %u of 20\n", WCD_ANA_TX_CH1, volume & 0x1f);
	}
	return codec_bits(WCD_CDC_DIG_CLK_CTL, 0xf0, 0xf0) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_ANA_TX_CLK_CTL, 0x01, 0x01) && codec_bits(WCD_MICB1_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_MICB2_TEST_CTL_2, 0x01, 0x01) && codec_bits(WCD_MICB3_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_MICB4_TEST_CTL_2, 0x01, 0x01) && codec_bits(WCD_ANA_MICB1, 0xc0, (test_bits & 1) ? 0x00 : 0x40) &&
	       /* "ADC1 Volume" (Xiaomi's mixer paths: 6; mic_adc_vol can raise it) */
	       codec_bits(WCD_ANA_TX_CH1, 0x1f, adc_volume & 0x1f) &&
	       codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) && codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) &&
	       codec_bits(WCD_ANA_TX_CH2, 0x40, 0x40) && codec_bits(WCD_CDC_TX_ANA_MODE_0_1, 0x0f, adc_mode & 0xf) &&
	       codec_bits(WCD_CDC_DIG_CLK_CTL, 0x10, 0x10) && codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00) &&
	       (!hdr12 || codec_bits(WCD_TX_NEW_AMIC_MUX_CFG, 0x10, 0x10)) && (!adc2 || adc2_on()) && (!adc4 || adc4_on());
}

/*
 * "MIC BIAS2" and ADC2's request, as adc1_on() does ADC1's (a test: does another ADC put data on the
 * bus?): its volume is ANA_TX_CH2's low five bits, its HPF init bit 5, its mode 0x3410's high nibble and
 * its clock 0x3409's bit 5.
 */
static bool
adc2_on(void)
{
	step("the codec's MIC BIAS2 and ADC2");
	return codec_bits(WCD_CDC_ANA_TX_CLK_CTL, 0x01, 0x01) && codec_bits(WCD_MICB2_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_ANA_MICB2, 0xc0, 0x40) && codec_bits(WCD_ANA_TX_CH2, 0x1f, adc_volume & 0x1f) &&
	       codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) && codec_bits(WCD_CDC_ANA_CLK_CTL, 0x10, 0x10) &&
	       codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) && codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) &&
	       codec_bits(WCD_ANA_TX_CH2, 0x20, 0x20) && codec_bits(WCD_CDC_TX_ANA_MODE_0_1, 0xf0, (adc_mode & 0xf) << 4) &&
	       codec_bits(WCD_CDC_DIG_CLK_CTL, 0x20, 0x20) && codec_bits(WCD_ANA_TX_CH2, 0x20, 0x00);
}

/*
 * "MIC BIAS4" and ADC4's request: the top microphone. Its SoundWire port is DP2, channel 1 (wcd938x:
 * WCD938X_ADC_3_4_PORT 2, BIT(1) for ADC4), and TX SMIC MUX0 takes it as input 4 ("ADC3" in the old
 * names, SWR_MIC3 in the new). The AMIC mux is read: INP5 is its bit 5 clear.
 */
static bool
adc4_on(void)
{
	uint8_t mux = 0;

	step("the codec's MIC BIAS4 and ADC4 (the top microphone)");
	if (swr_read(codec_device, WCD_TX_NEW_AMIC_MUX_CFG, &mux)) {
		say("mic: the codec's TX AMIC mux (0x%04x) = %#x (ADC4's INP5 is bit 5 clear)\n", WCD_TX_NEW_AMIC_MUX_CFG, mux);
	}
	return codec_bits(WCD_CDC_ANA_TX_CLK_CTL, 0x01, 0x01) && codec_bits(WCD_MICB4_TEST_CTL_2, 0x01, 0x01) &&
	       codec_bits(WCD_ANA_MICB4, 0xc0, 0x40) && codec_bits(WCD_ANA_TX_CH4, 0x1f, adc_volume & 0x1f) &&
	       codec_bits(WCD_CDC_ANA_CLK_CTL, 0x08, 0x08) && codec_bits(WCD_CDC_REQ_CTL, 0x02, 0x02) &&
	       codec_bits(WCD_CDC_REQ_CTL, 0x01, 0x00) && codec_bits(WCD_ANA_TX_CH4, 0x20, 0x20) &&
	       codec_bits(WCD_CDC_TX_ANA_MODE_2_3, 0x0f, adc_mode & 0xf) && codec_bits(WCD_CDC_DIG_CLK_CTL, 0x80, 0x80) &&
	       codec_bits(WCD_ANA_TX_CH4, 0x20, 0x00);
}

/* ---- the TX macro's decimator 1 ------------------------------------------------------------------------- */

#define TX_TOP_CSR_SWR_CTRL             0x088
#define TX_SWR_MIC0_CTL                 0x0d0
#define TX_SWR_MIC1_CTL                 0x0d4
#define TX_SWR_MIC2_CTL                 0x0c0
/*
 * The decimator the codec DMA port is fed by: 1 by default (the mixer paths' "TX DEC1 MUX" fed from
 * "TX SMIC MUX1"), 0 with mic_dec=0 (a test). Its path block is 0x80 further on for each decimator
 * (TX0 at 0x400, TX1 at 0x480) and its ADC mux 8 further on (MUX0 at 0x100, MUX1 at 0x108).
 */
static uint32_t decimator = 1;          /* boot-arg mic_dec=N */
#define TX_DEC_STRIDE                   0x80
#define TX_DEC_MUX_CFG0                 (0x100 + 8 * decimator)
#define TX_DEC_MUX_CFG1                 (0x104 + 8 * decimator)
#define TX_DEC_PATH_CTL                 (0x400 + TX_DEC_STRIDE * decimator)
#define TX_DEC_PATH_CFG0                (0x404 + TX_DEC_STRIDE * decimator)
#define TX_DEC_VOL_CTL                  (0x40c + TX_DEC_STRIDE * decimator)
#define TX_DEC_PATH_SEC2                (0x418 + TX_DEC_STRIDE * decimator)

#define VA_CORE_ID_0                    0x0c0
#define VA_CORE_ID_1                    0x0c4
#define VA_SWR_MIC_CTL0                 0x0d0
#define VA_SWR_MIC_CTL1                 0x0d4
#define VA_SWR_MIC_CTL2                 0x0d8

static bool dec_taken, va_mic_taken;
static unsigned bolero_version;         /* 20, 21, or 10 for a 1.x: the digital codec's own core ID (bolero_soc_codec_probe()) */
static uint8_t hpf_cut_off;             /* the decimator's high-pass filter as it was found */

/*
 * (CFG0 and SEC2 among them: a recording that ends before the filter has settled leaves it at 150 Hz,
 * which the next would otherwise find and keep as the decimator's own)
 */
static uint32_t dec_regs[16];
static size_t dec_reg_count;
static uint32_t found_dec[16], found_va_mic[3];

static void
dec_regs_make(void)
{
	static const uint32_t fixed[] = {
		TX_TOP_CSR_SWR_CTRL, TX_SWR_MIC0_CTL, TX_SWR_MIC1_CTL, TX_SWR_MIC2_CTL, TX_SWR_MIC2_CTL + 4,
		TX_SWR_MIC2_CTL + 8, TX_SWR_MIC2_CTL + 12,
	};

	dec_reg_count = 0;
	for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
		dec_regs[dec_reg_count++] = fixed[i];
	}
	dec_regs[dec_reg_count++] = TX_DEC_MUX_CFG0;
	dec_regs[dec_reg_count++] = TX_DEC_MUX_CFG1;
	dec_regs[dec_reg_count++] = TX_DEC_PATH_CFG0;
	dec_regs[dec_reg_count++] = TX_DEC_PATH_SEC2;
	dec_regs[dec_reg_count++] = TX_DEC_PATH_CTL;
	dec_regs[dec_reg_count++] = TX_DEC_VOL_CTL;
	if (decimator == 0) {
		dec_regs[dec_reg_count++] = 0x42c;      /* TX0_TX_PATH_SEC7 (tx_macro_component_probe(): [5:0] 0x0A) */
	}
}

/*
 * Which bolero this is: its core ID, as bolero_soc_codec_probe() reads it (01 0F: 2.0, 02 0E: 2.1),
 * whatever the tree says ("qcom,bolero-version" 4). 2.1 has the SoundWire mics' clock dividers in
 * the VA macro, which va_macro_init() sets (SWR_MIC_CTL0..2: 0xEE, 0xCC); 2.0 in the TX macro,
 * which tx_macro_enable_dec() sets.
 */
static bool
bolero_look(void)
{
	uint32_t id0 = get(&va_macro, "CORE_ID_0", VA_CORE_ID_0) & 0xff, id1 = get(&va_macro, "CORE_ID_1", VA_CORE_ID_1) & 0xff;

	bolero_version = id0 == 0x01 && id1 == 0x0f ? 20 : id0 == 0x02 && id1 == 0x0e ? 21 : 10;
	/* (alioth: kona's bolero is a 1.x, its core ID other than 2.0's and 2.1's; its SoundWire mics' clock dividers are
	 * left as reset has them, as mainline Linux leaves them on sm8250) */
	say("mic: the digital codec is bolero %s (core ID %#x %#x)\n",
	    bolero_version == 20 ? "2.0" : bolero_version == 21 ? "2.1" : "1.x", id0, id1);
	if (bolero_version != 21) {
		return true;
	}
	for (unsigned i = 0; i < 3; i++) {
		found_va_mic[i] = get(&va_macro, "SWR_MIC_CTL (as found)", VA_SWR_MIC_CTL0 + 4 * i);
	}
	va_mic_taken = true;
	return put_bits(&va_macro, "SWR_MIC_CTL0 (va_macro_init())", VA_SWR_MIC_CTL0, 0xee, 0xcc) &&
	       put_bits(&va_macro, "SWR_MIC_CTL1", VA_SWR_MIC_CTL1, 0xee, 0xcc) &&
	       put_bits(&va_macro, "SWR_MIC_CTL2", VA_SWR_MIC_CTL2, 0xee, 0xcc);
}

/* the mixer controls' writes ("TX SMIC MUX1" SWR_MIC0, "TX DEC1 MUX" SWR_MIC), hw_params' rate, and the decimator's PMU */
static bool
dec1_on(void)
{
	uint32_t cfg0;

	step("the decimator's registers as found");
	dec_regs_make();
	for (size_t i = 0; i < dec_reg_count; i++) {
		found_dec[i] = get(&tx_macro, "(as found)", dec_regs[i]);
	}
	/*
	 * The other decimator's registers, read only and never written: with the chosen one's they tell
	 * which path the codec's ADC really comes out of (MUX0/TX0 at 0x100/0x104 and 0x400..., MUX1/TX1
	 * at 0x108/0x10c and 0x480...).
	 */
	{
		uint32_t other = decimator ? 0 : 1;
		uint32_t regs[] = { 0x100 + 8 * other, 0x104 + 8 * other, 0x400 + TX_DEC_STRIDE * other,
			            0x404 + TX_DEC_STRIDE * other, 0x40c + TX_DEC_STRIDE * other,
			            0x418 + TX_DEC_STRIDE * other, 0x42c + TX_DEC_STRIDE * other };

		for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
			(void)get(&tx_macro, "the other decimator's (read only)", regs[i]);
		}
	}
	dec_taken = true;
	step("the mixer controls and the decimator's PMU");
	if ((decimator == 0 && !put_bits(&tx_macro, "TX0_TX_PATH_SEC7: 0xa (tx_macro_component_probe())", 0x42c, 0x3f, 0x0a)) ||
	    !put_bits(&tx_macro, "TX_PATH_CFG0: an analog mic", TX_DEC_PATH_CFG0, 0x80, 0x00) ||
	    !put_bits(&tx_macro, smic_input == 1 ? "ADC_MUX_CFG0: SWR_MIC0" : "ADC_MUX_CFG0: ANOTHER INPUT (mic_input)", TX_DEC_MUX_CFG0,
	    0x0f, smic_input & 0x0f) ||
	    !put_bits(&tx_macro, "ADC_MUX_CFG1: SWR_MIC", TX_DEC_MUX_CFG1, 0x03, 0x01) ||
	    !put_bits(&tx_macro, "TX_PATH_CTL: 48 kHz", TX_DEC_PATH_CTL, 0x0f, 0x04) ||
	    /* PRE_PMU: the decimator's mode (0), its PGA muted */
	    !put_bits(&tx_macro, "TX_PATH_CFG0: mode 0", TX_DEC_PATH_CFG0, 0x06, 0x00) ||
	    !put_bits(&tx_macro, "TX_PATH_CTL: muted", TX_DEC_PATH_CTL, 0x10, 0x10) ||
	    /* POST_PMU: on; the high-pass filter at 150 Hz while it settles */
	    !put_bits(&tx_macro, "TX_PATH_CTL: on", TX_DEC_PATH_CTL, 0x20, 0x20)) {
		return false;
	}
	cfg0 = get(&tx_macro, "TX_PATH_CFG0", TX_DEC_PATH_CFG0);
	step("the decimator's high-pass");
	hpf_cut_off = (cfg0 & 0x60) >> 5;
	if (hpf_cut_off != 2 && !put_bits(&tx_macro, "TX_PATH_CFG0: high-pass 150 Hz", TX_DEC_PATH_CFG0, 0x60, 2u << 5)) {
		return false;
	}
	if (hpf_cut_off != 2) {
		if (!put_bits(&tx_macro, "TX_PATH_SEC2: filter gate", TX_DEC_PATH_SEC2, 0x03, 0x02)) {
			return false;
		}
		sleep_ms(6);
		if (!put_bits(&tx_macro, "TX_PATH_SEC2", TX_DEC_PATH_SEC2, 0x02, 0x00)) {
			return false;
		}
	}
	/* the gain, written again after the decimator is on ("TX DEC Volume" 84: 0 dB) */
	step("the decimator's gain");
	if (!put(&tx_macro, "TX_VOL_CTL: 0 dB", TX_DEC_VOL_CTL, get(&tx_macro, "TX_VOL_CTL", TX_DEC_VOL_CTL), 0xff)) {
		return false;
	}
	if (bolero_version != 20) {
		return true;
	}
	/* bolero 2.0 only: the SoundWire mics' clocks */
	step("the SoundWire mics' clocks (bolero 2.0)");
	return put_bits(&tx_macro, "TOP_CSR_SWR_CTRL", TX_TOP_CSR_SWR_CTRL, 0x01, 0x01) &&
	       put_bits(&tx_macro, "SWR_MIC0_CTL", TX_SWR_MIC0_CTL, 0x0e, 0x0c) &&
	       put_bits(&tx_macro, "SWR_MIC1_CTL", TX_SWR_MIC1_CTL, 0x0e, 0x0c) &&
	       put_bits(&tx_macro, "SWR_MIC2_CTL", TX_SWR_MIC2_CTL, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC3_CTL", TX_SWR_MIC2_CTL + 4, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC4_CTL", TX_SWR_MIC2_CTL + 8, 0x0e, 0x00) &&
	       put_bits(&tx_macro, "SWR_MIC5_CTL", TX_SWR_MIC2_CTL + 12, 0x0e, 0x00);
}

/* the square root of the mean square, near enough: a level in 16-bit units */
static uint32_t
rms_of(uint64_t squares, uint32_t samples)
{
	uint32_t rms = 0;
	uint64_t mean = samples ? squares / samples : 0;

	while ((uint64_t)(rms + 1) * (rms + 1) <= mean) {
		rms++;
	}
	return rms;
}

/* after TX_MACRO_AMIC_UNMUTE_DELAY_MS: the PGA unmuted */
static bool
dec1_unmute(void)
{
	return put_bits(&tx_macro, "TX_PATH_CTL: unmuted", TX_DEC_PATH_CTL, 0x10, 0x00);
}

/* after TX_MACRO_AMIC_HPF_DELAY_MS: the codec's hold on ADC1 let go, the filter back to where it was */
static bool
dec1_settled(void)
{
	return codec_bits(WCD_ANA_TX_CH2, 0x40, (test_bits & 2) ? 0x40 : 0x00) &&
	       put_bits(&tx_macro, "TX_PATH_CFG0: high-pass as it was", TX_DEC_PATH_CFG0, 0x60, (uint32_t)hpf_cut_off << 5) &&
	       put_bits(&tx_macro, "TX_PATH_SEC2: filter gate", TX_DEC_PATH_SEC2, 0x03, 0x02) &&
	       (spin_us(21), put_bits(&tx_macro, "TX_PATH_SEC2", TX_DEC_PATH_SEC2, 0x03, 0x01));
}

static void
dec1_off(void)
{
	if (!dec_taken) {
		return;
	}
	broken = false;
	(void)put_bits(&tx_macro, "TX_PATH_CTL: muted", TX_DEC_PATH_CTL, 0x10, 0x10);
	(void)put_bits(&tx_macro, "TX_PATH_CTL: off", TX_DEC_PATH_CTL, 0x20, 0x00);
	for (size_t i = 0; i < dec_reg_count; i++) {
		(void)put(&tx_macro, "(put back as found)", dec_regs[i], found_dec[i], 0);
	}
	dec_taken = false;
}

static void
va_mic_off(void)
{
	if (!va_mic_taken) {
		return;
	}
	broken = false;
	for (unsigned i = 0; i < 3; i++) {
		(void)put(&va_macro, "SWR_MIC_CTL (put back as found)", VA_SWR_MIC_CTL0 + 4 * i, found_va_mic[i], 0);
	}
	va_mic_taken = false;
}

/*
 * The second decimator, for mic_both: DEC0 takes TX SMIC MUX0's input 4 (the old names' ADC3, the
 * fourth ADC -- ADC4, on SoundWire DP2), as Android's handset-mic path has it. Its registers are kept
 * and put back as the first one's are.
 */
static uint32_t other_regs[8], other_found[8];
static size_t other_count;
static bool other_taken;

static bool
dec_other_on(void)
{
	uint32_t other = decimator ? 0 : 1;
	uint32_t base = 0x400 + TX_DEC_STRIDE * other;
	uint32_t mux0 = 0x100 + 8 * other;

	other_regs[0] = mux0;
	other_regs[1] = 0x104 + 8 * other;
	other_regs[2] = base + 0x00;
	other_regs[3] = base + 0x04;
	other_regs[4] = base + 0x0c;
	other_regs[5] = base + 0x18;
	other_count = 6;
	step("the other decimator (Android's second microphone)");
	for (size_t i = 0; i < other_count; i++) {
		other_found[i] = get(&tx_macro, "(as found)", other_regs[i]);
	}
	other_taken = true;
	return put_bits(&tx_macro, "the other decimator: SMIC MUX <- ADC4's input", mux0, 0x0f, 4) &&
	       put_bits(&tx_macro, "the other decimator: ADC MUX <- SWR_MIC", other_regs[1], 0x03, 0x01) &&
	       put_bits(&tx_macro, "the other decimator: 48 kHz", base + 0x00, 0x0f, 0x04) &&
	       put_bits(&tx_macro, "the other decimator: muted", base + 0x00, 0x10, 0x10) &&
	       put_bits(&tx_macro, "the other decimator: on", base + 0x00, 0x20, 0x20) &&
	       put_bits(&tx_macro, "the other decimator: unmuted", base + 0x00, 0x10, 0x00);
}

static void
dec_other_off(void)
{
	if (!other_taken) {
		return;
	}
	broken = false;
	for (size_t i = 0; i < other_count; i++) {
		(void)put(&tx_macro, "(the other decimator, put back)", other_regs[i], other_found[i], 0);
	}
	other_taken = false;
}

/* ---- the DSP: the codec DMA port, a device path for recording, a stream that is read ------------------ */

#define APR_SVC_ASM                             7
#define APR_SVC_ADM                             8
#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_CODEC_DMA_CONFIG           0x000102b8u
#define MIC_PORT                                0xb037          /* TX_CDC_DMA_TX_3 */
#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_PATH_LIVE_RECORDING                 2
#define ADM_MATRIX_AUDIO_TX                     1
#define ADM_TOPOLOGY_NONE                       0x00010312u
#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_STREAM_CMD_OPEN_READ_V3             0x00010db4u
#define ASM_STREAM_CMD_SET_ENCDEC_PARAM         0x00010c10u
#define ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2      0x00010da3u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_READ_V2                    0x00010dacu
#define ASM_DATA_EVENT_READ_DONE_V2             0x00010d9au
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_SHMEM_4K_POOL                       3
#define MIC_SESSION                             2               /* (the speakers' is 1) */
#define MIC_STREAM_PORT                         (MIC_SESSION << 8 | 1)
#define READ_TOKEN                              0x40000000u     /* | the period */
#define PCM_CHANNEL_FL                          1
#define PCM_CHANNEL_FR                          2
#define PCM_CHANNEL_FC                          3
#define MIC_RATE                                48000
#define MIC_PERIODS                             8
#define MIC_PERIOD_FRAMES                       960             /* 20 ms, one channel of 16 bits */
#define MIC_PERIOD_BYTES                        (MIC_PERIOD_FRAMES * 2)

static uintptr_t mic_memory;
static uint64_t mic_address;
static bool memory_taken, mic_mapped, mic_copp_open, mic_stream_open, mic_port_on;
static uint32_t mic_map_handle, mic_copp;
static volatile uint32_t read_ready, read_errors, reads_done;
static volatile uint32_t read_sizes[MIC_PERIODS];

static bool
mic_events(uint8_t service, __unused uint16_t port, uint32_t opcode, uint32_t token, const uint32_t *payload, uint32_t length)
{
	if (service != APR_SVC_ASM || !(token & READ_TOKEN) || (token & 0x3fffffff) >= MIC_PERIODS) {
		return false;
	}
	if (opcode == ASM_DATA_EVENT_READ_DONE_V2) {
		if (length < 24 || payload[0] != 0) {
			OSIncrementAtomic((volatile SInt32 *)&read_errors);
		}
		read_sizes[token & 0x3fffffff] = length >= 24 ? payload[4] : 0;
		OSIncrementAtomic((volatile SInt32 *)&reads_done);
		OSBitOrAtomic(1u << (token & 31), &read_ready);
		return true;
	}
	if (opcode == APR_BASIC_RSP_RESULT) {
		OSIncrementAtomic((volatile SInt32 *)&read_errors);
		OSBitOrAtomic(1u << (token & 31), &read_ready);
		read_sizes[token & 0x3fffffff] = 0;
		return true;
	}
	return false;
}

static bool
mic_read(unsigned period)
{
	uint32_t read[5] = { (uint32_t)(mic_address + 4096 * period), (uint32_t)((mic_address + 4096 * period) >> 32),
		             mic_map_handle, MIC_PERIOD_FRAMES * MIC_CHANNELS * (bit_width == 16 ? 2 : 4), period };

	return hakios_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, READ_TOKEN | period, ASM_DATA_CMD_READ_V2, read, sizeof(read), 0, NULL);
}

static bool
afe_port_param(uint32_t module, uint32_t param, const void *data, uint16_t size, const char *what)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = MIC_PORT;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + size);
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, AFE_PORT_CMD_SET_PARAM_V2, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

/* a command of the stream's or the path's not done: refused (with what came back), or not answered at all */
static void
not_done(const char *what, bool answered, const struct hakios_apr_answer *answer, uint32_t status)
{
	if (answered) {
		say("mic: %s: REFUSED (%#x %#x)\n", what, answer->opcode, status);
	} else {
		say("mic: %s: NO ANSWER\n", what);
	}
}

/* the stream and the path, opened, mapped and routed (msm-pcm-q6 and q6adm/q6asm at a recording's open and prepare) */
static bool
dsp_path_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property, low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, 0, 0, 0 };
	struct {
		uint16_t flags, mode, endpoint1, endpoint2;
		uint32_t topology;
		uint16_t channels, bits;
		uint32_t rate;
		uint8_t map[8];
	} __attribute__((packed)) open = { 0, ADM_PATH_LIVE_RECORDING, MIC_PORT, 0xffff, ADM_TOPOLOGY_NONE, 0, 16, MIC_RATE,
		                           { 0 } };
	struct {
		uint32_t mode, endpoint, topology, format;
		uint16_t bits, reserved;
	} __attribute__((packed)) reading = { 0, 0, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2, 0, 0 };
	struct {
		uint32_t param, size, frames_per_buffer, block_size;
		uint16_t channels, bits;
		uint32_t rate;
		uint16_t is_signed, reserved;
		uint8_t map[8];
	} __attribute__((packed)) encoder = { ASM_PARAM_ID_ENCDEC_ENC_CFG_BLK_V2, 28, 0, 20, 0, 16, MIC_RATE, 1, 0, { 0 } };
	struct {
		uint32_t matrix, sessions;
		uint16_t session, copps;
		uint16_t copp[2];
	} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_TX, 1, MIC_SESSION, 1, { 0, 0 } };
	struct hakios_apr_answer answer;
	uint32_t bytes = 0;
	bool answered;

	/*
	 * As many channels as the stream: Android's handset-mic path has TX_CDC_DMA_TX_3 with two
	 * (ADC1's decimator and ADC4's), so mic_channels=2 says both. The map is Linux's for a mono
	 * (front center) or a stereo (front left, front right) stream (q6dsp_map_channels()).
	 */
	reading.bits = (uint16_t)bit_width;
	encoder.bits = (uint16_t)bit_width;
	open.channels = (uint16_t)MIC_CHANNELS;
	open.map[0] = MIC_CHANNELS == 2 ? PCM_CHANNEL_FL : PCM_CHANNEL_FC;
	open.map[1] = MIC_CHANNELS == 2 ? PCM_CHANNEL_FR : 0;
	encoder.channels = (uint16_t)MIC_CHANNELS;
	encoder.map[0] = open.map[0];
	encoder.map[1] = open.map[1];
	step("the DSP's memory for the periods");
	if (!hakios_audio_dsp_memory(&mic_memory, &mic_address, &bytes) || bytes < MIC_PERIODS * 4096) {
		say("mic: no memory the DSP can see\n");
		return false;
	}
	memory_taken = true;
	map.low = (uint32_t)mic_address;
	map.high = (uint32_t)(mic_address >> 32);
	map.size = MIC_PERIODS * 4096;
	hakios_adsp_apr_events_second(mic_events);
	step("mapping the periods for the DSP (ASM)");
	if (!command("our periods for the microphone, mapped for the DSP", APR_SVC_ASM, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map,
	    sizeof(map), ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		if (unanswered) {
			held("our periods for the microphone, mapped for the DSP");
		}
		return false;
	}
	mic_mapped = true;
	mic_map_handle = answer.words[0];
	say("mic: our %u KB at %#llx are the DSP's handle %#x\n", MIC_PERIODS * 4, mic_address, mic_map_handle);
	/* (open before it is asked for: a stream the DSP did not answer for may be open all the same, and is closed) */
	mic_stream_open = true;
	step("opening the stream (session 2, for reading)");
	answered = hakios_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_OPEN_READ_V3, &reading, sizeof(reading),
	    APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the stream, opened for reading", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the stream (session 2), opened for reading %u-bit linear PCM, no processing: done\n", bit_width);
	step("the stream's format");
	answered = hakios_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_SET_ENCDEC_PARAM, &encoder, sizeof(encoder),
	    APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the stream's format", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the stream's format: %u channel%s of %u bits at 48 kHz: done\n", MIC_CHANNELS, MIC_CHANNELS == 2 ? "s" : "",
	    bit_width);
	step("a device path from the port (ADM)");
	answered = hakios_adsp_apr(APR_SVC_ADM, MIC_PORT, 0, ADM_CMD_DEVICE_OPEN_V5, &open, sizeof(open), APR_WAIT_MS, &answer);
	if (!answered) {
		held("a device path from the port");
		return false;
	}
	if (answer.opcode != ADM_CMDRSP_DEVICE_OPEN_V5 || answer.words[0] != 0) {
		not_done("a device path from the port", true, &answer, answer.words[0]);
		return false;
	}
	mic_copp_open = true;
	mic_copp = answer.words[1] & 0xffff;
	route.copp[0] = (uint16_t)mic_copp;
	say("mic: the device path from port %#x is open: COPP %u (live recording, no processing, 1 channel, 16 bits, 48 kHz)\n",
	    MIC_PORT, mic_copp);
	step("routing the device path to session 2");
	return command("the device path routed to session 2", APR_SVC_ADM, ADM_CMD_MATRIX_MAP_ROUTINGS_V5, &route, sizeof(route), 0,
	           NULL);
}

/* the codec DMA port: TX_CDC_DMA_TX_3, one channel of 16 bits at 48 kHz from decimator 1 */
static bool
dsp_port_on(void)
{
	/*
	 * The AFE port's one channel is channel 1: with that mask the DSP gave periods (with 1 << 0 it gave
	 * none at all). Which decimator feeds it is what mic_dec asks.
	 */
	struct {
		uint32_t version, rate;
		uint16_t bits, format, channels, mask;
	} __attribute__((packed)) config = { 1, MIC_RATE, 16, 0, 1, 1u << 1 };
	uint16_t start[2] = { MIC_PORT, 0 };
	char what[120];

	/*
	 * The port's channels: one is channel 1 (with 1 << 0 the DSP gave no periods at all), and Android's
	 * handset-mic path has two -- so mic_channels=2 asks for both.
	 */
	config.bits = (uint16_t)bit_width;
	config.channels = (uint16_t)MIC_CHANNELS;
	config.mask = MIC_CHANNELS == 2 ? 0x3 : 1u << (afe_channel & 7);
	snprintf(what, sizeof(what), "the port TX_CDC_DMA_TX_3 (0xb037): %u channel%s of %u bits at 48 kHz, decimator %u",
	    MIC_CHANNELS, MIC_CHANNELS == 2 ? "s" : "", bit_width, decimator);
	step("the port's format (TX_CDC_DMA_TX_3)");
	if (!afe_port_param(AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_CODEC_DMA_CONFIG, &config, sizeof(config), what)) {
		return false;
	}
	/* (on before it is asked for: a start the DSP did not answer may have been done, and is stopped) */
	mic_port_on = true;
	step("starting the port 0xb037");
	return command("the port 0xb037, started", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_START, start, sizeof(start), 0, NULL);
}

static void
dsp_off(void)
{
	uint16_t stop[2] = { MIC_PORT, 0 };

	if (mic_stream_open) {
		(void)hakios_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_STREAM_CMD_CLOSE, NULL, 0, APR_WAIT_MS, NULL);
		say("mic: the stream, closed\n");
		mic_stream_open = false;
	}
	if (mic_copp_open) {
		(void)hakios_adsp_apr(APR_SVC_ADM, (uint16_t)mic_copp, 0, ADM_CMD_DEVICE_CLOSE_V5, NULL, 0, APR_WAIT_MS, NULL);
		say("mic: the device path, closed\n");
		mic_copp_open = false;
	}
	if (mic_port_on) {
		(void)command("the port 0xb037, stopped", APR_SVC_AFE, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
		mic_port_on = false;
	}
	if (mic_mapped) {
		(void)command("our periods, unmapped", APR_SVC_ASM, ASM_CMD_SHARED_MEM_UNMAP_REGIONS, &mic_map_handle,
		    sizeof(mic_map_handle), 0, NULL);
		mic_mapped = false;
	}
	hakios_adsp_apr_events_second(NULL);
	if (memory_taken) {
		hakios_audio_dsp_memory_put();
		memory_taken = false;
	}
}

/* ---- mic=4: the microphone for Darwin ------------------------------------------------------------------- */

/*
 * What the microphone hears goes into a ring, and /dev/hakios-mic gives it to Darwin's audio server
 * (HakiosAudio.driver's device "Codec", components/audio/audio_plugin.c): 16-bit samples, one channel,
 * 48 kHz. The path is up only while the device is open (the audio server opens it when its input
 * starts and closes it when it stops), and a read never waits: it gives what has come, keeping the
 * reader about 40 ms behind the DSP (it comes in 20 ms periods), and nothing until that much is
 * there; the audio server makes up the rest with silence.
 */
#define RING_FRAMES             16384           /* 341 ms; a power of two */
#define RING_KEEP               1920            /* 40 ms: how far behind the DSP a reader is kept */
#define RING_MOST               4800            /* 100 ms: more than this waiting, and the oldest is skipped */

static int16_t *ring;
static volatile uint64_t ring_written;          /* frames put into the ring since the device was made */
static uint64_t ring_read;                      /* frames taken from it (one reader: the audio server) */
static bool ring_primed;                        /* the reader is RING_KEEP behind; false after it ran dry */
static uint64_t ring_skipped, ring_dry;         /* frames skipped, reads that found too little: said when Darwin stops */
static volatile uint32_t darwin_wants;             /* the device is open */

static void
ring_put(const int16_t *samples, uint32_t count)
{
	uint64_t at = ring_written;

	for (uint32_t i = 0; i < count; i++) {
		ring[(at + i) % RING_FRAMES] = samples[i];
	}
	__atomic_store_n(&ring_written, at + count, __ATOMIC_RELEASE);
}

static int
mic_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t written = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE), avail, want;
	int error = 0;
	bool dry;

	if (ring == NULL || uio_resid(uio) < 2) {
		return 0;
	}
	want = (uint64_t)uio_resid(uio) / 2;
	avail = written - ring_read;
	if (avail > RING_MOST) {
		ring_skipped += avail - RING_KEEP;
		ring_read = written - RING_KEEP;
		avail = RING_KEEP;
	}
	if (!ring_primed && avail < RING_KEEP) {
		return 0;
	}
	dry = avail < want;
	/* (what a fault kept from the reader is not taken: it is there for the next read, as if this one had not been) */
	while (want > 0 && avail > 0) {
		uint64_t at = ring_read % RING_FRAMES, n = want < avail ? want : avail;

		n = n < RING_FRAMES - at ? n : RING_FRAMES - at;
		error = uiomove((caddr_t)&ring[at], (int)(n * 2), uio);
		if (error != 0) {
			return error;
		}
		ring_read += n;
		want -= n;
		avail -= n;
	}
	ring_dry += dry;
	ring_primed = !dry;
	return 0;
}

static int
mic_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	darwin_wants = 1;
	return 0;
}

/* (on the last close) */
static int
mic_dev_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	darwin_wants = 0;
	return 0;
}

static const struct cdevsw mic_cdevsw = {
	.d_open = mic_dev_open, .d_close = mic_dev_close, .d_read = mic_dev_read, .d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* ---- listening ---------------------------------------------------------------------------------------------- */

static uint32_t mic_secs = 10;

/*
 * The stream run, read for mic_secs (for_darwin: while Darwin has the device open): how loud it is, every
 * second (for Darwin: the first three, then every 30th); into the recording with rec_sound_mic=1; for
 * Darwin into the ring. False if it broke off: the stream not run, its reads not sent, nothing heard
 * for 1.5 s, or a write that did not read back.
 */
static bool
listen(bool for_darwin)
{
	uint32_t run[3] = { 0, 0, 0 }, frames = 0, samples_got = 0, seconds = 0, peak = 0, periods = 0, empty = 0, untouched = 0;
	int64_t sum = 0;
	uint64_t squares = 0, ch_squares[2] = { 0, 0 };
	uint32_t ch_samples[2] = { 0, 0 };
	unsigned next = 0;
	bool unmuted = false, settled = false, tapping = false, heard_nothing = false;
	uint64_t began = mach_absolute_time(), now, elapsed_ms, heard_ms = 0;   /* (heard_ms: the last period with samples) */
	struct hakios_apr_answer answer = { 0 };
	bool answered;

	read_ready = 0;
	reads_done = read_errors = 0;
	/*
	 * What the DSP leaves in the periods is told from what was there: each period filled with a
	 * pattern of its own and written out to memory, so that a period the DSP did not write still
	 * holds it (a cache invalidate then reads memory, not the pattern's own cache lines).
	 */
	for (unsigned p = 0; p < MIC_PERIODS; p++) {
		int16_t *samples = (int16_t *)(mic_memory + 4096 * p);

		if (bit_width == 32) {
			for (unsigned i = 0; i < 4096 / 4; i++) {
				((int32_t *)samples)[i] = (int32_t)(0x5a5a0000 + p);
			}
		} else {
			for (unsigned i = 0; i < MIC_PERIOD_FRAMES * MIC_CHANNELS; i++) {
				samples[i] = (int16_t)(0x5a5a + p);
			}
		}
	}
	hakios_cache_clean((uintptr_t)mic_memory, (uintptr_t)mic_memory + MIC_PERIODS * 4096);
	answered = hakios_adsp_apr(APR_SVC_ASM, MIC_STREAM_PORT, 0, ASM_SESSION_CMD_RUN_V2, run, sizeof(run), APR_WAIT_MS, &answer);
	if (!answered || answer.opcode != APR_BASIC_RSP_RESULT || answer.words[1] != 0) {
		not_done("the session, run", answered, &answer, answer.words[1]);
		return false;
	}
	say("mic: the session 2, run: done\n");
	for (unsigned p = 0; p < MIC_PERIODS; p++) {
		if (!mic_read(p)) {
			say("mic: a read could not be sent\n");
			return false;
		}
	}
	if (for_darwin) {
		say("mic: LISTENING for Darwin: %u reads of 20 ms given to the DSP\n", MIC_PERIODS);
	} else {
		say("mic: LISTENING: %u reads of 20 ms given to the DSP; for %u s\n", MIC_PERIODS, mic_secs);
	}
	uint8_t saved_lb[3] = { 0 };
	bool saved_lb_taken = false;

	step(NULL);             /* (listening is long by design: the watchdog is not for it) */
	if (scan == 3) {
		/*
		 * The codec's loopback and TX mode debug registers, scanned: what each mode does is not
		 * documented anywhere in the open drivers, so each value is tried for a second, and what
		 * comes out (if anything) is the level line. They are put back at the end.
		 */
		if (swr_read(codec_device, 0x347f, &saved_lb[0]) && swr_read(codec_device, 0x3482, &saved_lb[1]) &&
		    swr_read(codec_device, 0x3483, &saved_lb[2])) {
			saved_lb_taken = true;
			write_id = write_id < 14 ? write_id + 1 : 0;
			swr_write(codec_device, 0x347f, 1, write_id);
			{
				uint8_t dbg = 0;

				(void)swr_read(codec_device, 0x347f, &dbg);
				say("mic: the scan: TX_MODE_DBG_EN on (it reads %#x); LOOP_BACK_MODE and LB_IN_SEL_CTL 0 to 15, one a "
				    "second (they were %#x %#x %#x)\n", dbg, saved_lb[0], saved_lb[1], saved_lb[2]);
			}
		}
	} else if (scan == 1) {
		if (!put_bits(&tx_macro, "SMIC MUX1: the scan starts at SWR_MIC0", TX_DEC_MUX_CFG0, 0x0f, 1)) {
			return false;
		}
		say("mic: the scan: SMIC MUX1 is SWR_MIC0 for the first second, then SWR_MIC1 ... SWR_MIC7, one a second\n");
	} else if (scan == 2) {
		if (!put_bits(&tx_swr, "DP_PORT_CTRL (port 1): the scan starts at sample interval 0", SWRM_DP_PORT_CTRL_BANK(1, bank_now),
		    0xff, 0)) {
			return false;
		}
		say("mic: the scan: the master's DP1 sample interval is 0 for the first second, then 1 ... 15, one a second\n");
	}
	for (;;) {
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &now);
		elapsed_ms = now / NSEC_PER_MSEC;
		if (!unmuted && elapsed_ms >= 200) {            /* TX_MACRO_AMIC_UNMUTE_DELAY_MS */
			unmuted = dec1_unmute();
		}
		if (!settled && elapsed_ms >= 300) {            /* TX_MACRO_AMIC_HPF_DELAY_MS */
			settled = dec1_settled();
		}
		/* (once in a run: Darwin's later recordings, mic=4, are not shaken again) */
		if (tap == 1 && elapsed_ms >= 2000 && elapsed_ms < 3000) {
			hakios_haptic_pretend(20000);
			tapping = true;
		} else if (tap == 1 && elapsed_ms >= 3000) {
			hakios_haptic_pretend(0);
			tapping = false;
			tap = 2;
		}
		/* (and the run's end, at every level: hakios_mic_dsp_down() waits for this under mic_lock) */
		if ((for_darwin ? !darwin_wants : elapsed_ms >= mic_secs * 1000ull) || stopping || broken) {
			break;
		}
		/*
		 * Nothing with samples in it for 1.5 s: no read has come back, or the reads are refused or come
		 * back empty, or the DSP has stopped answering them. Asking again would go on for good, saying nothing.
		 */
		if (elapsed_ms - heard_ms > 1500) {
			if (reads_done == 0) {
				say("mic: NO READ HAS COME BACK in 1.5 s\n");
			} else {
				say("mic: NOTHING HEARD in 1.5 s (%u reads came back, %u errors): STOPPED\n", reads_done, read_errors);
			}
			heard_nothing = true;
			break;
		}
		if (!(read_ready & (1u << next))) {
			sleep_ms(2);
			continue;
		}
		OSBitAndAtomic(~(1u << next), &read_ready);
		{
			int16_t *samples = (int16_t *)(mic_memory + 4096 * next);
			/* 24 bits come packed in 3 bytes or in 32-bit words: the size read says which */
			uint32_t layout = bit_width;
			uint32_t got, bytes = MIC_PERIOD_FRAMES * MIC_CHANNELS * (bit_width == 16 ? 2 : 4);
			int16_t stereo[2 * 240];

			if (bit_width == 24) {
				layout = read_sizes[next] == MIC_PERIOD_FRAMES * MIC_CHANNELS * 4 ? 32 : 24;
			}
			got = layout == 16 ? read_sizes[next] / 2 : layout == 32 ? read_sizes[next] / 4 : read_sizes[next] / 3;
			hakios_cache_invalidate((uintptr_t)samples, (uintptr_t)samples + bytes);
			got = got > MIC_PERIOD_FRAMES * MIC_CHANNELS ? MIC_PERIOD_FRAMES * MIC_CHANNELS : got;
			empty += got == 0;
			if (bit_width == 16 && got > 0 && (uint16_t)samples[0] == (uint16_t)(0x5a5a + next) &&
			    (uint16_t)samples[got / 2 - 1] == (uint16_t)(0x5a5a + next)) {
				untouched++;           /* the DSP did not write this period: the pattern is still there */
			}
			if (bit_width == 32 && got > 0 && ((int32_t *)samples)[0] == (int32_t)(0x5a5a0000 + next) &&
			    ((int32_t *)samples)[got - 1] == (int32_t)(0x5a5a0000 + next)) {
				untouched++;
			}
			if (got > 0) {
				heard_ms = elapsed_ms;
			}
			{
				uint32_t period_peak = 0;
				int64_t period_sum = 0;

			for (uint32_t i = 0; i < got; i++) {
				/* wider words are taken at 16-bit scale, so the level means what it did: the ADC's low bits are kept */
				int32_t v;

				if (layout == 32) {
					v = ((int32_t *)samples)[i] >> 16;
				} else if (layout == 24) {
					const uint8_t *b = (const uint8_t *)samples + 3 * i;
					int32_t raw = b[0] | b[1] << 8 | b[2] << 16;

					v = (raw & 0x800000 ? raw | ~0xffffff : raw) >> 8;
				} else {
					v = samples[i];
				}
				uint32_t a = (uint32_t)(v < 0 ? -v : v);

				sum += v;
				period_sum += v;
				squares += (uint64_t)((int64_t)v * v);
				if (MIC_CHANNELS == 2) {
					ch_squares[i & 1] += (uint64_t)((int64_t)v * v);
					ch_samples[i & 1]++;
				}
				peak = a > peak ? a : peak;
				period_peak = a > period_peak ? a : period_peak;
			}
			if (trace && (trace > 1 || periods < 120)) {
				const uint8_t *b = (const uint8_t *)samples;

				say("mic: period %u: %u samples of %u bits (%u bytes read), peak %u, mean %lld; first bytes "
				    "%02x %02x %02x %02x %02x %02x %02x %02x\n", periods, got, layout, read_sizes[next], period_peak,
				    got ? period_sum / (int64_t)got : 0, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
			}
			}
			frames += got / MIC_CHANNELS;
			samples_got += got;
			if (for_darwin && bit_width == 16) {
				ring_put(samples, got);
			}
			if (bit_width == 16 && hakios_audio_recording_mic()) {
				for (uint32_t i = 0; i < got; i += 240) {
					uint32_t n = got - i < 240 ? got - i : 240;

					for (uint32_t j = 0; j < n; j++) {
						stereo[2 * j] = stereo[2 * j + 1] = samples[i + j];
					}
					hakios_audio_record_fed(stereo, n);
				}
			}
		}
		periods++;
		if (!mic_read(next)) {
			/* (that period would never come back, and this would wait on it for good, saying nothing) */
			say("mic: period %u could not be asked for again: STOPPED\n", next);
			broken = true;
			break;
		}
		next = (next + 1) % MIC_PERIODS;
		if (frames >= MIC_RATE) {
			uint64_t mean_square = squares / samples_got;
			uint32_t rms = 0;
			int db10 = -999;

			while ((uint64_t)(rms + 1) * (rms + 1) <= mean_square) {
				rms++;
			}
			if (rms > 0) {
				/* 20 log10(rms / 32768), in tenths, by a table of halvings: good enough to tell loud from quiet */
				uint32_t r = rms;
				int tenths = 0;

				while (r < 16384) {
					r *= 2;
					tenths -= 60;   /* 6.02 dB a halving, near enough */
				}
				db10 = tenths - (int)((32768 - r) * 60 / 16384);
			}
			seconds++;
			if (!for_darwin || seconds <= 3 || seconds % 30 == 0) {
				say("mic: second %u: %u frames (%u periods, %u empty), level %d.%d dBFS (rms %u), peak %u, mean %lld; "
				    "reads %u, errors %u%s%s\n", seconds, frames, periods, empty, db10 / 10, db10 < 0 ? -db10 % 10 : db10 % 10,
				    rms, peak, sum / (int64_t)samples_got, reads_done, read_errors, unmuted ? "" : " (muted)",
				    settled ? "" : " (settling)");
				if (untouched > 0) {
					say("mic:   %u of the periods still held the pattern: the DSP did not write them\n", untouched);
				}
				if (MIC_CHANNELS == 2) {
					say("mic:   channel 0: rms %u, channel 1: rms %u\n", rms_of(ch_squares[0], ch_samples[0]),
					    rms_of(ch_squares[1], ch_samples[1]));
					ch_squares[0] = ch_squares[1] = 0;
					ch_samples[0] = ch_samples[1] = 0;
				}
			}
			if (bias_sweep) {
				static const uint32_t vout[] = { 0, 10, 20, 35 };

				if (seconds >= 2 && seconds <= 5) {
					say("mic: the test: MIC BIAS1 output %u (%u mV)\n", vout[seconds - 2], 1000 + 50 * vout[seconds - 2]);
					(void)codec_bits(WCD_ANA_MICB1, 0x3f, vout[seconds - 2]);
				} else if (seconds == 6) {
					say("mic: the test: MIC BIAS1 off\n");
					(void)codec_bits(WCD_ANA_MICB1, 0xc0, 0x00);
				} else if (seconds == 7) {
					say("mic: the test: MIC BIAS1 on again at 2.75 V\n");
					(void)codec_bits(WCD_ANA_MICB1, 0xc0, 0x40);
				}
			}
			if (bias_test) {
				/* a change of the mic bias or of the gain moves the ADC's DC as well: a transient says it got there */
				if (seconds == 2) {
					say("mic: the test: MIC BIAS1 off\n");
					(void)codec_bits(WCD_ANA_MICB1, 0xc0, 0x00);
				} else if (seconds == 3) {
					say("mic: the test: MIC BIAS1 on\n");
					(void)codec_bits(WCD_ANA_MICB1, 0xc0, 0x40);
				} else if (seconds == 4) {
					say("mic: the test: ADC1 volume 20\n");
					(void)codec_bits(WCD_ANA_TX_CH1, 0x1f, 20);
				} else if (seconds == 5) {
					say("mic: the test: ADC1 volume 6\n");
					(void)codec_bits(WCD_ANA_TX_CH1, 0x1f, 6);
				}
			}
			if (scan == 1) {
				uint32_t was = seconds % 8 ? seconds % 8 : 8;   /* (1..8: SWR_MIC0..7) */
				uint32_t now_input = was == 8 ? 1 : was + 1;

				if (!put_bits(&tx_macro, "SMIC MUX1: the scan's next input", TX_DEC_MUX_CFG0, 0x0f, now_input)) {
					return false;
				}
				say("mic: the scan: second %u was SWR_MIC%u; SMIC MUX1 is SWR_MIC%u now\n", seconds, was - 1, now_input - 1);
			} else if (scan == 2) {
				uint32_t next_si = seconds % 16;

				if (!put_bits(&tx_swr, "DP_PORT_CTRL (port 1): the scan's sample interval",
				    SWRM_DP_PORT_CTRL_BANK(1, bank_now), 0xff, next_si)) {
					return false;
				}
				say("mic: the scan: second %u was the master's DP1 sample interval %u; it is %u now\n", seconds,
				    (next_si + 15) % 16, next_si);
			} else if (scan == 3) {
				uint8_t n = (uint8_t)(seconds % 16), dbg0 = 0, dbg1 = 0;

				write_id = write_id < 14 ? write_id + 1 : 0;
				swr_write(codec_device, 0x3483, n, write_id);
				write_id = write_id < 14 ? write_id + 1 : 0;
				swr_write(codec_device, 0x3482, n, write_id);
				(void)swr_read(codec_device, 0x3480, &dbg0);
				(void)swr_read(codec_device, 0x3481, &dbg1);
				say("mic: the scan: LOOP_BACK_MODE and LB_IN_SEL_CTL %u; TX_MODE_DBG_0_1 %#x, _2_3 %#x\n", n, dbg0,
				    dbg1);
			}
			frames = samples_got = periods = empty = untouched = peak = 0;
			sum = 0;
			squares = 0;
		}
	}
	if (tapping) {
		/* (a recording that ended while the motor ran: it is not run again in the next) */
		hakios_haptic_pretend(0);
		tap = 2;
	}
	if (saved_lb_taken) {
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, 0x3482, saved_lb[1], write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, 0x3483, saved_lb[2], write_id);
		write_id = write_id < 14 ? write_id + 1 : 0;
		swr_write(codec_device, 0x347f, saved_lb[0], write_id);
		say("mic: the scan: the loopback and TX mode debug registers are put back\n");
	}
	if (!for_darwin) {
		uint32_t status = swr_rd(SWRM_INTERRUPT_STATUS);

		say("mic: the SoundWire master's interrupt status after listening: %#x (read FIFO: underflow %u, overflow %u; "
		    "command error %u, read-enable mismatch %u)\n", status, (status >> 5) & 1, (status >> 4) & 1, (status >> 7) & 1,
		    (status >> 9) & 1);
	}
	return !heard_nothing && !broken;
}

static void
undo(void)
{
	step("undo: what was started is stopped, what was written put back");
	dsp_off();
	dec1_off();
	dec_other_off();
	va_mic_off();
	master_off();
	tx_clocks_off();
	pins_restore();
	reset_restore();
	clocks_off();
}

/*
 * Everything up to the stream's run, in a recording's order; false if any of it fails. (Not all of it
 * sets `broken': a vote refused, a link that does not come up, a codec that does not show up do not.)
 */
static bool
path_up(void)
{
#ifndef FAKEKERNEL_H
	if (supplies && !codec_supplies()) {
		return false;
	}
#endif
	step("the LPASS's votes and clocks");
	if (!clocks_on()) {
		say("mic: the clocks were not all given: the blocks are not touched\n");
		return false;
	}
	say("mic: the codec's reset on gpio%u: TLMM offset %#x (the tile the SoC file puts it in), then the pins\n", RESET_PIN,
	    TLMM_CFG_RESET);
	step("the codec's reset and the SoundWire pins");
	if (!reset_release() || !pins_on()) {
		return false;
	}
	if (level == 2 && path_step == 1) {
		say("mic: stops after the codec's reset and the pins (mic_step=1)\n");
		return true;
	}
	step("the TX macro's clocks and the SoundWire master");
	if (!tx_clocks_on() || !master_on()) {
		return false;
	}
	/* the master's interrupt status is read here, and clears: what it shows later is this run's */
	{
		uint32_t status = swr_rd(SWRM_INTERRUPT_STATUS);

		say("mic: the SoundWire master's interrupt status after it came up: %#x\n", status);
	}
	if (level == 2 && path_step == 2) {
		say("mic: stops after the SoundWire master's start (mic_step=2)\n");
		return true;
	}
	step("the codec's TX device on the bus");
	sleep_ms(5);    /* ("5 ms for SoundWire's auto-enumeration", wcd938x_bind()) */
	if ((codec_device = codec_wait()) == 0) {
		return false;
	}
	if (level == 2 && path_step == 3) {
		say("mic: stops after the codec's enumeration (mic_step=3)\n");
		return true;
	}
	step("the codec's registers");
	swr_write(0xf, SWRS_SCP_INT_STATUS_MASK_1, 0x04, 0xf);  /* (swrm_runtime_resume(): broadcast) */
	sleep_ms(10);
	if (!quiet) {
		codec_look();
	}
	if (level < 3) {
		return true;
	}
	/*
	 * One at a time, each named before it: a step that does not come back leaves its name as the log's
	 * last line (and the watchdog says it after ten seconds), where a chain of && told nothing.
	 */
	step("the digital codec's version (bolero)");
	if (!bolero_look()) {
		return false;
	}
	step("the codec's init (wcd938x_init_reg)");
	if (!codec_init()) {
		return false;
	}
	if (top_clk != 0) {
		step("the codec's top clock config (the clock notification's bits)");
		if (!codec_bits(0x3407, 0x06, top_clk & 0x06)) {
			return false;
		}
	}
	step("the DSP's stream and path");
	if (!dsp_path_on()) {
		return false;
	}
	step("the DSP's codec DMA port");
	if (!dsp_port_on()) {
		return false;
	}
	step(decimator ? "the TX macro's decimator 1" : "the TX macro's decimator 0 (mic_dec=0)");
	if (!dec1_on()) {
		return false;
	}
	if (both && !dec_other_on()) {
		return false;
	}
	if (adc_on && !adc1_on()) {
		return false;
	}
	step("the SoundWire data path");
	if (!datapath_on()) {
		return false;
	}
	/*
	 * The master's interrupt status: the read FIFO underflowing (the codec sends nothing), overflowing
	 * (it sends more than is read) or a command error is the difference between a dead codec TX and a
	 * wrong port setup, where the level alone says only "zero".
	 */
	{
		uint32_t status = swr_rd(SWRM_INTERRUPT_STATUS);

		say("mic: the SoundWire master's interrupt status after the setup: %#x (read FIFO: underflow %u, overflow %u; "
		    "command error %u, read-enable mismatch %u, auto-enum failed %u)\n", status, (status >> 5) & 1, (status >> 4) & 1,
		    (status >> 7) & 1, (status >> 9) & 1, (status >> 11) & 1);
	}
	if (!quiet) {
		codec_state();
	}
	return true;
}

/*
 * mic=4: the path up whenever Darwin opens /dev/hakios-mic, down when it closes it; after three
 * recordings that broke off, no more until the run ends. After one that broke off, the next waits
 * until Darwin has closed the device and opened it again, and RETRY_MS at least: its audio server
 * may well open it again at once.
 */
#define RETRY_MS                1000

static void
for_darwin(void)
{
	int major = cdevsw_add(-1, &mic_cdevsw);
	unsigned recordings = 0, failures = 0;

	ring = kalloc_data(RING_FRAMES * sizeof(int16_t), Z_WAITOK | Z_ZERO);
	if (ring == NULL || major < 0 ||
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
		say("mic: /dev/hakios-mic cannot be made\n");
		return;
	}
	say("mic: THE MICROPHONE IS DARWIN'S (/dev/hakios-mic) from here on, until the run ends: it listens only while Darwin records\n");
	while (!stopping) {
		uint64_t began, ns;
		bool failed, closed;

		if (!darwin_wants) {
			sleep_ms(20);
			continue;
		}
		lck_mtx_lock(&mic_lock);
		if (stopping) {
			lck_mtx_unlock(&mic_lock);
			break;
		}
		recordings++;
		quiet = recordings > 1;
		ring_primed = false;
		ring_skipped = ring_dry = 0;
		ring_read = __atomic_load_n(&ring_written, __ATOMIC_ACQUIRE);
		began = mach_absolute_time();
		say("mic: Darwin records (%u): the path up%s\n", recordings, quiet ? " (the lines that say all went well are not said again)" :
		    "");
		failed = !path_up() || !listen(true) || broken;
		absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
		say("mic: Darwin's recording %u %s after %llu.%llu s; last: %s; %llu frames skipped as too late, %llu reads found too little\n",
		    recordings, failed ? "BROKE OFF" : "ended", ns / NSEC_PER_SEC, ns % NSEC_PER_SEC / (NSEC_PER_SEC / 10), last_write,
		    ring_skipped, ring_dry);
		undo();
		lck_mtx_unlock(&mic_lock);
		if (dsp_held) {
			break;          /* (said where the DSP did not answer) */
		}
		if (failed) {
			broken = false;
			if (++failures >= 3) {
				say("mic: three recordings broke off: the microphone stays off until the run ends\n");
				break;
			}
			closed = false;
			for (unsigned waited = 0; (!closed || waited < RETRY_MS) && !stopping; waited += 20) {
				closed = closed || !darwin_wants;
				sleep_ms(20);
			}
		}
	}
}

static void
mic_thread(__unused void *parameter, __unused wait_result_t result)
{
	say("mic: level %u: %s\n", level, level == 1 ? "a look, after the LPASS's votes and clocks; nothing written to the codec" :
	    level == 2 ? "the codec brought up to answer on SoundWire, nothing of it set; then all undone" :
	    level == 3 ? "the main microphone, as Android records from it, listened to; then all undone" :
	    "the main microphone for Darwin (/dev/hakios-mic), up while Darwin records");
	if (level == 4) {
		for_darwin();
	} else {
		lck_mtx_lock(&mic_lock);
		if (stopping) {
			/* (the run ended before this began: nothing is brought up after hakios_mic_dsp_down() has undone it) */
			say("mic: the run has ended: nothing brought up\n");
		} else if (level == 1) {
			step("the look");
			if (clocks_on()) {
				sleep_ms(10);
				look();
			} else {
				say("mic: the clocks were not all given: the blocks are not touched\n");
			}
		} else {
			bool done = path_up() && (level < 3 || listen(false));

			say("mic: %s; last: %s\n", !done || broken ? "STOPPED" : level >= 3 ? "listened" : "done", last_write);
		}
		undo();
		lck_mtx_unlock(&mic_lock);
	}
	running = false;
	say("mic: done\n");
	thread_terminate(current_thread());
}

void
hakios_mic_dsp_up(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("mic", &level, sizeof(level)) || level == 0) {
		return;
	}
	PE_parse_boot_argn("mic_step", &path_step, sizeof(path_step));
	if (!hakios_board_has(HAKIOS_HAS_MIC_WCD938X)) {
		/* the codec, its pins and its SoundWire wiring below are one phone's */
		say("mic: disabled: this board's board.dts lists no \"mic-wcd938x\"\n");
		level = 0;
		return;
	}
	if (hakios_board()->pins.tlmm == 0 || hakios_board()->lpass.tx_macro == 0) {
		say("mic: disabled: the SoC file does not say where the pins and the audio subsystem's blocks are (pins { }, lpass { })\n");
		level = 0;
		return;
	}
	if (!hakios_board()->mic.wired) {
		say("mic: disabled: the board file does not say which pin the codec's reset is on (mic { })\n");
		level = 0;
		return;
	}
	blocks_from_board();
	level = level > 4 ? 4 : level;
	PE_parse_boot_argn("mic_secs", &mic_secs, sizeof(mic_secs));
	PE_parse_boot_argn("mic_input", &smic_input, sizeof(smic_input));
	PE_parse_boot_argn("mic_dec", &decimator, sizeof(decimator));
	PE_parse_boot_argn("mic_channels", &mic_channels, sizeof(mic_channels));
	PE_parse_boot_argn("mic_bits", &bit_width, sizeof(bit_width));
	bit_width = bit_width == 32 ? 32 : bit_width == 24 ? 24 : 16;
	PE_parse_boot_argn("mic_afe_ch", &afe_channel, sizeof(afe_channel));
	PE_parse_boot_argn("mic_master_port", &master_port, sizeof(master_port));
	master_port = master_port < 1 ? 1 : master_port > 7 ? 7 : master_port;
	PE_parse_boot_argn("mic_both", &both, sizeof(both));
	PE_parse_boot_argn("mic_trace", &trace, sizeof(trace));
	PE_parse_boot_argn("mic_bias_test", &bias_test, sizeof(bias_test));
	PE_parse_boot_argn("mic_bias_sweep", &bias_sweep, sizeof(bias_sweep));
	PE_parse_boot_argn("mic_supplies", &supplies, sizeof(supplies));
	decimator = decimator == 0 ? 0 : 1;
	PE_parse_boot_argn("mic_adc", &adc_on, sizeof(adc_on));
	PE_parse_boot_argn("mic_main", &main_timing, sizeof(main_timing));
	PE_parse_boot_argn("mic_test", &test_bits, sizeof(test_bits));
	PE_parse_boot_argn("mic_tap", &tap, sizeof(tap));
	PE_parse_boot_argn("mic_scan", &scan, sizeof(scan));
	PE_parse_boot_argn("mic_adc2", &adc2, sizeof(adc2));
	PE_parse_boot_argn("mic_adc4", &adc4, sizeof(adc4));
	PE_parse_boot_argn("mic_hdr12", &hdr12, sizeof(hdr12));
	PE_parse_boot_argn("mic_adc_vol", &adc_volume, sizeof(adc_volume));
	adc_volume = adc_volume > 20 ? 20 : adc_volume;
	PE_parse_boot_argn("mic_adc_mode", &adc_mode, sizeof(adc_mode));
	PE_parse_boot_argn("mic_top_clk", &top_clk, sizeof(top_clk));
	adc_mode &= 0xf;
	switch (adc_mode) {
	case 5:  adc_rate = 1; break;    /* LP: 4.8 MHz */
	case 9:  adc_rate = 5; break;    /* ULP1: 1.2 MHz */
	case 0xb: adc_rate = 6; break;   /* ULP2: 0.6 MHz */
	default: adc_rate = 0; break;    /* HIFI, LO_HIF, NORMAL: 9.6 MHz */
	}
	mic_secs = mic_secs < 1 ? 1 : mic_secs > 600 ? 600 : mic_secs;
	running = true;
	if (watch_call == NULL) {
		watch_call = thread_call_allocate_with_options(watch_tick, NULL, THREAD_CALL_PRIORITY_KERNEL, 0);
	}
	if (watch_call != NULL) {
		watch_again();
	}
	if (kernel_thread_start(mic_thread, NULL, &thread) != KERN_SUCCESS) {
		running = false;
		return;
	}
	thread_deallocate(thread);
}

void
hakios_mic_dsp_down(void)
{
	stopping = true;
	if (running) {
		lck_mtx_lock(&mic_lock);
		undo();
		lck_mtx_unlock(&mic_lock);
	}
}
