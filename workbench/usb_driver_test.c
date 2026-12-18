/*
 * The USB driver itself (drivers/board/usb.c), run as a host program against a model of the
 * controller's registers: GCC's power and clocks, the DWC3's identity, role and device state, the
 * Qualcomm wrapper, and the apps SMMU's stream matches and context banks. What is tested first is
 * what the look must never do: a write, or a read of the controller while its power or clocks are
 * off (which on the phone is an external abort).
 *
 *   usb_driver_test SCENARIO      one scenario a process: the driver keeps its state in statics
 */
#include <string.h>
#include <unistd.h>

#include "fakekernel.h"

#pragma GCC diagnostic ignored "-Wformat"

extern char log_text[];
int tsleep(void *chan, int pri, const char *wmesg, int timo);

/* the addresses of the test phone (workbench/devices/phone-usb/soc.dtsi) */
#define GCC_BASE        0x00100000u
#define USB_BASE        0x0a600000u
#define SMMU_BASE       0x15000000u
#define WINDOW          0x00100000u

static uint32_t model_gcc[0x20000 / 4];
static uint32_t model_dwc[WINDOW / 4];
static uint32_t model_smmu[0x10000 / 4];
static unsigned unexpected_reads, unexpected_writes, dwc_reads;

static uint32_t *
reg(uint32_t *window, uint32_t offset)
{
	return &window[offset / 4];
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	if (address >= GCC_BASE && address < GCC_BASE + 0x20000) {
		return *reg(model_gcc, address - GCC_BASE);
	}
	if (address >= USB_BASE && address < USB_BASE + WINDOW) {
		dwc_reads++;
		return *reg(model_dwc, address - USB_BASE);
	}
	if (address >= SMMU_BASE && address < SMMU_BASE + 0x10000) {
		return *reg(model_smmu, address - SMMU_BASE);
	}
	unexpected_reads++;
	return 0;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	(void)address;
	(void)value;
	unexpected_writes++;
}

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
void selrecord(struct proc *p, struct selinfo *s, void *wql) { (void)p; (void)s; (void)wql; }
void selwakeup(struct selinfo *s) { (void)s; }
int tsleep(void *chan, int pri, const char *wmesg, int timo) { (void)chan; (void)pri; (void)wmesg; (void)timo; return 0; }
uint64_t kvtophys(vm_offset_t va) { return va; }

/* the console tee the serial port reads (osfmk/arm64/loader_return.c in the kernel) */
char loader_log_tee[4 * 1024 * 1024];
volatile uint64_t loader_log_tee_total;
const uint32_t loader_log_tee_size = sizeof(loader_log_tee);

/* (the driver's includes are the kernel's: the fake kernel answers for them) */
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/usb.c"
/* (the DWC3 core has functions of its own called rd() and wr(): the macros of the kernel for its registers end here) */
#undef rd
#undef wr
#include "board/usb_dwc3.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* ---- the hardware's model, as the firmware leaves it ------------------------------- */

static void
phone(const char *name)
{
	board = name;
	if (hakios_board() == NULL) {
		fprintf(stderr, "no board %s\n", name);
		exit(2);
	}
}

static void
reset_model(void)
{
	memset(model_gcc, 0, sizeof(gcc));
	memset(model_dwc, 0, sizeof(dwc));
	memset(model_smmu, 0, sizeof(smmu));
	unexpected_reads = unexpected_writes = dwc_reads = 0;

	/* GCC: the USB30_PRIM power domain on, its master and sleep clocks running */
	*reg(model_gcc, 0xf004) = 1u << 31;
	*reg(model_gcc, 0xf010) = 0;
	*reg(model_gcc, 0xf018) = 0;
	/* the DWC3: DWC_usb31 1.10a, device role, high speed, configured, event buffer */
	*reg(model_dwc, 0xc120) = 0x5533330a;
	*reg(model_dwc, 0xc140) = 0x00203000;
	*reg(model_dwc, 0xc110) = 2u << 12;
	*reg(model_dwc, 0xc118) = 0x7;
	*reg(model_dwc, 0xc700) = 2;
	*reg(model_dwc, 0xc704) = 1u << 31;
	*reg(model_dwc, 0xc70c) = 2;
	*reg(model_dwc, 0xc400) = 0x12345000;
	*reg(model_dwc, 0xc404) = 0x1;
	*reg(model_dwc, 0xc408) = 0x1000;
	*reg(model_dwc, 0xf8810) = (1u << 20) | (1u << 28);
	/* the SMMU: eight matches and contexts, 4 KiB pages; SMR5 takes stream 0, bypassed to context 5 */
	*reg(model_smmu, 0x000) = 0;
	*reg(model_smmu, 0x020) = 8;
	*reg(model_smmu, 0x024) = 8;
	*reg(model_smmu, 0x800 + 4 * 5) = (1u << 31) | 0;
	*reg(model_smmu, 0xc00 + 4 * 5) = (1u << 16) | 5;
}

/* ---- scenarios ----------------------------------------------------------------------- */

static void
off_by_default(void)
{
	phone("phone-usb");
	boot_args = "";
	hakios_usb_init();
	CHECK(log_text[0] == 0, "without usb=N: not a word (%s)", log_text);
	CHECK(dwc_reads == 0 && unexpected_reads == 0, "and not a register read");
}

static void
look_only(void)
{
	phone("phone-usb");
	reset_model();
	boot_args = "usb=1";
	hakios_usb_init();
	CHECK(logged("usb: level 1: a look, reading only"), "the level is said: %s", log_text);
	CHECK(logged("usb: GCC USB30_PRIM GDSC 0x80000000: powered"), "the power domain is read: %s", log_text);
	CHECK(logged("usb: DWC3 GSNPSID 0x5533330a"), "the controller's identity is read: %s", log_text);
	CHECK(logged("port role 2: device"), "its role: %s", log_text);
	CHECK(logged("usb: SMR5 0x80000000 (id 0 mask 0) takes stream 0"), "the SMMU's match: %s", log_text);
	CHECK(logged("type 1 (BYPASS), context 5"), "and where it sends it: %s", log_text);
	CHECK(unexpected_writes == 0, "the look writes nothing (%u writes)", unexpected_writes);
}

static void
power_off()
{
	phone("phone-usb");
	reset_model();
	*reg(model_gcc, 0xf004) = 0;
	boot_args = "usb=1";
	hakios_usb_init();
	CHECK(logged("the controller's power or clocks are off: its registers are not read"), "said: %s", log_text);
	CHECK(dwc_reads == 0, "and no controller register is read (%u)", dwc_reads);
}

static void
translation(void)
{
	phone("phone-usb");
	reset_model();
	*reg(model_smmu, 0xc00 + 4 * 5) = 5;                  /* S2CR5: translation, context 5 */
	*reg(model_smmu, 0x1000 + 4 * 5) = 0x10000;           /* CBAR5: stage 1 */
	*reg(model_smmu, 0x1800 + 4 * 5) = 1;                 /* CBA2R5: 64-bit TTBR */
	*reg(model_smmu, 0x7000 + 0x00) = 1;                  /* CB5 SCTLR: translation on */
	*reg(model_smmu, 0x7000 + 0x30) = 0x2f;
	boot_args = "usb=1";
	hakios_usb_init();
	CHECK(logged("type 0 (translation), context 5"), "the match translates: %s", log_text);
	CHECK(logged("usb:   CBAR5 0x10000 CBA2R 0x1"), "its context bank: %s", log_text);
	CHECK(logged("usb:   CB5 SCTLR 0x1 TCR 0x2f"), "and that bank's attributes: %s", log_text);
}

static void
no_match(void)
{
	phone("phone-usb");
	reset_model();
	*reg(model_smmu, 0x800 + 4 * 5) = 0;                  /* SMR5 not valid */
	*reg(model_smmu, 0x000) = 1u << 10;                   /* unmatched streams fault */
	boot_args = "usb=1";
	hakios_usb_init();
	CHECK(logged("usb: no SMMU match takes stream 0"), "said: %s", log_text);
	CHECK(logged("NOWHERE (unmatched streams fault)"), "and where the DMA would go: %s", log_text);
}

static void
loader_keeps_it(void)
{
	phone("phone-usb");
	reset_model();
	boot_args = "usb=2 bootcpu=7";
	hakios_usb_init();
	CHECK(logged("the loader keeps a core of its own (bootcpu=7) and serves its link on this controller: left to it"),
	    "with the loader on core 0 and no usbfree=1, the controller is not taken: %s", log_text);
	CHECK(unexpected_writes == 0, "and nothing is written");
}

static void
power_off_takeover(void)
{
	phone("phone-usb");
	reset_model();
	*reg(model_gcc, 0xf004) = 0;            /* the controller's power domain off: its registers would abort */
	boot_args = "usb=2 bootcpu=7 usbfree=1";
	hakios_usb_init();
	CHECK(logged("the controller is not powered, clocked and in device mode as the firmware leaves it: not taken"),
	    "said: %s", log_text);
	CHECK(dwc_reads == 0 && unexpected_writes == 0, "the controller registers were not read, and nothing written");
}

static void
board_without_the_part(void)
{
	phone("phone-video");
	boot_args = "usb=1";
	hakios_usb_init();
	CHECK(logged("lists no \"usb-dwc3\""), "said: %s", log_text);
	CHECK(unexpected_reads == 0 && dwc_reads == 0, "and nothing is read");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "off_by_default", off_by_default }, { "look_only", look_only }, { "power_off", power_off },
		{ "translation", translation }, { "no_match", no_match }, { "board_without_the_part", board_without_the_part },
		{ "loader_keeps_it", loader_keeps_it }, { "power_off_takeover", power_off_takeover },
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
			fprintf(stderr, "%-22s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}

