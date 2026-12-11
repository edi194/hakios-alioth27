/*
 * The trap counters of the instruction emulator (arch/arm64/kernel/a64emu_stats.c), compiled as they are. Traps are told
 * to them as a64emu.c tells them, from the CPU (fake_core) and the process the test says; then what the sysctls and the
 * log line say, and when the line's call is entered. No clock runs the call here: the test runs it.
 *
 *   a64emu_stats_test SCENARIO      one scenario a process
 */
#include <stdarg.h>

#include "fakekernel.h"

#define TUNABLE(type, var, name, value)                 type var = value
#define TUNABLE_WRITEABLE(type, var, name, value)       type var = value
#define STARTUP(phase, rank, fn)                        __attribute__((unused)) static void (*const startup_##fn)(void) = fn
#define __improbable(x)                                 __builtin_expect(!!(x), 0)
#define os_atomic_thread_fence(order)                   __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define os_atomic_inc_orig(pointer, order)              __atomic_fetch_add((pointer), 1, __ATOMIC_RELAXED)

/* preemption: how deep it is off now, and how many times it was turned off */
static int preemption_off, preemption_offs;
static void disable_preemption(void) { preemption_off++, preemption_offs++; }
static void enable_preemption(void) { preemption_off--; }
static int cpu_number(void) { return (int)fake_core; }

/* the processes: the one that traps is the_task */
struct fake_task {
	int pid;
	const char *name;
};
typedef struct fake_task *task_t;
static struct fake_task processes[] = { { 45, "SpringBoard" }, { 300, "WebContent" }, { 77, "a-process-with-a-long-name" } };
static task_t the_task = &processes[0];
static task_t current_task(void) { return the_task; }
static void *get_bsdtask_info(task_t task) { return task; }
static int test_proc_pid(proc_t p) { return ((struct fake_task *)(void *)p)->pid; }
#define proc_pid test_proc_pid
char *proc_name_address(void *p);
char *proc_name_address(void *p) { return (char *)(uintptr_t)((struct fake_task *)p)->name; }

/* the program's memory, where a word that was not emulated is read */
#define USER_BASE       0x100000000ull
static uint8_t user_mem[4096];

static int
test_copyin(user_addr_t from, void *to, size_t length)
{
	if (from < USER_BASE || from - USER_BASE > sizeof(user_mem) || length > sizeof(user_mem) - (from - USER_BASE)) {
		return EFAULT;
	}
	memcpy(to, &user_mem[from - USER_BASE], length);
	return 0;
}
#define copyin test_copyin

/* the line's call: entered (how many times, and when for), never run but by the test */
static unsigned entered;
static uint64_t entered_for;

static bool
test_enter_delayed(thread_call_t call, uint64_t deadline)
{
	(void)call;
	entered++;
	entered_for = deadline;
	return false;
}
#define thread_call_enter_delayed test_enter_delayed

/* the loader's log (fakekernel.c's loader_log_line() writes it), its lines; and the console */
extern char log_text[1 << 16];
static char console_text[1 << 16];

static unsigned
lines_logged(void)
{
	unsigned n = 0;

	for (const char *c = log_text; *c != 0; c++) {
		n += *c == '\n';
	}
	return n;
}
#define log_lines lines_logged()

static int __attribute__((format(printf, 1, 2), unused))
test_console(const char *format, ...)
{
	size_t used = strlen(console_text);
	va_list list;
	int n;

	va_start(list, format);
	n = vsnprintf(console_text + used, sizeof(console_text) - used, format, list);
	va_end(list);
	return n;
}

static size_t
test_strlcpy(char *to, const char *from, size_t size)
{
	size_t length = strlen(from);

	if (size != 0) {
		size_t n = length < size - 1 ? length : size - 1;

		memcpy(to, from, n);
		to[n] = 0;
	}
	return length;
}

#define printf  test_console
#define strlcpy test_strlcpy
#include "../arch/arm64/kernel/a64emu_stats.c"
#undef printf
#undef copyin

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* a64emu.c's kinds, as it numbers them */
enum { RET, BR, BLR, PAC, PACGA, LDRA, RCPC2, FJCVTZS, SB, KINDS };

/* a trap on CPU cpu, of process p, at pc: emulated (done) as kind, or not */
static void
trap(unsigned cpu, unsigned p, uint64_t pc, unsigned kind, uint32_t instr, bool done)
{
	fake_core = cpu;
	the_task = &processes[p];
	hakios_a64emu_stats(kind, KINDS, pc, instr, done);
}

static const char *
sysctl_text(int (*handler) SYSCTL_HANDLER_ARGS)
{
	static char text[8192];
	struct sysctl_req req = { NULL, 0, text, sizeof(text), 0 };

	memset(text, 0, sizeof(text));
	CHECK(handler(NULL, NULL, 0, &req) == 0 && req.oldidx == strlen(text) + 1, "the sysctl's answer, %zu bytes", req.oldidx);
	return text;
}

#define HAS(text, part) CHECK(strstr((text), (part)) != NULL, "no \"%s\" in:\n%s", (part), (text))

/* each trap counted once, by its class and the CPU it was taken on; preemption off around it, and on again after */
static void
by_cpu_and_class(void)
{
	const char *text;
	uint32_t sha512h = 0xce608000;

	a64emu_stats_init();
	memcpy(&user_mem[0x40], &sha512h, sizeof(sha512h));
	for (unsigned i = 0; i < 3; i++) {
		trap(0, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	}
	trap(4, 1, USER_BASE + 0x200, FJCVTZS, 0x1e7e0020, true);
	trap(4, 1, USER_BASE + 0x200, FJCVTZS, 0x1e7e0020, true);
	trap(4, 1, USER_BASE + 0x40, KINDS, 0, false);         /* an instruction the emulator does not know */
	trap(7, 0, 0x1000, LDRA, 0, false);                   /* one it knows, whose access failed (its word not readable) */
	CHECK(preemption_off == 0 && preemption_offs == 7, "preemption off %d deep, %d times", preemption_off, preemption_offs);

	text = sysctl_text(sysctl_a64emu);
	HAS(text, "a64emu: 7 traps since boot; a line every 10 s");
	HAS(text, "\nRETAA/RETAB 3: cpu0 3\n");
	HAS(text, "\nFJCVTZS 2: cpu4 2\n");
	HAS(text, "\nmiss 1: cpu4 1\n");
	HAS(text, "\nfault 1: cpu7 1\n");
	HAS(text, "\nall 7: cpu0 3, cpu4 3, cpu7 1\n");
	CHECK(strstr(text, "BLRAA*") == NULL, "a class with no traps is not listed:\n%s", text);

	/* the miss and the fault said one by one, with the word read where the process is */
	HAS(log_text, "a64emu: WebContent[300]: 0xce608000 at 0x100000040 not emulated (an instruction it does not know)");
	HAS(log_text, "a64emu: SpringBoard[45]: 0 at 0x1000 not emulated (its memory access failed)");
	CHECK(log_lines == 2 && console_text[0] == 0, "%u lines, none on the console: %s", log_lines, console_text);
}

/* the addresses that trap most, merged over the CPUs by address and process, most first */
static void
top_addresses(void)
{
	const char *text;

	a64emu_stats_init();
	for (unsigned i = 0; i < 100; i++) {
		trap(i % 2, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);       /* on two CPUs: one entry of 100 */
	}
	for (unsigned i = 0; i < 30; i++) {
		trap(0, 1, USER_BASE + 0x100, BLR, 0xd73f0843, true);          /* the same address in another process */
	}
	for (unsigned i = 0; i < 10; i++) {
		trap(2, 2, USER_BASE + 0x300, PAC, 0xdac10020, true);
	}
	text = sysctl_text(sysctl_a64emu_top);
	HAS(text, "count process[pid] address class instruction (3 addresses; each count at least that)\n"
	    "100 SpringBoard[45] 0x100000100 RETAA/RETAB 0xd65f0bff\n"
	    "30 WebContent[300] 0x100000100 BLRAA* 0xd73f0843\n"
	    "10 a-process-with-a[77] 0x100000300 PAC/AUT 0xdac10020\n");
}

/*
 * A table that 500 other addresses go through, twice each, keeps the one that traps all the time, with its whole count;
 * the others count each other down (a full bucket of addresses seen twice), and the classes stay exact
 */
static void
heavy_hitter_kept(void)
{
	const char *text;

	a64emu_stats_init();
	for (unsigned i = 0; i < 10; i++) {
		trap(0, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	}
	for (unsigned i = 0; i < 500; i++) {
		trap(0, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
		trap(0, 1, 0x200000000ull + 4 * i, BLR, 0xd73f0843, true);
		trap(0, 1, 0x200000000ull + 4 * i, BLR, 0xd73f0843, true);
	}
	for (unsigned i = 0; i < 490; i++) {
		trap(0, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	}
	text = sysctl_text(sysctl_a64emu);
	HAS(text, "\nRETAA/RETAB 1000: cpu0 1000\n");
	HAS(text, "\nBLRAA* 1000: cpu0 1000\n");
	HAS(text, "\nall 2000: cpu0 2000\n");
	CHECK(strstr(text, "table: 32 addresses a CPU; 0 traps") == NULL && strstr(text, "table: 32 addresses a CPU; ") != NULL,
	    "some counted down:\n%s", text);
	text = sysctl_text(sysctl_a64emu_top);
	HAS(text, "\n1000 SpringBoard[45] 0x100000100 RETAA/RETAB 0xd65f0bff\n");
}

/*
 * The line: its call entered by the first trap, and by no other while it is entered; made when there were traps since the
 * last, the call entered again then; when there were none, no line, and the next trap enters the call. a64emu_secs=0: no
 * call entered at all.
 */
static void
the_line(void)
{
	a64emu_stats_init();
	a64emu_line_call(NULL, NULL);
	CHECK(log_lines == 0 && entered == 0, "nothing trapped: no line (%u), the call not entered (%u)", log_lines, entered);

	trap(1, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	CHECK(entered == 1 && entered_for > mach_absolute_time(), "the first trap enters the call (%u), for later", entered);
	for (unsigned i = 0; i < 4; i++) {
		trap(5, 1, USER_BASE + 0x200, FJCVTZS, 0x1e7e0020, true);
	}
	CHECK(entered == 1, "not again while it is entered (%u)", entered);

	a64emu_line_call(NULL, NULL);
	CHECK(log_lines == 1 && entered == 2, "a line (%u), the call entered again (%u)", log_lines, entered);
	HAS(log_text, "a64emu: 5 traps in the last ");
	HAS(log_text, " s (RETAA/RETAB 1, FJCVTZS 4); CPU 1:1 5:4; 5 since boot; top WebContent[300] 0x100000200 FJCVTZS 4, "
	    "SpringBoard[45] 0x100000100 RETAA/RETAB 1\n");
	CHECK(console_text[0] == 0, "nothing on the kernel's console, where a program's output would have it in its middle:\n%s",
	    console_text);

	a64emu_line_call(NULL, NULL);
	CHECK(log_lines == 1 && entered == 2 && a64emu_armed == 0, "nothing since: no line (%u), not entered again (%u)", log_lines,
	    entered);
	trap(2, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	CHECK(entered == 3 && a64emu_armed == 1, "the next trap enters it (%u)", entered);
	a64emu_line_call(NULL, NULL);
	HAS(log_text, "a64emu: 1 traps in the last ");
	HAS(log_text, " s (RETAA/RETAB 1); CPU 2:1; 6 since boot; top ");

	a64emu_secs = 0;
	trap(2, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	a64emu_line_call(NULL, NULL);
	CHECK(log_lines == 3 && entered == 4 && a64emu_armed == 0, "a64emu_secs=0: the last line (%u), not entered again (%u)",
	    log_lines, entered);
	trap(2, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	CHECK(entered == 4 && a64emu_armed == 0, "nor by a trap (%u)", entered);
}

/* boot-arg a64emu_stats=0: nothing counted, nothing entered, and the sysctl says so */
static void
not_counted(void)
{
	a64emu_stats_init();
	a64emu_stats_on = 0;
	trap(0, 0, USER_BASE + 0x100, RET, 0xd65f0bff, true);
	trap(0, 0, USER_BASE + 0x40, KINDS, 0, false);
	CHECK(preemption_offs == 0 && entered == 0 && log_lines == 0, "%d, %u, %u", preemption_offs, entered, log_lines);
	HAS(sysctl_text(sysctl_a64emu), "a64emu: not counted (boot-arg a64emu_stats=0)\n");
}

/* an emulator with more kinds than these counters name: its kinds said by number, its misses still misses */
static void
other_kinds(void)
{
	const char *text;

	a64emu_stats_init();
	fake_core = 3;
	hakios_a64emu_stats(10, 12, USER_BASE + 0x100, 0x12345678, true);
	hakios_a64emu_stats(12, 12, USER_BASE + 0x40, 0, false);
	hakios_a64emu_stats(11, 12, USER_BASE + 0x40, 0, false);
	hakios_a64emu_stats(40, 12, USER_BASE + 0x100, 0x12345678, true);       /* past what they keep: not counted */
	text = sysctl_text(sysctl_a64emu);
	HAS(text, "a64emu: 3 traps since boot");
	HAS(text, "\nkind 10 1: cpu3 1\n");
	HAS(text, "\nmiss 1: cpu3 1\n");
	HAS(text, "\nfault 1: cpu3 1\n");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "by_cpu_and_class", by_cpu_and_class }, { "top_addresses", top_addresses }, { "heavy_hitter_kept", heavy_hitter_kept },
		{ "the_line", the_line }, { "not_counted", not_counted }, { "other_kinds", other_kinds },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			puts(scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-24s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
