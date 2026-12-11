/*
 * How often arm64e user code traps into the instruction emulator (a64emu.c), and where: counters by CPU and by class,
 * and a small table on each CPU of the addresses that trap most, with their process. What the translation costs,
 * measured on the phone, before anything is done to lower it (the Redmi K40 branch's first boots of iOS 27).
 *
 *   sysctl kern.hakios.a64emu       the traps since boot, by class -- the emulator's nine (RETAA/RETAB ... SB), "miss"
 *                                   (an undefined instruction the emulator does not know: FCMA, SHA3, FHM ..., which the
 *                                   process gets as EXC_BAD_INSTRUCTION) and "fault" (one it knows, whose memory access
 *                                   failed) -- each with its total and each CPU's share
 *   sysctl kern.hakios.a64emu_top   the addresses that trapped most: count, process[pid], address, class, instruction
 *   sysctl kern.hakios.a64emu_secs  the period of the line below, read and written (0: no line)
 *
 * Every a64emu_secs seconds in which anything trapped, one line in the loader's log (as the drivers' "tl:" lines):
 *
 *   a64emu: 1234 traps in the last 10 s (RETAA/RETAB 1000, BLRAA* 200, FJCVTZS 30, miss 4); CPU 0:12 4:1100 7:122;
 *   56789 since boot; top SpringBoard[45] 0x1a2b3c4d4 RETAA/RETAB 800, ...
 *
 * and the first few misses and faults one by one, with the instruction's word. Nothing is armed while nothing traps.
 * Not on the kernel's console: a line of its own there, at any time, would land in the middle of what a program on the
 * console writes (QEMU's shell, which workbench/qemu_boot_test.sh reads as it is).
 *
 * Boot-arg a64emu_stats=0: nothing is counted (the default, 1, counts). Boot-arg a64emu_secs=N: the line every N
 * seconds (default 10; 0: never; the sysctls answer all the same).
 *
 * What a trap costs here: with preemption off, one increment of this CPU's counter of the class and a look into this
 * CPU's table -- a multiplication, one to four compares and one more increment. No lock and no atomic operation: a CPU
 * writes its own counters and table only, and the readers (the sysctls, the line) read them as they are, so a count
 * read may be one behind. An address seen for the first time on a CPU takes a slot (the process's name copied, under a
 * generation count the readers check). The table keeps the addresses that trap most: four slots a bucket, eight buckets
 * a CPU; a new address takes a free slot or one seen once, else it counts down the least seen of its bucket (as
 * Misra-Gries counts): the counts of the table are lower bounds, the class counters exact.
 *
 * (Compiled with the BSD part of the kernel, as osfmk/kperf/kperfbsd.c is -- kernel/patches/0001-build.patch lists it in
 * bsd/conf/files: <sys/sysctl.h> does not go with osfmk's own types. So only what osfmk exports is used here.)
 */
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/cpu_number.h>
#include <kern/locks.h>
#include <kern/startup.h>
#include <kern/task.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <os/atomic_private.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern char *proc_name_address(void *p);
extern void loader_log_line(const char *line);

/* a64emu.c calls it for every trap of a 64-bit user thread: the kind it found (kinds: none), emulated or not */
void hakios_a64emu_stats(unsigned kind, unsigned kinds, uint64_t pc, uint32_t instr, bool done);

#define A64EMU_KINDS            9       /* a64emu.c's EMU_KINDS: the classes named below */
#define A64EMU_KINDS_MAX        16      /* room for more, should it get more (said as "kind N") */
#define A64EMU_MISS             A64EMU_KINDS_MAX         /* an undefined instruction it does not know */
#define A64EMU_FAULT            (A64EMU_KINDS_MAX + 1)   /* one it knows, whose memory access failed */
#define A64EMU_CLASSES          (A64EMU_KINDS_MAX + 2)
#define A64EMU_CPUS             16      /* (a CPU numbered past it shares a row: a few of its counts may be lost) */
#define A64EMU_WAYS             4
#define A64EMU_BUCKETS          8
#define A64EMU_SLOTS            (A64EMU_WAYS * A64EMU_BUCKETS)
#define A64EMU_NAME             17      /* a process's name as the kernel keeps it (MAXCOMLEN), and its end */
#define A64EMU_TOP_LINES        32      /* in kern.hakios.a64emu_top */
#define A64EMU_TOP_IN_LINE      3       /* in the line */
#define A64EMU_SAID             8       /* the first so many misses and faults said one by one (and the 100th, 10000th) */
#define A64EMU_MAX_SECS         3600

static const char *const a64emu_names[A64EMU_KINDS] = {
	"RETAA/RETAB", "BRAA*", "BLRAA*", "PAC/AUT", "PACGA", "LDRAA/LDRAB", "LDAPUR/STLUR", "FJCVTZS", "SB"
};

struct a64emu_slot {
	uint64_t        pc;             /* the trapping instruction's address (0: free) */
	uintptr_t       task;           /* ... and whose: the two are the key */
	uint32_t        count;          /* traps of it on this CPU since it took the slot (a lower bound) */
	uint32_t        gen;            /* odd while the slot is being taken: what the readers check */
	uint32_t        instr;          /* the instruction, as read when the slot was taken */
	int32_t         pid;
	uint8_t         kind;
	char            name[A64EMU_NAME];
};

struct a64emu_cpu {
	uint64_t        n[A64EMU_CLASSES];
	uint64_t        counted_down;   /* traps whose address found its bucket full: counted above, not kept below */
	struct a64emu_slot slot[A64EMU_SLOTS];
} __attribute__((aligned(128)));        /* (a CPU's counters on lines of its own) */

static struct a64emu_cpu a64emu_cpus[A64EMU_CPUS];
static TUNABLE(uint32_t, a64emu_stats_on, "a64emu_stats", 1);
static TUNABLE_WRITEABLE(uint32_t, a64emu_secs, "a64emu_secs", 10);
static uint32_t a64emu_kinds_seen = A64EMU_KINDS;
static uint32_t a64emu_armed;           /* the line's call is entered: a trap need not enter it */
static uint64_t a64emu_said;
static thread_call_t a64emu_call;

/* the readers': the sums the last line was made from, and their scratch (under the lock) */
static LCK_GRP_DECLARE(a64emu_grp, "a64emu_stats");
static LCK_MTX_DECLARE(a64emu_lock, &a64emu_grp);
static uint64_t a64emu_line_n[A64EMU_CLASSES], a64emu_line_cpu[A64EMU_CPUS], a64emu_line_at;
static char a64emu_text[4096];

struct a64emu_seen {
	uint64_t        pc, count;
	uint32_t        instr;
	int32_t         pid;
	uint8_t         kind;
	char            name[A64EMU_NAME];
};
static struct a64emu_seen a64emu_merged[A64EMU_CPUS * A64EMU_SLOTS];

static unsigned
a64emu_bucket(uint64_t pc, uintptr_t task)
{
	return (unsigned)((((pc >> 2) ^ ((uint64_t)task >> 4)) * 0x9e3779b97f4a7c15ull) >> 61);    /* (A64EMU_BUCKETS: 8) */
}

/* (preemption off: this CPU's slot) */
static void
a64emu_take(struct a64emu_slot *s, uint64_t pc, uintptr_t task, uint32_t instr, unsigned kind)
{
	void *proc = get_bsdtask_info((task_t)task);
	uint32_t gen = s->gen;

	os_atomic_store(&s->gen, gen + 1, relaxed);
	os_atomic_thread_fence(release);
	s->pc = pc;
	s->task = task;
	s->count = 1;
	s->instr = instr;
	s->pid = proc != NULL ? proc_pid((proc_t)proc) : -1;
	s->kind = (uint8_t)kind;
	strlcpy(s->name, proc != NULL ? proc_name_address(proc) : "?", sizeof(s->name));
	os_atomic_store(&s->gen, gen + 2, release);
}

static void
a64emu_arm(void)
{
	uint32_t secs = a64emu_secs;
	uint64_t deadline;

	if (secs == 0 || a64emu_call == NULL || !os_atomic_cmpxchg(&a64emu_armed, 0, 1, relaxed)) {
		return;
	}
	clock_interval_to_deadline(secs < A64EMU_MAX_SECS ? secs : A64EMU_MAX_SECS, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(a64emu_call, deadline);
}

static void
a64emu_say(unsigned k, uint64_t pc, uint32_t instr)
{
	uint64_t n = os_atomic_inc_orig(&a64emu_said, relaxed);
	task_t task = current_task();
	void *proc = get_bsdtask_info(task);
	char line[224];

	if (n >= A64EMU_SAID && n != 99 && n != 9999) {
		return;
	}
	snprintf(line, sizeof(line), "a64emu: %s[%d]: %#x at %#llx not emulated (%s): EXC_BAD_INSTRUCTION; %llu so far\n",
	    proc != NULL ? proc_name_address(proc) : "?", proc != NULL ? proc_pid((proc_t)proc) : -1, instr, (unsigned long long)pc,
	    k == A64EMU_MISS ? "an instruction it does not know" : "its memory access failed", (unsigned long long)n + 1);
	loader_log_line(line);
}

void
hakios_a64emu_stats(unsigned kind, unsigned kinds, uint64_t pc, uint32_t instr, bool done)
{
	struct a64emu_cpu *cpu;
	struct a64emu_slot *bucket, *least;
	uintptr_t task;
	unsigned k;

	if (!a64emu_stats_on) {
		return;
	}
	if (done) {
		if (kind >= A64EMU_KINDS_MAX) {
			return;
		}
		k = kind;
	} else {
		k = kind < kinds ? A64EMU_FAULT : A64EMU_MISS;
		/* (the word, read here with preemption on: the process is about to get the exception anyway) */
		if (copyin((user_addr_t)pc, &instr, sizeof(instr)) != 0) {
			instr = 0;
		}
	}
	if (__improbable(a64emu_kinds_seen != kinds)) {
		a64emu_kinds_seen = kinds;
	}
	task = (uintptr_t)current_task();

	disable_preemption();
	cpu = &a64emu_cpus[(unsigned)cpu_number() % A64EMU_CPUS];
	cpu->n[k]++;
	bucket = &cpu->slot[a64emu_bucket(pc, task) * A64EMU_WAYS];
	least = &bucket[0];
	for (unsigned w = 0; w < A64EMU_WAYS; w++) {
		if (bucket[w].pc == pc && bucket[w].task == task) {
			bucket[w].count++;
			least = NULL;
			break;
		}
		if (bucket[w].count < least->count) {
			least = &bucket[w];
		}
	}
	if (least != NULL) {
		if (least->count > 1) {
			least->count--;
			cpu->counted_down++;
		} else {
			a64emu_take(least, pc, task, instr, k);
		}
	}
	enable_preemption();

	if (__improbable(k >= A64EMU_MISS)) {
		a64emu_say(k, pc, instr);
	}
	if (__improbable(os_atomic_load(&a64emu_armed, relaxed) == 0)) {
		a64emu_arm();
	}
}

/* ---- the readers ---- */

static const char *
a64emu_class(unsigned k, char *room, size_t size)
{
	if (k == A64EMU_MISS) {
		return "miss";
	}
	if (k == A64EMU_FAULT) {
		return "fault";
	}
	if (a64emu_kinds_seen == A64EMU_KINDS && k < A64EMU_KINDS) {
		return a64emu_names[k];
	}
	snprintf(room, size, "kind %u", k);
	return room;
}

/* every CPU's counters summed, by class and by CPU; the total */
static uint64_t
a64emu_sum(uint64_t n[A64EMU_CLASSES], uint64_t by_cpu[A64EMU_CPUS], uint64_t *counted_down)
{
	uint64_t all = 0;

	bzero(n, sizeof(uint64_t) * A64EMU_CLASSES);
	bzero(by_cpu, sizeof(uint64_t) * A64EMU_CPUS);
	*counted_down = 0;
	for (unsigned c = 0; c < A64EMU_CPUS; c++) {
		for (unsigned k = 0; k < A64EMU_CLASSES; k++) {
			uint64_t v = os_atomic_load(&a64emu_cpus[c].n[k], relaxed);

			n[k] += v;
			by_cpu[c] += v;
			all += v;
		}
		*counted_down += os_atomic_load(&a64emu_cpus[c].counted_down, relaxed);
	}
	return all;
}

/* a slot as it is, if it is whole and in use */
static bool
a64emu_read_slot(struct a64emu_slot *s, struct a64emu_seen *out)
{
	uint32_t gen = os_atomic_load(&s->gen, acquire);

	if (gen & 1) {
		return false;
	}
	out->pc = s->pc;
	out->count = os_atomic_load(&s->count, relaxed);
	out->instr = s->instr;
	out->pid = s->pid;
	out->kind = s->kind;
	memcpy(out->name, s->name, sizeof(out->name));
	out->name[sizeof(out->name) - 1] = 0;
	os_atomic_thread_fence(acquire);
	return os_atomic_load(&s->gen, relaxed) == gen && out->pc != 0 && out->count != 0 && out->kind < A64EMU_CLASSES;
}

/* every CPU's table, one entry an address and process, the WANT most counted first; how many there are (under the lock) */
static unsigned
a64emu_merge(unsigned want)
{
	unsigned n = 0;

	for (unsigned c = 0; c < A64EMU_CPUS; c++) {
		for (unsigned i = 0; i < A64EMU_SLOTS; i++) {
			struct a64emu_seen s;
			unsigned j;

			if (!a64emu_read_slot(&a64emu_cpus[c].slot[i], &s)) {
				continue;
			}
			for (j = 0; j < n && !(a64emu_merged[j].pc == s.pc && a64emu_merged[j].pid == s.pid); j++) {
			}
			if (j < n) {
				a64emu_merged[j].count += s.count;
			} else {
				a64emu_merged[n++] = s;
			}
		}
	}
	for (unsigned t = 0; t < want && t < n; t++) {
		unsigned most = t;

		for (unsigned j = t + 1; j < n; j++) {
			if (a64emu_merged[j].count > a64emu_merged[most].count) {
				most = j;
			}
		}
		if (most != t) {
			struct a64emu_seen swap = a64emu_merged[t];

			a64emu_merged[t] = a64emu_merged[most];
			a64emu_merged[most] = swap;
		}
	}
	return n;
}

#define A64EMU_ADD(...) do { \
	if (at < (int)sizeof(a64emu_text) - 1) { \
	        at += snprintf(a64emu_text + at, sizeof(a64emu_text) - (size_t)at, __VA_ARGS__); \
	} \
} while (0)

/* the line, if anything trapped since the last one (under the lock; into a64emu_text); whether it was made */
static bool
a64emu_line(void)
{
	uint64_t n[A64EMU_CLASSES], by_cpu[A64EMU_CPUS], counted_down, all, now = mach_absolute_time(), ns, since = 0;
	unsigned shown = 0, top;
	char room[16];
	int at = 0;

	all = a64emu_sum(n, by_cpu, &counted_down);
	for (unsigned k = 0; k < A64EMU_CLASSES; k++) {
		since += n[k] - a64emu_line_n[k];
	}
	if (since == 0) {
		return false;
	}
	absolutetime_to_nanoseconds(now - a64emu_line_at, &ns);
	A64EMU_ADD("a64emu: %llu traps in the last %llu s (", (unsigned long long)since, (unsigned long long)(ns / NSEC_PER_SEC));
	for (unsigned k = 0; k < A64EMU_CLASSES; k++) {
		if (n[k] != a64emu_line_n[k]) {
			A64EMU_ADD("%s%s %llu", shown++ ? ", " : "", a64emu_class(k, room, sizeof(room)),
			    (unsigned long long)(n[k] - a64emu_line_n[k]));
		}
		a64emu_line_n[k] = n[k];
	}
	A64EMU_ADD("); CPU");
	for (unsigned c = 0; c < A64EMU_CPUS; c++) {
		if (by_cpu[c] != a64emu_line_cpu[c]) {
			A64EMU_ADD(" %u:%llu", c, (unsigned long long)(by_cpu[c] - a64emu_line_cpu[c]));
		}
		a64emu_line_cpu[c] = by_cpu[c];
	}
	A64EMU_ADD("; %llu since boot; top", (unsigned long long)all);
	top = a64emu_merge(A64EMU_TOP_IN_LINE);
	for (unsigned t = 0; t < A64EMU_TOP_IN_LINE && t < top; t++) {
		A64EMU_ADD("%s %s[%d] %#llx %s %llu", t ? "," : "", a64emu_merged[t].name, a64emu_merged[t].pid,
		    (unsigned long long)a64emu_merged[t].pc, a64emu_class(a64emu_merged[t].kind, room, sizeof(room)),
		    (unsigned long long)a64emu_merged[t].count);
	}
	A64EMU_ADD("\n");
	a64emu_line_at = now;
	return true;
}

static void
a64emu_line_call(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	uint64_t n[A64EMU_CLASSES], by_cpu[A64EMU_CPUS], counted_down, all, before = 0, deadline;
	uint32_t secs = a64emu_secs;
	bool made;

	lck_mtx_lock(&a64emu_lock);
	made = a64emu_line();
	if (made) {
		loader_log_line(a64emu_text);
	}
	lck_mtx_unlock(&a64emu_lock);
	if (made && secs != 0) {
		clock_interval_to_deadline(secs < A64EMU_MAX_SECS ? secs : A64EMU_MAX_SECS, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(a64emu_call, deadline);
		return;
	}
	/*
	 * Nothing trapped (or no line wanted): the next trap enters the call again. One that came between the look above
	 * and this, and saw the call still entered, is looked for here.
	 */
	os_atomic_store(&a64emu_armed, 0, seq_cst);
	all = a64emu_sum(n, by_cpu, &counted_down);
	lck_mtx_lock(&a64emu_lock);
	for (unsigned k = 0; k < A64EMU_CLASSES; k++) {
		before += a64emu_line_n[k];
	}
	lck_mtx_unlock(&a64emu_lock);
	if (all != before) {
		a64emu_arm();
	}
}

static int
sysctl_a64emu SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	uint64_t n[A64EMU_CLASSES], by_cpu[A64EMU_CPUS], counted_down, all;
	char room[16];
	int at = 0, error;

	lck_mtx_lock(&a64emu_lock);
	all = a64emu_sum(n, by_cpu, &counted_down);
	if (!a64emu_stats_on) {
		A64EMU_ADD("a64emu: not counted (boot-arg a64emu_stats=0)\n");
	} else {
		A64EMU_ADD("a64emu: %llu traps since boot; a line every %u s with any (a64emu_secs)\n", (unsigned long long)all,
		    a64emu_secs);
	}
	for (unsigned k = 0; k <= A64EMU_CLASSES; k++) {
		uint64_t total = k < A64EMU_CLASSES ? n[k] : all;
		const char *name = k < A64EMU_CLASSES ? a64emu_class(k, room, sizeof(room)) : "all";

		if (total == 0) {
			continue;
		}
		A64EMU_ADD("%s %llu:", name, (unsigned long long)total);
		for (unsigned c = 0, first = 1; c < A64EMU_CPUS; c++) {
			uint64_t v = k < A64EMU_CLASSES ? os_atomic_load(&a64emu_cpus[c].n[k], relaxed) : by_cpu[c];

			if (v != 0) {
				A64EMU_ADD("%s cpu%u %llu", first ? "" : ",", c, (unsigned long long)v);
				first = 0;
			}
		}
		A64EMU_ADD("\n");
	}
	A64EMU_ADD("table: %u addresses a CPU; %llu traps of addresses not kept (their bucket full)\n", A64EMU_SLOTS,
	    (unsigned long long)counted_down);
	error = SYSCTL_OUT(req, a64emu_text, strlen(a64emu_text) + 1);
	lck_mtx_unlock(&a64emu_lock);
	return error;
}

static int
sysctl_a64emu_top SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	char room[16];
	unsigned found;
	int at = 0, error;

	lck_mtx_lock(&a64emu_lock);
	found = a64emu_merge(A64EMU_TOP_LINES);
	A64EMU_ADD("count process[pid] address class instruction (%u addresses; each count at least that)\n", found);
	for (unsigned t = 0; t < A64EMU_TOP_LINES && t < found; t++) {
		A64EMU_ADD("%llu %s[%d] %#llx %s %#x\n", (unsigned long long)a64emu_merged[t].count, a64emu_merged[t].name,
		    a64emu_merged[t].pid, (unsigned long long)a64emu_merged[t].pc,
		    a64emu_class(a64emu_merged[t].kind, room, sizeof(room)), a64emu_merged[t].instr);
	}
	error = SYSCTL_OUT(req, a64emu_text, strlen(a64emu_text) + 1);
	lck_mtx_unlock(&a64emu_lock);
	return error;
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, a64emu, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_a64emu, "A",
    "the instruction emulator's traps since boot: each class's total and each CPU's share");
SYSCTL_PROC(_kern_hakios, OID_AUTO, a64emu_top, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, sysctl_a64emu_top, "A",
    "the addresses that trapped most: count, process[pid], address, class, instruction");
SYSCTL_UINT(_kern_hakios, OID_AUTO, a64emu_secs, CTLFLAG_RW | CTLFLAG_LOCKED, &a64emu_secs, 0,
    "a line of the instruction emulator's traps every so many seconds in which there were any (0: none)");

static void
a64emu_stats_init(void)
{
	a64emu_call = thread_call_allocate_with_options(a64emu_line_call, NULL, THREAD_CALL_PRIORITY_LOW, 0);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, a64emu_stats_init);
