/*
 * The sensor DSP of the Redmi K40 / POCO F3 (alioth): the SLPI (Snapdragon "sensor low-power island",
 * Android's "slpi", the dt's qcom,ssc@5c00000), started and linked so that the sensor hub (board/ssc.c)
 * and its registry server (board/fastrpc.c) have a router and a FastRPC channel to work over.
 *
 * Adapted from board/adsp.c with the SLPI's numbers: processor 3 in the shared memory, its SMP2P items
 * 481 (its), 430 (ours) and its last words in item 424; IPCC client 4 (signal 0 GLINK, 2 SMP2P);
 * TrustZone image 12; reserved memory 0x88c00000, 0x2f00000 bytes (the board's slpi { }); "slpi" to the
 * always-on processor; its firmware is slpi.mdt and slpi.b00-b20 in /fw (firmware/alioth/fw).
 *
 * Boot-args: slpi=1 (all of it, left up), slpi_step=N, slpi_keep=1, slpi_again=1, slpi_wait=S,
 * slpi_new=K, slpi_pause=MS, slpi_listen=S, slpi_return=1. With sensors=1 the sensor hub is spoken to
 * over QRTR on the channel "IPCRTR" (board/ssc.c) and its sensors domain's files are served over
 * FastRPC on "fastrpcglink-apps-dsp" (board/fastrpc.c).
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <os/atomic_private.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <vm/memory_types.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/stat.h>
#include <sys/systm.h>
#include <sys/board/input.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>  /* xnu-12377: the KMA flags and kmem_alloc moved to the internal header */
#include <sys/board/input.h>
#include <sys/board/qrtr.h>
#include <sys/board/motion.h>
#include "kernel.h"
#include "scm.h"
#include "cache.h"
#include "board.h"
#include "time.h"

/* What the Wi-Fi's DSP and this one both use (board/wifi.c). */
extern lck_mtx_t hakios_aop_mailbox_lock;
extern lck_mtx_t hakios_smem_alloc_lock;

static LCK_GRP_DECLARE(slpi_lock_group, "hakios-slpi");

#define STEPS                   10

static uint32_t last_step, pause_ms = 2200, listen_seconds = 3;
static uint32_t step;                   /* the one being performed */
static uint32_t new_from;               /* the first of the steps that have not been seen to work: they wait */
static char last_write[96] = "nothing written";
static bool leaving;                    /* on the way back to the loader after a panic: no lock is taken, nothing sleeps */

/*
 * Every line goes to the log the loader reads from another core as well (as in board/wifi.c);
 * with slpi=1 only the few that say how it went (tell()), the rest to the kernel's own log.
 */

static LCK_MTX_DECLARE(say_lock, &slpi_lock_group);
static bool quiet;

static void
say_line(const char *line, bool aloud)
{
	if (leaving) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
		return;
	}
	lck_mtx_lock(&say_lock);
	if (!quiet || aloud) {
		for (const char *c = line; *c != 0; c++) {
			loader_log_putc(*c);
		}
	}
	printf("%s", line);
	lck_mtx_unlock(&say_lock);
}

static int say(const char *format, ...) __printflike(1, 2);
static int tell(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, false);
	return length;
}

static int
tell(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	say_line(line, true);
	return length;
}
#define printf say

/*
 * Text the DSP writes (its last words, the names of its entries and of the channels it opens), made fit
 * for the log, as board/wifi.c makes the Wi-Fi DSP's: at most `size` bytes of `from`, up to a zero, into
 * `to`, every byte that is not printable ASCII (0x20 to 0x7e) a '?', so that none of it moves the
 * console's cursor, colours it or begins a line of its own in the log the loader shows. `to` may be
 * `from`. Returns `to`.
 */
static char *
printable(char *to, size_t to_size, const void *from, size_t size)
{
	const uint8_t *in = from;
	size_t n;

	if (to_size == 0) {
		return to;
	}
	for (n = 0; n < size && n < to_size - 1 && in[n] != 0; n++) {
		to[n] = in[n] >= 0x20 && in[n] <= 0x7e ? (char)in[n] : '?';
	}
	to[n] = 0;
	return to;
}

static bool
option(const char *name)
{
	uint32_t value = 0;

	return PE_parse_boot_argn(name, &value, sizeof(value)) && value != 0;
}

/* ---- register access (as in board/wifi.c) ------------------------------------------------------- */

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static void
need(struct block *b)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
}

/* Time for the loader to note what has just been said, where it is not yet known to be harmless. */
static void
hold(void)
{
	if (step >= new_from && pause_ms && !leaving) {
		sleep_ms(pause_ms);
	}
}

static void
announce(const char *what)
{
	printf("slpi: step %u: %s\n", step, what);
	hold();
}

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	need(b);
	value = rd(b->base + offset);
	printf("slpi: %u: %s %s (%#x) = %#x\n", step, b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	need(b);
	printf("slpi: %u: about to write %s %s at %#x: %#x\n", step, b->name, name, b->phys + offset, value);
	snprintf(last_write, sizeof(last_write), "step %u wrote %#x to %s %s at %#x", step, value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
}

/* ---- the shared memory (board/wifi.c, step 1) --------------------------------------------------- */

#define SMEM_PHYS               ((unsigned long)hakios_board()->ipc.smem)       /* the SoC file's ipc { } */
#define SMEM_SIZE               (hakios_board()->ipc.smem_size)
#define SMEM_US                 0
#define SMEM_SLPI               3               /* dt: qcom,remote-pid of qcom,smp2p-dsps and qcom,glink/dsps */

#include "smem.h"                    /* the area's structures, its partitions and their items */

/*
 * The DSP's items (dt: qcom,smem of qcom,smp2p-slpi, <481 430>: the item the DSP writes first, then
 * ours -- the Wi-Fi's <617 616> are in the same order; taken the other way round, the DSP made
 * our item its own and never said "up" --, and qcom,smem-id of qcom,lpass@3700000).
 */
#define ITEM_SMP2P_OURS         430
#define ITEM_SMP2P_THEIRS       481
#define ITEM_CRASH_REASON       424
#define ITEM_GLINK_OUR_QUEUE    479

static const volatile uint8_t *smem;

static bool
smem_peek(uint64_t offset, void *to, uint32_t size)
{
	if (smem == NULL) {
		smem = (const volatile uint8_t *)ml_io_map_unmappable(SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
	}
	return hakios_smem_peek(&(struct hakios_smem){ smem, SMEM_SIZE }, offset, to, size);
}

/* The area for board/smem.h, mapped if it was not yet. */
static struct hakios_smem
smem_area(void)
{
	uint8_t first;

	(void)smem_peek(0, &first, sizeof(first));
	return (struct hakios_smem){ smem, SMEM_SIZE };
}

static void
smem_poke(uint32_t offset, uint32_t value)
{
	wr((vm_offset_t)smem + offset, value);
}

static uint32_t
smem_word(uint32_t offset)
{
	return rd((vm_offset_t)smem + offset);
}

static uint32_t
smem_partition(uint16_t one, uint16_t other, uint32_t *cacheline, uint32_t *size)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_partition(&area, one, other, cacheline, size);
}

static unsigned
smem_items(uint32_t partition, uint32_t cacheline, struct smem_item *found, unsigned max)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_items(&area, partition, cacheline, found, max);
}

static uint32_t
smem_item(uint32_t item, uint32_t *size)
{
	struct hakios_smem area = smem_area();

	return hakios_smem_item(&area, SMEM_US, SMEM_SLPI, item, size);
}

static void
show_partition(void)
{
	static struct smem_item found[256];
	struct smem_partition header;
	uint32_t cacheline = 0, size = 0, partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	unsigned count;
	char line[320];

	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no partition for us and the sensor DSP (0 and 3)\n", step);
		return;
	}
	count = smem_items(partition, cacheline, found, 256);
	printf("slpi: %u: the partition for us and the sensor DSP (0 and 3): at %#lx, %#x bytes, of which %#x free; %u items\n", step,
	    SMEM_PHYS + partition, size, header.free_cached - header.free_uncached, count);
	for (unsigned i = 0; i < count && i < 256;) {
		int at = 0;

		for (unsigned n = 0; n < 12 && i < count && i < 256; n++, i++) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %u (%u)", found[i].item, found[i].size);
		}
		printf("slpi: %u:   items (bytes):%s\n", step, line);
	}
}

/* ---- SMP2P ---------------------------------------------------------------------------------------- */

#include "smp2p.h"                   /* an SMP2P item's shape, and a word of it by name */

/* The bits of the DSP's entry "slave-kernel" (dt: the interrupts of qcom,lpass@3700000). */
#define DSP_FATAL               (1u << 0)
#define DSP_READY               (1u << 1)
#define DSP_HANDOVER            (1u << 2)
#define DSP_STOP_ACK            (1u << 3)
#define DSP_SHUTDOWN_ACK        (1u << 7)

/* Our entry (dt: the child "master-kernel" of qcom,smp2p-slpi; "qcom,force-stop" of qcom,lpass@3700000). */
#define OUR_ENTRY_STOP          "master-kernel"
#define DSP_STOP                (1u << 0)

static bool
dsp_words(struct smp2p *words)
{
	static uint32_t at;
	uint32_t size = 0;

	if (at == 0) {
		at = smem_item(ITEM_SMP2P_THEIRS, &size);
		if (at == 0 || size < sizeof(*words)) {
			at = 0;
			return false;
		}
	}
	return smem_peek(at, words, sizeof(*words)) && words->magic == SMP2P_MAGIC;
}

static uint32_t
dsp_state(const struct smp2p *words)
{
	int entry = smp2p_entry(words, "slave-kernel");

	return entry < 0 ? 0 : words->entry[entry].value;
}

static void
show_words(const char *prefix, const struct smp2p *words)
{
	char line[320];
	int at = 0;

	line[0] = 0;
	for (unsigned i = 0; i < words->valid && i < 16 && at < (int)sizeof(line) - 40; i++) {
		char name[sizeof(words->entry[i].name) + 1];

		at += snprintf(line + at, sizeof(line) - (size_t)at, " %s = %#x;", printable(name, sizeof(name), words->entry[i].name,
		    sizeof(words->entry[i].name)), words->entry[i].value);
	}
	printf("slpi: %u: %s: SMP2P version %u, features %#x, from processor %u to %u, flags %#x, %u of %u entries:%s\n", step, prefix,
	    words->version & 0xff, words->version >> 8, words->local, words->remote, words->flags, words->valid, words->total, line);
}

static void
show_crash_reason(void)
{
	char text[81];
	uint32_t size = 0, at = smem_item(ITEM_CRASH_REASON, &size);

	if (at == 0 || size == 0) {
		printf("slpi: %u: item %u, the DSP's last words: not there\n", step, ITEM_CRASH_REASON);
		return;
	}
	bzero(text, sizeof(text));
	smem_peek(at, text, size < sizeof(text) - 1 ? size : sizeof(text) - 1);
	printable(text, sizeof(text), text, sizeof(text));
	if (text[0] == 0) {
		printf("slpi: %u: item %u, the DSP's last words (%u bytes): none\n", step, ITEM_CRASH_REASON, size);
	} else {
		printf("slpi: %u: THE SENSOR DSP'S LAST WORDS (item %u, %u bytes): \"%s\"\n", step, ITEM_CRASH_REASON, size, text);
	}
}

/* ---- the doorbells, and the mailbox to the always-on processor (board/wifi.c, steps 2 and 7) ------ */

#include "ipc.h"                     /* the mailbox's words and the doorbells' registers */

static struct block aoss = { "mailbox", 0, 0x400 };              /* where: the SoC file's ipc { }, at the start */

#define IPCC_SLPI               4u              /* dt: mboxes of qcom,smp2p-dsps and qcom/glink/dsps */

static struct block ipcc = { "ipcc", 0, 0x1000 };                /* where: the SoC file's ipc { }, at the start */

static struct {
	uint32_t glink, smp2p, said;
	uint64_t since;
} doorbell;

/*
 * The sensor DSP's rings, counted and cleared. Another's ring (the Wi-Fi DSP's, the always-on
 * processor's) is left for whoever listens for it: IPCC names the same one until it is cleared,
 * so the look ends there.
 */
static void
doorbells(void)
{
	for (unsigned i = 0; i < 8; i++) {
		uint32_t who = rd(ipcc.base + IPCC_RECEIVED);

		if (who == IPCC_NOBODY || who >> 16 != IPCC_SLPI) {
			return;
		}
		wr(ipcc.base + IPCC_CLEAR, who);
		doorbell.glink += (who & 0xffff) == IPCC_GLINK;
		doorbell.smp2p += (who & 0xffff) == IPCC_SMP2P;
		if (doorbell.said < 24) {
			uint64_t now = now_us() - doorbell.since;

			doorbell.said++;
			printf("slpi: doorbell: +%llu.%03llu ms: signal %u of the sensor DSP; heard and cleared\n", now / 1000, now % 1000,
			    who & 0xffff);
		}
	}
}

static uint32_t our_box;                /* where in the message memory our mailbox is; 0: not open */

static bool
mailbox_wait(uint32_t offset, uint32_t value, uint32_t ms)
{
	for (uint32_t i = 0; i < ms * 10; i++) {
		if (rd(aoss.base + offset) == value) {
			return true;
		}
		sleep_us(100);
	}
	return rd(aoss.base + offset) == value;
}

static void
ring_aop(void)
{
	wr(ipcc.base + IPCC_SEND, IPCC_AOP << 16 | 0);
}

/* Linux's qmp_open(), as board/wifi.c does it; what is done already is found done. Under the mailbox's lock. */
static bool
mailbox_open(void)
{
	uint32_t box, size;

	need(&aoss);
	need(&ipcc);
	if (get(&aoss, "magic", QMP_MAGIC) != QMP_MAGIC_VALUE || get(&aoss, "version", QMP_VERSION) != 1) {
		printf("slpi: %u: not a mailbox this knows\n", step);
		return false;
	}
	box = get(&aoss, "our mailbox", QMP_OUR_BOX);
	size = get(&aoss, "our mailbox's size", QMP_OUR_BOX_SIZE);
	if (!qmp_box_usable(box, size, aoss.size)) {
		printf("slpi: %u: our mailbox is not where a message fits\n", step);
		return false;
	}
	if (rd(aoss.base + QMP_OUR_LINK) == QMP_UP && rd(aoss.base + QMP_OUR_LINK_ACK) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL) == QMP_UP && rd(aoss.base + QMP_THEIR_CHANNEL) == QMP_UP &&
	    rd(aoss.base + QMP_OUR_CHANNEL_ACK) == QMP_UP) {
		printf("slpi: %u: the mailbox is open already (the Wi-Fi's start, or a kernel before this one, opened it)\n", step);
		our_box = box;
		return true;
	}
	put(&aoss, "their link, seen by us", QMP_THEIR_LINK_ACK, rd(aoss.base + QMP_THEIR_LINK));
	put(&aoss, "our link", QMP_OUR_LINK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_LINK_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT ACKNOWLEDGE OUR LINK within a second; taken down again\n", step);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_THEIR_CHANNEL, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT OPEN ITS CHANNEL within a second; ours is taken down again\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	put(&aoss, "their channel, seen by us", QMP_THEIR_CHANNEL_ACK, QMP_UP);
	ring_aop();
	if (!mailbox_wait(QMP_OUR_CHANNEL_ACK, QMP_UP, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT ACKNOWLEDGE OUR CHANNEL within a second; taken down again\n", step);
		put(&aoss, "our channel", QMP_OUR_CHANNEL, QMP_DOWN);
		put(&aoss, "our link", QMP_OUR_LINK, QMP_DOWN);
		ring_aop();
		return false;
	}
	printf("slpi: %u: THE MAILBOX TO THE ALWAYS-ON PROCESSOR IS OPEN\n", step);
	our_box = box;
	return true;
}

/* A message to the always-on processor (Linux's qmp_send()), under the lock the Wi-Fi's start takes too. */
static bool
mailbox_send(const char *text)
{
	uint32_t words[QMP_MESSAGE / 4] = { 0 };
	bool sent = false;

	if (!leaving) {
		lck_mtx_lock(&hakios_aop_mailbox_lock);
	}
	if (our_box == 0 && (leaving || !mailbox_open())) {
		goto out;
	}
	strlcpy((char *)words, text, sizeof(words));
	printf("slpi: %u: about to tell the always-on processor \"%s\"\n", step, text);
	snprintf(last_write, sizeof(last_write), "step %u sent the always-on processor a message", step);
	if (rd(aoss.base + our_box) != 0) {
		printf("slpi: %u: our mailbox still holds a message of %u bytes: not sent\n", step, rd(aoss.base + our_box));
		goto out;
	}
	for (unsigned i = 0; i < QMP_MESSAGE / 4; i++) {
		wr(aoss.base + our_box + 4 + 4 * i, words[i]);
	}
	wr(aoss.base + our_box, QMP_MESSAGE);
	(void)rd(aoss.base + our_box);
	ring_aop();
	if (!mailbox_wait(our_box, 0, 1000)) {
		printf("slpi: %u: THE ALWAYS-ON PROCESSOR DOES NOT TAKE THE MESSAGE within a second; it is taken back\n", step);
		wr(aoss.base + our_box, 0);
		goto out;
	}
	printf("slpi: %u: the always-on processor has taken it\n", step);
	sent = true;
out:
	if (!leaving) {
		lck_mtx_unlock(&hakios_aop_mailbox_lock);
	}
	return sent;
}

/* ---- RPMh: the DSP's two rails, asked for while it boots ------------------------------------------------ */

/*
 * The sensor DSP's logic and memories run from LPASS's own rails, LCX and LMX (dt: vdd_cx and
 * vdd_mx of qcom,lpass@3700000 are PM7325 L5 and L4 "level" regulators, RPMh resources lcx.lvl and
 * lmx.lvl), which the boot loader leaves at retention (16). Linux and Android ask for level 384
 * while the DSP boots, until it says it has asked for its own (bit 2, "proxy-unvote"); without it
 * the DSP rang once and left "SFR Init: wdog or kernel error suspected." in its last words.
 *
 * A request goes to RPMh through the application processor's sequencer (dt: rsc@18200000, DRV 2,
 * qcom,tcs-offset 0xd00, qcom,tcs-config: TCSs 0 and 1 are for requests made at once), as Linux's
 * rpmh-rsc.c writes one: the command's message id, address and value into a TCS that is idle, the
 * command enabled and marked to be waited for, the TCS put in "active" mode and triggered, and its
 * bit in the status of completions looked for. A rail asked for by level is asked by position in
 * the list of its levels that the boot loader's command database keeps (cmd-db.c), the first
 * position at or above the level wanted.
 */
#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)           /* the SoC file's rpmh { } */
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)

#include "cmd_db.h"

static const struct cmd_db_header *cmd_db;

static struct block rsc = { "rsc", 0, 0x10000 };        /* where: the SoC file's rpmh { }, at the start */
#define RSC_TCS_BASE            (hakios_board()->rpmh.tcs_offset)
#define RSC_IRQ_STATUS          (RSC_TCS_BASE + 0x04)   /* a bit per TCS: done */
#define RSC_IRQ_CLEAR           (RSC_TCS_BASE + 0x08)
#define RSC_TCS(n)              (RSC_TCS_BASE + 672 * (n))
#define TCS_WAIT_FOR_DONE       0x10
#define TCS_CONTROL             0x14
#define TCS_STATUS              0x18                    /* not zero: idle */
#define TCS_ENABLED             0x1c
#define TCS_COMMAND(c)          (0x30 + 20 * (c))       /* message id, address, value, status */
#define TCS_ACTIVE_MODE         (1u << 16)
#define TCS_TRIGGER             (1u << 24)
#define MSGID_WRITE_WAITED      (8u | 1u << 8 | 1u << 16)       /* four bytes, an answer wanted, a write */
#define RPMH_TCS                0                       /* the first of the two for requests made at once */

/* The level position RPMh takes for that rail and level; -1: not found. */
static int
rail_position(const char *name, uint32_t level, uint32_t *address)
{
	uint16_t levels[16];
	unsigned count = 0;
	uint32_t at_rpmh;
	char text[160];
	int at;

	if (cmd_db == NULL) {
		cmd_db = (const struct cmd_db_header *)ml_io_map_unmappable(CMD_DB_PHYS, CMD_DB_SIZE, VM_WIMG_WCOMB);
	}
	if (!hakios_cmd_db_valid(cmd_db)) {
		printf("slpi: %u: the boot loader's command database is not there\n", step);
		return -1;
	}
	at_rpmh = hakios_cmd_db_levels(cmd_db, CMD_DB_SIZE, name, levels, 16, &count);
	if (at_rpmh == 0) {
		printf("slpi: %u: RPMh has no \"%s\"\n", step, name);
		return -1;
	}
	at = snprintf(text, sizeof(text), "%s at %#x, levels:", name, at_rpmh);
	for (unsigned l = 0; l < count; l++) {
		at += snprintf(text + at, sizeof(text) - (size_t)at, " %u", levels[l]);
	}
	printf("slpi: %u: RPMh has %s\n", step, text);
	for (unsigned l = 0; l < count; l++) {
		if (levels[l] >= level) {
			*address = at_rpmh;
			return (int)l;
		}
	}
	return -1;
}

/* The two rails at that level (Linux's proxy request), or given back (level 0). True: RPMh has said done. */
static bool rails_locked(uint32_t level);

static bool
rails(uint32_t level)
{
	bool done;
	if (!leaving) hakios_rpmh_lock();
	done = rails_locked(level);
	if (!leaving) hakios_rpmh_unlock();
	return done;
}

static bool
rails_locked(uint32_t level)
{
	static const char *const names[2] = { "lcx.lvl", "lmx.lvl" };
	uint32_t addresses[2] = { 0, 0 }, values[2] = { 0, 0 }, done = 0;
	uint64_t began;

	for (unsigned r = 0; r < 2; r++) {
		int position = level == 0 ? 0 : rail_position(names[r], level, &addresses[r]);

		if (level == 0) {
			rail_position(names[r], 0, &addresses[r]);
		}
		if (position < 0 || addresses[r] == 0) {
			printf("slpi: %u: no position for %s at level %u: the rails are not asked\n", step, names[r], level);
			return false;
		}
		values[r] = (uint32_t)position;
	}
	need(&rsc);
	/* (the boot loader leaves the trigger set after its last request, done: idle is what the status says) */
	if (rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS) == 0) {
		printf("slpi: %u: TCS %u of the sequencer is busy (status %#x, control %#x): the rails are not asked\n", step, RPMH_TCS,
		    rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS), rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL));
		return false;
	}
	printf("slpi: %u: about to ask RPMh, through TCS %u, for lcx.lvl (%#x) = %u and lmx.lvl (%#x) = %u (level %u%s)\n", step,
	    RPMH_TCS, addresses[0], values[0], addresses[1], values[1], level, level == 0 ? ": given back" : "");
	snprintf(last_write, sizeof(last_write), "step %u asked RPMh for the sensor DSP's rails at level %u", step, level);
	hold();
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << RPMH_TCS);
	for (unsigned r = 0; r < 2; r++) {
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r), MSGID_WRITE_WAITED);
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r) + 4, addresses[r]);
		wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(r) + 8, values[r]);
	}
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_WAIT_FOR_DONE, 3);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_ENABLED, 3);
	hakios_barrier();
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) & ~TCS_TRIGGER);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) | TCS_ACTIVE_MODE);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) | TCS_TRIGGER);
	began = now_us();
	while (now_us() - began < 100000) {
		done = rd(rsc.base + RSC_IRQ_STATUS) & (1u << RPMH_TCS);
		if (done) {
			break;
		}
		sleep_us(50);
	}
	printf("slpi: %u: RPMh %s after %llu us; the commands' status %#x %#x, the TCS's %#x\n", step, done ? "HAS DONE IT" :
	    "HAS NOT SAID DONE", now_us() - began, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(0) + 12),
	    rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_COMMAND(1) + 12), rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_STATUS));
	wr(rsc.base + RSC_IRQ_CLEAR, 1u << RPMH_TCS);
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL, rd(rsc.base + RSC_TCS(RPMH_TCS) + TCS_CONTROL) & ~(TCS_TRIGGER | TCS_ACTIVE_MODE));
	wr(rsc.base + RSC_TCS(RPMH_TCS) + TCS_ENABLED, 0);
	return done != 0;
}

/* ---- step 1: the shared memory --------------------------------------------------------------------- */

static bool
step_survey(void)
{
	struct smp2p words;
	uint32_t size = 0;

	announce("read our partition with the sensor DSP in the shared memory, and its items");
	show_partition();
	if (dsp_words(&words)) {
		show_words("the DSP's item (481) is there: it has run since the phone was started", &words);
	} else {
		printf("slpi: %u: the DSP's SMP2P item (%u) is not there: it has not run since the phone was started\n", step,
	    ITEM_SMP2P_THEIRS);
	}
	printf("slpi: %u: our SMP2P item (%u): %s; GLINK's descriptor (478): %s, our queue (479): %s, the DSP's (480): %s\n", step,
	    ITEM_SMP2P_OURS, smem_item(ITEM_SMP2P_OURS, &size) ? "there" : "not there", smem_item(478, &size) ? "there" : "NOT THERE",
	    smem_item(479, &size) ? "there" : "NOT THERE", smem_item(480, &size) ? "there" : "not there (the DSP makes it)");
	show_crash_reason();
	need(&ipcc);
	printf("slpi: %u: the doorbells say %#x\n", step, rd(ipcc.base + IPCC_RECEIVED));
	return smem_partition(SMEM_US, SMEM_SLPI, &size, &size) != 0;
}

/* ---- step 2: the firmware -------------------------------------------------------------------------- */

#define SLPI_MEMORY             slpi_memory     /* dt: the reserved memory the DSP's node points at (memory-region) */
#define SLPI_MEMORY_SIZE        slpi_memory_size
static uint32_t slpi_memory, slpi_memory_size;  /* the board's slpi { } memory and memory_size */
static const char *slpi_firmware = "fw";        /* ... and its firmware directory */
#define PAS_SLPI                12              /* dt: qcom,pas-id of qcom,ssc@5c00000 */

/*
 * A file of /fw on the root file system, read whole into memory of ours: the phone's firmware directory on the root. It is compressed there, which the file
 * system undoes and the reading of the small image's memory below does not; and it is there only
 * once the root is mounted, so only slpi=1, which waits for that on its own thread, finds it so.
 */
static const uint8_t *
root_file(const char *name, uint64_t *size)
{
	char path[64];
	vfs_context_t context = vfs_context_kernel();
	vnode_t vnode = NULLVP;
	struct vnode_attr attributes;
	uint8_t *data;
	int left = 0, error;

	if (rootvnode == NULLVP) {
		return NULL;
	}
	snprintf(path, sizeof(path), "/%s/%s", slpi_firmware, name);
	if (vnode_lookup(path, 0, &vnode, context) != 0) {
		return NULL;
	}
	VATTR_INIT(&attributes);
	VATTR_WANTED(&attributes, va_data_size);
	if (vnode_getattr(vnode, &attributes, context) != 0 || attributes.va_data_size == 0 ||
	    attributes.va_data_size > SLPI_MEMORY_SIZE) {
		vnode_put(vnode);
		return NULL;
	}
	data = kalloc_data(attributes.va_data_size, Z_WAITOK);
	if (data == NULL) {
		vnode_put(vnode);
		return NULL;
	}
	error = vn_rdwr(UIO_READ, vnode, (caddr_t)data, (int)attributes.va_data_size, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(context), &left, vfs_context_proc(context));
	vnode_put(vnode);
	if (error != 0 || left != 0) {
		printf("slpi: %u: %s: read error %d, %d bytes left\n", step, path, error, left);
		kfree_data(data, attributes.va_data_size);
		return NULL;
	}
	*size = attributes.va_data_size;
	return data;
}

static bool from_root;                  /* a file of the image came from the root (for the log) */

/* For the sound (board/sound.c): a file of /fw on the root, read whole into memory of ours, and given back. */
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);   /* board/image.c */

const uint8_t *
hakios_slpi_fw_file(const char *name, uint64_t *size)
{
	/*
	 * fw/ of the small image first, where Darwin 26/27's boots have the phone's firmware (firmware/BOARD/fw/;
	 * their system image has no /fw): a copy, so that the caller gives back what it was given either way
	 * (hakios_slpi_fw_free()). Then the root's, as on 16.5.
	 */
	uint64_t found = 0;
	const uint8_t *in_image = hakios_image_file("fw", name, &found, NULL);
	uint8_t *copy;

	if (in_image != NULL && found != 0 && (copy = kalloc_data(found, Z_WAITOK)) != NULL) {
		memcpy(copy, in_image, found);
		*size = found;
		return copy;
	}
	return root_file(name, size);
}

void
hakios_slpi_fw_free(const uint8_t *data, uint64_t size)
{
	uint8_t *ours = __DECONST(uint8_t *, data);

	kfree_data(ours, size);
}

/*
 * A file of the firmware directory in the small image (firmware/BOARD/fw/), else of the board's firmware
 * directory on the root (above). *owned: whether it is memory of ours, read from the root, to be given back (at *size, its
 * own size), or the small image's, only lent. Each file says it for itself: an image of both kinds is given back file by
 * file, what was lent left alone.
 */
static const uint8_t *
image_file(const char *name, uint64_t *size, bool *owned)
{
	*owned = false;
	{
		const uint8_t *data = hakios_image_file("fw", name, size, NULL);  /* (board/image.c) */

		if (data != NULL) {
			return data;
		}
	}
	{
		const uint8_t *data = root_file(name, size);

		if (data != NULL) {
			from_root = true;
			*owned = true;
			return data;
		}
	}
	printf("slpi: %u: no fw/%s in the small image nor /%s/%s on the root: put the phone's /vendor/firmware_mnt/image/%s into "
	    "firmware/BOARD/fw/ and run darwin/userland/root26-darwin.sh\n", step, name, slpi_firmware, name, name);
	return NULL;
}

#include "mdt.h"                    /* the header file and its segments, checked */
#define MAX_SEGMENTS            48

static struct {
	const uint8_t *header;
	uint64_t header_size;
	bool header_owned;
	struct {
		uint32_t at;
		uint32_t file_size, memory_size;
		const uint8_t *file;
		uint64_t owned_size;            /* the file as read from the root, its own size; 0: lent, not ours to give back */
	} segment[MAX_SEGMENTS];
	unsigned segments;
	uint32_t size, segment_base;
} image;

/* The image's files given back, those read into memory of ours, each at the size it was read at. */
static void
image_forget(void)
{
	if (image.header != NULL && image.header_owned) {
		void *data = (void *)(uintptr_t)image.header;

		kfree_data(data, image.header_size);
	}
	for (unsigned s = 0; s < image.segments; s++) {
		if (image.segment[s].file != NULL && image.segment[s].owned_size != 0) {
			void *data = (void *)(uintptr_t)image.segment[s].file;

			kfree_data(data, image.segment[s].owned_size);
		}
	}
	bzero(&image, sizeof(image));
	from_root = false;
}

#define MDT_RELOCATABLE         (1u << 27)

static bool
step_firmware(void)
{
	struct elf_segment segment;
	const uint8_t *header;
	uint64_t size = 0, files = 0, highest = 0;
	uint32_t count, hashes = 0, hash_segments = 0, lowest = ~0u, loadable = 0;
	bool relocatable = false;

	announce("find the sensor DSP's image in the small image or on the root, and check it against its own header");
	image_forget();
	image.segments = 0;
	header = image_file("slpi.mdt", &size, &image.header_owned);
	if (header == NULL) {
		return false;
	}
	image.header = header;
	image.header_size = size;
	count = mdt_segment_count(header, size, MAX_SEGMENTS, PAGE_SIZE);
	if (count == 0) {
		printf("slpi: %u: slpi.mdt is not such a header (%llu bytes)\n", step, size);
		goto fail;
	}
	/* Qualcomm's relocatable MDTs use segment addresses relative to their lowest segment. PAS memory setup
	 * relocates that span into the reserved carveout (slpi { } memory). */
	for (uint32_t i = 0; i < count; i++) {
		uint64_t end;

		mdt_segment(header, i, &segment);
		if (MDT_HASH(segment.flags)) {
			hashes = segment.file_size;
			hash_segments++;
		}
		if (!mdt_loaded(&segment)) {
			continue;
		}
		if (segment.file_size > segment.memory_size) {
			printf("slpi: %u: segment %u has %u file bytes but only %u memory bytes\n", step, i, segment.file_size,
			    segment.memory_size);
			goto fail;
		}
		relocatable |= (segment.flags & MDT_RELOCATABLE) != 0;
		end = (uint64_t)segment.paddr + segment.memory_size;
		if (end > UINT32_MAX) {
			printf("slpi: %u: segment %u wraps the firmware address space\n", step, i);
			goto fail;
		}
		if (segment.paddr < lowest) {
			lowest = segment.paddr;
		}
		if (end > highest) {
			highest = end;
		}
		loadable++;
	}
	image.segment_base = relocatable ? lowest : SLPI_MEMORY;
	if (loadable == 0 || lowest < image.segment_base || highest < image.segment_base ||
	    highest - image.segment_base > SLPI_MEMORY_SIZE ||
	    ((highest - image.segment_base + 0xfff) & ~0xfffull) > SLPI_MEMORY_SIZE) {
		printf("slpi: %u: the image span %#x..%#llx (%s) does not fit the DSP's %#x-byte carveout at %#x\n", step, lowest,
		    highest, relocatable ? "relocatable" : "fixed", SLPI_MEMORY_SIZE, SLPI_MEMORY);
		goto fail;
	}
	image.size = (uint32_t)((highest - image.segment_base + 0xfff) & ~0xfffull);
	for (uint32_t i = 0; i < count; i++) {
		uint32_t at;

		mdt_segment(header, i, &segment);
		if (!mdt_loaded(&segment)) {
			continue;
		}
		at = segment.paddr - image.segment_base;
		for (uint32_t j = 0; j < image.segments; j++) {
			if (!mdt_apart(at, segment.memory_size, image.segment[j].at, image.segment[j].memory_size)) {
				printf("slpi: %u: segment %u (%#x, %#x bytes) is loaded over one before it\n", step, i, segment.paddr,
				    segment.memory_size);
				goto fail;
			}
		}
		image.segment[image.segments].at = at;
		image.segment[image.segments].file_size = segment.file_size;
		image.segment[image.segments].memory_size = segment.memory_size;
		image.segment[image.segments].file = NULL;
		image.segment[image.segments].owned_size = 0;
		if (segment.file_size != 0) {
			char name[16];
			uint64_t file_size = 0;
			bool owned = false;

			snprintf(name, sizeof(name), "slpi.b%02u", i);
			image.segment[image.segments].file = image_file(name, &file_size, &owned);
			if (image.segment[image.segments].file == NULL) {
				goto fail;
			}
			image.segment[image.segments].owned_size = owned ? file_size : 0;
			if (file_size != segment.file_size) {
				printf("slpi: %u: fw/%s has %llu bytes, the header says %u\n", step, name, file_size, segment.file_size);
				image.segments++;               /* (for its file to be given back) */
				goto fail;
			}
			files += file_size;
		}
		image.segments++;
	}
	if (image.segments != loadable || hash_segments != 1 || hashes == 0 ||
	    52 + 32 * (uint64_t)count + hashes != size) {
		printf("slpi: %u: not what TrustZone takes: %u segments to load, the lowest at %#x; the header file has %llu bytes, "
		    "the header %u and the hashes %u (%u segments)\n", step, image.segments, lowest, size, 52 + 32 * count, hashes,
		    hash_segments);
		goto fail;
	}
	printf("slpi: %u: the image is whole (%s, %s MDT): a header of %llu bytes (%u of hashes), %u segments, %llu bytes of files, "
	    "span %#x from %#x into the DSP's %#x-byte carveout at %#x\n", step,
	    from_root ? "from /fw on the root" : "from the small image", relocatable ? "relocatable" : "fixed", size, hashes,
	    image.segments, files, image.size, image.segment_base, SLPI_MEMORY_SIZE, SLPI_MEMORY);
	return true;
fail:
	image_forget();
	image.segments = 0;
	return false;
}

/* ---- step 3: the mailbox --------------------------------------------------------------------------- */

static bool
step_mailbox(void)
{
	bool open;

	announce("open the mailbox to the always-on processor, unless it is open: words of its message memory, and its doorbell");
	lck_mtx_lock(&hakios_aop_mailbox_lock);
	open = mailbox_open();
	lck_mtx_unlock(&hakios_aop_mailbox_lock);
	return open;
}

/* ---- TrustZone, and stopping the DSP --------------------------------------------------------------- */

static LCK_MTX_DECLARE(dsp_lock, &slpi_lock_group);     /* the DSP being started or stopped */
static bool rails_asked;                /* our request for its rails stands (until it asks for its own, or is shut down) */
static bool dsp_started;
static bool stopped_by_its_word;
static uint32_t our_item;
static bool smp2p_agreed, smp2p_restart_acks, smp2p_restart_acked;

static int32_t
scm(const char *what, uint64_t function, uint64_t arguments, uint64_t first, uint64_t second, uint64_t third, uint64_t *answer)
{
	int result;

	function |= SCM_64 | SCM_SIP;
	printf("slpi: %u: about to ask TrustZone %s: smc %#llx, arguments %#llx, %#llx, %#llx\n", step, what, function, first,
	    second, third);
	snprintf(last_write, sizeof(last_write), "step %u asked TrustZone %#llx(%#llx, %#llx)", step, function, first, second);
	result = hakios_scm_call(function, arguments, first, second, third, answer);
	if (result == SCM_GAVE_UP) {
		printf("slpi: %u: TrustZone keeps saying the call was interrupted\n", step);
		return -1;
	}
	printf("slpi: %u: TrustZone returns %d, answer %#llx\n", step, result, *answer);
	return result;
}

static uint32_t
our_item_find(void)
{
	uint32_t size = 0, at = smem_item(ITEM_SMP2P_OURS, &size);

	return at != 0 && size >= sizeof(struct smp2p) ? at : 0;
}

/* What Linux does when the DSP rings for SMP2P: agree on the features once, and answer a restart. */
static void
dsp_listen(const struct smp2p *theirs)
{
	struct smp2p ours;

	if (our_item == 0 || !smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC) {
		return;
	}
	if (!smp2p_agreed) {
		uint32_t features = (ours.version >> 8) & (theirs->version >> 8);

		if ((theirs->version & 0xff) != (ours.version & 0xff)) {
			return;
		}
		if (features != ours.version >> 8) {
			smem_poke(our_item + SMP2P_AT_VERSION, features << 8 | (ours.version & 0xff));
		}
		smp2p_restart_acks = features & SMP2P_RESTART_ACKS;
		smp2p_agreed = true;
		printf("slpi: %u: the DSP and we agree on SMP2P: version %u, features %#x\n", step, ours.version & 0xff, features);
	}
	if (smp2p_restart_acks && ((theirs->flags & SMP2P_RESTART_DONE) != 0) != smp2p_restart_acked) {
		smp2p_restart_acked = !smp2p_restart_acked;
		printf("slpi: %u: the DSP's flags say it has restarted (%#x): answered in our flags (bit 1 = %u), and its SMP2P doorbell\n",
		    step, theirs->flags, smp2p_restart_acked);
		smem_poke(our_item + SMP2P_AT_FLAGS, (ours.flags & ~SMP2P_RESTART_ACK) | (smp2p_restart_acked ? SMP2P_RESTART_ACK : 0));
		hakios_barrier();
		wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	}
}

/* Linux's qcom_q6v5_request_stop(): our bit "stop", the DSP's "stop ack" waited for, our bit taken back. */
static bool
dsp_ask_to_stop(uint32_t bound_ms)
{
	struct smp2p ours, theirs;
	uint32_t at = our_item_find(), state, value_at;
	uint64_t asked, now;
	int entry = -1;

	if (at == 0 || !smem_peek(at, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC || (ours.version & 0xff) != SMP2P_VERSION ||
	    (entry = smp2p_entry(&ours, OUR_ENTRY_STOP)) < 0) {
		printf("slpi: %u: the DSP is not asked to stop first: there is no SMP2P item of ours to ask it with\n", step);
		return false;
	}
	if (!dsp_words(&theirs) || smp2p_entry(&theirs, "slave-kernel") < 0) {
		printf("slpi: %u: the DSP is not asked to stop first: its item has no entry to answer in\n", step);
		return false;
	}
	state = dsp_state(&theirs);
	if (state & DSP_STOP_ACK) {
		printf("slpi: %u: the DSP is not asked to stop: its entry says %#x, that it has stopped when asked before\n", step, state);
		return true;
	}
	if (!(state & DSP_READY) || (state & DSP_FATAL)) {
		printf("slpi: %u: the DSP is not asked to stop first: its entry says %#x, not \"up\"\n", step, state);
		return false;
	}
	need(&ipcc);
	value_at = at + SMP2P_AT_VALUE((uint32_t)entry);
	printf("slpi: %u: about to ask the DSP to stop: bit 0 of our entry \"%s\" at %#lx, and its SMP2P doorbell\n", step,
	    OUR_ENTRY_STOP, SMEM_PHYS + value_at);
	snprintf(last_write, sizeof(last_write), "step %u asked the sensor DSP to stop", step);
	smem_poke(value_at, ours.entry[entry].value | DSP_STOP);
	hakios_barrier();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	asked = now = now_us();
	while (now - asked < bound_ms * 1000ull) {
		if (dsp_words(&theirs) && (dsp_state(&theirs) & (DSP_STOP_ACK | DSP_FATAL))) {
			break;
		}
		sleep_us(200);
		now = now_us();
	}
	state = dsp_words(&theirs) ? dsp_state(&theirs) : 0;
	printf("slpi: %u: %s after %llu.%03llu ms; its entry says %#x\n", step, state & DSP_STOP_ACK ?
	    "THE SENSOR DSP ACKNOWLEDGES THE STOP" : "THE SENSOR DSP DOES NOT ACKNOWLEDGE THE STOP", (now - asked) / 1000,
	    (now - asked) % 1000, state);
	smem_poke(value_at, ours.entry[entry].value & ~DSP_STOP);
	hakios_barrier();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	return (state & DSP_STOP_ACK) != 0;
}

static void link_stop(void);

/* Asked to stop, then shut down by TrustZone, then the always-on processor told that the image is gone. */
static bool
dsp_shutdown(const char *why)
{
	uint64_t answer = ~0ull;
	int32_t result;

	printf("slpi: %u: %s: the sensor DSP is asked to stop, then TrustZone to shut it down\n", step, why);
	if (!leaving) {
		link_stop();
	}
	stopped_by_its_word = dsp_ask_to_stop(leaving ? 2000 : 5000);
	result = scm("to shut the sensor DSP down", SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_SLPI, 0, 0, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT SHUT THE SENSOR DSP DOWN: the call returns %d, its answer is %#llx\n", step, result,
		    answer);
		return false;
	}
	printf("slpi: %u: THE SENSOR DSP IS SHUT DOWN\n", step);
	need(&ipcc);
	wr(ipcc.base + IPCC_DISABLE, IPCC_SLPI << 16 | IPCC_SMP2P);
	wr(ipcc.base + IPCC_DISABLE, IPCC_SLPI << 16 | IPCC_GLINK);   /* (both of the two step 7 listened for) */
	doorbells();
	dsp_started = false;
	mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
	if (rails_asked) {
		rails(0);
		rails_asked = false;
	}
	return true;
}

/* ---- step 4: TrustZone takes the header ------------------------------------------------------------ */

static bool
step_header(void)
{
	struct smp2p words;
	vm_offset_t page = 0;
	uint64_t answer = ~0ull;
	int32_t result;

	if (image.segments == 0) {
		return false;
	}
	if (dsp_words(&words)) {
		show_words("the DSP has left words in the shared memory", &words);
		announce("ask TrustZone to shut down an sensor DSP that a kernel before this one may have left running");
		if (!dsp_shutdown("it may be running")) {
			return false;
		}
		if (!stopped_by_its_word && !option("slpi_again")) {
			printf("slpi: %u: THE SENSOR DSP IS NOT STARTED AGAIN: it was shut down without having acknowledged a stop, and "
			    "with the Wi-Fi's DSP a start after that reset the phone (slpi_again=1 to try all the same)\n", step);
			return false;
		}
	} else {
		printf("slpi: %u: the DSP has left nothing in the shared memory: it has not run since the phone was started\n", step);
	}

	announce("hand the image's header to TrustZone to check its signature (image 1), in a page of ours");
	if (kmem_alloc(kernel_map, &page, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("slpi: %u: no memory\n", step);
		return false;
	}
	memcpy((void *)page, image.header, image.header_size);
	hakios_cache_flush(page, page + PAGE_SIZE);
	hakios_barrier();
	result = scm("to take the sensor DSP's header", SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_SLPI, kvtophys(page), 0, &answer);
	/* (TrustZone has taken its copy by the time the call returns: Linux's qcom_scm_pas_init_image() frees it then too) */
	kmem_free(kernel_map, page, PAGE_SIZE);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT TAKE THE HEADER: the call returns %d, its answer is %#llx\n", step, result, answer);
		return false;
	}
	printf("slpi: %u: TRUSTZONE ACCEPTS THE SENSOR DSP'S SIGNATURE FROM THIS KERNEL\n", step);

	announce("tell TrustZone where the image will be");
	result = scm("where the image will be", SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_SLPI, SLPI_MEMORY, image.size, &answer);
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT TAKE THE PLACE: the call returns %d, its answer is %#llx\n", step, result, answer);
		return false;
	}
	printf("slpi: %u: TrustZone takes the place: %#x bytes at %#x\n", step, image.size, SLPI_MEMORY);
	return true;
}

/* ---- step 5: the image, in the DSP's memory --------------------------------------------------------- */

static bool image_written;

static uint64_t
segment_word(unsigned s, uint32_t at)
{
	uint64_t word = 0;

	for (unsigned b = 0; b < 8 && at + b < image.segment[s].file_size; b++) {
		word |= (uint64_t)image.segment[s].file[at + b] << (8 * b);
	}
	return word;
}

static uint8_t
segment_byte(unsigned s, uint32_t at)
{
	return at < image.segment[s].file_size ? image.segment[s].file[at] : 0;
}

static bool
step_image(void)
{
	volatile uint8_t *dsp_memory;
	uint64_t written = 0, cleared = 0, wrong = 0;

	if (image.segments == 0) {
		return false;
	}
	announce("put the image's segments into the sensor DSP's reserved memory, with zeroes where a segment is longer than its "
	    "file, and read them back");
	dsp_memory = (volatile uint8_t *)ml_io_map_unmappable(SLPI_MEMORY, SLPI_MEMORY_SIZE, VM_WIMG_WCOMB);
	snprintf(last_write, sizeof(last_write), "step %u wrote the image at %#x", step, SLPI_MEMORY);
	for (unsigned s = 0; s < image.segments; s++) {
		uint32_t at = image.segment[s].at, i = 0, size = image.segment[s].memory_size;

		/* Keep exact segment boundaries: some MDT segments end on a four-byte boundary. */
		while (i < size && ((at + i) & 7)) {
			dsp_memory[at + i] = segment_byte(s, i);
			i++;
		}
		for (; i + 8 <= size; i += 8) {
			volatile uint64_t *to = (volatile uint64_t *)(dsp_memory + at + i);

			*to = segment_word(s, i);
		}
		for (; i < size; i++) {
			dsp_memory[at + i] = segment_byte(s, i);
		}
		written += image.segment[s].file_size;
		cleared += image.segment[s].memory_size - image.segment[s].file_size;
	}
	hakios_barrier();
	for (unsigned s = 0; s < image.segments; s++) {
		uint32_t at = image.segment[s].at, i = 0, size = image.segment[s].memory_size;

		while (i < size && ((at + i) & 7)) {
			wrong += dsp_memory[at + i] != segment_byte(s, i);
			i++;
		}
		for (; i + 8 <= size; i += 8) {
			volatile uint64_t *from = (volatile uint64_t *)(dsp_memory + at + i);

			wrong += *from != segment_word(s, i);
		}
		for (; i < size; i++) {
			wrong += dsp_memory[at + i] != segment_byte(s, i);
		}
	}
	printf("slpi: %u: %u segments, %llu bytes written and %llu cleared; read back, %llu bytes differ\n", step,
	    image.segments, written, cleared, wrong);
	hakios_barrier();
	ml_io_unmap((vm_offset_t)dsp_memory, SLPI_MEMORY_SIZE);
	image_written = wrong == 0;
	image_forget();                         /* (it is in the DSP's memory now: what was read of the root, given back) */
	return image_written;
}

/* ---- step 6: our SMP2P item ------------------------------------------------------------------------ */

static struct block smem_lock = { "shared memory's lock", 0, 0x1000 }; /* where: the SoC file's ipc { }, at the start */
#define LOCK_OWNER              0x000
#define LOCK_US                 1u

/* Our item made in the partition, as Linux's qcom_smem_alloc_private() makes one (board/wifi.c: our_item_make()). */
static bool
smem_private_item_make(uint32_t partition, uint32_t item, uint32_t bytes)
{
	struct smem_partition header;
	struct smem_entry entry;
	const uint32_t item_size = (bytes + 7) & ~7u, need_bytes = sizeof(entry) + item_size;
	uint32_t owner = ~0u, at;
	bool made = false;

	lck_mtx_lock(&hakios_smem_alloc_lock);         /* (the Wi-Fi's start allocates under the same hardware lock) */
	need(&smem_lock);
	printf("slpi: %u: about to take the lock (%#x), write an entry for item %u with %u bytes behind it at the partition's mark, "
	    "move the mark by %u, and release the lock\n", step, smem_lock.phys + LOCK_OWNER, item, item_size, need_bytes);
	snprintf(last_write, sizeof(last_write), "step %u took the shared memory's lock for item %u", step, item);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: THE LOCK IS HELD BY PROCESSOR %u AND STAYS SO FOR A SECOND: nothing is written\n", step, owner);
		lck_mtx_unlock(&hakios_smem_alloc_lock);
		return false;
	}
	if (!smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.free_cached ||
	    header.free_cached > header.size) {
		printf("slpi: %u: the partition's marks make no sense: nothing is written\n", step);
		goto out;
	}
	for (at = sizeof(header); at < header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > header.size) {
			break;
		}
		if (entry.item == item) {
			printf("slpi: %u: item %u appeared while the allocation lock was held: nothing is written\n", step, item);
			goto out;
		}
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	if (at != header.free_uncached) {
		printf("slpi: %u: the partition's entries do not end at its mark (+%#x, the mark is +%#x), or the item has appeared: "
		    "nothing is written\n", step, at, header.free_uncached);
		goto out;
	}
	if (at + need_bytes > header.free_cached) {
		printf("slpi: %u: no room: %u bytes wanted, %u free: nothing is written\n", step, need_bytes, header.free_cached - at);
		goto out;
	}
	smem_poke(partition + at, SMEM_CANARY | item << 16);
	smem_poke(partition + at + 4, item_size);
	smem_poke(partition + at + 8, item_size - bytes);
	smem_poke(partition + at + 12, 0);
	hakios_barrier();
	smem_poke(partition + __offsetof(struct smem_partition, free_uncached), at + need_bytes);
	hakios_barrier();
	made = true;
out:
	wr(smem_lock.base + LOCK_OWNER, 0);
	printf("slpi: %u: the lock is released (it reads %u)\n", step, rd(smem_lock.base + LOCK_OWNER));
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return made;
}

/* Our SMP2P item and GLINK's 16 KiB host-to-DSP queue are private items in this partition. */
static bool
our_item_make(uint32_t partition)
{
	return smem_private_item_make(partition, ITEM_SMP2P_OURS, sizeof(struct smp2p));
}

/* Repair a malformed old entry only when its allocation is exactly the requested size. */
static bool
smem_private_item_repair_padding(uint32_t partition, uint32_t item, uint32_t bytes)
{
	struct smem_partition header;
	struct smem_entry entry;
	const uint32_t item_size = (bytes + 7) & ~7u, expected_padding = item_size - bytes;
	uint32_t owner = ~0u, at;
	bool repaired = false;

	lck_mtx_lock(&hakios_smem_alloc_lock);
	need(&smem_lock);
	for (uint32_t ms = 0; ms <= 1000; ms++) {
		wr(smem_lock.base + LOCK_OWNER, LOCK_US);
		owner = rd(smem_lock.base + LOCK_OWNER);
		if (owner == LOCK_US) {
			break;
		}
		sleep_ms(1);
	}
	if (owner != LOCK_US) {
		printf("slpi: %u: cannot inspect item %u: shared-memory lock stays with processor %u\n", step, item, owner);
		goto out;
	}
	if (!smem_peek(partition, &header, sizeof(header)) || header.free_uncached > header.free_cached ||
	    header.free_cached > header.size) {
		printf("slpi: %u: cannot inspect item %u: the partition's marks make no sense\n", step, item);
		goto out;
	}
	for (at = sizeof(header); at < header.free_uncached;) {
		if (!smem_peek(partition + at, &entry, sizeof(entry)) || entry.canary != SMEM_CANARY || entry.size > header.size) {
			break;
		}
		if (entry.item == item) {
			if (entry.size != item_size || entry.padding_header != 0 || entry.padding_data > entry.size) {
				printf("slpi: %u: item %u cannot be repaired safely: allocation %u bytes, padding %u/%u\n", step, item,
				    entry.size, entry.padding_header, entry.padding_data);
				goto out;
			}
			if (entry.padding_data != expected_padding) {
				printf("slpi: %u: correcting item %u padding from %u to %u bytes; its allocation remains %u bytes\n", step,
				    item, entry.padding_data, expected_padding, entry.size);
				smem_poke(partition + at + 8, expected_padding | (uint32_t)entry.padding_header << 16);
				hakios_barrier();
			}
			repaired = true;
			break;
		}
		at += sizeof(entry) + entry.padding_header + entry.size;
	}
	// replaced below
	return repaired;
out:
	if (owner == LOCK_US) {
		wr(smem_lock.base + LOCK_OWNER, 0);
	}
	lck_mtx_unlock(&hakios_smem_alloc_lock);
	return repaired;
}

static void glink_reset(void);

static bool
step_our_item(void)
{
	struct smem_partition header;
	struct smp2p ours;
	uint32_t cacheline = 0, size = 0, partition, name[4] = { 0 };

	announce("look for an SMP2P item of ours (430) in our partition with the sensor DSP, make it if there is none, and fill it in");
	partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
	if (partition == 0 || !smem_peek(partition, &header, sizeof(header))) {
		printf("slpi: %u: there is no such partition\n", step);
		return false;
	}
	our_item = our_item_find();
	if (our_item != 0) {
		printf("slpi: %u: item %u is there, at %#lx: a kernel before this one made it, and it is used again\n", step,
		    ITEM_SMP2P_OURS, SMEM_PHYS + our_item);
	} else {
		if (!our_item_make(partition)) {
			return false;
		}
		our_item = our_item_find();
		if (our_item == 0) {
			printf("slpi: %u: THE ITEM IS NOT FOUND where it was just made\n", step);
			return false;
		}
		printf("slpi: %u: item %u made, at %#lx\n", step, ITEM_SMP2P_OURS, SMEM_PHYS + our_item);
	}
	/* zeroes; from processor 0 to 2, room for 16 entries, "master-kernel" at zero, feature bit 0; last the version */
	snprintf(last_write, sizeof(last_write), "step %u filled in our SMP2P item", step);
	for (uint32_t at = 0; at < sizeof(ours); at += 4) {
		smem_poke(our_item + at, 0);
	}
	hakios_barrier();
	smem_poke(our_item, SMP2P_MAGIC);
	smem_poke(our_item + SMP2P_AT_PROCESSORS, SMEM_US | SMEM_SLPI << 16);
	strlcpy((char *)name, OUR_ENTRY_STOP, sizeof(name));
	for (uint32_t word = 0; word < 4; word++) {
		smem_poke(our_item + SMP2P_AT_NAME(0) + 4 * word, name[word]);
	}
	/*
	 * "sleepstate" (dt: the child sleepstate-out of qcom,smp2p-dsps, which qcom,smp2p_sleepstate drives),
	 * bit 0 set: the AP is awake. The sensors' framework holds back what it has for a sleeping AP without it.
	 */
	bzero(name, sizeof(name));
	strlcpy((char *)name, "sleepstate", sizeof(name));
	for (uint32_t word = 0; word < 4; word++) {
		smem_poke(our_item + SMP2P_AT_NAME(1) + 4 * word, name[word]);
	}
	smem_poke(our_item + SMP2P_AT_VALUE(1), 1);
	smem_poke(our_item + SMP2P_AT_COUNTS, 16 | 2u << 16);
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8);
	hakios_barrier();
	smem_poke(our_item + SMP2P_AT_VERSION, SMP2P_RESTART_ACKS << 8 | SMP2P_VERSION);
	hakios_barrier();
	smp2p_agreed = smp2p_restart_acks = smp2p_restart_acked = false;
	need(&ipcc);
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_SMP2P);
	if (!smem_peek(our_item, &ours, sizeof(ours)) || ours.magic != SMP2P_MAGIC || smp2p_entry(&ours, OUR_ENTRY_STOP) < 0) {
		printf("slpi: %u: OUR ITEM DOES NOT READ BACK AS WRITTEN\n", step);
		return false;
	}
	show_words("our item reads back", &ours);
	{
		uint32_t queue_size = 0, queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);

		if (queue != 0) {
			if (queue_size != 0x4000) {
				printf("slpi: %u: GLINK's host queue (item %u) reads as %u bytes; checking its private allocation\n", step,
				    ITEM_GLINK_OUR_QUEUE, queue_size);
				if (!smem_private_item_repair_padding(partition, ITEM_GLINK_OUR_QUEUE, 0x4000)) {
					return false;
				}
				queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);
				if (queue == 0 || queue_size != 0x4000) {
					printf("slpi: %u: GLINK's host queue (item %u) remains the wrong size (%u; expected 16384)\n", step,
					    ITEM_GLINK_OUR_QUEUE, queue_size);
					return false;
				}
			}
			printf("slpi: %u: GLINK's host queue (item %u) is already there, at %#lx, %u bytes\n", step,
			    ITEM_GLINK_OUR_QUEUE, SMEM_PHYS + queue, queue_size);
		} else {
			if (!smem_private_item_make(partition, ITEM_GLINK_OUR_QUEUE, 0x4000)) {
				return false;
			}
			queue = smem_item(ITEM_GLINK_OUR_QUEUE, &queue_size);
			if (queue == 0 || queue_size != 0x4000) {
				printf("slpi: %u: GLINK's host queue (item %u) did not read back at 16384 bytes\n", step,
				    ITEM_GLINK_OUR_QUEUE);
				return false;
			}
			printf("slpi: %u: made GLINK's host queue (item %u), at %#lx, %u bytes\n", step,
			    ITEM_GLINK_OUR_QUEUE, SMEM_PHYS + queue, queue_size);
		}
	}
	glink_reset();
	return true;
}

/* ---- step 7: the DSP, started ---------------------------------------------------------------------- */

/*
 * Android's kernel (this phone, dmesg): the image loaded at 8.92 s, "brought out of reset" at
 * 9.10, "error ready" 40 ms later; the sensor services' protection domain up at 9.39.
 * Here (runs 085341 and later): the DSP's SMP2P item appears 17 ms after TrustZone returns, with
 * a ring of its SMP2P and GLINK doorbells; at 41 ms "slave-kernel" says 6, up and asking for its
 * own power, and our request for the rails is given back; at 2.2 s it adds "sleepstate_see".
 * Asked to stop, it acknowledges within 25 ms (0x10e), and it starts again in the same session.
 */
static bool
step_start(void)
{
	struct smp2p words, last;
	uint64_t answer = ~0ull, started, now, ready_at = 0, limit;
	uint32_t state = 0, rang, changes = 0, wait_seconds = 10;
	int32_t result;
	bool have, spoke = false, handed_over = false;

	if (!image_written) {
		printf("slpi: %u: the image is not in place\n", step);
		return false;
	}
	PE_parse_boot_argn("slpi_wait", &wait_seconds, sizeof(wait_seconds));
	bzero(&last, sizeof(last));
	have = dsp_words(&last);
	announce("listen for the sensor DSP's doorbells, ask RPMh for its rails, tell the always-on processor that its image is "
	    "loaded, and ask TrustZone to authenticate the image and let the DSP out of reset");
	need(&ipcc);
	for (unsigned i = 0; i < 8 && (rang = rd(ipcc.base + IPCC_RECEIVED)) != IPCC_NOBODY && rang >> 16 == IPCC_SLPI; i++) {
		put(&ipcc, "heard", IPCC_CLEAR, rang);
	}
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_SLPI << 16 | IPCC_SMP2P);
	put(&ipcc, "listened for", IPCC_ENABLE, IPCC_SLPI << 16 | IPCC_GLINK);
	bzero(&doorbell, sizeof(doorbell));
	lck_mtx_lock(&dsp_lock);
	if (!rails(384)) {
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	rails_asked = true;
	if (!mailbox_send("{class: image, res: load_state, name: slpi, val: on}")) {
		rails(0);
		rails_asked = false;
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	result = scm("to authenticate the sensor DSP's image and start it", SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_SLPI, 0, 0,
	    &answer);
	doorbell.since = started = now_us();
	image_written = false;
	if (result != 0 || answer != 0) {
		printf("slpi: %u: TRUSTZONE DOES NOT START THE SENSOR DSP: the call returns %d, its answer is %#llx\n", step, result,
		    answer);
		mailbox_send("{class: image, res: load_state, name: slpi, val: off}");
		rails(0);
		rails_asked = false;
		lck_mtx_unlock(&dsp_lock);
		return false;
	}
	dsp_started = true;
	lck_mtx_unlock(&dsp_lock);
	printf("slpi: %u: TRUSTZONE HAS AUTHENTICATED THE IMAGE AND LET THE SENSOR DSP OUT OF RESET; watching for %u s\n", step,
	    wait_seconds);
	limit = started + wait_seconds * 1000000ull;
	for (;;) {
		now = now_us();
		if (now >= limit || !dsp_started) {
			break;
		}
		doorbells();
		spoke = spoke || doorbell.glink + doorbell.smp2p != 0;
		if (dsp_words(&words) && (!have || memcmp(&words, &last, sizeof(words)) != 0)) {
			char when[64];

			snprintf(when, sizeof(when), "+%llu.%03llu ms: the DSP's item %s", (now - started) / 1000, (now - started) % 1000,
			    have ? "changes" : "APPEARS");
			if (changes++ < 40) {
				show_words(when, &words);
			}
			last = words;
			have = spoke = true;
			dsp_listen(&words);
			state = dsp_state(&words);
			if ((state & DSP_READY) && ready_at == 0) {
				ready_at = now;
				limit = now + 3000000ull;
				printf("slpi: %u: THE SENSOR DSP SAYS IT IS UP: \"slave-kernel\" says %#x, %llu.%03llu ms after TrustZone started "
				    "it\n", step, state, (now - started) / 1000, (now - started) % 1000);
			}
			if ((state & DSP_HANDOVER) && !handed_over) {
				handed_over = true;
				printf("slpi: %u: the DSP says it has asked for its own power (bit 2), %llu.%03llu ms after the start: ours is "
				    "given back\n", step, (now - started) / 1000, (now - started) % 1000);
				lck_mtx_lock(&dsp_lock);
				if (rails_asked) {
					rails(0);
					rails_asked = false;
				}
				lck_mtx_unlock(&dsp_lock);
			}
			if (state & DSP_FATAL) {
				printf("slpi: %u: THE SENSOR DSP SAYS IT HAS GIVEN UP\n", step);
				show_crash_reason();
				break;
			}
		}
		sleep_us(200);
	}
	printf("slpi: %u: the watch is over after %llu ms; its doorbells heard: GLINK %u, SMP2P %u\n", step,
	    (now_us() - started) / 1000, doorbell.glink, doorbell.smp2p);
	show_partition();
	if (our_item != 0 && smem_peek(our_item, &words, sizeof(words))) {
		show_words("our item (430) now", &words);
	}
	{
		/* (what is at the bottom of our partition, entry by entry, as it is now) */
		uint32_t cacheline = 0, size = 0, partition = smem_partition(SMEM_US, SMEM_SLPI, &cacheline, &size);
		struct smem_partition header;
		struct smem_entry entry;

		if (partition != 0 && smem_peek(partition, &header, sizeof(header))) {
			printf("slpi: %u: the partition's header: hosts %u and %u, size %#x, free from the bottom at +%#x, from the top at "
			    "+%#x; the table's line size %u\n", step, header.host0, header.host1, header.size, header.free_uncached,
			    header.free_cached, cacheline);
			for (uint32_t at = sizeof(header), n = 0; at + sizeof(entry) <= header.size && n < 8; n++) {
				smem_peek(partition + at, &entry, sizeof(entry));
				printf("slpi: %u:   +%#x: canary %#x item %u size %u padding %u/%u\n", step, at, entry.canary, entry.item,
				    entry.size, entry.padding_data, entry.padding_header);
				if (entry.canary != SMEM_CANARY) {
					break;
				}
				at += sizeof(entry) + entry.padding_header + entry.size;
			}
		}
	}
	if (state & DSP_FATAL) {
		return false;
	}
	if (ready_at == 0) {
		printf("slpi: %u: %s\n", step, spoke ? "THE SENSOR DSP RUNS BUT HAS NOT SAID \"UP\"" : "NOT A WORD FROM THE SENSOR DSP");
		show_crash_reason();
	}
	return ready_at != 0;
}

/* ---- GLINK (board/wifi.c; items 478 to 480 of our partition with the sensor DSP) ------------------- */

#define ITEM_GLINK_DESCRIPTOR   478
#define ITEM_GLINK_THEIR_QUEUE  480
#include "glink_queue.h"             /* the descriptor's words, and the arithmetic of the two queues' marks */

#define GLINK_INTENT_REUSE      1u

struct glink_packet {
	struct glink_packet *next;
	uint32_t length;
	uint8_t data[];
};

/*
 * The channels we answer when the DSP opens them, each with our number for it and the intents
 * we give it when it is open both ways (how many buffers of which size the DSP may send into):
 * IPCRTR, which carries QRTR (dt: qcom,intents of qcom,dsps_qrtr) and FastRPC's channel
 * particular intents: what the DSP sends there is a few hundred bytes, up to a few kilobytes).
 */
enum { CHANNEL_QRTR, CHANNEL_FASTRPC, CHANNELS };

struct glink_channel {
	const char *name;
	uint32_t ours;                          /* our number for it */
	struct {
		uint32_t size, count;
	} intents[3];
	uint32_t theirs;                        /* the DSP's number for it; 0: it has not opened it */
	bool asked, acknowledged, open;         /* our open sent; acknowledged; both ways done and our intents told */
	bool request_answered, request_granted; /* our last request for an intent */
	struct {
		uint32_t id, size;
		bool there, in_use;
	} their_intents[64];                    /* what we may send into */
	struct {
		uint32_t size, fill;
		uint8_t *data;
		bool dropping;                  /* a packet too long for it is being let go of, piece by piece, to its end */
	} our_intents[24];                      /* what the DSP may send into; an intent's number is its place here + 1 */
	uint32_t our_intent_count;
	struct glink_packet *first, *last;      /* received, in order */
	uint32_t openings;                      /* how many times it has been open both ways since step 9 took up the link */
};

static LCK_MTX_DECLARE(glink_lock, &slpi_lock_group);
static struct {
	uint32_t descriptor, ours, ours_size, theirs, theirs_size;
	bool up, broken;
	bool given_up;                          /* the DSP has said it has given up: nothing sent waits for it any more */
	uint32_t features;
	bool agreed;
	struct glink_channel channel[CHANNELS];
	uint32_t said, heard, trace;
	char others[4][33];                     /* the channels the DSP opens that nobody here speaks (for the log) */
} glink = {
	.channel = {
		[CHANNEL_QRTR] = { .name = "IPCRTR", .ours = 1, .intents = { { 0x800, 5 }, { 0x2000, 3 }, { 0x4400, 2 } } },
		/* FastRPC's (board/fastrpc.c), as the SLPI's dt names it: answers of a few words each */
		[CHANNEL_FASTRPC] = { .name = "fastrpcglink-apps-dsp", .ours = 2, .intents = { { 0x80, 16 }, { 0, 0 }, { 0, 0 } } },
	},
};

static struct glink_channel *
glink_theirs(uint32_t theirs)
{
	for (unsigned c = 0; c < CHANNELS; c++) {
		if (glink.channel[c].theirs != 0 && glink.channel[c].theirs == theirs) {
			return &glink.channel[c];
		}
	}
	return NULL;
}

static bool
glink_find(void)
{
	uint32_t size = 0;

	glink.descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);
	if (glink.descriptor == 0 || size != 32) {
		return false;
	}
	glink.ours = smem_item(ITEM_GLINK_OUR_QUEUE, &glink.ours_size);
	glink.theirs = smem_item(ITEM_GLINK_THEIR_QUEUE, &glink.theirs_size);
	return glink.ours != 0 && glink.theirs != 0 && glink_queues_usable(glink.ours_size, glink.theirs_size);
}

static void
glink_reset(void)
{
	uint32_t size = 0, descriptor = smem_item(ITEM_GLINK_DESCRIPTOR, &size);

	if (descriptor == 0 || size != 32) {
		printf("slpi: %u: GLINK's descriptor (item %u) is not there: nothing to reset\n", step, ITEM_GLINK_DESCRIPTOR);
		return;
	}
	printf("slpi: %u: GLINK's descriptor at %#lx: our queue read to %#x and written to %#x, the DSP's read to %#x and written "
	    "to %#x\n", step, SMEM_PHYS + descriptor, smem_word(descriptor + GLINK_OUR_TAIL), smem_word(descriptor + GLINK_OUR_HEAD),
	    smem_word(descriptor + GLINK_THEIR_TAIL), smem_word(descriptor + GLINK_THEIR_HEAD));
	if (smem_word(descriptor + GLINK_OUR_HEAD) != 0 || smem_word(descriptor + GLINK_THEIR_TAIL) != 0) {
		printf("slpi: %u: about to write our two marks there (+4, +8): 0\n", step);
		smem_poke(descriptor + GLINK_OUR_HEAD, 0);
		smem_poke(descriptor + GLINK_THEIR_TAIL, 0);
		hakios_barrier();
	}
}

static uint32_t
glink_waiting(void)
{
	uint32_t unread = glink_queue_unread(smem_word(glink.descriptor + GLINK_THEIR_HEAD),
	    smem_word(glink.descriptor + GLINK_THEIR_TAIL), glink.theirs_size);

	/* (the head read before the bytes it says are there: the DSP wrote them before it moved the head) */
	hakios_barrier();
	return unread;
}

static void
glink_peek(void *to, uint32_t offset, uint32_t count)
{
	glink_queue_peek(smem + glink.theirs, glink.theirs_size, smem_word(glink.descriptor + GLINK_THEIR_TAIL), offset, to, count);
}

static void
glink_advance(uint32_t count)
{
	/* (every byte of them read before the tail gives their room back to the DSP) */
	hakios_barrier();
	smem_poke(glink.descriptor + GLINK_THEIR_TAIL,
	    glink_queue_after(smem_word(glink.descriptor + GLINK_THEIR_TAIL), count, glink.theirs_size));
}

static uint32_t
glink_room(void)
{
	return glink_queue_room(smem_word(glink.descriptor + GLINK_OUR_HEAD), smem_word(glink.descriptor + GLINK_OUR_TAIL),
	           glink.ours_size);
}

static bool
glink_put(const void *first, uint32_t first_length, const void *second, uint32_t second_length)
{
	volatile uint8_t *queue = (volatile uint8_t *)(uintptr_t)smem + glink.ours;
	uint32_t head = smem_word(glink.descriptor + GLINK_OUR_HEAD), length = first_length + second_length;
	uint32_t padded = (length + 7) & ~7u;

	if (!glink.up || glink_room() < padded) {
		return false;
	}
	(void)glink_queue_put(queue, glink.ours_size, head, first, first_length, second, second_length);
	hakios_barrier();
	smem_poke(glink.descriptor + GLINK_OUR_HEAD, glink_queue_after(head, padded, glink.ours_size));
	hakios_barrier();
	wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_GLINK);
	glink.said++;
	return true;
}

static const char *
glink_name(unsigned command)
{
	static const char *const names[] = {
		"version", "version-ack", "open", "close", "open-ack", "intent", "done", "intent-request", "intent-request-ack",
		"data", "10", "close-ack", "data-more", "read-notify", "done-reuse", "signals"
	};

	return command < sizeof(names) / sizeof(names[0]) ? names[command] : "?";
}

static void
glink_say(unsigned command, uint32_t param1, uint32_t param2, const void *more, uint32_t more_length)
{
	struct glink_message message = { .command = (uint16_t)command, .param1 = (uint16_t)param1, .param2 = param2 };
	bool sent = glink_put(&message, sizeof(message), more, more_length);

	if (glink.trace > 0 || !sent) {
		glink.trace -= glink.trace > 0;
		printf("slpi: glink: > %s %u %#x%s\n", glink_name(command), param1, param2, sent ? "" : ": NO ROOM IN OUR QUEUE, not sent");
	}
}

static bool
glink_offer(struct glink_channel *channel, uint32_t size)
{
	uint32_t words[2] = { size, channel->our_intent_count + 1 }, i = channel->our_intent_count;

	if (i >= sizeof(channel->our_intents) / sizeof(channel->our_intents[0]) || size == 0 || size > 0x10000) {
		return false;
	}
	if (channel->our_intents[i].data != NULL && channel->our_intents[i].size != size) {
		/* (a slot offered before at another size: its buffer given back, not dropped -- the DSP decides the sizes) */
		kfree_data(channel->our_intents[i].data, channel->our_intents[i].size);
		channel->our_intents[i].data = NULL;
	}
	if (channel->our_intents[i].data == NULL) {
		channel->our_intents[i].data = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (channel->our_intents[i].data == NULL) {
		return false;
	}
	channel->our_intents[i].size = size;
	channel->our_intents[i].fill = 0;
	channel->our_intent_count++;
	glink_say(GLINK_INTENT, channel->ours, 1, words, sizeof(words));
	return true;
}

/* Everything the DSP has put into its queue, taken out and acted on (Linux's qcom_glink_native_rx()). With glink_lock held. */
static void
glink_pump(void)
{
	struct glink_message message;
	struct glink_channel *channel;
	uint32_t words[4];
	char name[33];

	while (glink.up && !glink.broken) {
		uint32_t waiting = glink_waiting(), length;
		uint64_t whole;
		uint32_t piece = 0;

		if (waiting < sizeof(message)) {
			return;
		}
		glink_peek(&message, 0, sizeof(message));
		if (message.command == GLINK_DATA || message.command == GLINK_DATA_MORE) {
			if (waiting < 16) {
				return;
			}
			glink_peek(words, 8, 8);
			piece = words[0];
		}
		whole = glink_message_length(&message, piece);   /* (64 bits: the counts are the DSP's) */
		length = whole > UINT32_MAX ? UINT32_MAX : (uint32_t)whole;
		if (whole > glink.theirs_size - 8) {
			printf("slpi: glink: A MESSAGE OF %u BYTES (%s %u %#x): not believed, and nothing more is read\n", length,
			    glink_name(message.command), message.param1, message.param2);
			glink.broken = true;
			return;
		}
		if (waiting < length) {
			return;
		}
		glink.heard++;
		if (glink.trace > 0 && message.command != GLINK_DATA && message.command != GLINK_DATA_MORE &&
		    message.command != GLINK_INTENT && message.command != GLINK_DONE_REUSE) {
			glink.trace--;
			printf("slpi: glink: < %s %u %#x\n", glink_name(message.command), message.param1, message.param2);
		}
		switch (message.command) {
		case GLINK_VERSION:
			if (message.param1 == GLINK_VERSION_1) {
				glink.features &= message.param2;
			}
			glink_advance(length);
			glink_say(GLINK_VERSION_ACK, GLINK_VERSION_1, glink.features, NULL, 0);
			break;
		case GLINK_VERSION_ACK:
			glink_advance(length);
			if (message.param1 == GLINK_VERSION_1 && message.param2 == glink.features) {
				glink.agreed = true;
			} else if (message.param1 != 0) {
				glink.features &= message.param2;
				glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
			}
			break;
		case GLINK_OPEN:
			bzero(name, sizeof(name));
			glink_peek(name, sizeof(message), message.param2 < sizeof(name) - 1 ? message.param2 : sizeof(name) - 1);
			glink_advance(length);
			channel = NULL;
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (strcmp(name, glink.channel[c].name) == 0) {
					channel = &glink.channel[c];
				}
			}
			if (channel == NULL) {
				printable(name, sizeof(name), name, sizeof(name));      /* (for the log, here and in step 9's) */
				printf("slpi: glink: the DSP opens \"%s\" as its channel %u: left unanswered, nobody here speaks it\n", name,
				    message.param1);
				for (unsigned i = 0; i < 4; i++) {
					if (glink.others[i][0] == 0) {
						strlcpy(glink.others[i], name, sizeof(glink.others[i]));
						break;
					}
				}
				break;
			}
			printf("slpi: glink: the DSP opens \"%s\" as its channel %u: acknowledged, and opened from our side as channel %u\n",
			    name, message.param1, channel->ours);
			channel->theirs = message.param1;
			glink_say(GLINK_OPEN_ACK, channel->theirs, 0, NULL, 0);
			if (!channel->asked) {
				uint32_t size = (uint32_t)strlen(channel->name) + 1;

				bzero(name, sizeof(name));
				strlcpy(name, channel->name, sizeof(name));
				glink_say(GLINK_OPEN, channel->ours, size, name, (size + 7) & ~7u);
				channel->asked = true;
			}
			break;
		case GLINK_OPEN_ACK:
			glink_advance(length);
			for (unsigned c = 0; c < CHANNELS; c++) {
				if (message.param1 == glink.channel[c].ours) {
					glink.channel[c].acknowledged = true;
				}
			}
			break;
		case GLINK_INTENT:
			channel = glink_theirs(message.param1);
			for (uint32_t i = 0; channel != NULL && i < message.param2; i++) {
				int place = -1;

				glink_peek(words, 8 + 8 * i, 8);
				/*
				 * (an intent we know of, told again, in its place -- looked for among all of them before a free one is
				 * taken: a free place before it, of an intent taken back, would have it twice, the old size kept beside
				 * the new, and a message sent into it at the old)
				 */
				for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
					if (channel->their_intents[n].there && channel->their_intents[n].id == words[1]) {
						place = (int)n;
						break;
					}
					if (!channel->their_intents[n].there && place < 0) {
						place = (int)n;
					}
				}
				if (place >= 0) {
					channel->their_intents[place].there = true;
					channel->their_intents[place].in_use = false;
					channel->their_intents[place].size = words[0];
					channel->their_intents[place].id = words[1];
				}
			}
			glink_advance(length);
			break;
		case GLINK_DONE:
		case GLINK_DONE_REUSE:
			channel = glink_theirs(message.param1);
			for (unsigned n = 0; channel != NULL && n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
				if (channel->their_intents[n].there && channel->their_intents[n].id == message.param2) {
					channel->their_intents[n].in_use = false;
					channel->their_intents[n].there = message.command == GLINK_DONE_REUSE;
				}
			}
			glink_advance(length);
			break;
		case GLINK_INTENT_REQUEST:
			glink_advance(length);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				bool granted = glink_offer(channel, message.param2);

				glink_say(GLINK_INTENT_REQUEST_ACK, channel->ours, granted, NULL, 0);
			}
			break;
		case GLINK_INTENT_REQUEST_ACK:
			/*
			 * (the DSP answers with its own number for the channel, as it names it in everything it sends -- Linux's
			 * qcom_glink_handle_intent_req_ack() looks it up among the remote's numbers --, and its numbers and ours
			 * are counted apart: its refusal on its channel 1 is not the answer to what our channel 1 waits for)
			 */
			glink_advance(length);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				channel->request_answered = true;
				channel->request_granted = message.param2 != 0;
			}
			break;
		case GLINK_DATA:
		case GLINK_DATA_MORE: {
			uint32_t intent = message.param2 - 1;

			channel = glink_theirs(message.param1);
			if (channel == NULL || intent >= channel->our_intent_count) {
				printf("slpi: glink: < data of %u bytes on channel %u for intent %u: NOT OURS, dropped\n", words[0],
				    message.param1, message.param2);
				glink_advance(length);
				break;
			}
			if (channel->our_intents[intent].dropping ||
			    words[0] > channel->our_intents[intent].size - channel->our_intents[intent].fill) {
				/*
				 * Too much for the intent: the whole packet is let go of, the pieces still to come with it, and the
				 * intent given back at its end -- not kept by the DSP as used for good, nor half filled for the next.
				 */
				if (!channel->our_intents[intent].dropping) {
					printf("slpi: glink: < data of %u bytes on channel %u for intent %u: TOO MUCH, the packet dropped\n",
					    words[0], message.param1, message.param2);
				}
				channel->our_intents[intent].dropping = words[1] != 0;
				channel->our_intents[intent].fill = 0;
				glink_advance(length);
				if (words[1] == 0) {
					glink_say(GLINK_DONE_REUSE, channel->ours, message.param2, NULL, 0);
				}
				break;
			}
			glink_peek(channel->our_intents[intent].data + channel->our_intents[intent].fill, 16, words[0]);
			channel->our_intents[intent].fill += words[0];
			glink_advance(length);
			if (words[1] == 0) {
				struct glink_packet *packet = kalloc_data(sizeof(*packet) + channel->our_intents[intent].fill, Z_WAITOK);

				if (packet != NULL) {
					packet->next = NULL;
					packet->length = channel->our_intents[intent].fill;
					memcpy(packet->data, channel->our_intents[intent].data, packet->length);
					if (channel->last != NULL) {
						channel->last->next = packet;
					} else {
						channel->first = packet;
					}
					channel->last = packet;
				}
				channel->our_intents[intent].fill = 0;
				glink_say(GLINK_DONE_REUSE, channel->ours, message.param2, NULL, 0);
			}
			break;
		}
		case GLINK_READ_NOTIFY:
			glink_advance(length);
			wr(ipcc.base + IPCC_SEND, IPCC_SLPI << 16 | IPCC_GLINK);
			break;
		case GLINK_CLOSE:
			glink_advance(length);
			glink_say(GLINK_CLOSE_ACK, message.param1, 0, NULL, 0);
			if ((channel = glink_theirs(message.param1)) != NULL) {
				printf("slpi: glink: THE DSP CLOSES \"%s\": closed from our side too, to be opened afresh if it opens it again\n",
				    channel->name);
				if (channel->asked) {
					glink_say(GLINK_CLOSE, channel->ours, 0, NULL, 0);
				}
				/* (as at the start: its intents and ours forgotten -- ours offered again, in the same memory, on a reopening) */
				channel->open = false;
				channel->theirs = 0;
				channel->asked = channel->acknowledged = false;
				bzero(channel->their_intents, sizeof(channel->their_intents));
				channel->our_intent_count = 0;
				for (unsigned n = 0; n < sizeof(channel->our_intents) / sizeof(channel->our_intents[0]); n++) {
					channel->our_intents[n].fill = 0;
					channel->our_intents[n].dropping = false;
				}
			}
			break;
		case GLINK_CLOSE_ACK:
		case GLINK_SIGNALS:
			glink_advance(length);
			break;
		default:
			printf("slpi: glink: A MESSAGE THIS DOES NOT KNOW (%u, %u, %#x): nothing more is read\n", message.command,
			    message.param1, message.param2);
			glink.broken = true;
			return;
		}
		for (unsigned c = 0; c < CHANNELS; c++) {
			channel = &glink.channel[c];
			if (channel->theirs != 0 && channel->acknowledged && !channel->open) {
				channel->open = true;
				channel->openings++;
				printf("slpi: glink: THE CHANNEL \"%s\" IS OPEN both ways (ours %u, the DSP's %u); telling the DSP our intents\n",
				    channel->name, channel->ours, channel->theirs);
				for (unsigned i = 0; i < 3; i++) {
					for (unsigned n = 0; n < channel->intents[i].count; n++) {
						glink_offer(channel, channel->intents[i].size);
					}
				}
			}
		}
	}
}

/*
 * One whole message to the DSP on a channel; waits up to five seconds for an intent of the DSP's that it fits, and
 * not at all once the DSP has said it has given up: a DSP that has died gives no intent back (board/wifi.c).
 */
static int
glink_send(struct glink_channel *channel, const void *data, uint32_t length)
{
	struct {
		struct glink_message message;
		uint32_t size, left;
	} header = { { GLINK_DATA, (uint16_t)channel->ours, 0 }, length, 0 };
	bool asked = false, fits;
	int found = -1;

	lck_mtx_lock(&glink_lock);
	if (glink.up && length + sizeof(header) + 8 > glink.ours_size - GLINK_RESERVE) {
		lck_mtx_unlock(&glink_lock);
		return EMSGSIZE;
	}
	for (unsigned waited = 0;; waited++) {
		glink_pump();
		if (!glink.up || !channel->open || glink.broken || glink.given_up) {
			lck_mtx_unlock(&glink_lock);
			return ENOTCONN;
		}
		found = -1;
		fits = false;
		for (unsigned n = 0; n < sizeof(channel->their_intents) / sizeof(channel->their_intents[0]); n++) {
			if (!channel->their_intents[n].there || channel->their_intents[n].size < length) {
				continue;
			}
			fits = true;
			if (!channel->their_intents[n].in_use &&
			    (found < 0 || channel->their_intents[n].size < channel->their_intents[found].size)) {
				found = (int)n;
			}
		}
		if (found >= 0 && glink_room() >= ((length + sizeof(header) + 7) & ~7u)) {
			break;
		}
		if (!fits && !asked) {
			channel->request_answered = false;
			glink_say(GLINK_INTENT_REQUEST, channel->ours, length, NULL, 0);
			asked = true;
		}
		if (waited >= 5000 || (!fits && asked && channel->request_answered && !channel->request_granted)) {
			lck_mtx_unlock(&glink_lock);
			return found < 0 ? ENOBUFS : EAGAIN;
		}
		lck_mtx_unlock(&glink_lock);
		sleep_ms(1);
		lck_mtx_lock(&glink_lock);
	}
	channel->their_intents[found].in_use = true;
	header.message.param2 = channel->their_intents[found].id;
	glink_put(&header, sizeof(header), data, length);
	lck_mtx_unlock(&glink_lock);
	return 0;
}

/* ---- QRTR: hello, the services the DSP tells of, and ports of our own (board/mpss.c's, with the DSP's numbers) ---- */

/*
 * Ports of our own on the sensor DSP's router, for the QMI clients of the rest of the kernel (sys/board/qrtr.h): the
 * sensors' hub, Qualcomm's SSC, is one of the services this DSP offers (400, board/ssc.c). It is the modem's code
 * (board/mpss.c: why each thing is done so is said there), with what differs: no servers of ours to tell of (a lookup
 * of the DSP's is said and left unanswered, as before), and the link's thread also carries FastRPC's channel
 * channel.
 */
#include "qrtr_frame.h"             /* the header in either version, its constants, and where the datagram is */
#define HAKIOS_QRTR_MAX         8192            /* the most a datagram holds, either way */
#define QRTR_FIRST_PORT         0x4000u         /* where Linux begins numbering ports that ask for no number */

struct hakios_qrtr_port {
	uint32_t number;                        /* 0: free */
	hakios_qrtr_receive_t receive;
	hakios_qrtr_server_t server;
	void *context;
	struct {
		uint32_t service, instance;     /* the instance as on the wire: version | instance << 8; 0: any */
		bool asked;
		bool fresh;                     /* not yet told of the services that were there before it */
	} lookups[4];
};

static LCK_MTX_DECLARE(qrtr_lock, &slpi_lock_group);    /* the tables below */
static LCK_MTX_DECLARE(qrtr_calling, &slpi_lock_group); /* held by the link's thread around a callback */
static struct hakios_qrtr_port qrtr_ports[8];
static struct {
	uint32_t service, instance, node, port;
	bool there;
} qrtr_servers[64];
static uint32_t qrtr_peer, qrtr_in, qrtr_out, qrtr_hellos, qrtr_lookups;
static uint32_t qrtr_hello_answered;    /* the opening of "IPCRTR" (its count) whose hello has been answered; 0: none */
static uint32_t qrtr_next_port = QRTR_FIRST_PORT;
static thread_t link_thread_is;

static int
qrtr_out_packet(uint32_t type, uint32_t from_port, uint32_t to_node, uint32_t to_port, const void *data, uint32_t length)
{
	uint32_t padded = (length + 3) & ~3u;
	struct qrtr_header *packet;
	int error;

	if (length == 0 || length > HAKIOS_QRTR_MAX) {
		return EMSGSIZE;
	}
	packet = kalloc_data(sizeof(*packet) + padded, Z_WAITOK | Z_ZERO);
	if (packet == NULL) {
		return ENOMEM;
	}
	packet->version = 1;
	packet->type = type;
	packet->from_node = QRTR_US;
	packet->from_port = from_port;
	packet->size = length;
	packet->to_node = to_node;
	packet->to_port = to_port;
	memcpy(packet + 1, data, length);
	error = glink_send(&glink.channel[CHANNEL_QRTR], packet, (uint32_t)sizeof(*packet) + padded);
	kfree_data(packet, sizeof(*packet) + padded);
	qrtr_out += error == 0;
	return error;
}

static bool
qrtr_matches(uint32_t service, uint32_t instance, unsigned server)
{
	return qrtr_servers[server].there && qrtr_servers[server].service == service &&
	       (instance == 0 || qrtr_servers[server].instance == instance);
}

/* Everybody who looked a service up is told that it has come, or gone. From the link's thread. */
static void
qrtr_tell(uint32_t service, uint32_t instance, uint32_t node, uint32_t port, bool arrived)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server = NULL;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number != 0 && qrtr_ports[p].lookups[l].asked && !qrtr_ports[p].lookups[l].fresh &&
			    qrtr_ports[p].lookups[l].service == service &&
			    (qrtr_ports[p].lookups[l].instance == 0 || qrtr_ports[p].lookups[l].instance == instance)) {
				server = qrtr_ports[p].server;
			}
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			if (server != NULL) {
				server(context, arrived, service, instance & 0xff, instance >> 8, node, port);
			}
		}
	}
}

static void
qrtr_control(const struct qrtr_header *header, const struct qrtr_control *control)
{
	struct qrtr_control hello = { .command = QRTR_HELLO };
	int found = -1, error;
	uint32_t opening;

	switch (control->command) {
	case QRTR_HELLO:
		/*
		 * (answered once each time the channel is opened: two that answer every hello never end. A DSP that closes
		 * "IPCRTR" and opens it again starts its router afresh on it, says hello again, and until ours comes back
		 * takes us for a node that is not there -- tells nothing, answers nothing -- as on the first opening)
		 */
		qrtr_hellos++;
		lck_mtx_lock(&glink_lock);
		opening = glink.channel[CHANNEL_QRTR].openings;
		lck_mtx_unlock(&glink_lock);
		if (opening == qrtr_hello_answered) {
			break;
		}
		qrtr_hello_answered = opening;
		error = qrtr_out_packet(QRTR_HELLO, QRTR_CONTROL, header->from_node, QRTR_CONTROL, &hello, sizeof(hello));
		printf("slpi: qrtr: HELLO FROM NODE %u; ours to it: %s\n", header->from_node, error == 0 ? "SENT" : "NOT SENT");
		break;
	case QRTR_NEW_SERVER:
		lck_mtx_lock(&qrtr_lock);
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			if (qrtr_servers[i].there && qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]) {
				found = (int)i;
				break;
			}
			if (!qrtr_servers[i].there && found < 0) {
				found = (int)i;
			}
		}
		if (found >= 0) {
			qrtr_servers[found].there = true;
			qrtr_servers[found].service = control->words[0];
			qrtr_servers[found].instance = control->words[1];
			qrtr_servers[found].node = control->words[2];
			qrtr_servers[found].port = control->words[3];
		}
		lck_mtx_unlock(&qrtr_lock);
		printf("slpi: qrtr: a service: %u (%#x), version %u, instance %u, at node %u port %u\n", control->words[0],
		    control->words[0], control->words[1] & 0xff, control->words[1] >> 8, control->words[2], control->words[3]);
		qrtr_tell(control->words[0], control->words[1], control->words[2], control->words[3], true);
		break;
	case QRTR_DEL_SERVER:
	case QRTR_BYE:
		if (control->command == QRTR_BYE) {
			printf("slpi: qrtr: BYE from node %u\n", header->from_node);
		}
		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			bool gone;

			lck_mtx_lock(&qrtr_lock);
			gone = qrtr_servers[i].there && (control->command == QRTR_BYE ? qrtr_servers[i].node == header->from_node :
			    qrtr_servers[i].node == control->words[2] && qrtr_servers[i].port == control->words[3]);
			qrtr_servers[i].there = qrtr_servers[i].there && !gone;
			lck_mtx_unlock(&qrtr_lock);
			if (gone) {
				printf("slpi: qrtr: service %u at node %u port %u has gone\n", qrtr_servers[i].service, qrtr_servers[i].node,
				    qrtr_servers[i].port);
				qrtr_tell(qrtr_servers[i].service, qrtr_servers[i].instance, qrtr_servers[i].node, qrtr_servers[i].port, false);
			}
		}
		break;
	case QRTR_NEW_LOOKUP:
		/* the DSP looks for a service of ours (a protection domain's locator, say): there are none */
		if (qrtr_lookups++ < 16) {
			tell("slpi: qrtr: the DSP looks for service %u (%#x), instance %u: nobody here offers it\n", control->words[0],
			    control->words[0], control->words[1]);
		}
		break;
	default:
		break;
	}
}

/* A message from the channel: one datagram. From the link's thread, with qrtr_calling held. */
static void
qrtr_input(const uint8_t *data, uint32_t length)
{
	struct qrtr_header header;
	hakios_qrtr_receive_t receive = NULL;
	void *context = NULL;
	uint32_t at;

	switch (qrtr_frame(data, length, &header, &at)) {
	case QRTR_FRAME_NO_DATAGRAM:
		printf("slpi: qrtr: %u bytes that are no datagram (they begin %#x)\n", length, length ? data[0] : 0);
		return;
	case QRTR_FRAME_SIZE_WRONG:
		printf("slpi: qrtr: a datagram of %u bytes in a message of %u: dropped\n", header.size, length);
		return;
	case QRTR_FRAME_OK:
		break;
	}
	qrtr_in++;
	if (qrtr_peer == 0) {
		qrtr_peer = header.from_node;
	}
	if (header.type == QRTR_RESUME_TX) {
		return;
	}
	if (header.confirm) {
		struct qrtr_control resume = { .command = QRTR_RESUME_TX, .words = { header.to_node, header.to_port } };

		qrtr_out_packet(QRTR_RESUME_TX, header.to_port, header.from_node, header.from_port, &resume, sizeof(resume));
	}
	if (header.to_port == QRTR_CONTROL || header.type == QRTR_HELLO || header.type == QRTR_BYE ||
	    header.type == QRTR_NEW_SERVER || header.type == QRTR_DEL_SERVER || header.type == QRTR_NEW_LOOKUP) {
		struct qrtr_control control = { 0 };

		memcpy(&control, data + at, header.size < sizeof(control) ? header.size : sizeof(control));
		qrtr_control(&header, &control);
		return;
	}
	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		if (qrtr_ports[p].number == header.to_port && header.type == QRTR_DATA) {
			receive = qrtr_ports[p].receive;
			context = qrtr_ports[p].context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	if (receive != NULL) {
		receive(context, header.from_node, header.from_port, data + at, header.size);
	} else if (qrtr_in <= 64) {
		printf("slpi: qrtr: a datagram of %u bytes from node %u port %u to our port %u: nobody here listens there\n", header.size,
		    header.from_node, header.from_port, header.to_port);
	}
}

/* Lookups made since the last look are told of the services that were there before them. From the link's thread. */
static void
qrtr_fresh(void)
{
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]); p++) {
		for (unsigned l = 0; l < 4; l++) {
			hakios_qrtr_server_t server;
			uint32_t service, instance;
			void *context;

			lck_mtx_lock(&qrtr_lock);
			if (qrtr_ports[p].number == 0 || !qrtr_ports[p].lookups[l].fresh) {
				lck_mtx_unlock(&qrtr_lock);
				continue;
			}
			qrtr_ports[p].lookups[l].fresh = false;
			server = qrtr_ports[p].server;
			service = qrtr_ports[p].lookups[l].service;
			instance = qrtr_ports[p].lookups[l].instance;
			context = qrtr_ports[p].context;
			lck_mtx_unlock(&qrtr_lock);
			for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]) && server != NULL; i++) {
				if (qrtr_matches(service, instance, i)) {
					server(context, true, qrtr_servers[i].service, qrtr_servers[i].instance & 0xff,
					    qrtr_servers[i].instance >> 8, qrtr_servers[i].node, qrtr_servers[i].port);
				}
			}
		}
	}
}

static struct hakios_qrtr_port *
qrtr_open(hakios_qrtr_receive_t receive, hakios_qrtr_server_t server, void *context)
{
	struct hakios_qrtr_port *port = NULL;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned p = 0; p < sizeof(qrtr_ports) / sizeof(qrtr_ports[0]) && port == NULL; p++) {
		if (qrtr_ports[p].number == 0) {
			port = &qrtr_ports[p];
			bzero(port, sizeof(*port));
			port->number = qrtr_next_port++;
			port->receive = receive;
			port->server = server;
			port->context = context;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return port;
}

static int
qrtr_send(struct hakios_qrtr_port *port, uint32_t node, uint32_t to, const void *data, size_t length)
{
	if (port == NULL || port->number == 0 || length > HAKIOS_QRTR_MAX) {
		return EINVAL;
	}
	return qrtr_out_packet(QRTR_DATA, port->number, node, to, data, (uint32_t)length);
}

static int
qrtr_lookup(struct hakios_qrtr_port *port, uint32_t service, uint32_t version, uint32_t instance)
{
	int error = ENOSPC;

	lck_mtx_lock(&qrtr_lock);
	for (unsigned l = 0; l < 4 && error != 0 && port != NULL && port->number != 0; l++) {
		if (!port->lookups[l].asked) {
			port->lookups[l].service = service;
			port->lookups[l].instance = instance != 0 ? (version & 0xff) | instance << 8 : 0;
			port->lookups[l].asked = true;
			port->lookups[l].fresh = true;
			error = 0;
		}
	}
	lck_mtx_unlock(&qrtr_lock);
	return error;
}

static void
qrtr_close(struct hakios_qrtr_port *port)
{
	struct qrtr_control gone = { .command = QRTR_DEL_CLIENT, .words = { QRTR_US, port ? port->number : 0 } };
	bool outside = current_thread() != link_thread_is;

	if (port == NULL || port->number == 0) {
		return;
	}
	if (outside) {
		lck_mtx_lock(&qrtr_calling);            /* (a callback of the port's that is running ends first) */
	}
	lck_mtx_lock(&qrtr_lock);
	port->number = 0;
	lck_mtx_unlock(&qrtr_lock);
	if (outside) {
		lck_mtx_unlock(&qrtr_calling);
	}
	if (qrtr_peer != 0 && glink.channel[CHANNEL_QRTR].open) {
		qrtr_out_packet(QRTR_DEL_CLIENT, gone.words[1], qrtr_peer, QRTR_CONTROL, &gone, sizeof(gone));
	}
}

static const struct hakios_qrtr_ops qrtr_ops = { .open = qrtr_open, .send = qrtr_send, .lookup = qrtr_lookup, .close = qrtr_close };

/* The sensor DSP's QRTR for the rest of the kernel: NULL until the link is up (sys/board/qrtr.h). */
const struct hakios_qrtr_ops *
hakios_slpi_qrtr(void)
{
	return glink.channel[CHANNEL_QRTR].open ? &qrtr_ops : NULL;
}

/* FastRPC's channel, for board/fastrpc.c: whether it is open both ways, and one message on it (may sleep). */
bool
hakios_slpi_fastrpc_open(void)
{
	return glink.up && glink.channel[CHANNEL_FASTRPC].open;
}

int
hakios_slpi_fastrpc_send(const void *message, uint32_t length)
{
	if (!hakios_slpi_fastrpc_open()) {
		return ENXIO;
	}
	return glink_send(&glink.channel[CHANNEL_FASTRPC], message, length);
}

/* ---- the link's thread ----------------------------------------------------------------------------- */

static volatile bool link_wanted, link_runs;

static void
link_thread(__unused void *parameter, __unused wait_result_t result)
{
	struct smp2p words, last;
	struct glink_packet *packet;
	bool gave_up = false;

	link_thread_is = current_thread();
	bzero(&last, sizeof(last));
	dsp_words(&last);
	while (link_wanted) {
		sleep_us(1000);
		doorbells();
		if (dsp_words(&words) && memcmp(&words, &last, sizeof(words)) != 0) {
			last = words;
			dsp_listen(&words);
			if ((dsp_state(&words) & DSP_FATAL) && !gave_up) {
				gave_up = true;
				/*
				 * (whoever sends to it would wait five seconds for an intent it never gives, and a FastRPC call
				 * for an answer that never comes -- the sound's and the microphones' way down, a command after another,
				 * and the battery's every round: they fail at once from here, as on Linux once the DSP has crashed)
				 */
				lck_mtx_lock(&glink_lock);
				glink.given_up = true;
				lck_mtx_unlock(&glink_lock);
				printf("slpi: link: THE SENSOR DSP SAYS IT HAS GIVEN UP (\"slave-kernel\" = %#x)\n", dsp_state(&words));
				show_crash_reason();
			}
		}
		for (;;) {
			unsigned from = CHANNELS;

			lck_mtx_lock(&glink_lock);
			glink_pump();
			packet = NULL;
			for (unsigned c = 0; c < CHANNELS && packet == NULL; c++) {
				struct glink_channel *channel = &glink.channel[c];

				if ((packet = channel->first) != NULL) {
					channel->first = packet->next;
					channel->last = channel->first == NULL ? NULL : channel->last;
					from = c;
				}
			}
			lck_mtx_unlock(&glink_lock);
			if (packet == NULL) {
				break;
			}
			if (from == CHANNEL_QRTR) {
				lck_mtx_lock(&qrtr_calling);
				qrtr_input(packet->data, packet->length);
				lck_mtx_unlock(&qrtr_calling);
			} else if (from == CHANNEL_FASTRPC) {
				hakios_fastrpc_input(packet->data, packet->length);
			}
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		lck_mtx_lock(&qrtr_calling);
		qrtr_fresh();
		lck_mtx_unlock(&qrtr_calling);
	}
	link_runs = false;
	thread_terminate(current_thread());
}

static void
link_stop(void)
{
	struct glink_packet *packet;

	if (link_runs) {
		link_wanted = false;
		for (unsigned ms = 0; ms < 2000 && link_runs; ms++) {
			sleep_ms(1);
		}
		printf("slpi: link: %s; GLINK said %u and heard %u messages, QRTR sent %u and received %u datagrams; its doorbells "
		    "heard: GLINK %u, SMP2P %u\n", link_runs ? "THE THREAD DOES NOT END" : "down", glink.said, glink.heard, qrtr_out,
		    qrtr_in, doorbell.glink, doorbell.smp2p);
	}
	lck_mtx_lock(&glink_lock);
	glink.up = false;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->open = false;
		while ((packet = channel->first) != NULL) {
			channel->first = packet->next;
			kfree_data(packet, sizeof(*packet) + packet->length);
		}
		channel->last = NULL;
	}
	lck_mtx_unlock(&glink_lock);
	lck_mtx_lock(&qrtr_lock);
	bzero(qrtr_servers, sizeof(qrtr_servers));
	lck_mtx_unlock(&qrtr_lock);
	qrtr_peer = 0;
}

/* ---- step 8: GLINK's queues, looked at -------------------------------------------------------------- */

static bool
step_queues(void)
{
	struct glink_message message;
	uint32_t head, tail;

	announce("find GLINK's descriptor and the two queues, and read what the sensor DSP has put into its own");
	if (!glink_find()) {
		printf("slpi: %u: GLINK's items are not all there, or not of a shape this knows (descriptor %#x, ours %#x of %u bytes, "
		    "the DSP's %#x of %u)\n", step, glink.descriptor, glink.ours, glink.ours_size, glink.theirs, glink.theirs_size);
		return false;
	}
	head = smem_word(glink.descriptor + GLINK_THEIR_HEAD);
	tail = smem_word(glink.descriptor + GLINK_THEIR_TAIL);
	printf("slpi: %u: our queue: %u bytes at %#lx, written to %#x, read by the DSP to %#x; the DSP's: %u bytes at %#lx, written "
	    "to %#x, read by us to %#x\n", step, glink.ours_size, SMEM_PHYS + glink.ours, smem_word(glink.descriptor + GLINK_OUR_HEAD),
	    smem_word(glink.descriptor + GLINK_OUR_TAIL), glink.theirs_size, SMEM_PHYS + glink.theirs, head, tail);
	for (uint32_t at = 0, shown = 0; at + sizeof(message) <= head && head < glink.theirs_size && tail == 0 && shown < 8; shown++) {
		char name[33] = "";
		uint32_t length = sizeof(message);

		glink_peek(&message, at, sizeof(message));
		if (message.command == GLINK_OPEN) {
			glink_peek(name, at + 8, message.param2 < 32 ? message.param2 : 32);
			length += message.param2;
		}
		printf("slpi: %u:   in the DSP's queue at %#x: %s %u %#x %s\n", step, at, glink_name(message.command), message.param1,
		    message.param2, printable(name, sizeof(name), name, sizeof(name)));
		if (message.command != GLINK_VERSION && message.command != GLINK_OPEN) {
			break;
		}
		at += (length + 7) & ~7u;
	}
	return true;
}

/* ---- step 9: GLINK, spoken -------------------------------------------------------------------------- */

static bool
step_link(void)
{
	thread_t thread;
	uint64_t began;

	if (!dsp_started || glink.descriptor == 0) {
		return false;
	}
	if (link_runs) {
		/* (link_stop() went on after two seconds without it: a second thread would read the same queue as the first) */
		printf("slpi: %u: the link's thread from before has not ended: GLINK is not taken up again\n", step);
		return false;
	}
	announce("take up GLINK with the sensor DSP: our version, then whatever its messages call for; a thread of ours listens "
	    "from here on, every millisecond");
	snprintf(last_write, sizeof(last_write), "step %u took up GLINK", step);
	lck_mtx_lock(&glink_lock);
	glink.features = GLINK_INTENT_REUSE;
	glink.agreed = glink.broken = glink.given_up = false;
	glink.said = glink.heard = 0;
	for (unsigned c = 0; c < CHANNELS; c++) {
		struct glink_channel *channel = &glink.channel[c];

		channel->asked = channel->acknowledged = channel->open = false;
		channel->theirs = channel->our_intent_count = channel->openings = 0;
		bzero(channel->their_intents, sizeof(channel->their_intents));
	}
	bzero(glink.others, sizeof(glink.others));
	glink.trace = 60;
	glink.up = true;
	qrtr_hellos = qrtr_in = qrtr_out = qrtr_lookups = qrtr_hello_answered = 0;
	doorbell.since = began = now_us();
	glink_say(GLINK_VERSION, GLINK_VERSION_1, glink.features, NULL, 0);
	lck_mtx_unlock(&glink_lock);
	link_wanted = link_runs = true;
	if (kernel_thread_start(link_thread, NULL, &thread) != KERN_SUCCESS) {
		link_wanted = link_runs = false;
		printf("slpi: %u: no thread\n", step);
		return false;
	}
	thread_deallocate(thread);
	for (unsigned ms = 0; ms < 5000 && !glink.channel[CHANNEL_QRTR].open && !glink.broken; ms++) {
		sleep_ms(1);
	}
	sleep_ms(50);
	printf("slpi: %u: %llu ms after our version: versions %s (features %#x); the channel \"IPCRTR\" is %s, \"fastrpcglink-apps-dsp\" %s; "
	    "the DSP also opened \"%s\" \"%s\" \"%s\" \"%s\"\n", step, (now_us() - began) / 1000, glink.agreed ? "agreed" :
	    "NOT AGREED", glink.features, glink.channel[CHANNEL_QRTR].open ? "OPEN" : "NOT OPEN",
	    glink.channel[CHANNEL_FASTRPC].open ? "OPEN" : "NOT OPEN", glink.others[0], glink.others[1], glink.others[2], glink.others[3]);
	return glink.channel[CHANNEL_QRTR].open;
}

/* ---- step 10: QRTR ---------------------------------------------------------------------------------- */

static bool
step_qrtr(void)
{
	unsigned services = 0;

	if (!glink.channel[CHANNEL_QRTR].open) {
		return false;
	}
	/* boot-arg slpi_listen=N: for how many seconds (default 3) the services the DSP tells of are written down */
	PE_parse_boot_argn("slpi_listen", &listen_seconds, sizeof(listen_seconds));
	announce("listen to QRTR on the channel: the DSP's hello (answered from the link's thread), and the services it tells of");
	for (unsigned ms = 0; ms < listen_seconds * 1000; ms++) {
		sleep_ms(1);
	}
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	printf("slpi: %u: after %u s: %s; the DSP is node %u and has told of %u services; it looked for %u of ours; QRTR received %u "
	    "and sent %u datagrams\n", step, listen_seconds, qrtr_hellos ? "HELLO BOTH WAYS" : "NO HELLO FROM THE DSP", qrtr_peer,
	    services, qrtr_lookups, qrtr_in, qrtr_out);
	return qrtr_hellos != 0;
}

/* ---- the steps, and their end ----------------------------------------------------------------------- */

static bool (*const steps[STEPS])(void) = {
	step_survey, step_firmware, step_mailbox, step_header, step_image, step_our_item, step_start, step_queues, step_link,
	step_qrtr,
};

static bool keep;                       /* the DSP and the link stay up while the system runs (slpi_keep, slpi=1) */

static void
steps_over(uint32_t done)
{
	lck_mtx_lock(&dsp_lock);
	if (dsp_started && done == last_step && keep) {
		printf("slpi: THE SENSOR DSP STAYS ON while the system runs%s\n", link_runs ? ", and the link with it" : "");
	} else if (dsp_started) {
		dsp_shutdown("the steps are over");
	}
	lck_mtx_unlock(&dsp_lock);
}

/* When the run ends in order: a DSP that runs is shut down, for the next kernel to start again. */
void
hakios_slpi_stop(void)
{
	hakios_ssc_dsp_down();                 /* (the sensors' streams stopped and their port given back first) */
	hakios_fastrpc_dsp_down();             /* (and the sensors' domain no longer served) */
	lck_mtx_lock(&dsp_lock);
	if (dsp_started) {
		unsigned services = 0;
		uint32_t node = qrtr_peer;
		bool down;

		for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
			services += qrtr_servers[i].there;
		}
		down = dsp_shutdown("the run is about to end");
		/* (said again at the end: a long run's log keeps its beginning and its end, and the middle may be gone) */
		tell("slpi: the sensor DSP is off: it had been up%s (node %u, %u services), it %s, and TrustZone %s\n",
		    node ? " and linked" : ", NOT LINKED", node, services, stopped_by_its_word ?
		    "stopped when asked" : "DID NOT SAY IT HAD STOPPED", down ? "has shut it down" : "DID NOT SHUT IT DOWN");
	}
	lck_mtx_unlock(&dsp_lock);
}

/* The same on a panic's way back to the loader: one processor, interrupts off, no lock, no sleep. */
void
hakios_slpi_quiesce(void)
{
	if (!dsp_started) {
		return;
	}
	leaving = true;
	new_from = ~0u;
	dsp_shutdown("the kernel is on its way back to the loader");
}

static void
run_steps(void)
{
	uint32_t done = 0;

	for (step = 1; step <= last_step; step++) {
		if (!steps[step - 1]()) {
			printf("slpi: step %u: FAILED; the steps after it are not attempted\n", step);
			break;
		}
		printf("slpi: step %u: done\n", step);
		done = step;
	}
	step = done;
	new_from = STEPS + 1;
	steps_over(done);
	printf("slpi: over after step %u; %s\n", done, last_write);
}

static void
whole_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t began = now_us();
	unsigned services = 0;

	/* (the firmware may be on the root file system, which is not mounted yet when this begins: a minute at most) */
	for (unsigned waited = 0; waited < 300 && rootvnode == NULLVP; waited++) {
		sleep_ms(200);
	}
	run_steps();
	for (unsigned i = 0; i < sizeof(qrtr_servers) / sizeof(qrtr_servers[0]); i++) {
		services += qrtr_servers[i].there;
	}
	if (step == STEPS && dsp_started) {
		tell("slpi: THE SENSOR DSP IS UP AND LINKED, %llu ms after the kernel began on it (the root's waited for included): "
		    "node %u, %u services; it stays on\n", (now_us() - began) / 1000, qrtr_peer, services);
		hakios_fastrpc_dsp_up();        /* (boot-arg sensors=1: its sensors' domain served its files: board/fastrpc.c) */
		hakios_ssc_dsp_up(&qrtr_ops);   /* (boot-arg sensors=1: the motion sensors, from its sensor hub: board/ssc.c) */
	} else {
		tell("slpi: THE SENSOR DSP DID NOT COME UP: step %u failed (%s); see the kernel's own log for the steps\n", step + 1,
		    last_write);
	}
	thread_terminate(current_thread());
}

/* Called while the system starts (bsd/dev/board/drivers.c), after the Wi-Fi's start has been set going. */
void
hakios_slpi_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t on = 0;
	thread_t thread;

	PE_parse_boot_argn("slpi_step", &last_step, sizeof(last_step));
	if (last_step == 0 && (!PE_parse_boot_argn("slpi", &on, sizeof(on)) || on != 1)) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_SLPI) || board->slpi.firmware == NULL || board->slpi.memory == 0 ||
	    board->slpi.memory_size == 0) {
		printf("slpi: slpi=1 and slpi_step=N are for a phone's sensor DSP: this board's board.dts lists no \"slpi\" with "
		    "a slpi { } section\n");
		return;
	}
	if (board->rpmh.cmd_db == 0 || board->rpmh.rsc == 0 || board->ipc.aoss == 0 || board->ipc.ipcc == 0 ||
	    board->ipc.smem == 0 || board->ipc.smem_lock == 0) {
		printf("slpi: disabled: the SoC file does not say where RPMh and the way to the other processors are (rpmh { }, "
		    "ipc { }): the DSP's supplies are asked for there, and the DSP is talked to through it\n");
		return;
	}
	rsc.phys = board->rpmh.rsc;
	aoss.phys = board->ipc.aoss;
	ipcc.phys = board->ipc.ipcc;
	smem_lock.phys = board->ipc.smem_lock;
	slpi_firmware = board->slpi.firmware;
	slpi_memory = board->slpi.memory;
	slpi_memory_size = board->slpi.memory_size;
	if (last_step == 0) {
		/* all of it, on a thread of its own, and left up */
		last_step = STEPS;
		keep = true;
		quiet = true;
		pause_ms = 0;
		listen_seconds = 1;
		new_from = STEPS + 1;
		if (kernel_thread_start(whole_thread, NULL, &thread) != KERN_SUCCESS) {
			printf("slpi: no thread: the sensor DSP is not brought up\n");
			return;
		}
		thread_deallocate(thread);
		tell("slpi: the sensor DSP is being brought up beside the system's start (slpi=1)\n");
		return;
	}
	if (last_step > STEPS) {
		last_step = STEPS;
	}
	keep = option("slpi_keep");
	new_from = last_step;
	PE_parse_boot_argn("slpi_new", &new_from, sizeof(new_from));
	PE_parse_boot_argn("slpi_pause", &pause_ms, sizeof(pause_ms));
	printf("slpi: steps up to %u; those from %u on are new and wait %u ms after each announcement\n", last_step, new_from,
	    pause_ms);
	run_steps();
	if (option("slpi_return")) {
		printf("slpi: back to the loader (slpi_return)\n");
		loader_return();
	}
	printf("slpi: the system goes on starting\n");
}
