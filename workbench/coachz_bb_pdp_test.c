/*
 * The portable parts of the PDP observer (drivers/board/coachz_bb_pdp.h): the IPv6 runtime-settings
 * candidate and the per-mux family mask, with the TLV 0x25 parse and the teardown that clears it.
 *
 *   coachz_bb_pdp_test SCENARIO
 */
#include "fakekernel.h"
#include "board/coachz_bb_pdp.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static uint32_t tlv(uint8_t *s, uint32_t at, uint8_t type, const void *v, uint16_t n)
{
	s[at] = type; put16(s + at + 1, n); memcpy(s + at + 3, v, n);
	put16(s + 5, (uint16_t)(cbd_rd16(s + 5) + 3u + n));
	return at + 3u + n;
}

static uint32_t message(uint8_t *s, uint8_t type, uint16_t txn, uint16_t id)
{
	s[0] = type; put16(s + 1, txn); put16(s + 3, id); put16(s + 5, 0);
	return 7;
}

/* every reply of the modem carries TLV 0x02 (result, error); cbd_error reads 0xffff without it */
static uint32_t result(uint8_t *s, uint32_t at)
{
	static const uint8_t ok[4];
	return tlv(s, at, 0x02, ok, sizeof ok);
}

static const uint8_t global[17] = { 0x2a, 0x01, 0x0e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x02, 64 };
static const uint8_t linklocal[17] = { 0xfe, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 64 };

static void
runtime_settings(void)
{
	uint8_t s[64], out[17];
	struct cbp_client c = { 0 };

	c.mux = 1; c.family = 6; c.active = 1;
	uint32_t at = message(s, 2, 6, CBP_SETTINGS);
	at = tlv(s, at, 0x25, global, 17);
	at = result(s, at);
	CHECK(cbp_observe(&c, s, at) == 1, "a 0x2d reply is taken");
	CHECK(memcmp(c.v6cfg, global, 17) == 0, "TLV 0x25 kept as address and prefix");
	CHECK(c.settings == 2, "settings flags the IPv6 address (%u)", c.settings);

	CHECK(cbp_v6_candidate(&c, 1, 1, out) == 1 && memcmp(out, global, 17) == 0, "the mux's candidate is the address");
	CHECK(cbp_v6_candidate(&c, 1, 2, out) == 0, "another mux has none");

	c.active = 0;
	CHECK(cbp_v6_candidate(&c, 1, 1, out) == 0, "an inactive context is no candidate");
	c.active = 1; c.family = 4;
	CHECK(cbp_v6_candidate(&c, 1, 1, out) == 0, "an IPv4 context is no candidate");
	c.family = 6;

	/* a stop clears the activation's runtime settings */
	struct cbp_client d = { 0 };
	d.mux = 1; d.family = 6; d.active = 1;
	memcpy(d.v6cfg, global, 17);
	at = message(s, 0, 9, CBP_STOP);
	CHECK(cbp_observe(&d, s, at) == 1, "a stop request is tracked");
	at = message(s, 2, 9, CBP_STOP);
	at = result(s, at);
	CHECK(cbp_observe(&d, s, at) == 1, "its answer is tracked");
	CHECK(d.active == 0 && d.v6cfg[0] == 0, "the answer clears active and the address");

	/* link-local is never a candidate */
	struct cbp_client e = { 0 };
	e.mux = 1; e.family = 6; e.active = 1; memcpy(e.v6cfg, linklocal, 17);
	CHECK(cbp_v6_candidate(&e, 1, 1, out) == 0, "a link-local address is no candidate");
}

static void
families(void)
{
	struct cbp_client c[3] = { { 0 } };
	c[0].mux = 1; c[0].family = 4; c[0].active = 1;
	c[1].mux = 1; c[1].family = 6; c[1].active = 1;
	c[2].mux = 2; c[2].family = 6; c[2].active = 0;
	CHECK(cbp_active_families(c, 3, 1) == 3, "IPv4 and IPv6 on mux 1");
	CHECK(cbp_active_families(c, 3, 2) == 0, "nothing active on mux 2");
	c[1].active = 0;
	CHECK(cbp_active_families(c, 3, 1) == 1, "a disconnect keeps the other family");
}

static void
prefix_mask(void)
{
	uint8_t m[16];
	cbp_prefix_mask(m, 0);
	for (unsigned i = 0; i < 16; i++) CHECK(m[i] == 0, "prefix 0 byte %u is %#x", i, m[i]);
	cbp_prefix_mask(m, 64);
	for (unsigned i = 0; i < 8; i++) CHECK(m[i] == 0xff, "prefix 64 byte %u is %#x", i, m[i]);
	for (unsigned i = 8; i < 16; i++) CHECK(m[i] == 0, "prefix 64 byte %u is %#x", i, m[i]);
	cbp_prefix_mask(m, 128);
	for (unsigned i = 0; i < 16; i++) CHECK(m[i] == 0xff, "prefix 128 byte %u is %#x", i, m[i]);
	cbp_prefix_mask(m, 17);
	CHECK(m[0] == 0xff && m[1] == 0xff && m[2] == 0x80, "prefix 17 is %#x %#x %#x", m[0], m[1], m[2]);
	for (unsigned i = 3; i < 16; i++) CHECK(m[i] == 0, "prefix 17 byte %u is %#x", i, m[i]);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "runtime_settings", runtime_settings }, { "families", families }, { "prefix_mask", prefix_mask },
	};
	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) printf("%s\n", scenarios[i].name);
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-16s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
