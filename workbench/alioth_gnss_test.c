/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * What a reader makes of the external SDX55M driver's GNSS on alioth
 * (components/location/alioth_gnss.h, which mirrors drivers/board/alioth_mdm.c's struct alioth_gnss):
 * the modem's position report turned into what gpsd's device expects of kern.hakios.gnss -- a
 * position with its uncertainty, and what it has besides -- the optional fields left as gpsd's
 * device expects them when the report has none, and a session that timed out not taken as a fix.
 * The structure's layout is checked by the header's own assertions, compiled here too.
 */
#include <stdio.h>
#include <string.h>

#include "../components/location/alioth_gnss.h"

static int failures;
#define CHECK(condition, ...) do { \
	if (!(condition)) { \
		failures++; \
		fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #condition); \
		fprintf(stderr, __VA_ARGS__); \
		fprintf(stderr, "\n"); \
	} \
} while (0)

static struct alioth_gnss modem;

static void
fresh(void)
{
	memset(&modem, 0, sizeof(modem));
	modem.version = 1;
	modem.size = sizeof(modem);
}

static void
set_double(uint64_t *field, double value)
{
	memcpy(field, &value, sizeof(value));
}

static void
set_float(uint32_t *field, float value)
{
	memcpy(field, &value, sizeof(value));
}

static double
get_double(uint64_t bits)
{
	double value;

	memcpy(&value, &bits, sizeof(value));
	return value;
}

static float
get_float(uint32_t bits)
{
	float value;

	memcpy(&value, &bits, sizeof(value));
	return value;
}

/* a report with a position and its uncertainty, the used list as asked */
static void
report(unsigned used, uint32_t status)
{
	fresh();
	set_double(&modem.latitude_bits, 34.5);
	set_double(&modem.longitude_bits, -118.25);
	set_float(&modem.accuracy_bits, 5.5f);
	modem.valid = ALIOTH_GNSS_V_POSITION | ALIOTH_GNSS_V_ACCURACY | ALIOTH_GNSS_V_USED_LIST;
	modem.session_status = status;
	modem.sat_count = used;
	for (unsigned i = 0; i < used && i < ALIOTH_GNSS_SATS; i++) {
		modem.sat[i].used = 1;
	}
}

int
main(void)
{
	struct hakios_gnss_position p;

	/* nothing reported yet: read, but no fix */
	fresh();
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 0, "no report");
	CHECK(!p.valid && p.satellites_used == 0 && p.speed == -1 && p.course == -1 && p.utc_ms == 0, "no report's fields");

	/* another driver's structure, or a kernel without it: not this ABI */
	fresh();
	modem.version = 2;
	CHECK(hakios_alioth_gnss_position(&modem, &p) == -1, "version 2");
	fresh();
	modem.size--;
	CHECK(hakios_alioth_gnss_position(&modem, &p) == -1, "short");
	CHECK(hakios_alioth_gnss_position(NULL, &p) == -1, "null");

	/* a position with no uncertainty is no fix (the device refuses a zero accuracy too) */
	fresh();
	set_double(&modem.latitude_bits, 34.5);
	set_double(&modem.longitude_bits, -118.25);
	modem.valid = ALIOTH_GNSS_V_POSITION;
	modem.session_status = 0;
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 0, "no accuracy");
	CHECK(!p.valid && p.horizontal_accuracy == 0, "no fix without it");

	/* a fix: four satellites used, the optional fields as the report had them */
	report(4, 0);
	set_float(&modem.altitude_ellipsoid_bits, 120.5f);
	set_float(&modem.vertical_bits, 8.0f);
	set_float(&modem.speed_bits, 1.25f);
	set_float(&modem.heading_bits, 275.0f);
	modem.utc_ms = 1700000000123ull;
	modem.valid |= ALIOTH_GNSS_V_ALTITUDE_ELL | ALIOTH_GNSS_V_VERTICAL | ALIOTH_GNSS_V_SPEED |
	    ALIOTH_GNSS_V_HEADING | ALIOTH_GNSS_V_UTC;
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 1, "a fix");
	CHECK(p.valid && p.satellites_used == 4, "valid, four used");
	CHECK(p.latitude == 34.5 && p.longitude == -118.25, "position");
	CHECK(p.horizontal_accuracy == 5.5, "hacc");
	CHECK(p.altitude == 120.5 && p.vertical_accuracy == 8.0, "altitude");
	CHECK(p.speed == 1.25 && p.course == 275.0, "speed and course");
	CHECK(p.utc_ms == 1700000000123ll && p.session_status == 0, "time and status");

	/* without them: the defaults gpsd's device gives */
	report(4, 0);
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 1, "a fix without the optional fields");
	CHECK(p.speed == -1 && p.course == -1 && p.utc_ms == 0 && p.altitude == 0 && p.vertical_accuracy == 0, "defaults");

	/* an intermediate report is no fix (an estimate, its uncertainty huge); a timed-out session's is not either */
	report(4, 1);
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 0 && !p.valid && p.session_status == 1, "in progress");
	report(4, 3);
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 0, "timeout");
	report(4, 7);
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 0, "engine locked");

	/* a count past the array is held to it */
	report(ALIOTH_GNSS_SATS, 0);
	modem.sat_count = 1000;
	CHECK(hakios_alioth_gnss_position(&modem, &p) == 1 && p.satellites_used == ALIOTH_GNSS_SATS,
	    "count clamped: %u", p.satellites_used);

	/* the hint structures are the driver's (its sysctls take these bytes) */
	{
		struct alioth_gnss_seed seed = {0};
		struct alioth_gnss_time time = {0};

		set_double(&seed.latitude_bits, 1.5);
		set_double(&seed.longitude_bits, -2.5);
		set_float(&seed.accuracy_bits, 35.0f);
		seed.source = 3;
		seed.utc_ms = 42;
		CHECK(get_double(seed.latitude_bits) == 1.5 && get_double(seed.longitude_bits) == -2.5 &&
		    get_float(seed.accuracy_bits) == 35.0f && seed.source == 3 && seed.utc_ms == 42, "seed");
		time.utc_ms = 1700000000000ull;
		time.uncertainty_ms = 250;
		CHECK(time.utc_ms == 1700000000000ull && time.uncertainty_ms == 250, "time");
	}

	if (failures != 0) {
		fprintf(stderr, "alioth_gnss_test: %d failures\n", failures);
		return 1;
	}
	printf("alioth_gnss_test: ok\n");
	return 0;
}
