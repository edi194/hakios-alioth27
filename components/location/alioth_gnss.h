/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * The modem's GNSS as the external SDX55M driver on alioth gives it, read by gpsd's device.
 *
 * drivers/board/alioth_mdm.c (boot-arg mdm_loc=1, in the AppleBaseband bridge's loop) keeps the QMI LOC
 * session's last position report in sysctl kern.hakios.alioth_gnss (struct alioth_gnss, version 1): the
 * fields as the modem sent them -- doubles and floats as their IEEE bits, the kernel has no floating
 * point -- and the satellites in view, up to 64. The generic SM7325 modem driver instead gives
 * kern.hakios.gnss (struct hakios_gnss_fix, version 2, include/board/loc.h), takes the receiver's help
 * through kern.hakios.gnss_inject and XTRA through kern.hakios.gnss_xtra; on alioth the kernel's are
 * kern.hakios.gnss_seed and gnss_time for the position and time hints, and
 * kern.hakios.alioth_gnss_xtra for XTRA. This file is the alioth side of the first two, so that
 * gpsd's device library (gnss_device.cpp) reads either driver.
 *
 * A position is taken only from a report whose status is 0 (success), with a position and its
 * uncertainty: status 1 (in progress) is the engine's estimate closing in -- 9,999,000 m of
 * uncertainty on the first ones -- not a fix, and the same test is made by umi_gnss_qmi.h on this
 * modem and was made by the iOS 16 port's gnss_feed. What the newer interface has and this one has not is the
 * position's technology mask: kern.hakios.gnss marks a Wi-Fi or cell position, which loc.c refuses,
 * while here an early report that only gives back the position injected into the engine cannot be
 * told from a GNSS one. The satellites used are counted for the log; the device checks the
 * numbers' ranges as it does for kern.hakios.gnss.
 *
 * C only (no Darwin, no kernel): workbench/alioth_gnss_test.c builds and checks it on the host.
 */
#ifndef HAKIOS_ALIOTH_GNSS_H
#define HAKIOS_ALIOTH_GNSS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__cplusplus)
#define HAKIOS_GNSS_ASSERT(condition, message) static_assert(condition, message)
#else
#define HAKIOS_GNSS_ASSERT(condition, message) _Static_assert(condition, message)
#endif

#define ALIOTH_GNSS_SATS        64

/*
 * drivers/board/alioth_mdm.c's struct alioth_gnss_sat and struct alioth_gnss, field for field
 * (keep them together: the offsets are checked below against the ones the kernel's layout has --
 * sat size 20, elevation at 8; updated_ms 8, state 16, valid 44, latitude 48, utc_ms 88,
 * sat_count 96, sat 100, size 1384 on a 64-bit target).
 */
struct alioth_gnss_sat {
	uint32_t system;                /* QMI LOC: 1 GPS, 2 Galileo, 3 SBAS, 4 BeiDou (COMPASS), 5 GLONASS, 6 BDS, 7 QZSS */
	uint16_t prn;
	uint8_t status;                 /* 1 idle, 2 searched for, 3 tracked */
	uint8_t used;                   /* in the last fix (the position report's used list) */
	uint32_t elevation_bits, azimuth_bits, snr_bits;        /* degrees, degrees, dB-Hz: IEEE singles */
};
struct alioth_gnss {
	uint32_t version, size;         /* 1, sizeof(struct alioth_gnss) */
	uint64_t updated_ms;            /* since the modem's reset, of the last report of either kind; 0 none yet */
	uint32_t state;                 /* 0 not asked (no mdm_loc=1), 1 LOC not seen yet, 2 starting, 3 running */
	uint32_t engine_state;          /* LOC's last ENGINE_STATE: 1 on, 2 off, 0 not said */
	uint32_t session_status;        /* the last position report's: 0 success, 1 in progress, 3 timeout, 7 locked */
	uint32_t opmode;                /* DMS operating mode: 0 online, 1 low power, 3 offline; ~0 not asked */
	uint32_t reports, fixes, sv_reports;
	uint32_t valid;                 /* which fields below the last position report had: ALIOTH_GNSS_V_... */
	uint64_t latitude_bits, longitude_bits;                 /* degrees: IEEE doubles */
	uint32_t accuracy_bits, altitude_ellipsoid_bits, altitude_msl_bits, speed_bits, heading_bits, vertical_bits;
	uint64_t utc_ms;
	uint32_t sat_count;
	struct alioth_gnss_sat sat[ALIOTH_GNSS_SATS];
};
#define ALIOTH_GNSS_V_POSITION         (1u << 0)
#define ALIOTH_GNSS_V_ACCURACY         (1u << 1)
#define ALIOTH_GNSS_V_ALTITUDE_ELL     (1u << 2)
#define ALIOTH_GNSS_V_ALTITUDE_MSL     (1u << 3)
#define ALIOTH_GNSS_V_SPEED            (1u << 4)
#define ALIOTH_GNSS_V_HEADING          (1u << 5)
#define ALIOTH_GNSS_V_VERTICAL         (1u << 6)
#define ALIOTH_GNSS_V_UTC              (1u << 7)
#define ALIOTH_GNSS_V_USED_LIST        (1u << 8)

/* the kernel's own layout: a change to either struct that moves one of these is caught here */
HAKIOS_GNSS_ASSERT(sizeof(struct alioth_gnss_sat) == 20, "alioth_gnss_sat");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss_sat, elevation_bits) == 8, "alioth_gnss_sat");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, updated_ms) == 8, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, state) == 16, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, valid) == 44, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, latitude_bits) == 48, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, utc_ms) == 88, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, sat_count) == 96, "alioth_gnss");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss, sat) == 100, "alioth_gnss");
HAKIOS_GNSS_ASSERT(sizeof(struct alioth_gnss) == 1384, "alioth_gnss");

/* What a reader makes of it: the same numbers as kern.hakios.gnss gives it in struct hakios_gnss_fix. */
struct hakios_gnss_position {
	int valid;              /* 1: a position the GNSS engine took part in */
	double latitude, longitude;     /* degrees (WGS 84) */
	double altitude;        /* metres above the ellipsoid; 0 when not given */
	double horizontal_accuracy, vertical_accuracy;   /* metres; 0 when not given */
	double speed, course;   /* m/s, degrees from north; -1 when not given */
	int64_t utc_ms;         /* 0 when not given */
	uint32_t session_status;        /* the report's: 0 success, 1 in progress, 3 timeout, 7 locked */
	uint32_t satellites_used;
};

/*
 * -1: not this version of the structure (another driver's, or a kernel without it);
 *  0: the structure read, but no fix yet (the report had no position or no satellites used);
 *  1: a fix, its numbers in *position.
 */
static inline int
hakios_alioth_gnss_position(const struct alioth_gnss *g, struct hakios_gnss_position *position)
{
	uint32_t used = 0;

	if (g == NULL || position == NULL || g->version != 1 || g->size != sizeof(*g)) {
		return -1;
	}
	memset(position, 0, sizeof(*position));
	position->speed = position->course = -1;
	position->session_status = g->session_status;
	for (uint32_t i = 0; i < g->sat_count && i < ALIOTH_GNSS_SATS; i++) {
		if (g->sat[i].used) {
			used++;
		}
	}
	position->satellites_used = used;
	if ((g->valid & (ALIOTH_GNSS_V_POSITION | ALIOTH_GNSS_V_ACCURACY)) !=
	    (ALIOTH_GNSS_V_POSITION | ALIOTH_GNSS_V_ACCURACY)) {
		return 0;
	}
	memcpy(&position->latitude, &g->latitude_bits, sizeof(position->latitude));
	memcpy(&position->longitude, &g->longitude_bits, sizeof(position->longitude));
	{
		float accuracy;

		memcpy(&accuracy, &g->accuracy_bits, sizeof(accuracy));
		position->horizontal_accuracy = accuracy;
	}
	if (g->valid & ALIOTH_GNSS_V_ALTITUDE_ELL) {
		float altitude;

		memcpy(&altitude, &g->altitude_ellipsoid_bits, sizeof(altitude));
		position->altitude = altitude;
	}
	if (g->valid & ALIOTH_GNSS_V_VERTICAL) {
		float accuracy;

		memcpy(&accuracy, &g->vertical_bits, sizeof(accuracy));
		position->vertical_accuracy = accuracy;
	}
	if (g->valid & ALIOTH_GNSS_V_SPEED) {
		float speed;

		memcpy(&speed, &g->speed_bits, sizeof(speed));
		position->speed = speed;
	}
	if (g->valid & ALIOTH_GNSS_V_HEADING) {
		float course;

		memcpy(&course, &g->heading_bits, sizeof(course));
		position->course = course;
	}
	if (g->valid & ALIOTH_GNSS_V_UTC) {
		position->utc_ms = (int64_t)g->utc_ms;
	}
	position->valid = g->session_status == 0;
	return position->valid ? 1 : 0;
}

/*
 * Help for the receiver, as kern.hakios.gnss_inject takes it (struct hakios_gnss_hint): the alioth
 * driver takes it as kern.hakios.gnss_seed and kern.hakios.gnss_time instead. Their layouts,
 * drivers/board/alioth_mdm.c's struct alioth_gnss_seed and alioth_gnss_time (32 and 16 bytes).
 */
struct alioth_gnss_seed {
	uint64_t latitude_bits, longitude_bits;         /* degrees: doubles */
	uint32_t accuracy_bits, source;                 /* metres: a float; QMI LOC's position source (3 Wi-Fi) */
	uint64_t utc_ms;                                /* when it was measured */
};
struct alioth_gnss_time {
	uint64_t utc_ms;
	uint32_t uncertainty_ms, reserved;
};
HAKIOS_GNSS_ASSERT(sizeof(struct alioth_gnss_seed) == 32, "alioth_gnss_seed");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss_seed, accuracy_bits) == 16, "alioth_gnss_seed");
HAKIOS_GNSS_ASSERT(offsetof(struct alioth_gnss_seed, utc_ms) == 24, "alioth_gnss_seed");
HAKIOS_GNSS_ASSERT(sizeof(struct alioth_gnss_time) == 16, "alioth_gnss_time");

#endif /* HAKIOS_ALIOTH_GNSS_H */
