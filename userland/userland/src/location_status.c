/*
 * location_status: what the location stack has, for a test boot's console log (darwin/userland/rc.jobs.location-test).
 *
 * The layers, as they stand:
 *   - the modem's GNSS: kern.hakios.alioth_gnss (drivers/board/alioth_mdm.c, boot-arg mdm_loc=1 with mdm_step=6):
 *     LOC's session state, the last position report's status and accuracy, the satellites; read here through
 *     components/location/alioth_gnss.h, the same reader gpsd's device uses;
 *   - XTRA: kern.hakios.alioth_gnss_xtra (0 not asked, 1 waiting for the file, 2 giving it, 3 given, 4 refused),
 *     fetched by xtra_fetch (its log /var/xtra.log);
 *   - the seed and the time userland gives the engine: kern.hakios.gnss_seed and gnss_time (a read: how many
 *     were given);
 *   - the two daemons' logs: gpsd's device (/var/db/gpsd/hakios_gnss.log), locationd's notes and its stderr
 *     (/private/var/root/hakios_locationd.log, locd.err).
 *
 * usage: location_status [state] [tail] [loop [SECONDS]] [debug] [seed LAT LON HACC]
 *   state            the kernel's numbers (the default when nothing is given)
 *   tail             the new lines of the logs
 *   loop [SECONDS]   state and tail every SECONDS (10) until the run ends
 *   debug            make /private/var/root/locd.debug, so locationd's stderr goes to locd.err (run it
 *                    before locationd starts: a test boot's job)
 *   seed LAT LON HACC
 *                    write a position hint (source Wi-Fi, as locationd's assistance position is) and a time
 *                    hint, to show the kernel takes them (root; a test boot only)
 *
 * The position itself is never printed, as the kernel driver never prints it.
 */
#include <errno.h>
#include <fcntl.h>
#include <notify.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <unistd.h>

#include "alioth_gnss.h"

static int64_t
now_ms(void)
{
	struct timeval tv;

	gettimeofday(&tv, NULL);
	return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/* SpringBoard's own state, as its Darwin notifications carry it (raw: the lock screen, a blanked screen) */
static void
springboard_state(void)
{
	const char *names[] = { "com.apple.springboard.lockstate", "com.apple.springboard.hasBlankedScreen" };
	uint64_t states[2] = { 0, 0 };
	bool any = false;

	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		int token;

		if (notify_register_check(names[i], &token) == NOTIFY_STATUS_OK) {
			any = notify_get_state(token, &states[i]) == NOTIFY_STATUS_OK || any;
			notify_cancel(token);
		}
	}
	if (any) {
		printf("location_status: SpringBoard: lock state %llu, screen blanked %llu\n",
			(unsigned long long)states[0], (unsigned long long)states[1]);
	}
}

static void
kernel_state(void)
{
	struct alioth_gnss g;
	size_t size = sizeof(g);
	uint32_t value;

	if (sysctlbyname("kern.hakios.alioth_gnss", &g, &size, NULL, 0) == 0 && size == sizeof(g)) {
		struct hakios_gnss_position p;
		int fix = hakios_alioth_gnss_position(&g, &p);

		printf("location_status: alioth_gnss: state %u (0 not asked, 1 LOC not seen, 2 starting, 3 running), "
		    "engine %u (1 on, 2 off), session %u (0 done, 1 in progress, 3 timeout, 7 locked), opmode %u "
		    "(0 online, 1 low power, 3 offline), reports %u, fixes %u, sv %u, valid %#x, satellites %u, used %u, "
		    "fix %d", g.state, g.engine_state, g.session_status, g.opmode, g.reports, g.fixes, g.sv_reports,
		    g.valid, g.sat_count, p.satellites_used, fix);
		if (fix == 1) {
			printf(", accuracy %.1f m", p.horizontal_accuracy);
		}
		printf(", updated %llu ms after the reset\n", (unsigned long long)g.updated_ms);
	} else {
		printf("location_status: alioth_gnss: not there (%s): not this board's kernel?\n", strerror(errno));
	}
	size = sizeof(value);
	if (sysctlbyname("kern.hakios.alioth_gnss_xtra", &value, &size, NULL, 0) == 0 && size == sizeof(value)) {
		printf("location_status: alioth_gnss_xtra: %u (%s)\n", value,
		    value == 0 ? "not asked: no GNSS session" : value == 1 ? "waiting for the file" :
		    value == 2 ? "giving it" : value == 3 ? "given" : value == 4 ? "refused by the modem" : "?");
	}
	size = sizeof(value);
	if (sysctlbyname("kern.hakios.gnss_seed", &value, &size, NULL, 0) == 0 && size == sizeof(value)) {
		uint32_t times = 0;
		size_t times_size = sizeof(times);

		(void)sysctlbyname("kern.hakios.gnss_time", &times, &times_size, NULL, 0);
		printf("location_status: hints given to the engine: %u position seeds, %u times\n", value, times);
	}
}

/* the logs, each from where the last look stopped (a partial line is read again) */
static struct {
	const char *path;
	off_t at;
} files[] = {
	{ "/var/db/gpsd/hakios_gnss.log", 0 },
	{ "/private/var/root/hakios_locationd.log", 0 },
	{ "/private/var/root/locd.err", 0 },
	{ "/var/xtra.log", 0 },
};

/* locationd's stderr is mostly not about location (accessories, Core Data): left out, so that what is
   (authorization, Wi-Fi, GNSS) is not pushed off the console by it */
static bool
noise(const char *path, const char *line)
{
	static const char *const words[] = { "ExternalAccessory", "CoreData", "IAPApp", "IAPD", "IAP2D",
		"implemented in both" };

	if (strcmp(path, "/private/var/root/locd.err") != 0) {
		return false;
	}
	for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); i++) {
		if (strstr(line, words[i]) != NULL) {
			return true;
		}
	}
	return false;
}

static void
tails(void)
{
	char buffer[8192];

	for (size_t i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
		int fd = open(files[i].path, O_RDONLY);
		struct stat st;
		ssize_t got;
		unsigned lines = 0;
		off_t consumed = 0;

		if (fd < 0) {
			continue;
		}
		if (fstat(fd, &st) != 0 || st.st_size < files[i].at ||
			lseek(fd, files[i].at, SEEK_SET) < 0) {
			close(fd);
			continue;
		}
		got = read(fd, buffer, sizeof(buffer) - 1);
		close(fd);
		if (got <= 0) {
			continue;
		}
		buffer[got] = 0;
		for (ssize_t k = 0; k < got && lines < 60; k++) {
			if (buffer[k] == '\n') {
				buffer[k] = 0;
				if (!noise(files[i].path, buffer + consumed)) {
					printf("location_status: %s: %s\n", files[i].path, buffer + consumed);
					lines++;
				}
				consumed = k + 1;
			}
		}
		files[i].at += consumed;
	}
}

/* a test boot's hints: the kernel takes them as root, from alioth_gnss.h's structures */
static int
seed(double latitude, double longitude, double accuracy)
{
	struct alioth_gnss_seed s = {0};
	struct alioth_gnss_time t = {0};
	float f = (float)accuracy;
	int error;

	memcpy(&s.latitude_bits, &latitude, sizeof(latitude));
	memcpy(&s.longitude_bits, &longitude, sizeof(longitude));
	memcpy(&s.accuracy_bits, &f, sizeof(f));
	s.source = 3;           /* QMI LOC's Wi-Fi */
	s.utc_ms = (uint64_t)now_ms();
	if (sysctlbyname("kern.hakios.gnss_seed", NULL, NULL, &s, sizeof(s)) != 0) {
		printf("location_status: the seed: %s\n", strerror(errno));
		return 1;
	}
	t.utc_ms = (uint64_t)now_ms();
	t.uncertainty_ms = 1000;
	error = sysctlbyname("kern.hakios.gnss_time", NULL, NULL, &t, sizeof(t));
	printf("location_status: a seed of +-%.0f m given%s\n", accuracy, error ? " (the time not)" : " with the time");
	return error ? 1 : 0;
}

int
main(int argc, char **argv)
{
	int loop = 0, seconds = 10, state_wanted = 1, tail_wanted = 0;

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "loop") == 0) {
			loop = 1;
			if (i + 1 < argc && atoi(argv[i + 1]) > 0) {
				seconds = atoi(argv[++i]);
			}
		} else if (strcmp(argv[i], "seed") == 0 && i + 3 < argc) {
			if (seed(atof(argv[i + 1]), atof(argv[i + 2]), atof(argv[i + 3])) != 0) {
				return 1;
			}
			i += 3;
		} else if (strcmp(argv[i], "debug") == 0) {
			FILE *f = fopen("/private/var/root/locd.debug", "w");
			bool made = f != NULL;

			if (made) {
				fputs("1\n", f);
				fclose(f);
			}
			printf("location_status: %s\n", made ? "locationd's stderr will go to /private/var/root/locd.err" :
			    "no /private/var/root/locd.debug");
		} else if (strcmp(argv[i], "tail") == 0) {
			tail_wanted = 1;
		} else if (strcmp(argv[i], "state") == 0) {
			state_wanted = 1;
		} else {
			printf("usage: location_status [state] [tail] [loop [SECONDS]] [debug] [seed LAT LON HACC]\n");
			return 2;
		}
	}
	do {
		if (state_wanted) {
			kernel_state();
			springboard_state();
		}
		if (tail_wanted || loop) {
			tails();
		}
		fflush(stdout);
		if (!loop) {
			break;
		}
		sleep((unsigned)seconds);
	} while (1);
	return 0;
}
