/*
 * sapd_tail: sapd's log on the console, for a test boot with no SSH.
 *
 *   sapd_tail SECONDS [PATH]     (PATH: /var/sapd.log)
 *
 * Waits SECONDS, prints PATH from its start, then follows it for the rest of the run: the boot
 * log then carries what sapd said -- its listener, the signer's setup, and one line per signature.
 * rc.jobs runs it in the background (darwin/userland/rc.jobs.weather-test):
 *   /hakios/bin/sapd_tail 20 >> /dev/console &
 */
#include <fcntl.h>
#include <stdlib.h>
#include <sys/types.h>
#include <unistd.h>

int
main(int argc, char **argv)
{
	const char *path = argc > 2 ? argv[2] : "/var/sapd.log";
	unsigned delay = argc > 1 ? (unsigned)atoi(argv[1]) : 30;
	char buffer[4096];
	int fd = -1;

	sleep(delay);
	while (fd < 0) {
		fd = open(path, O_RDONLY);
		if (fd < 0) {
			sleep(2);
		}
	}
	for (;;) {
		ssize_t n = read(fd, buffer, sizeof(buffer));

		if (n <= 0) {
			sleep(1);
			continue;
		}
		for (ssize_t off = 0; off < n; ) {
			ssize_t w = write(1, buffer + off, (size_t)(n - off));

			if (w <= 0) {
				return 1;
			}
			off += w;
		}
	}
}
