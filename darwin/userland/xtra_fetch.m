/*
 * xtra_fetch: XTRA, Qualcomm's predicted satellite orbits, for the modem's GNSS receiver.
 *
 * Without them the receiver has to hear each satellite's orbit from the satellite itself, which takes half a minute and
 * more at every cold start (and indoors near a window, often longer than locationd's short sessions). Android's
 * xtra-daemon on this phone downloads a file of some 50-64 KB from Qualcomm's servers about once a day and gives it to the
 * receiver; here the kernel gives it (kern.hakios.gnss_xtra, drivers/board/mpss.c and loc.c), and this program gets it.
 *
 * Started from the boot job list. It waits for the receiver (kern.hakios.gnss_xtra_info answers ENODEV until the modem's
 * location service is there), asks how long the data the receiver has is good for, and when that is less than a day
 * fetches a file -- from the receiver's own list of servers first, then from those Android's xtra-daemon names -- and
 * gives it to the kernel. A file the receiver refuses (another format than it reads) makes it try the next one.
 * Each step is said on standard output, which the job list sends to /var/xtra.log.
 */
#import <Foundation/Foundation.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

/* sys/board/loc.h's struct hakios_loc_xtra, version 1: keep the two together */
#define XTRA_SERVERS    3
#define XTRA_URL        128
struct hakios_loc_xtra {
	uint32_t version;
	int32_t validity_status;
	uint64_t valid_from;
	uint32_t valid_hours;
	uint32_t max_file;
	uint32_t max_part;
	uint32_t servers;
	char server[XTRA_SERVERS][XTRA_URL];
	uint32_t requests;
	int32_t part_status;
	uint32_t part_number;
	uint32_t parts_taken;
	uint32_t refused;
	int32_t refused_error;
};

/* xtra-daemon's own (vendor/bin/xtra-daemon of the phone's Android): every system, then without Galileo's and others */
static NSString *const fallback[] = {
	@"https://path1.xtracloud.net/xtra3Mgrbeji.bin",
	@"https://path2.xtracloud.net/xtra3Mgrbeji.bin",
	@"https://path1.xtracloud.net/xtra3grcej.bin",
	@"https://path2.xtracloud.net/xtra3grcej.bin",
};

static void
say(const char *format, ...) __printflike(1, 2);

static void
say(const char *format, ...)
{
	char when[32];
	time_t now = time(NULL);
	va_list args;

	strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", gmtime(&now));
	printf("%s xtra_fetch: ", when);
	va_start(args, format);
	vprintf(format, args);
	va_end(args);
	printf("\n");
}

static int
info(struct hakios_loc_xtra *x)
{
	size_t size = sizeof(*x);

	if (sysctlbyname("kern.hakios.gnss_xtra_info", x, &size, NULL, 0) != 0) {
		return errno;
	}
	return size == sizeof(*x) && x->version == 1 ? 0 : EINVAL;
}

/* how long the receiver's data is good for from now, seconds (0 or less: none, or no longer) */
static long long
left(const struct hakios_loc_xtra *x)
{
	if (x->validity_status != 0 || x->valid_from == 0 || x->valid_hours == 0) {
		return 0;
	}
	return (long long)x->valid_from + (long long)x->valid_hours * 3600 - (long long)time(NULL);
}

/* the time the HTTP answer carried (Date), ms since 1970: the calendar may be days off before the network sets it */
static int64_t network_utc_ms;

static NSData *
fetch(NSString *url)
{
	__block NSData *got = nil;
	dispatch_semaphore_t done = dispatch_semaphore_create(0);
	NSURLSessionConfiguration *configuration = [NSURLSessionConfiguration ephemeralSessionConfiguration];
	NSURL *where = [NSURL URLWithString:url];

	if (where == nil) {
		return nil;
	}
	configuration.timeoutIntervalForRequest = 30;
	configuration.timeoutIntervalForResource = 60;
	NSURLSession *session = [NSURLSession sessionWithConfiguration:configuration];
	[[session dataTaskWithURL:where completionHandler:^(NSData *data, NSURLResponse *response, NSError *error) {
		NSInteger code = [response isKindOfClass:[NSHTTPURLResponse class]] ? [(NSHTTPURLResponse *)response statusCode] : 0;

		if ([response isKindOfClass:[NSHTTPURLResponse class]]) {
			NSString *date = [(NSHTTPURLResponse *)response allHeaderFields][@"Date"];
			NSDateFormatter *formatter = [[NSDateFormatter alloc] init];

			formatter.locale = [NSLocale localeWithLocaleIdentifier:@"en_US_POSIX"];
			formatter.dateFormat = @"EEE, dd MMM yyyy HH:mm:ss zzz";
			NSDate *when = date != nil ? [formatter dateFromString:date] : nil;
			if (when != nil) {
				network_utc_ms = (int64_t)(when.timeIntervalSince1970 * 1000);
			}
		}

		if (error == nil && code == 200 && data.length != 0) {
			got = data;
		} else {
			say("%s: %s", url.UTF8String, error != nil ? error.localizedDescription.UTF8String :
			    [NSString stringWithFormat:@"HTTP %ld, %lu bytes", (long)code, (unsigned long)data.length].UTF8String);
		}
		dispatch_semaphore_signal(done);
	}] resume];
	dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 90 * NSEC_PER_SEC));
	[session invalidateAndCancel];
	return got;
}

/*
 * The file to the kernel, and the receiver's word on it: 0 when it took every part, else its status for the part it
 * refused (10: a format it does not read), 1000 + the QMI error when it refused the request itself, or -1 when nothing
 * came.
 */
static int
give(NSData *data, const struct hakios_loc_xtra *before)
{
	uint32_t part = before->max_part != 0 && before->max_part < 1024 ? before->max_part : 1024;
	uint32_t parts = (uint32_t)((data.length + part - 1) / part);
	struct hakios_loc_xtra x;

	if (sysctlbyname("kern.hakios.gnss_xtra", NULL, NULL, (void *)data.bytes, data.length) != 0) {
		say("the kernel did not take the file: %s", strerror(errno));
		return -1;
	}
	for (int waited = 0; waited < 120; waited++) {
		sleep(1);
		if (info(&x) != 0) {
			continue;
		}
		if (x.parts_taken >= before->parts_taken + parts) {
			return 0;
		}
		if (x.part_status > 0 && x.parts_taken < before->parts_taken + parts) {
			return x.part_status;
		}
		if (x.refused > before->refused) {
			return 1000 + x.refused_error;
		}
	}
	return -1;
}

/*
 * The external SDX55M's own XTRA interface (kern.hakios.alioth_gnss_xtra, drivers/board/alioth_mdm.c): a read gives
 * the state -- 0 not asked (no GNSS session), 1 waiting for a file, 2 giving it, 3 given, 4 refused by the modem --
 * and a file is taken while it is 1. It says nothing of what the receiver has (validity, servers): the fallback list
 * is used, and the state is the receiver's word.
 */
static int
alioth_state(uint32_t *state)
{
	size_t size = sizeof(*state);

	if (sysctlbyname("kern.hakios.alioth_gnss_xtra", state, &size, NULL, 0) != 0) {
		return errno;
	}
	return size == sizeof(*state) ? 0 : EINVAL;
}

/* the file to the external modem's receiver: 0 taken, 1 refused, -1 no word (or not taken at all) */
static int
alioth_give(NSData *data)
{
	uint32_t state = 0;

	if (data.length < 64 || data.length > 256 * 1024) {
		say("the file is %lu bytes: the receiver takes 64 to 262144", (unsigned long)data.length);
		return -1;
	}
	if (sysctlbyname("kern.hakios.alioth_gnss_xtra", NULL, NULL, (void *)data.bytes, data.length) != 0) {
		say("the kernel did not take the file: %s", strerror(errno));
		return -1;
	}
	for (int waited = 0; waited < 120; waited++) {
		sleep(1);
		if (alioth_state(&state) != 0) {
			continue;
		}
		if (state == 3) {
			return 0;
		}
		if (state == 4) {
			return 1;
		}
	}
	return -1;
}

/* the driver's struct alioth_gnss_time (drivers/board/alioth_mdm.c): keep the two together */
struct alioth_gnss_time {
	uint64_t utc_ms;
	uint32_t uncertainty_ms, reserved;
};

/* the network's time to the receiver, as kern.hakios.gnss_time takes it (the calendar is not trusted) */
static void
give_time(void)
{
	struct alioth_gnss_time t;

	if (network_utc_ms == 0) {
		return;
	}
	memset(&t, 0, sizeof(t));
	t.utc_ms = (uint64_t)network_utc_ms;
	t.uncertainty_ms = 2000;
	if (sysctlbyname("kern.hakios.gnss_time", NULL, NULL, &t, sizeof(t)) == 0) {
		say("the network's time given to the receiver (+-2 s)");
	}
}

/*
 * One round of the state machine. 1 is the only state a file can be given in; after a give the state stays 3 and
 * nothing is fetched for six hours, a refusal is tried again in ten minutes, and with no session (0) it is asked
 * again every minute.
 */
static void
alioth_round(uint32_t state)
{
	if (state == 1) {
		bool given = false;

		for (unsigned i = 0; i < sizeof(fallback) / sizeof(fallback[0]) && !given; i++) {
			NSData *data = fetch(fallback[i]);

			if (data == nil) {
				continue;
			}
			int status = alioth_give(data);

			give_time();
			say("%s: %lu bytes, %s", fallback[i].UTF8String, (unsigned long)data.length,
				status == 0 ? "the receiver took them" : status > 0 ? "the receiver refused them" :
				"no word from the receiver");
			given = status == 0;
		}
		sleep(given ? 60 : 600);
	} else {
		sleep(state == 0 ? 5 : 60);      /* (the session may begin any moment: the file is fetched then) */
	}
}


int
main(void)
{
	@autoreleasepool {
		setvbuf(stdout, NULL, _IOLBF, 0);
		for (unsigned asked = 0;;) {
			struct hakios_loc_xtra x;
			uint32_t alioth;
			int error;

			/* (the external SDX55M first: on alioth the generic interface is there, its receiver not) */
			if (alioth_state(&alioth) == 0) {
				alioth_round(alioth);
				continue;
			}
			error = info(&x);

			if (error == ENOENT) {
				say("this kernel has no kern.hakios.gnss_xtra_info: nothing to do");
				return 1;
			}
			if (error != 0) {
				sleep(60);              /* no receiver (yet): the modem is started by the kernel with modem=1 */
				continue;
			}
			if (x.validity_status < 0 && asked++ < 12) {
				sleep(5);               /* the receiver has not answered what it has yet */
				continue;
			}
			long long remains = left(&x);

			if (remains > 24 * 3600) {
				say("the receiver's data is good for %lld more hours", remains / 3600);
				sleep((unsigned)MIN(remains - 24 * 3600, 6 * 3600));
				continue;
			}
			NSMutableArray<NSString *> *urls = [NSMutableArray array];
			for (unsigned i = 0; i < x.servers && i < XTRA_SERVERS; i++) {
				NSString *url = [NSString stringWithUTF8String:x.server[i]];

				if (url.length != 0 && ![urls containsObject:url]) {
					[urls addObject:url];
				}
			}
			for (unsigned i = 0; i < sizeof(fallback) / sizeof(fallback[0]); i++) {
				if (![urls containsObject:fallback[i]]) {
					[urls addObject:fallback[i]];
				}
			}
			say("the receiver's data: %s; %lu server%s to try", remains > 0 ? "less than a day left" : "none",
			    (unsigned long)urls.count, urls.count == 1 ? "" : "s");
			bool given = false;
			for (NSString *url in urls) {
				NSData *data = fetch(url);

				if (data == nil) {
					continue;
				}
				if (x.max_file != 0 && data.length > x.max_file) {
					say("%s: %lu bytes, more than the receiver takes (%u)", url.UTF8String, (unsigned long)data.length,
					    x.max_file);
					continue;
				}
				int status = give(data, &x);

				if (status == 0) {
					struct hakios_loc_xtra now;

					sleep(3);
					if (info(&now) == 0) {
						x = now;
					}
					say("%s: %lu bytes, the receiver took them; good for %lld hours", url.UTF8String,
					    (unsigned long)data.length, left(&x) / 3600);
					given = true;
					break;
				}
				say("%s: %lu bytes, the receiver %s (status %d)", url.UTF8String, (unsigned long)data.length,
				    status > 0 ? "refused them" : "said nothing of them", status);
				if (info(&x) != 0) {
					break;
				}
			}
			/* again in a day's quarter when given (the loop then waits on what it is good for), in ten minutes if not */
			sleep(given ? 6 * 3600 : 600);
		}
	}
}
