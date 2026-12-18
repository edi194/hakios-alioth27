/*
 * oslog [PREDICATE]: the system's log as it is written, every process's, from logd's live stream -- what `log stream`
 * is on a Mac (LoggingSupport's OSLogEventLiveStore / OSLogEventLiveStream). The processes whose standard error goes
 * nowhere -- XPC services, application extensions -- can be heard only this way: OS_ACTIVITY_DT_MODE puts a
 * program's log on its stderr, and a service's stderr is /dev/null.
 *
 * PREDICATE is an NSPredicate over the events, as `log stream --predicate` takes it:
 *   oslog 'process == "PhotosReliveWidget"'
 *   oslog 'eventMessage CONTAINS "exception"'
 * One line per event: time, process[pid], type, subsystem:category, message.
 *
 * oslog --boot[ --modem][ --debug]: from the start of the run (a line of rc.jobs), for what happens once, as the system
 * comes up, and is gone by the time anyone can log in: with boot-arg oslog=NAME[,NAME...] the events of the processes
 * whose name contains one of the NAMEs go to /dev/console; without the boot-arg it does nothing. --modem keeps only the
 * modem's own lines (CommCenter, abm-helper), as the DAD debugging read them. --debug takes debug-level events in as
 * well (they are most of the output, and every line is a slow console write).
 */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <sys/sysctl.h>

/* (the private framework is opened at run time: the SDK has nothing to link it with) */
@protocol OSLogEventLiveStore
+ (id)liveLocalStore;
- (void)prepareWithCompletionHandler:(void (^)(id source, NSError *error))handler;
@end
@protocol OSLogEventProxy
@property (readonly) NSString *composedMessage;
@property (readonly) NSString *process;
@property (readonly) int processIdentifier;
@property (readonly) NSString *subsystem;
@property (readonly) NSString *category;
@property (readonly) NSDate *date;
@property (readonly) unsigned char logType;
@end
@protocol OSLogEventLiveStream
- (instancetype)initWithLiveSource:(id)source;
- (void)setEventHandler:(void (^)(id<OSLogEventProxy> event))handler;
- (void)setInvalidationHandler:(void (^)(int reason, id info))handler;
- (void)setFilterPredicate:(NSPredicate *)predicate;
- (void)setFlags:(unsigned long long)flags;
- (void)activate;
@end

static const char *
type_name(unsigned char t)
{
	switch (t) {
	case 0x00: return "default";
	case 0x01: return "info";
	case 0x02: return "debug";
	case 0x10: return "error";
	case 0x11: return "fault";
	default: return "-";
	}
}

/* --boot: the predicate the boot-arg oslog=NAME[,NAME...] asks for, or nil (no boot-arg) */
static NSPredicate *
boot_predicate(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	NSMutableArray *terms = [NSMutableArray array];

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return nil;
	}
	for (NSString *word in [@(args) componentsSeparatedByString:@" "]) {
		if ([word hasPrefix:@"oslog="]) {
			for (NSString *name in [[word substringFromIndex:6] componentsSeparatedByString:@","]) {
				if (name.length != 0) {
					[terms addObject:[NSPredicate predicateWithFormat:@"process CONTAINS %@", name]];
				}
			}
		}
	}
	return terms.count != 0 ? [NSCompoundPredicate orPredicateWithSubpredicates:terms] : nil;
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		NSPredicate *predicate = nil;
		NSDateFormatter *clock = [NSDateFormatter new];
		const bool boot = argc > 1 && strcmp(argv[1], "--boot") == 0;
		const bool modem = boot && argc > 2 && strcmp(argv[2], "--modem") == 0;
		bool debugLevel = false;

		for (int i = boot ? 2 : 1; i < argc; i++) {
			if (strcmp(argv[i], "--debug") == 0) debugLevel = true;
		}
		if (boot) {
			predicate = boot_predicate();
			if (predicate == nil) {
				return 0;
			}
			if (freopen("/dev/console", "a", stdout) == NULL) {
				return 1;
			}
		} else if (argc > 1) {
			@try {
				predicate = [NSPredicate predicateWithFormat:@(argv[1])];
			} @catch (NSException *e) {
				fprintf(stderr, "oslog: not a predicate: %s\n", e.reason.UTF8String);
				return 2;
			}
		}
		if (dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW) == NULL) {
			fprintf(stderr, "oslog: %s\n", dlerror());
			return 1;
		}
		clock.dateFormat = @"HH:mm:ss.SSS";
		setvbuf(stdout, NULL, _IOLBF, 0);
		[[(Class<OSLogEventLiveStore>)NSClassFromString(@"OSLogEventLiveStore") liveLocalStore]
		    prepareWithCompletionHandler:^(id source, NSError *error) {
			if (source == nil) {
				fprintf(stderr, "oslog: no live source: %s\n", error.description.UTF8String);
				exit(1);
			}
			id<OSLogEventLiveStream> stream = [[NSClassFromString(@"OSLogEventLiveStream") alloc] initWithLiveSource:source];

			/* (info: 0x1; debug too, 0x2, only when asked: as `log stream --level debug`) */
			[stream setFlags:debugLevel ? 0x3 : 0x1];
			if (predicate != nil) {
				[stream setFilterPredicate:predicate];
			}
			[stream setEventHandler:^(id<OSLogEventProxy> e) {
				const char *p = e.process.UTF8String ?: "";
				if (modem || (boot && (strcmp(p, "CommCenter") == 0 || strcmp(p, "abm-helper") == 0))) {
					/* (the modem's noise filter: another process the boot-arg names is printed as it comes) */
					const char *sub = e.subsystem.UTF8String ?: "";
					const char *cat = e.category.UTF8String ?: "";
					const char *msg = e.composedMessage.UTF8String ?: "";
					if (e.logType == 2) {
						/* debug: only CommCenter's data/registration decisions, not the PCI/qmux flood */
						if (strcmp(p, "CommCenter") != 0) return;
						if (!strstr(cat, "DATA") && !strstr(cat, "WDS") && !strstr(cat, "reg") && !strstr(cat, "pp")) return;
						if (strstr(msg, "setup config:") || strstr(msg, "refreshAllDataSettings: for") ||
						    strstr(msg, "refreshAllDataSettings: OTA") || strstr(msg, "refreshAllDataSettings: APN") ||
						    strstr(msg, "qmux QMI:") || strstr(msg, "QMI:") || strstr(msg, "CTL.qmux") ||
						    strstr(msg, "setPolicy") || strstr(msg, "fPolicies") || strstr(msg, "Adding default") ||
						    strstr(msg, "Adding non-default") || strstr(msg, "Applied policy") || strstr(msg, "pathSatisfied") ||
						    strstr(msg, "registrationStateChanged") || strstr(msg, "checkActivateConnection") ||
						    strstr(msg, "No SIM info") || strstr(msg, "keepAlive") || strstr(msg, "KeepAlive")) return;
					}
					int want = strstr(sub, "telephony") != NULL;
					if (!want && strstr(sub, "CommCenter")) {
						want = strstr(cat, "boot") || strstr(cat, "bb") || strstr(cat, "radio") ||
						       strstr(cat, "vinyl") || strstr(cat, "reg") || strstr(cat, "pp") ||
						       strstr(cat, "DATA.BB") || strstr(cat, "cp.") || strstr(cat, "sbs");
					}
					if (!want && (strstr(msg, "FW path") || strstr(msg, "Baseband") ||
					              strstr(msg, "firmware") || strstr(msg, "preboot") || strstr(msg, "Mav20"))) want = 1;
					if (!want) return;
				}
				if (argc > 1 && strcmp(argv[1], "--boot") == 0 &&
				    strcmp(e.process.UTF8String ?: "", "CommCenter") != 0 && strcmp(e.process.UTF8String ?: "", "abm-helper") != 0 &&
				    e.logType != 0x10 && e.logType != 0x11) {
					return;         /* (not the modem: errors and faults only, or the console is drowned) */
				}
				printf("%s %s[%d] %s %s:%s %s\n", [clock stringFromDate:e.date].UTF8String, e.process.UTF8String ?: "?",
				    e.processIdentifier, type_name(e.logType), e.subsystem.UTF8String ?: "", e.category.UTF8String ?: "",
				    e.composedMessage.UTF8String ?: "");
			}];
			[stream setInvalidationHandler:^(int reason, id info) {
				fprintf(stderr, "oslog: the stream ended (%d)\n", reason);
				exit(0);
			}];
			[stream activate];
			(void)CFBridgingRetain(stream);
		}];
		dispatch_main();
	}
}
