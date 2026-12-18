/*
 * loc_enable: Location Services' own switch, through CoreLocation's API, as the Setup Assistant
 * turns it on on an iPhone that is set up -- and, for each bundle ID given, an application's
 * location authorization "while using", as Settings' switch does it. A test boot's job
 * (darwin/userland/rc.jobs.location-test) runs it; the seeded preferences are then not needed.
 *
 * usage: loc_enable [1|0] [BUNDLE-ID ...]
 *
 * The two calls are CoreLocation's private class methods (+[CLLocationManager
 * setLocationServicesEnabled:] and +[CLLocationManager setAuthorizationStatusByType:
 * forBundleIdentifier:]); the second needs this program's entitlements (loc_enable.entitlements).
 * An authorization is given only for an application LaunchServices knows (it may still be starting
 * at boot), and the answer is read back: the status it had, then the one it has a moment later.
 */
#import <CoreLocation/CoreLocation.h>
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

@interface CLLocationManager (HakiosPrivate)
+ (void)setLocationServicesEnabled:(BOOL)enabled;
+ (void)setAuthorizationStatusByType:(int)status forBundleIdentifier:(NSString *)bundleIdentifier;
+ (int)authorizationStatusForBundleIdentifier:(NSString *)bundleIdentifier;
@end

@interface LSApplicationProxy : NSObject
+ (instancetype)applicationProxyForIdentifier:(NSString *)identifier;
@property (readonly) NSURL *bundleURL;
@end

#define ALLOWED_WHEN_IN_USE 4

/* is the application installed as LaunchServices knows it? Asked every 2 s, 60 s at most: an
   authorization for a bundle it does not know goes nowhere */
static bool
installed(NSString *bundle)
{
	Class proxy = NSClassFromString(@"LSApplicationProxy");

	if (proxy == Nil) {
		return true;
	}
	for (int waited = 0; waited < 60; waited += 2) {
		LSApplicationProxy *application = [proxy applicationProxyForIdentifier:bundle];

		if (application.bundleURL != nil) {
			printf("loc_enable: %s is installed (asked for %d s)\n", bundle.UTF8String, waited);
			return true;
		}
		sleep(2);
	}
	printf("loc_enable: %s is not known to LaunchServices after 60 s\n", bundle.UTF8String);
	return false;
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		BOOL on = YES;
		int first = 1;

		if (argc > 1 && (strcmp(argv[1], "0") == 0 || strcmp(argv[1], "1") == 0)) {
			on = argv[1][0] == '1';
			first = 2;
		}
		if (![CLLocationManager respondsToSelector:@selector(setLocationServicesEnabled:)]) {
			printf("loc_enable: no setLocationServicesEnabled: here\n");
			return 1;
		}
		[CLLocationManager setLocationServicesEnabled:on];
		for (int waited = 0; waited < 10 && [CLLocationManager locationServicesEnabled] != on; waited++) {
			usleep(500000);
		}
		printf("loc_enable: Location Services %s (asked %s)\n",
		    [CLLocationManager locationServicesEnabled] ? "on" : "off", on ? "on" : "off");
		dlopen("/System/Library/Frameworks/MobileCoreServices.framework/MobileCoreServices", RTLD_NOW);
	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
		for (int i = first; i < argc; i++) {
			NSString *bundle = [NSString stringWithUTF8String:argv[i]];
			int before, now;

			if (![CLLocationManager respondsToSelector:@selector(setAuthorizationStatusByType:forBundleIdentifier:)] ||
			    ![CLLocationManager respondsToSelector:@selector(authorizationStatusForBundleIdentifier:)]) {
				printf("loc_enable: no setAuthorizationStatusByType:forBundleIdentifier: here\n");
				break;
			}
			if (!installed(bundle)) {
				continue;
			}
			before = [CLLocationManager authorizationStatusForBundleIdentifier:bundle];
			[CLLocationManager setAuthorizationStatusByType:ALLOWED_WHEN_IN_USE forBundleIdentifier:bundle];
			now = before;
			for (int waited = 0; waited < 20 && now == before; waited++) {
				usleep(500000);
				now = [CLLocationManager authorizationStatusForBundleIdentifier:bundle];
			}
			printf("loc_enable: %s allowed while in use: status %d -> %d\n", argv[i], before, now);
		}
		fflush(stdout);
	}
	return 0;
}
