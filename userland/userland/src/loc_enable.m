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
 */
#import <CoreLocation/CoreLocation.h>
#import <Foundation/Foundation.h>
#include <stdio.h>
#include <string.h>

@interface CLLocationManager (HakiosPrivate)
+ (void)setLocationServicesEnabled:(BOOL)enabled;
+ (void)setAuthorizationStatusByType:(int)status forBundleIdentifier:(NSString *)bundleIdentifier;
+ (int)authorizationStatusForBundleIdentifier:(NSString *)bundleIdentifier;
@end

#define ALLOWED_WHEN_IN_USE 4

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
		printf("loc_enable: Location Services %s\n", on ? "on" : "off");
		for (int i = first; i < argc; i++) {
			NSString *bundle = [NSString stringWithUTF8String:argv[i]];

			if (![CLLocationManager respondsToSelector:@selector(setAuthorizationStatusByType:forBundleIdentifier:)]) {
				printf("loc_enable: no setAuthorizationStatusByType:forBundleIdentifier: here\n");
				break;
			}
			[CLLocationManager setAuthorizationStatusByType:ALLOWED_WHEN_IN_USE forBundleIdentifier:bundle];
			int status = [CLLocationManager respondsToSelector:@selector(authorizationStatusForBundleIdentifier:)] ?
			    [CLLocationManager authorizationStatusForBundleIdentifier:bundle] : -1;
			printf("loc_enable: %s allowed while in use (status now %d)\n", argv[i], status);
		}
		fflush(stdout);
	}
	return 0;
}
