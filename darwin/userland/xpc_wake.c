/*
 * xpc_wake: look a Mach service up, which is what makes launchd start its job on demand.
 *
 *   xpc_wake SERVICE...
 *
 * For a test boot with no SSH: the Weather app should connect to com.apple.weatherd.weatherkit
 * itself, but when it does not, this asks launchd for the service and says whether the job
 * answered. The job and its plist are Apple's, in the system image (no image change).
 */
#include <mach/mach.h>
extern mach_port_t bootstrap_port;
extern kern_return_t bootstrap_look_up(mach_port_t, const char *, mach_port_t *);
#include <stdio.h>

int
main(int argc, char **argv)
{
	int failed = 0;

	for (int i = 1; i < argc; i++) {
		mach_port_t port = MACH_PORT_NULL;
		kern_return_t kr = bootstrap_look_up(bootstrap_port, argv[i], &port);

		printf("xpc_wake: %s: %s (%#x)\n", argv[i], kr == KERN_SUCCESS ? "the job answered" : "no answer", kr);
		if (kr != KERN_SUCCESS) {
			failed = 1;
		} else {
			mach_port_deallocate(mach_task_self(), port);
		}
	}
	return failed;
}
