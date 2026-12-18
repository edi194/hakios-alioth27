/* the host test's stand-in for XNU's <sys/select.h>: the selinfo a driver's select() records in */
#ifndef _FAKEKERNEL_SYS_SELECT_H
#define _FAKEKERNEL_SYS_SELECT_H
struct proc;
struct selinfo {
	int si_flags;
};
void selrecord(struct proc *selector, struct selinfo *, void *);
void selwakeup(struct selinfo *);
#endif
