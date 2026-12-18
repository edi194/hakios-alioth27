/* the host test's stand-in for XNU's <sys/filio.h> */
#ifndef _FAKEKERNEL_SYS_FILIO_H
#define _FAKEKERNEL_SYS_FILIO_H
#include <sys/ioccom.h>
#ifndef FIONBIO
#define FIONBIO         _IOW('f', 126, int)
#endif
#ifndef FIOASYNC
#define FIOASYNC        _IOW('f', 125, int)
#endif
#endif
