/* the host test's stand-in for XNU's <sys/fcntl.h>: what the drivers under test use of it */
#ifndef _FAKEKERNEL_SYS_FCNTL_H
#define _FAKEKERNEL_SYS_FCNTL_H
#ifndef FREAD
#define FREAD           0x00000001
#endif
#ifndef FWRITE
#define FWRITE          0x00000002
#endif
#define IO_NDELAY       0x0010
#endif
