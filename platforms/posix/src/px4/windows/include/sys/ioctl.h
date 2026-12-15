/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sys/ioctl.h
 *
 * ioctl() for Windows: FIONREAD and FIONBIO on sockets, pipes and the
 * console, and TIOCGWINSZ on the console.
 *
 * <winsock2.h> defines the BSD ioctl macros without include guards, so the
 * definitions here repeat its replacement lists token for token: either
 * header can then come first without a macro redefinition.
 * This header stays free of <windows.h> because <px4_platform_common/defines.h>
 * includes it everywhere.
 */

#pragma once

#include <sys/types.h>

#ifdef __cplusplus
extern "C" {
#endif
// the same typedef as <winsock2.h>, which repeats it
typedef unsigned long   u_long;
#ifdef __cplusplus
}
#endif

#define IOCPARM_MASK    0x7f            /* parameters must be < 128 bytes */
#define IOC_VOID        0x20000000      /* no parameters */
#define IOC_OUT         0x40000000      /* copy out parameters */
#define IOC_IN          0x80000000      /* copy in parameters */
#define IOC_INOUT       (IOC_IN|IOC_OUT)
#define _IO(x,y)        (IOC_VOID|((x)<<8)|(y))
#define _IOR(x,y,t)     (IOC_OUT|(((long)sizeof(t)&IOCPARM_MASK)<<16)|((x)<<8)|(y))
#define _IOW(x,y,t)     (IOC_IN|(((long)sizeof(t)&IOCPARM_MASK)<<16)|((x)<<8)|(y))
#define FIONREAD    _IOR('f', 127, u_long) /* get # bytes to read */
#define FIONBIO     _IOW('f', 126, u_long) /* set/clear non-blocking i/o */
#define FIOASYNC    _IOW('f', 125, u_long) /* set/clear async i/o */

#define TIOCGWINSZ  0x5413

struct winsize {
	unsigned short ws_row;
	unsigned short ws_col;
	unsigned short ws_xpixel;
	unsigned short ws_ypixel;
};

#ifdef __cplusplus
extern "C" {
#endif

int ioctl(int fd, unsigned long request, ...);

#ifdef __cplusplus
}
#endif
