/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file syslog.h
 *
 * <syslog.h>. Windows has no system log for text, so a message goes to an attached debugger, and to
 * stderr if openlog() was called with LOG_PERROR.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <stdarg.h>

#define LOG_EMERG   0
#define LOG_ALERT   1
#define LOG_CRIT    2
#define LOG_ERR     3
#define LOG_WARNING 4
#define LOG_NOTICE  5
#define LOG_INFO    6
#define LOG_DEBUG   7

#define LOG_KERN   (0 << 3)
#define LOG_USER   (1 << 3)
#define LOG_MAIL   (2 << 3)
#define LOG_DAEMON (3 << 3)
#define LOG_AUTH   (4 << 3)
#define LOG_SYSLOG (5 << 3)
#define LOG_LPR    (6 << 3)
#define LOG_NEWS   (7 << 3)
#define LOG_UUCP   (8 << 3)
#define LOG_CRON   (9 << 3)
#define LOG_LOCAL0 (16 << 3)
#define LOG_LOCAL1 (17 << 3)
#define LOG_LOCAL2 (18 << 3)
#define LOG_LOCAL3 (19 << 3)
#define LOG_LOCAL4 (20 << 3)
#define LOG_LOCAL5 (21 << 3)
#define LOG_LOCAL6 (22 << 3)
#define LOG_LOCAL7 (23 << 3)

#define LOG_PID    0x01
#define LOG_CONS   0x02
#define LOG_ODELAY 0x04
#define LOG_NDELAY 0x08
#define LOG_NOWAIT 0x10
#define LOG_PERROR 0x20

#define LOG_PRI(priority)  ((priority) & 7)
#define LOG_MASK(priority) (1 << (priority))
#define LOG_UPTO(priority) ((1 << ((priority) + 1)) - 1)

PX4_POSIX_C_BEGIN

void px4_posix_closelog(void);
void px4_posix_openlog(const char *name, int options, int facility);
int px4_posix_setlogmask(int mask);
void px4_posix_vsyslog(int priority, const char *format, va_list arguments);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE void closelog(void) { px4_posix_closelog(); }
PX4_POSIX_INLINE void openlog(const char *name, int options, int facility) { px4_posix_openlog(name, options, facility); }
PX4_POSIX_INLINE int setlogmask(int mask) { return px4_posix_setlogmask(mask); }

#ifdef __GNUC__
__attribute__((format(printf, 2, 3)))
#endif
PX4_POSIX_INLINE void syslog(int priority, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	px4_posix_vsyslog(priority, format, arguments);
	va_end(arguments);
}

PX4_POSIX_INLINE void vsyslog(int priority, const char *format, va_list arguments)
{
	px4_posix_vsyslog(priority, format, arguments);
}

PX4_POSIX_INLINE_END
