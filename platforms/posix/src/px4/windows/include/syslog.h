/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file syslog.h
 *
 * syslog() for Windows: there is no system log daemon, so messages go to stderr.
 */

#pragma once

#include <stdarg.h>
#include <stdio.h>

#define LOG_EMERG   0
#define LOG_ALERT   1
#define LOG_CRIT    2
#define LOG_ERR     3
#define LOG_WARNING 4
#define LOG_NOTICE  5
#define LOG_INFO    6
#define LOG_DEBUG   7

static inline void syslog(int priority, const char *format, ...) __attribute__((format(printf, 2, 3)));

static inline void syslog(int priority, const char *format, ...)
{
	(void)priority;
	va_list args;
	va_start(args, format);
	vfprintf(stderr, format, args);
	va_end(args);
}
