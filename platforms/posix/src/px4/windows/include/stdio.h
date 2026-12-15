/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stdio.h
 *
 * Adds the POSIX formatted output to descriptors to the C runtime's <stdio.h>.
 */

#pragma once

#include_next <stdio.h>
#include <stdarg.h>

#ifdef __cplusplus
extern "C" {
#endif

int vdprintf(int fd, const char *format, va_list args);
int dprintf(int fd, const char *format, ...) __attribute__((format(printf, 2, 3)));

#ifdef __cplusplus
}
#endif
