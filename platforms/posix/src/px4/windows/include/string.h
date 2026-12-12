/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file string.h
 *
 * Adds the POSIX string functions to the C runtime's <string.h>.
 */

#pragma once

#include_next <string.h>

#ifdef __cplusplus
extern "C" {
#endif

char *strndup(const char *s, size_t n);
char *strsep(char **stringp, const char *delim);

static inline char *strtok_r(char *str, const char *delim, char **saveptr)
{
	return strtok_s(str, delim, saveptr);
}

static inline int strerror_r(int errnum, char *buf, size_t buflen)
{
	return strerror_s(buf, buflen, errnum);
}

#ifdef __cplusplus
}
#endif
