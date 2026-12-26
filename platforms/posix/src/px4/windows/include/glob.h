/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file glob.h
 *
 * <glob.h>: the names of files that fit a pattern. In a pattern a "\" takes the meaning from the next
 * character, so it does not separate directories there.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <stddef.h>

#define GLOB_APPEND   0x01
#define GLOB_DOOFFS   0x02
#define GLOB_ERR      0x04
#define GLOB_MARK     0x08
#define GLOB_NOCHECK  0x10
#define GLOB_NOESCAPE 0x20
#define GLOB_NOSORT   0x40

#define GLOB_ABORTED 1
#define GLOB_NOMATCH 2
#define GLOB_NOSPACE 3

typedef struct {
	size_t gl_pathc;
	char **gl_pathv;
	size_t gl_offs;
} glob_t;

PX4_POSIX_C_BEGIN

int px4_posix_glob(const char *pattern, int flags, int (*on_error)(const char *path, int error), glob_t *result);
void px4_posix_globfree(glob_t *result);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int glob(const char *pattern, int flags, int (*on_error)(const char *path, int error), glob_t *result)
{
	return px4_posix_glob(pattern, flags, on_error, result);
}

PX4_POSIX_INLINE void globfree(glob_t *result) { px4_posix_globfree(result); }

PX4_POSIX_INLINE_END
