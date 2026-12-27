/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file time.h
 *
 * <sys/time.h>: time with microseconds.
 */

#pragma once

#include <px4_posix/linkage.h>
#include <sys/types.h>

#include <time.h> // struct timeval

#include <sys/select.h>

PX4_POSIX_C_BEGIN

int px4_posix_gettimeofday(struct timeval *now);
int px4_posix_utimensat(int directory, const char *path, const struct timespec times[2], int flags); // of <sys/stat.h>

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

// Not in POSIX any more, but in every system. Not a function with this name in the layer: the libstdc++ of a GCC with
// the thread model win32 calls that of mingw-w64, whose struct timeval has 32-bit numbers
PX4_POSIX_INLINE int gettimeofday(struct timeval *now, void *time_zone)
{
	(void)time_zone; // has no effect
	return px4_posix_gettimeofday(now);
}

PX4_POSIX_INLINE int utimes(const char *path, const struct timeval times[2])
{
	struct timespec converted[2];

	for (int i = 0; times && i < 2; i++) {
		converted[i].tv_sec = times[i].tv_sec;
		converted[i].tv_nsec = times[i].tv_usec * 1000;
	}

	return px4_posix_utimensat(-100 /* AT_FDCWD */, path, times ? converted : 0, 0);
}

PX4_POSIX_INLINE_END
