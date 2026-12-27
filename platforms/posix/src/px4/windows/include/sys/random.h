/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file random.h
 *
 * <sys/random.h>, a header of Linux: random numbers of the system. Windows always has enough of them,
 * so the flags change nothing.
 */

#pragma once

#include <px4_posix/files.h>

#include <errno.h>
#include <stddef.h>
#include <sys/types.h>

#define GRND_NONBLOCK 1
#define GRND_RANDOM   2

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE ssize_t getrandom(void *buffer, size_t size, unsigned int flags)
{
	size_t done = 0;

	if (flags & ~(GRND_NONBLOCK | GRND_RANDOM)) {
		errno = EINVAL;
		return -1;
	}

	while (done < size) {
		const size_t part = size - done < 256 ? size - done : 256; // the most that getentropy() takes

		if (px4_posix_getentropy((char *)buffer + done, part) == -1) {
			return -1;
		}

		done += part;
	}

	return (ssize_t)done;
}

PX4_POSIX_INLINE_END
