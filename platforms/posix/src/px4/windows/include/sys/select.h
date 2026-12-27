/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file select.h
 *
 * <sys/select.h>: sets of descriptors, one bit for each number.
 */

#pragma once

#include <px4_posix/descriptors.h>

#include <sys/time.h>
#include <time.h>

#ifndef WSADESCRIPTION_LEN // both versions of Winsock have an fd_set. <windows.h> includes the first one

#ifndef _WINSOCKAPI_
#define _WINSOCKAPI_ // a <windows.h> that comes later leaves it out
#endif

#define FD_SETSIZE 8192 // every descriptor that the C runtime can give out

typedef struct fd_set {
	uint64_t fds_bits[FD_SETSIZE / 64];
} fd_set;

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE void FD_CLR(int fd, fd_set *set) { set->fds_bits[fd / 64] &= ~((uint64_t)1 << (fd % 64)); }
PX4_POSIX_INLINE int FD_ISSET(int fd, const fd_set *set) { return (int)(set->fds_bits[fd / 64] >> (fd % 64) & 1); }
PX4_POSIX_INLINE void FD_SET(int fd, fd_set *set) { set->fds_bits[fd / 64] |= (uint64_t)1 << (fd % 64); }

PX4_POSIX_INLINE void FD_ZERO(fd_set *set)
{
	for (int i = 0; i < FD_SETSIZE / 64; ++i) {
		set->fds_bits[i] = 0;
	}
}

PX4_POSIX_INLINE int pselect(int count, fd_set *readable, fd_set *writable, fd_set *exceptional,
			     const struct timespec *timeout, const sigset_t *mask)
{
	return px4_posix_select(count, readable ? readable->fds_bits : 0, writable ? writable->fds_bits : 0,
				exceptional ? exceptional->fds_bits : 0, timeout, mask);
}

PX4_POSIX_INLINE int select(int count, fd_set *readable, fd_set *writable, fd_set *exceptional, struct timeval *timeout)
{
	struct timespec time;

	if (timeout) {
		time.tv_sec = timeout->tv_sec;
		time.tv_nsec = timeout->tv_usec * 1000;
	}

	return pselect(count, readable, writable, exceptional, timeout ? &time : 0, 0);
}

PX4_POSIX_INLINE_END

#endif // WSADESCRIPTION_LEN
