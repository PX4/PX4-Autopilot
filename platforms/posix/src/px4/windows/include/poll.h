/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file poll.h
 *
 * <poll.h>
 */

#pragma once

#include <px4_posix/descriptors.h>

#include <time.h>

#ifndef _WINSOCK2API_ // which has a pollfd of its own

#define POLLIN     0x0001
#define POLLPRI    0x0002
#define POLLOUT    0x0004
#define POLLERR    0x0008
#define POLLHUP    0x0010
#define POLLNVAL   0x0020
#define POLLRDNORM 0x0040
#define POLLRDBAND 0x0080
#define POLLWRNORM 0x0100
#define POLLWRBAND 0x0200

struct pollfd {
	int fd;
	short events;
	short revents;
};

typedef unsigned long nfds_t;

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int poll(struct pollfd fds[], nfds_t nfds, int timeout)
{
	return px4_posix_poll(fds, nfds, timeout);
}

PX4_POSIX_INLINE int ppoll(struct pollfd fds[], nfds_t nfds, const struct timespec *timeout, const sigset_t *mask)
{
	return px4_posix_ppoll(fds, nfds, timeout, mask);
}

PX4_POSIX_INLINE_END

#endif // _WINSOCK2API_
