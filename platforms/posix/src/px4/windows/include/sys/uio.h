/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file uio.h
 *
 * <sys/uio.h>
 */

#pragma once

#include <px4_posix/descriptors.h>

struct iovec {
	void *iov_base;
	size_t iov_len;
};

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE ssize_t readv(int fd, const struct iovec *parts, int count)
{
	return px4_posix_readv(fd, parts, count);
}

PX4_POSIX_INLINE ssize_t writev(int fd, const struct iovec *parts, int count)
{
	return px4_posix_writev(fd, parts, count);
}

PX4_POSIX_INLINE_END
