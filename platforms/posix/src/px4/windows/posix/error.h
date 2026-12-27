/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file error.h
 *
 * From the errors of Windows to errno. Every function of the layer reports a failure through one of
 * these, so that one table decides what a Windows error means.
 */

#pragma once

#include <errno.h>

namespace px4_posix
{

/** errno for an error of Win32 or Winsock; EIO if the table does not have it. */
int errno_from_windows(unsigned long error);

/** Sets errno and returns -1. */
inline int fail(int error)
{
	errno = error;
	return -1;
}

/** Sets errno from a Windows error, by default the thread's last one, and returns -1. */
int fail_windows();
int fail_windows(unsigned long error);

} // namespace px4_posix
