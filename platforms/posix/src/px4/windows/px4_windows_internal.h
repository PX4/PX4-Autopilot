/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_windows_internal.h
 *
 * Shared between the sources of the Windows POSIX layer.
 */

#pragma once

#include <px4_windows/winsdk.h>
#include <time.h>

namespace px4_windows
{

/**
 * Sleeps for a duration in 100 ns units. Returns false when pthread_kill()
 * woke the thread first (the sleep then fails with EINTR).
 */
bool sleep_interruptible(long long duration_100ns);

/** Milliseconds from now until an absolute time on a clock, rounded up: 0 once it has passed. */
DWORD ms_until(clockid_t clock, const struct timespec *abstime);

/** Nanoseconds since an arbitrary point on a clock. */
long long clock_ns(clockid_t clock);

/** Whether a descriptor is a Winsock socket rather than a C runtime descriptor. */
bool is_socket(int fd);

/** errno for a Winsock error code. */
int errno_from_wsa(int wsa_error);

} // namespace px4_windows
