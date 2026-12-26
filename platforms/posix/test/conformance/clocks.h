/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file clocks.h
 *
 * Points in time for functions that take a deadline.
 */

#pragma once

#include "conformance.h"

#include <time.h>

namespace conformance
{

/** A number that names no clock on any system. macOS has an enumeration of 32 values here. */
constexpr clockid_t kNoClock = static_cast<clockid_t>(29);

inline timespec now(clockid_t clock)
{
	timespec time{};
	EXPECT_EQ(clock_gettime(clock, &time), 0);
	return time;
}

inline long long nanoseconds(const timespec &time)
{
	return static_cast<long long>(time.tv_sec) * 1000000000LL + time.tv_nsec;
}

inline timespec from_nanoseconds(long long value)
{
	timespec time{};
	time.tv_sec = static_cast<time_t>(value / 1000000000LL);
	time.tv_nsec = static_cast<long>(value % 1000000000LL);
	return time;
}

/** The time on a clock some milliseconds from now, or before now. */
inline timespec in_ms(clockid_t clock, double ms)
{
	return from_nanoseconds(nanoseconds(now(clock)) + static_cast<long long>(ms * 1e6));
}

/** Whether a clock has reached a deadline: a wait that times out earlier is wrong. */
inline bool reached(clockid_t clock, const timespec &deadline)
{
	return nanoseconds(now(clock)) >= nanoseconds(deadline);
}

} // namespace conformance
