/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file time.cpp
 *
 * POSIX clocks and sleeps on Win32. CLOCK_MONOTONIC is the performance
 * counter and CLOCK_REALTIME the precise system time. Sleeps use a high
 * resolution waitable timer and end with a short spin on the performance
 * counter, so usleep() below a millisecond works and sleeps end on time
 * (see sleep_interruptible() in pthread.cpp), and pthread_kill() interrupts
 * them with EINTR.
 */

#include "px4_windows_internal.h"

#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace
{

// 100 ns intervals between 1601-01-01 (FILETIME) and 1970-01-01 (Unix time)
constexpr long long kUnixEpoch100ns = 116444736000000000LL;

long long performance_frequency()
{
	static const long long frequency = [] {
		LARGE_INTEGER value;
		QueryPerformanceFrequency(&value);
		return value.QuadPart;
	}();
	return frequency;
}

long long filetime_100ns(const FILETIME &filetime)
{
	return (static_cast<long long>(filetime.dwHighDateTime) << 32) | filetime.dwLowDateTime;
}

void to_timespec(long long ns, struct timespec *tp)
{
	tp->tv_sec = static_cast<time_t>(ns / 1000000000LL);
	tp->tv_nsec = static_cast<long>(ns % 1000000000LL);
}

long long to_ns(const struct timespec *tp)
{
	return static_cast<long long>(tp->tv_sec) * 1000000000LL + tp->tv_nsec;
}

bool known_clock(clockid_t clock)
{
	switch (clock) {
	case CLOCK_REALTIME:
	case CLOCK_MONOTONIC:
	case CLOCK_PROCESS_CPUTIME_ID:
	case CLOCK_THREAD_CPUTIME_ID:
	case CLOCK_MONOTONIC_RAW:
	case CLOCK_BOOTTIME:
		return true;

	default:
		return false;
	}
}

bool valid_duration(const struct timespec *tp)
{
	return tp != nullptr && tp->tv_sec >= 0 && tp->tv_nsec >= 0 && tp->tv_nsec < 1000000000L;
}

} // namespace

namespace px4_windows
{

long long clock_ns(clockid_t clock)
{
	switch (clock) {
	case CLOCK_REALTIME: {
			FILETIME now;
			GetSystemTimePreciseAsFileTime(&now);
			return (filetime_100ns(now) - kUnixEpoch100ns) * 100;
		}

	case CLOCK_PROCESS_CPUTIME_ID: {
			FILETIME creation, exit, kernel, user;
			GetProcessTimes(GetCurrentProcess(), &creation, &exit, &kernel, &user);
			return (filetime_100ns(kernel) + filetime_100ns(user)) * 100;
		}

	case CLOCK_THREAD_CPUTIME_ID: {
			FILETIME creation, exit, kernel, user;
			GetThreadTimes(GetCurrentThread(), &creation, &exit, &kernel, &user);
			return (filetime_100ns(kernel) + filetime_100ns(user)) * 100;
		}

	default: {
			LARGE_INTEGER counter;
			QueryPerformanceCounter(&counter);
			const long long frequency = performance_frequency();
			return (counter.QuadPart / frequency) * 1000000000LL + (counter.QuadPart % frequency) * 1000000000LL / frequency;
		}
	}
}

DWORD ms_until(clockid_t clock, const struct timespec *abstime)
{
	const long long remaining_ns = to_ns(abstime) - clock_ns(clock);

	if (remaining_ns <= 0) {
		return 0;
	}

	const long long ms = (remaining_ns + 999999) / 1000000;
	return ms >= static_cast<long long>(INFINITE) ? INFINITE - 1 : static_cast<DWORD>(ms);
}

} // namespace px4_windows

int clock_gettime(clockid_t clock_id, struct timespec *tp)
{
	if (tp == nullptr) {
		errno = EFAULT;
		return -1;
	}

	if (!known_clock(clock_id)) {
		errno = EINVAL;
		return -1;
	}

	to_timespec(px4_windows::clock_ns(clock_id), tp);
	return 0;
}

int clock_settime(clockid_t clock_id, const struct timespec *tp)
{
	(void)clock_id;
	(void)tp;
	errno = EPERM;
	return -1;
}

int clock_getres(clockid_t clock_id, struct timespec *res)
{
	if (res) {
		res->tv_sec = 0;

		if (clock_id == CLOCK_REALTIME || clock_id == CLOCK_PROCESS_CPUTIME_ID || clock_id == CLOCK_THREAD_CPUTIME_ID) {
			res->tv_nsec = 100;

		} else {
			const long long ns = 1000000000LL / performance_frequency();
			res->tv_nsec = static_cast<long>(ns > 0 ? ns : 1);
		}
	}

	return 0;
}

int clock_nanosleep(clockid_t clock_id, int flags, const struct timespec *request, struct timespec *remain)
{
	// POSIX: EINVAL for a bad time or clock, and for the calling thread's CPU-time clock
	if (!known_clock(clock_id) || clock_id == CLOCK_THREAD_CPUTIME_ID
	    || request == nullptr || request->tv_nsec < 0 || request->tv_nsec >= 1000000000L
	    || (!(flags & TIMER_ABSTIME) && request->tv_sec < 0)) {
		return EINVAL;
	}

	const long long start = px4_windows::clock_ns(CLOCK_MONOTONIC);
	long long ns = to_ns(request);

	if (flags & TIMER_ABSTIME) {
		ns -= px4_windows::clock_ns(clock_id);
	}

	if (!px4_windows::sleep_interruptible((ns + 99) / 100)) {
		if (remain && !(flags & TIMER_ABSTIME)) {
			// POSIX: an interrupted relative sleep reports the time it did not sleep, so
			// that a caller can sleep the rest
			const long long left = ns - (px4_windows::clock_ns(CLOCK_MONOTONIC) - start);
			to_timespec(left > 0 ? left : 0, remain);
		}

		return EINTR;
	}

	return 0;
}

int nanosleep(const struct timespec *request, struct timespec *remain)
{
	if (!valid_duration(request)) {
		errno = EINVAL;
		return -1;
	}

	const int result = clock_nanosleep(CLOCK_MONOTONIC, 0, request, remain);

	if (result != 0) {
		errno = result;
		return -1;
	}

	return 0;
}

int usleep(useconds_t usec)
{
	if (!px4_windows::sleep_interruptible(static_cast<long long>(usec) * 10)) {
		errno = EINTR;
		return -1;
	}

	return 0;
}

unsigned int sleep(unsigned int seconds)
{
	const long long start = px4_windows::clock_ns(CLOCK_MONOTONIC);

	if (!px4_windows::sleep_interruptible(static_cast<long long>(seconds) * 10000000LL)) {
		const long long slept_s = (px4_windows::clock_ns(CLOCK_MONOTONIC) - start) / 1000000000LL;
		return seconds > slept_s ? static_cast<unsigned int>(seconds - slept_s) : 0;
	}

	return 0;
}

int gettimeofday(struct timeval *tv, void *tz)
{
	(void)tz;

	if (tv) {
		const long long ns = px4_windows::clock_ns(CLOCK_REALTIME);
		tv->tv_sec = static_cast<long>(ns / 1000000000LL);
		tv->tv_usec = static_cast<long>((ns % 1000000000LL) / 1000);
	}

	return 0;
}

time_t timegm(struct tm *tm)
{
	return _mkgmtime(tm);
}

char *strptime(const char *s, const char *format, struct tm *tm)
{
	std::istringstream input(s);
	input.imbue(std::locale::classic());
	input >> std::get_time(tm, format);

	if (input.fail()) {
		return nullptr;
	}

	const std::streamoff consumed = input.eof() ? static_cast<std::streamoff>(strlen(s)) : static_cast<std::streamoff>(input.tellg());
	return const_cast<char *>(s) + consumed;
}
