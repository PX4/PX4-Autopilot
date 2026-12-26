/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file clock.cpp
 *
 * Clocks, sleeps, and what a process uses and may use.
 *
 * CLOCK_MONOTONIC is the performance counter and CLOCK_REALTIME the precise system time. Windows
 * moves its other clocks once per tick, every 15.6 ms unless a program asks for less.
 */

#include "thread.h"

#include <errno.h>
#include <limits.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/times.h>
#include <time.h>

#include <algorithm>
#include <atomic>

namespace
{

int64_t filetime_100ns(const FILETIME &time)
{
	return static_cast<int64_t>(static_cast<uint64_t>(time.dwHighDateTime) << 32 | time.dwLowDateTime);
}

struct ProcessorTime {
	int64_t user_ns;
	int64_t system_ns;
};

/** `get` is GetThreadTimes() or GetProcessTimes(). */
template<BOOL (WINAPI *get)(HANDLE, FILETIME *, FILETIME *, FILETIME *, FILETIME *)>
ProcessorTime processor_time(HANDLE object)
{
	FILETIME created;
	FILETIME ended;
	FILETIME kernel {};
	FILETIME user {};
	get(object, &created, &ended, &kernel, &user);
	return {filetime_100ns(user) * 100, filetime_100ns(kernel) * 100};
}

ProcessorTime process_time(HANDLE process) { return processor_time<GetProcessTimes>(process); }
ProcessorTime thread_time(HANDLE thread) { return processor_time<GetThreadTimes>(thread); }

std::atomic<int64_t> children_user_ns{0};
std::atomic<int64_t> children_system_ns{0};

} // namespace

namespace px4_posix
{

int64_t clock_ns(clockid_t clock)
{
	if (clock == CLOCK_MONOTONIC) {
		static std::atomic<int64_t> frequency{0}; // constant while Windows runs
		int64_t per_second = frequency.load(std::memory_order_relaxed);

		if (!per_second) {
			LARGE_INTEGER value;
			QueryPerformanceFrequency(&value);
			per_second = value.QuadPart;
			frequency.store(per_second, std::memory_order_relaxed);
		}

		LARGE_INTEGER count;
		QueryPerformanceCounter(&count);
		return count.QuadPart / per_second * NS_PER_S + count.QuadPart % per_second * NS_PER_S / per_second;
	}

	if (clock == CLOCK_REALTIME) {
		constexpr int64_t EPOCH_100NS = 116444736000000000; // 1601 to 1970, too long for nanoseconds
		FILETIME now;
		GetSystemTimePreciseAsFileTime(&now);
		return (filetime_100ns(now) - EPOCH_100NS) * 100;
	}

	const ProcessorTime time = clock == CLOCK_THREAD_CPUTIME_ID ? thread_time(GetCurrentThread()) : process_time(GetCurrentProcess());
	return time.user_ns + time.system_ns;
}

Deadline deadline_after(int64_t ns)
{
	const int64_t now = clock_ns(CLOCK_MONOTONIC);
	return Deadline{CLOCK_MONOTONIC, ns < INT64_MAX - now ? now + ns : INT64_MAX};
}

Deadline deadline_at(clockid_t clock, const struct timespec &time)
{
	if (time.tv_sec < 0) {
		return Deadline{clock, 0}; // has passed
	}

	return Deadline{clock, time.tv_sec < INT64_MAX / NS_PER_S ? NS_PER_S *time.tv_sec + time.tv_nsec : INT64_MAX};
}

struct timespec threads::to_timespec(int64_t ns)
{
	struct timespec time;
	time.tv_sec = ns / NS_PER_S;
	time.tv_nsec = static_cast<long>(ns % NS_PER_S);
	return time;
}

} // namespace px4_posix

using namespace px4_posix;
using namespace px4_posix::threads;

namespace
{

struct timeval to_timeval(int64_t ns)
{
	struct timeval time;
	time.tv_sec = ns / NS_PER_S;
	time.tv_usec = static_cast<long>(ns % NS_PER_S / 1000);
	return time;
}

bool is_clock(clockid_t clock) { return clock >= CLOCK_REALTIME && clock <= CLOCK_THREAD_CPUTIME_ID; }

// The clock of another thread is this number plus the lower bits of its id
constexpr clockid_t FIRST_THREAD_CLOCK = 1 << 30;

clockid_t clock_of(pthread_t id) { return FIRST_THREAD_CLOCK | static_cast<clockid_t>(id % FIRST_THREAD_CLOCK); }

/** The processor time of the thread that a clock belongs to, or -1 if there is no such clock. */
int64_t thread_clock_ns(clockid_t clock)
{
	const LockGuard guard(threads_lock);

	for (const Thread *thread = all_threads; thread; thread = thread->next) {
		if (clock_of(thread->id) == clock && find(thread->id)) {
			const ProcessorTime time = thread_time(thread->handle);
			return time.user_ns + time.system_ns;
		}
	}

	return -1;
}

} // namespace

// Clocks

int clock_gettime(clockid_t clock, struct timespec *now)
{
	const int64_t ns = is_clock(clock) ? clock_ns(clock) : thread_clock_ns(clock);

	if (ns < 0) {
		return fail(EINVAL);
	}

	*now = to_timespec(ns);
	return 0;
}

int clock_getres(clockid_t clock, struct timespec *resolution)
{
	if (!is_clock(clock) && thread_clock_ns(clock) < 0) {
		return fail(EINVAL);
	}

	int64_t ns = 100;

	if (clock == CLOCK_MONOTONIC) {
		LARGE_INTEGER frequency;
		QueryPerformanceFrequency(&frequency);
		ns = std::max<int64_t>(1, NS_PER_S / frequency.QuadPart);

	} else if (clock != CLOCK_REALTIME) {
		// Windows charges processor time in ticks
		DWORD adjustment;
		DWORD increment;
		BOOL disabled;
		GetSystemTimeAdjustment(&adjustment, &increment, &disabled);
		ns = static_cast<int64_t>(increment) * 100;
	}

	if (resolution) {
		*resolution = to_timespec(ns);
	}

	return 0;
}

int clock_settime(clockid_t clock, const struct timespec *now)
{
	// A flight simulation does not set the clock of the computer, whatever its privileges are
	return fail(clock == CLOCK_REALTIME && is_valid(now) ? EPERM : EINVAL);
}

int pthread_getcpuclockid(pthread_t id, clockid_t *clock)
{
	const LockGuard guard(threads_lock);

	if (!find(id)) {
		return ESRCH;
	}

	*clock = clock_of(id);
	return 0;
}

int px4_posix_gettimeofday(struct timeval *now)
{
	*now = to_timeval(clock_ns(CLOCK_REALTIME));
	return 0;
}

// Processor time

clock_t px4_posix_clock(void) { return clock_ns(CLOCK_PROCESS_CPUTIME_ID) / (NS_PER_S / CLOCKS_PER_SEC); }

namespace px4_posix
{

void add_child_time(HANDLE process)
{
	const ProcessorTime time = process_time(process);
	children_user_ns += time.user_ns;
	children_system_ns += time.system_ns;
}

} // namespace px4_posix

clock_t times(struct tms *used)
{
	constexpr int64_t NS_PER_TICK = NS_PER_S / CLOCKS_PER_SEC; // sysconf(_SC_CLK_TCK) is CLOCKS_PER_SEC
	const ProcessorTime own = process_time(GetCurrentProcess());
	used->tms_utime = own.user_ns / NS_PER_TICK;
	used->tms_stime = own.system_ns / NS_PER_TICK;
	used->tms_cutime = children_user_ns / NS_PER_TICK;
	used->tms_cstime = children_system_ns / NS_PER_TICK;
	return clock_ns(CLOCK_MONOTONIC) / NS_PER_TICK;
}

// Limits

int getrlimit(int resource, struct rlimit *limit)
{
	limit->rlim_cur = RLIM_INFINITY;

	switch (resource) {
	case RLIMIT_CORE: // whether Windows keeps a dump of a crash is up to its settings
	case RLIMIT_CPU:
	case RLIMIT_DATA:
	case RLIMIT_FSIZE:
		break;

	case RLIMIT_AS: {
			SYSTEM_INFO info;
			GetSystemInfo(&info);
			limit->rlim_cur = reinterpret_cast<uintptr_t>(info.lpMaximumApplicationAddress);
			break;
		}

	case RLIMIT_NOFILE:
		limit->rlim_cur = OPEN_MAX;
		break;

	case RLIMIT_STACK: { // of the main thread
			const auto *image = reinterpret_cast<const char *>(GetModuleHandleW(nullptr));
			const auto *dos = reinterpret_cast<const IMAGE_DOS_HEADER *>(image);
			limit->rlim_cur = reinterpret_cast<const IMAGE_NT_HEADERS *>(image + dos->e_lfanew)->OptionalHeader.SizeOfStackReserve;
			break;
		}

	default:
		return fail(EINVAL);
	}

	limit->rlim_max = limit->rlim_cur;
	return 0;
}

int setrlimit(int resource, const struct rlimit *limit)
{
	struct rlimit present;

	if (getrlimit(resource, &present) != 0 || limit->rlim_cur > limit->rlim_max) {
		return fail(EINVAL);
	}

	if (limit->rlim_max > present.rlim_max) {
		return fail(EPERM);
	}

	// Windows has no lower limit that a process could give itself
	return limit->rlim_cur == present.rlim_cur && limit->rlim_max == present.rlim_max ? 0 : fail(EINVAL);
}

// Sleeps

int clock_nanosleep(clockid_t clock, int flags, const struct timespec *request, struct timespec *remaining)
{
	if (clock == CLOCK_PROCESS_CPUTIME_ID) {
		return ENOTSUP;
	}

	const bool absolute = flags & TIMER_ABSTIME;

	if (!can_wait_for(clock) || !is_valid(request) || (request->tv_sec < 0 && !absolute)) {
		return EINVAL;
	}

	// Setting the clock does not change how long a relative sleep takes
	const Deadline time = deadline_at(clock, *request);
	const Deadline deadline = absolute ? time : deadline_after(time.ns);
	pthread_testcancel();

	if (wait_for(nullptr, 0, deadline, Restart::never) == WAIT_TIMED_OUT) {
		return 0;
	}

	pthread_testcancel();

	if (!absolute && remaining) {
		*remaining = to_timespec(std::max<int64_t>(0, deadline.ns - clock_ns(CLOCK_MONOTONIC)));
	}

	return EINTR;
}

int nanosleep(const struct timespec *request, struct timespec *remaining)
{
	const int error = clock_nanosleep(CLOCK_MONOTONIC, 0, request, remaining);
	return error ? fail(error) : 0;
}

int usleep(unsigned int microseconds)
{
	const struct timespec request = to_timespec(microseconds * static_cast<int64_t>(1000));
	return nanosleep(&request, nullptr);
}

unsigned int sleep(unsigned int seconds)
{
	const struct timespec request = to_timespec(seconds * NS_PER_S);
	struct timespec remaining {};

	if (nanosleep(&request, &remaining) == 0) {
		return 0;
	}

	return static_cast<unsigned int>(remaining.tv_sec + (remaining.tv_nsec > 0));
}

#ifdef __MINGW32__

// winpthreads has these names since mingw-w64 14, and libstdc++ of GCC 16 calls them. struct _timespec64
// is struct timespec

extern "C" int clock_gettime64(clockid_t clock, struct _timespec64 *now)
{
	return clock_gettime(clock, reinterpret_cast<struct timespec *>(now));
}

extern "C" int nanosleep64(const struct _timespec64 *request, struct _timespec64 *remaining)
{
	return nanosleep(reinterpret_cast<const struct timespec *>(request), reinterpret_cast<struct timespec *>(remaining));
}

extern "C" int pthread_cond_timedwait64(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct _timespec64 *deadline)
{
	return pthread_cond_timedwait(cond, mutex, reinterpret_cast<const struct timespec *>(deadline));
}

#endif
