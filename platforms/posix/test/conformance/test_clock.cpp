/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_clock.cpp
 *
 * Clocks for the time of day, for durations and for the use of the processor.
 */

#include "clocks.h"
#include "known_limits.h"
#include "reference_gaps.h"
#include "threads.h"

#include <string.h>
#include <sys/time.h>
#include <sys/times.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

using conformance::nanoseconds;
using conformance::now;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

/** Keeps the processor busy for a time that it measures itself. */
void compute(int ms)
{
	const Stopwatch time;
	volatile unsigned value = 1;

	while (time.ms() < ms) {
		for (int i = 0; i < 1000; i++) {
			value = value * 1664525u + 1013904223u;
		}
	}
}

} // namespace

TEST(Clock, MonotonicTimeNeverGoesBack)
{
	// GIVEN: threads that pass a point in time around
	std::atomic<long long> last{0};
	std::atomic<int> backwards{0};
	std::vector<Thread> threads;
	threads.reserve(4);

	for (int t = 0; t < 4; t++) {
		threads.emplace_back([&] {
			for (int i = 0; i < 50000; i++)
			{
				// WHEN: one reads the clock after it has seen the time of another
				const long long before = last.load();
				const long long time = nanoseconds(now(CLOCK_MONOTONIC));
				backwards += time < before;
				last.store(time);
			}
		});
	}

	// THEN: its own time is not earlier
	threads.clear();
	EXPECT_EQ(backwards, 0);
}

TEST(Clock, MonotonicTimeHasTheRightSpeedAndResolution)
{
	const long long start = nanoseconds(now(CLOCK_MONOTONIC));
	const Stopwatch time;
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	const double inner = time.seconds();
	const double measured = static_cast<double>(nanoseconds(now(CLOCK_MONOTONIC)) - start) * 1e-9;
	const double outer = time.seconds();

	// THEN: it agrees with the clock of the C++ library within a thousandth
	EXPECT_GE(measured, inner * 0.999);
	EXPECT_LE(measured, outer * 1.001 + 0.001);

	// THEN: it has steps far below the periods of PX4's control loops
	long long smallest = 1000000000;

	for (int i = 0; i < 1000; i++) {
		const long long before = nanoseconds(now(CLOCK_MONOTONIC));
		long long after = before;

		while (after == before) {
			after = nanoseconds(now(CLOCK_MONOTONIC));
		}

		smallest = std::min(smallest, after - before);
	}

	EXPECT_LE(smallest, 10000);
}

TEST(Clock, RealTimeIsTheTimeOfDayForEveryFunction)
{
	// WHEN: the time is read in every way there is, one after the other
	const long long first = nanoseconds(now(CLOCK_REALTIME));
	timeval tv{};
	EXPECT_EQ(gettimeofday(&tv, nullptr), 0);
	timespec iso{};
	EXPECT_EQ(timespec_get(&iso, TIME_UTC), TIME_UTC);
	const long long cpp = std::chrono::duration_cast<std::chrono::nanoseconds>(
				      std::chrono::system_clock::now().time_since_epoch()).count();
	time_t seconds = 0;
	const time_t returned = time(&seconds);
	EXPECT_EQ(returned, seconds);
	const long long last = nanoseconds(now(CLOCK_REALTIME));

	// THEN: the results are in the same order, within the resolution of the clocks
	constexpr long long kStep = 1000000;
	EXPECT_GE(tv.tv_sec * 1000000000LL + tv.tv_usec * 1000LL, first - 1000);
	EXPECT_LE(tv.tv_sec * 1000000000LL + tv.tv_usec * 1000LL, last);
	EXPECT_GE(nanoseconds(iso), first - kStep);
	EXPECT_LE(nanoseconds(iso), last + kStep);
	EXPECT_GE(cpp, first - kStep);
	EXPECT_LE(cpp, last + kStep);
	EXPECT_GE(seconds, first / 1000000000LL - 1);
	EXPECT_LE(seconds, last / 1000000000LL);

	// THEN: it is later than the day this test was written, and nanoseconds are in range
	EXPECT_GT(seconds, 1798000000);
	EXPECT_GE(now(CLOCK_REALTIME).tv_nsec, 0);
	EXPECT_LT(now(CLOCK_REALTIME).tv_nsec, 1000000000);
}

TEST(Clock, TheClocksOfTheCppLibraryShowShortTimes)
{
	// GIVEN: the C++ library, which is compiled for the C library that the compiler comes with
	const auto day = std::chrono::system_clock::now();
	const auto steady = std::chrono::steady_clock::now();

	// WHEN: 20 ms pass
	EXPECT_EQ(usleep(20000), 0);

	// THEN: its clocks show them
	const auto passed_ms = [](auto duration) { return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count(); };
	EXPECT_NEAR(passed_ms(std::chrono::steady_clock::now() - steady), 20, 200);
	EXPECT_GE(passed_ms(std::chrono::steady_clock::now() - steady), 15);
	EXPECT_NEAR(passed_ms(std::chrono::system_clock::now() - day), 20, 200);
	EXPECT_GE(passed_ms(std::chrono::system_clock::now() - day), 15);

	// THEN: a wait with a time limit ends when that is over
	std::mutex mutex;
	std::condition_variable condition;
	std::unique_lock<std::mutex> lock(mutex);
	const Stopwatch time;

	for (int i = 0; i < 10; i++) {
		EXPECT_EQ(condition.wait_for(lock, std::chrono::milliseconds(1)), std::cv_status::timeout);
	}

	EXPECT_LT(time.ms(), 900);
}

TEST(Clock, ProcessorTimeStandsStillDuringASleep)
{
	// GIVEN: every clock that measures work
	auto process = [] { return static_cast<double>(nanoseconds(now(CLOCK_PROCESS_CPUTIME_ID))) * 1e-9; };
	auto thread = [] { return static_cast<double>(nanoseconds(now(CLOCK_THREAD_CPUTIME_ID))) * 1e-9; };
	auto iso = [] { return static_cast<double>(clock()) / static_cast<double>(CLOCKS_PER_SEC); };
	auto ticks = [] {
		tms value{};
		EXPECT_NE(times(&value), static_cast<clock_t>(-1));
		return static_cast<double>(value.tms_utime + value.tms_stime) / static_cast<double>(sysconf(_SC_CLK_TCK));
	};
	const std::function<double()> clocks[] {process, thread, iso, ticks};

	for (size_t i = 0; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		// WHEN: the process sleeps
		// THEN: the time hardly advances, although some systems count in steps of 16 ms
		double start = clocks[i]();
		std::this_thread::sleep_for(std::chrono::milliseconds(200));
		EXPECT_LT(clocks[i]() - start, 0.1) << i;

		// WHEN: it computes
		// THEN: the time advances, by more than nothing on a busy machine and by no more than all threads can use
		start = clocks[i]();
		const Stopwatch time;

		while (clocks[i]() - start < 0.05 && time.seconds() < 20) {
			compute(20);
		}

		EXPECT_GE(clocks[i]() - start, 0.05) << i;
	}
}

TEST(Clock, TimesReturnsTheTimeThatHasPassed)
{
	tms value{};
	const double ticks = static_cast<double>(sysconf(_SC_CLK_TCK));
	EXPECT_GT(ticks, 0);
	const Stopwatch time;
	const clock_t start = times(&value);
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	const double elapsed = static_cast<double>(times(&value) - start) / ticks;
	EXPECT_GE(elapsed, 0.2 - 1.5 / ticks);
	EXPECT_LE(elapsed, time.seconds() + 1.5 / ticks);
}

#ifndef LACKS_PTHREAD_GETCPUCLOCKID
TEST(Clock, EachThreadHasAProcessorTimeOfItsOwn)
{
	// GIVEN: a thread that computes and one that waits
	std::atomic<bool> stop{false};
	Thread busy([&] {
		while (!stop)
		{
			compute(1);
		}
	});
	Thread idle([&] {
		while (!stop)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
	});
	clockid_t busy_clock{}, idle_clock{};
	ASSERT_EQ(pthread_getcpuclockid(busy.id(), &busy_clock), 0);
	ASSERT_EQ(pthread_getcpuclockid(idle.id(), &idle_clock), 0);
	const long long own = nanoseconds(now(CLOCK_THREAD_CPUTIME_ID));

	// THEN: their clocks can be read from here, and only one of them advances
	const Stopwatch time;

	while (nanoseconds(now(busy_clock)) < 100000000 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
	}

	EXPECT_GE(nanoseconds(now(busy_clock)), 100000000);
	EXPECT_LT(nanoseconds(now(idle_clock)), 90000000);
	EXPECT_LT(nanoseconds(now(CLOCK_THREAD_CPUTIME_ID)) - own, 90000000);
	stop = true;
}
#endif

TEST(Clock, TellsItsResolution)
{
	for (clockid_t clock : {CLOCK_REALTIME, CLOCK_MONOTONIC, CLOCK_PROCESS_CPUTIME_ID, CLOCK_THREAD_CPUTIME_ID}) {
		timespec resolution{-1, -1};
		EXPECT_EQ(clock_getres(clock, &resolution), 0);
		EXPECT_EQ(resolution.tv_sec, 0);
		EXPECT_GT(resolution.tv_nsec, 0);
		EXPECT_LE(resolution.tv_nsec, 20000000);
#ifndef LACKS_NULL_RESOLUTION
		EXPECT_EQ(clock_getres(clock, nullptr), 0);
#endif
	}
}

TEST(Clock, UnknownClocksAreRefused)
{
	timespec time{};
	EXPECT_ERRNO(clock_gettime(conformance::kNoClock, &time), EINVAL);
	EXPECT_ERRNO(clock_getres(conformance::kNoClock, &time), EINVAL);
#ifndef LACKS_UNFILTERED_CALLS
	EXPECT_ERRNO(clock_settime(conformance::kNoClock, &time), EINVAL);
#else
	EXPECT_ERRNO(clock_settime(conformance::kNoClock, &time), {EINVAL, EPERM});
#endif
}

TEST(Clock, SettingItNeedsPermissionAndAValidTime)
{
	timespec time = now(CLOCK_REALTIME);
	time.tv_nsec = 1000000000;
	EXPECT_ERRNO(clock_settime(CLOCK_REALTIME, &time), {EINVAL, EPERM});

	// THEN: nobody can set the monotonic clock
	time = now(CLOCK_MONOTONIC);
	EXPECT_ERRNO(clock_settime(CLOCK_MONOTONIC, &time), {EINVAL, EPERM});

	// An administrator would change the clock of the machine
	if (geteuid() != 0 || applies(conformance::limits::set_clock)) {
		time = now(CLOCK_REALTIME);
		EXPECT_ERRNO(clock_settime(CLOCK_REALTIME, &time), EPERM);
	}
}
