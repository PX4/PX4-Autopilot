/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_sleep.cpp
 *
 * Sleeping: never too short, whatever the length, the function and the clock.
 */

#include "clocks.h"
#include "reference_gaps.h"
#include "threads.h"

#include <algorithm>
#include <atomic>

using conformance::from_nanoseconds;
using conformance::in_ms;
using conformance::reached;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

int sleep_with_nanosleep(double ms)
{
	const timespec time = from_nanoseconds(static_cast<long long>(ms * 1e6));
	return nanosleep(&time, nullptr);
}

int sleep_with_usleep(double ms)
{
	return usleep(static_cast<useconds_t>(ms * 1e3));
}

#ifndef LACKS_CLOCK_NANOSLEEP
template<clockid_t clock>
int sleep_for(double ms)
{
	const timespec time = from_nanoseconds(static_cast<long long>(ms * 1e6));
	return clock_nanosleep(clock, 0, &time, nullptr);
}

template<clockid_t clock>
int sleep_until(double ms)
{
	const timespec time = in_ms(clock, ms);
	return clock_nanosleep(clock, TIMER_ABSTIME, &time, nullptr);
}
#endif

struct Sleep {
	const char *name;
	int (*call)(double ms);
};

const Sleep sleeps[] {
	{"Nanosleep", sleep_with_nanosleep},
	{"Usleep", sleep_with_usleep},
#ifndef LACKS_CLOCK_NANOSLEEP
	{"ClockNanosleepMonotonic", sleep_for<CLOCK_MONOTONIC>},
	{"ClockNanosleepRealtime", sleep_for<CLOCK_REALTIME>},
	{"ClockNanosleepUntilMonotonic", sleep_until<CLOCK_MONOTONIC>},
	{"ClockNanosleepUntilRealtime", sleep_until<CLOCK_REALTIME>},
#endif
};

std::string sleep_name(const testing::TestParamInfo<Sleep> &sleep) { return sleep.param.name; }

} // namespace

class EverySleep : public testing::TestWithParam<Sleep>
{
};

TEST_P(EverySleep, IsAsLongAsAskedForOrLonger)
{
	// WHEN: the length is that of a fast control loop, of the steps of a simulation, or longer
	for (double ms : {0.001, 0.05, 0.1, 0.25, 0.4, 1., 1.5, 4., 10., 15.7}) {
		for (int i = 0; i < 20; i++) {
			const Stopwatch time;
			EXPECT_EQ(GetParam().call(ms), 0);

			// THEN: it is never shorter
			EXPECT_GE(time.ms(), ms);
			EXPECT_LT(time.ms(), ms + 2000);
		}
	}
}

TEST_P(EverySleep, IsNotRoundedToTheTickOfTheSystem)
{
	// GIVEN: a hundred sleeps of one millisecond
	std::vector<double> lengths;

	for (int i = 0; i < 100; i++) {
		const Stopwatch time;
		EXPECT_EQ(GetParam().call(1), 0);
		lengths.push_back(time.ms());
	}

	// THEN: a quarter of them ends within 12 ms, however busy the machine is. With a tick of 15.6 ms none does
	std::sort(lengths.begin(), lengths.end());
	EXPECT_LT(lengths[25], 12);
	RecordProperty("median_us", static_cast<int>(lengths[50] * 1000));
}

TEST_P(EverySleep, DoesNotDependOnOtherThreads)
{
	// GIVEN: many threads that sleep at the same time for different times
	std::atomic<int> too_short{0}, failed{0};
	std::vector<Thread> threads;
	threads.reserve(30);

	for (int t = 0; t < 30; t++) {
		threads.emplace_back([ &, t] {
			for (int i = 0; i < 20; i++)
			{
				const double ms = 0.2 + (t + i) % 10;
				const Stopwatch time;
				failed += GetParam().call(ms) != 0;
				too_short += time.ms() < ms;
			}
		});
	}

	threads.clear();
	EXPECT_EQ(failed, 0);
	EXPECT_EQ(too_short, 0);
}

INSTANTIATE_TEST_SUITE_P(Sleep, EverySleep, testing::ValuesIn(sleeps), sleep_name);

TEST(Sleep, WholeSecondsPassInSleep)
{
	const Stopwatch time;
	EXPECT_EQ(sleep(1), 0u);
	EXPECT_GE(time.seconds(), 1);
	EXPECT_LT(time.seconds(), 4);
	EXPECT_EQ(sleep(0), 0u);
}

TEST(Sleep, ATimeThatIsNoTimeIsRefused)
{
	const Stopwatch time;
	EXPECT_EQ(sleep_with_nanosleep(0), 0);

	for (const timespec &wrong : {timespec{0, 1000000000}, timespec{5, -1}, timespec{-1, 0}}) {
		EXPECT_ERRNO(nanosleep(&wrong, nullptr), EINVAL);
#ifndef LACKS_CLOCK_NANOSLEEP
		// THEN: this one returns the error
		EXPECT_EQ(clock_nanosleep(CLOCK_MONOTONIC, 0, &wrong, nullptr), EINVAL);
#endif
	}

	EXPECT_LT(time.ms(), 2000);
}

#ifndef LACKS_CLOCK_NANOSLEEP
TEST(Sleep, UntilAPointInThePastReturnsAtOnce)
{
	for (clockid_t clock : {CLOCK_MONOTONIC, CLOCK_REALTIME}) {
		const Stopwatch time;
		const timespec past = in_ms(clock, -5000), epoch{};
		EXPECT_EQ(clock_nanosleep(clock, TIMER_ABSTIME, &past, nullptr), 0);
		EXPECT_EQ(clock_nanosleep(clock, TIMER_ABSTIME, &epoch, nullptr), 0);
		EXPECT_LT(time.ms(), 2000);
	}
}

TEST(Sleep, OnlySomeClocksCanBeSleptOn)
{
	const timespec time{0, 1000};
	EXPECT_EQ(clock_nanosleep(conformance::kNoClock, 0, &time, nullptr), EINVAL);
	EXPECT_EQ(clock_nanosleep(CLOCK_THREAD_CPUTIME_ID, 0, &time, nullptr), EINVAL);

	// THEN: a system may offer the clock of the process, whose time passes while a thread computes
	std::atomic<bool> done{false};
	const conformance::Thread busy([&] { while (!done) {} });
	const timespec computed{0, 20000000};
	timespec before{}, after{};
	EXPECT_EQ(clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &before), 0);
	const int error = clock_nanosleep(CLOCK_PROCESS_CPUTIME_ID, 0, &computed, nullptr);
	EXPECT_EQ(clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &after), 0);
	done = true;

	if (error == 0) {
		EXPECT_GE((after.tv_sec - before.tv_sec) * 1000000000LL + after.tv_nsec - before.tv_nsec, computed.tv_nsec);

	} else {
		EXPECT_EQ(error, ENOTSUP);
	}
}

TEST(Sleep, UntilADeadlineKeepsARate)
{
	// WHEN: a loop sleeps until deadlines that are 2 ms apart, like a simulation that keeps pace
	timespec deadline = in_ms(CLOCK_MONOTONIC, 0);
	const Stopwatch time;

	for (int i = 0; i < 100; i++) {
		deadline = from_nanoseconds(conformance::nanoseconds(deadline) + 2000000);
		EXPECT_EQ(clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr), 0);
		EXPECT_TRUE(reached(CLOCK_MONOTONIC, deadline));
	}

	// THEN: late wake-ups do not add up
	EXPECT_GE(time.ms(), 200 - 0.1);
	EXPECT_LT(time.ms(), 2000);
}
#endif
