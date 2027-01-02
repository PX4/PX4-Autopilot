/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_semaphore.cpp
 *
 * Unnamed semaphores.
 */

#include "clocks.h"
#include "known_limits.h"
#include "reference_gaps.h"
#include "threads.h"

#include <limits.h>
#include <semaphore.h>
#include <string.h>

#include <atomic>

#ifndef LACKS_UNNAMED_SEMAPHORES

using conformance::in_ms;
using conformance::reached;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

struct Semaphore {
	explicit Semaphore(unsigned count) { EXPECT_EQ(sem_init(&value, 0, count), 0); }
	~Semaphore() { EXPECT_EQ(sem_destroy(&value), 0); }
	operator sem_t *() { return &value; }
	sem_t value;
};

int count_of(Semaphore &semaphore)
{
	int count = -1;
	EXPECT_EQ(sem_getvalue(semaphore, &count), 0);
	return count;
}

} // namespace

TEST(Semaphore, CountsPostsAndWaits)
{
	// GIVEN: a semaphore with two units
	Semaphore semaphore(2);
	EXPECT_EQ(count_of(semaphore), 2);

	// WHEN: both are taken
	EXPECT_EQ(sem_wait(semaphore), 0);
	EXPECT_EQ(sem_trywait(semaphore), 0);
	EXPECT_EQ(count_of(semaphore), 0);

	// THEN: there is no third one
	EXPECT_ERRNO(sem_trywait(semaphore), EAGAIN);
	EXPECT_EQ(count_of(semaphore), 0);

	// WHEN: units come back
	EXPECT_EQ(sem_post(semaphore), 0);
	EXPECT_EQ(sem_post(semaphore), 0);
	EXPECT_EQ(sem_post(semaphore), 0);
	EXPECT_EQ(count_of(semaphore), 3);
}

TEST(Semaphore, HasAnUpperLimit)
{
	sem_t value;
	static_assert(SEM_VALUE_MAX >= 32767, "the minimum of POSIX");
	EXPECT_ERRNO(sem_init(&value, 0, static_cast<unsigned>(SEM_VALUE_MAX) + 1), EINVAL);

	Semaphore semaphore(SEM_VALUE_MAX);
	EXPECT_EQ(count_of(semaphore), SEM_VALUE_MAX);
	EXPECT_ERRNO(sem_post(semaphore), EOVERFLOW);
	EXPECT_EQ(count_of(semaphore), SEM_VALUE_MAX);
	EXPECT_EQ(sem_trywait(semaphore), 0);
	EXPECT_EQ(sem_post(semaphore), 0);
}

TEST(Semaphore, WaitBlocksUntilAPost)
{
	Semaphore semaphore(0);
	std::atomic<bool> posted{false};
	Thread other([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		posted = true;
		EXPECT_EQ(sem_post(semaphore), 0);
	});
	EXPECT_EQ(sem_wait(semaphore), 0);
	EXPECT_TRUE(posted);
}

TEST(Semaphore, EachPostLetsOneThreadPass)
{
	// GIVEN: more threads than units
	constexpr int kThreads = 10;
	Semaphore semaphore(0);
	std::atomic<int> passed{0};
	std::vector<Thread> threads;
	threads.reserve(kThreads);

	for (int i = 0; i < kThreads; i++) {
		threads.emplace_back([&] {
			EXPECT_EQ(sem_wait(semaphore), 0);
			passed++;
		});
	}

	// WHEN: units arrive one by one
	for (int i = 1; i <= kThreads; i++) {
		EXPECT_EQ(sem_post(semaphore), 0);
		const Stopwatch time;

		while (passed < i && time.seconds() < 20) {
			std::this_thread::yield();
		}

		// THEN: exactly as many threads have passed
		EXPECT_EQ(passed, i);
	}
}

TEST(Semaphore, NoUnitIsLostOrInvented)
{
	// GIVEN: four producers and four consumers, half of whom give up now and then
	constexpr int kUnits = 5000;
	Semaphore semaphore(0);
	std::atomic<int> taken{0};
	std::vector<Thread> threads;

	for (int t = 0; t < 4; t++) {
		threads.emplace_back([&] {
			for (int i = 0; i < kUnits; i++)
			{
				EXPECT_EQ(sem_post(semaphore), 0);
			}
		});
		threads.emplace_back([ &, t] {
			for (int i = 0; i < kUnits;)
			{
				const timespec soon = in_ms(CLOCK_REALTIME, 0.1);

				if ((t % 2 ? sem_timedwait(semaphore, &soon) : sem_wait(semaphore)) == 0) {
					taken++;
					i++;

				} else {
					EXPECT_EQ(errno, ETIMEDOUT);
				}
			}
		});
	}

	threads.clear();
	EXPECT_EQ(taken, 4 * kUnits);
	EXPECT_EQ(count_of(semaphore), 0);
}

TEST(Semaphore, CanBeDestroyedAsSoonAsAWaitReturns)
{
	// GIVEN: a semaphore for one answer, whose owner frees it after the wait, as px4_poll() does
	for (int i = 0; i < 1000; i++) {
		sem_t *const semaphore = new sem_t;
		ASSERT_EQ(sem_init(semaphore, 0, 0), 0);
		Thread answer([semaphore] { EXPECT_EQ(sem_post(semaphore), 0); });

		// WHEN: the thread that posts may still be in the call
		EXPECT_EQ(sem_wait(semaphore), 0);
		EXPECT_EQ(sem_destroy(semaphore), 0);
		memset(static_cast<void *>(semaphore), 0xa5, sizeof(*semaphore));
		delete semaphore;
	}
}

TEST(Semaphore, CanBeSharedBetweenProcesses)
{
	sem_t semaphore;

	if (applies(conformance::limits::process_shared)) {
		EXPECT_ERRNO(sem_init(&semaphore, 1, 1), ENOSYS);
		return;
	}

	EXPECT_EQ(sem_init(&semaphore, 1, 1), 0);
	EXPECT_EQ(sem_wait(&semaphore), 0);
	EXPECT_EQ(sem_destroy(&semaphore), 0);
}

namespace
{

struct TimedWait {
	const char *name;
	clockid_t clock;
	int (*wait)(sem_t *semaphore, const timespec *deadline);
};

const TimedWait timed_waits[] {
	{"Timedwait", CLOCK_REALTIME, sem_timedwait},
#ifndef LACKS_SEM_CLOCKWAIT
	{"ClockwaitRealtime", CLOCK_REALTIME, [](sem_t * s, const timespec * t) { return sem_clockwait(s, CLOCK_REALTIME, t); }},
	{"ClockwaitMonotonic", CLOCK_MONOTONIC, [](sem_t * s, const timespec * t) { return sem_clockwait(s, CLOCK_MONOTONIC, t); }},
#endif
};

std::string timed_wait_name(const testing::TestParamInfo<TimedWait> &wait) { return wait.param.name; }

} // namespace

class SemaphoreTimeout : public testing::TestWithParam<TimedWait>
{
};

TEST_P(SemaphoreTimeout, GivesUpAtTheDeadlineButNeverBefore)
{
	const auto [name, clock, wait] = GetParam();
	Semaphore semaphore(0);

	for (double ms : {0.1, 1., 2.5, 7., 16., 30.}) {
		for (int i = 0; i < 5; i++) {
			const timespec deadline = in_ms(clock, ms);
			const Stopwatch time;
			EXPECT_ERRNO(wait(semaphore, &deadline), ETIMEDOUT);
			EXPECT_TRUE(reached(clock, deadline)) << ms;
			EXPECT_LT(time.ms(), 2000);
		}
	}

	const timespec past = in_ms(clock, -1000);
	EXPECT_ERRNO(wait(semaphore, &past), ETIMEDOUT);
	EXPECT_EQ(count_of(semaphore), 0);

	for (long wrong : {-1L, 1000000000L}) {
		timespec invalid = in_ms(clock, 1000);
		invalid.tv_nsec = wrong;
		EXPECT_ERRNO(wait(semaphore, &invalid), EINVAL);
	}

	// WHEN: a unit is there
	// THEN: the time does not matter
	EXPECT_EQ(sem_post(semaphore), 0);
	EXPECT_EQ(wait(semaphore, &past), 0);

	// WHEN: a unit arrives during the wait
	Thread other([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
		EXPECT_EQ(sem_post(semaphore), 0);
	});
	const timespec deadline = in_ms(clock, 10000);
	EXPECT_EQ(wait(semaphore, &deadline), 0);
	EXPECT_FALSE(reached(clock, deadline));
}

INSTANTIATE_TEST_SUITE_P(Semaphore, SemaphoreTimeout, testing::ValuesIn(timed_waits), timed_wait_name);

#ifndef LACKS_SEM_CLOCKWAIT
TEST(Semaphore, ClockwaitRefusesOtherClocks)
{
	Semaphore semaphore(0);
	const timespec deadline = in_ms(CLOCK_MONOTONIC, 1000);
	EXPECT_ERRNO(sem_clockwait(semaphore, CLOCK_PROCESS_CPUTIME_ID, &deadline), EINVAL);
	EXPECT_ERRNO(sem_clockwait(semaphore, conformance::kNoClock, &deadline), EINVAL);
}
#endif

#endif // LACKS_UNNAMED_SEMAPHORES

#ifndef LACKS_UNNAMED_SEMAPHORES
TEST(Semaphore, WakesItsOwnThreadAmongMany)
{
	// GIVEN: 64 semaphores, and a thread that waits for each of them
	constexpr int kCount = 64;
	static sem_t semaphores[kCount];
	std::atomic<int> passed{0};
	std::vector<Thread> threads;

	for (int i = 0; i < kCount; i++) {
		ASSERT_EQ(sem_init(&semaphores[i], 0, 0), 0);
		threads.emplace_back([&passed, i] {
			EXPECT_EQ(sem_wait(&semaphores[i]), 0);
			passed++;
		});
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	EXPECT_EQ(passed, 0);

	// WHEN: they are posted one after the other, the last one first
	for (int i = kCount - 1; i >= 0; i--) {
		EXPECT_EQ(sem_post(&semaphores[i]), 0);

		// THEN: that thread goes on and nobody else
		threads[i].join();
		EXPECT_EQ(passed, kCount - i);
		EXPECT_EQ(sem_destroy(&semaphores[i]), 0);
	}
}
#endif
