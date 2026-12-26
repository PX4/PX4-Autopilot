/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_rwlock.cpp
 *
 * Read-write locks.
 */

#include "clocks.h"
#include "reference_gaps.h"
#include "threads.h"

#include <atomic>

using conformance::in_ms;
using conformance::reached;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

struct Lock {
	Lock() { EXPECT_EQ(pthread_rwlock_init(&value, nullptr), 0); }
	~Lock() { EXPECT_EQ(pthread_rwlock_destroy(&value), 0); }
	operator pthread_rwlock_t *() { return &value; }
	pthread_rwlock_t value;
};

/** What another thread gets from an attempt. It gives the lock back if it was successful. */
int elsewhere(pthread_rwlock_t *lock, int (*attempt)(pthread_rwlock_t *lock))
{
	int result = -1;
	Thread([&] {
		result = attempt(lock);

		if (result == 0)
		{
			EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
		}
	}).join();
	return result;
}

} // namespace

TEST(RwLock, SharesReadersAndExcludesWriters)
{
	Lock lock;

	// WHEN: this thread reads
	EXPECT_EQ(pthread_rwlock_rdlock(lock), 0);

	// THEN: others can read but not write
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_tryrdlock), 0);
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_rdlock), 0);
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_trywrlock), EBUSY);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);

	// WHEN: this thread writes
	EXPECT_EQ(pthread_rwlock_wrlock(lock), 0);

	// THEN: others can do neither
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_tryrdlock), EBUSY);
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_trywrlock), EBUSY);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	EXPECT_EQ(elsewhere(lock, pthread_rwlock_trywrlock), 0);
}

TEST(RwLock, CountsTheReadersOfOneThread)
{
	Lock lock;

	for (int i = 0; i < 3; i++) {
		EXPECT_EQ(pthread_rwlock_rdlock(lock), 0);
	}

	for (int i = 0; i < 3; i++) {
		EXPECT_EQ(elsewhere(lock, pthread_rwlock_trywrlock), EBUSY);
		EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	}

	EXPECT_EQ(elsewhere(lock, pthread_rwlock_trywrlock), 0);
}

TEST(RwLock, TellsAWriterThatItWaitsForItself)
{
	Lock lock;
	EXPECT_EQ(pthread_rwlock_wrlock(lock), 0);
	EXPECT_EQ(pthread_rwlock_wrlock(lock), EDEADLK);
	EXPECT_EQ(pthread_rwlock_rdlock(lock), EDEADLK);
#ifndef LACKS_RWLOCK_EBUSY
	EXPECT_EQ(pthread_rwlock_trywrlock(lock), EBUSY);
	EXPECT_EQ(pthread_rwlock_tryrdlock(lock), EBUSY);
#endif
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
}

TEST(RwLock, WakesThoseWhoWait)
{
	Lock lock;
	std::atomic<int> readers{0}, writers{0};

	// WHEN: readers wait for a writer
	EXPECT_EQ(pthread_rwlock_wrlock(lock), 0);
	std::vector<Thread> threads;
	threads.reserve(5);

	for (int i = 0; i < 5; i++) {
		threads.emplace_back([&] {
			EXPECT_EQ(pthread_rwlock_rdlock(lock), 0);
			readers++;
			const Stopwatch time;

			// THEN: all of them get the lock together
			while (readers < 5 && time.seconds() < 20)
			{
				std::this_thread::yield();
			}

			EXPECT_EQ(readers, 5);
			EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
		});
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(30));
	EXPECT_EQ(readers, 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	threads.clear();

	// WHEN: a writer waits for two readers
	EXPECT_EQ(pthread_rwlock_rdlock(lock), 0);
	EXPECT_EQ(pthread_rwlock_rdlock(lock), 0);
	Thread writer([&] {
		EXPECT_EQ(pthread_rwlock_wrlock(lock), 0);
		writers++;
		EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_EQ(writers, 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);

	// THEN: it goes on after the last one
	writer.join();
	EXPECT_EQ(writers, 1);
}

TEST(RwLock, NeverShowsHalfAChange)
{
	// GIVEN: two numbers that writers change together, and a lock that needs no initialisation call
	static pthread_rwlock_t lock = PTHREAD_RWLOCK_INITIALIZER;
	static long first, second;
	first = second = 0;
	std::atomic<int> torn{0};
	std::vector<Thread> threads;

	for (int t = 0; t < 6; t++) {
		const bool writes = t < 2;
		threads.emplace_back([&torn, writes] {
			for (int i = 0; i < 3000; i++)
			{
				if (writes) {
					EXPECT_EQ(pthread_rwlock_wrlock(&lock), 0);
					first++;
					second++;

				} else {
					EXPECT_EQ(pthread_rwlock_rdlock(&lock), 0);
					torn += first != second;
				}

				EXPECT_EQ(pthread_rwlock_unlock(&lock), 0);
			}
		});
	}

	threads.clear();
	EXPECT_EQ(torn, 0);
	EXPECT_EQ(first, 2 * 3000);
	EXPECT_EQ(pthread_rwlock_destroy(&lock), 0);
}

TEST(RwLock, TakesAttributes)
{
	pthread_rwlockattr_t attributes;
	ASSERT_EQ(pthread_rwlockattr_init(&attributes), 0);
	pthread_rwlock_t lock;
	ASSERT_EQ(pthread_rwlock_init(&lock, &attributes), 0);
	EXPECT_EQ(pthread_rwlockattr_destroy(&attributes), 0);
	EXPECT_EQ(pthread_rwlock_wrlock(&lock), 0);
	EXPECT_EQ(pthread_rwlock_unlock(&lock), 0);
	EXPECT_EQ(pthread_rwlock_destroy(&lock), 0);
}

#ifndef LACKS_TIMED_LOCKS

namespace
{

struct TimedLock {
	const char *name;
	clockid_t clock;
	int (*read)(pthread_rwlock_t *lock, const timespec *deadline);
	int (*write)(pthread_rwlock_t *lock, const timespec *deadline);
};

template<clockid_t clock>
int read_until(pthread_rwlock_t *lock, const timespec *deadline)
{
	return pthread_rwlock_clockrdlock(lock, clock, deadline);
}

template<clockid_t clock>
int write_until(pthread_rwlock_t *lock, const timespec *deadline)
{
	return pthread_rwlock_clockwrlock(lock, clock, deadline);
}

const TimedLock timed_locks[] {
	{"Timed", CLOCK_REALTIME, pthread_rwlock_timedrdlock, pthread_rwlock_timedwrlock},
	{"ClockRealtime", CLOCK_REALTIME, read_until<CLOCK_REALTIME>, write_until<CLOCK_REALTIME>},
	{"ClockMonotonic", CLOCK_MONOTONIC, read_until<CLOCK_MONOTONIC>, write_until<CLOCK_MONOTONIC>},
};

std::string timed_lock_name(const testing::TestParamInfo<TimedLock> &lock) { return lock.param.name; }

} // namespace

class RwLockTimeout : public testing::TestWithParam<TimedLock>
{
};

TEST_P(RwLockTimeout, GivesUpAtTheDeadlineButNeverBefore)
{
	const TimedLock &timed = GetParam();
	Lock lock;
	std::atomic<int> state{0};

	// GIVEN: a writer in another thread
	Thread owner([&] {
		EXPECT_EQ(pthread_rwlock_wrlock(lock), 0);
		state = 1;

		while (state != 2)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	});

	while (state != 1) {
		std::this_thread::yield();
	}

	for (const auto attempt : {timed.read, timed.write}) {
		for (double ms : {0.5, 3., 20.}) {
			const timespec deadline = in_ms(timed.clock, ms);
			const Stopwatch time;
			EXPECT_EQ(attempt(lock, &deadline), ETIMEDOUT);
			EXPECT_TRUE(reached(timed.clock, deadline)) << ms;
			EXPECT_LT(time.ms(), 2000);
		}

		const timespec past = in_ms(timed.clock, -1000);
		EXPECT_EQ(attempt(lock, &past), ETIMEDOUT);

		for (long wrong : {-1L, 1000000000L}) {
			timespec invalid = in_ms(timed.clock, 1000);
			invalid.tv_nsec = wrong;
			EXPECT_EQ(attempt(lock, &invalid), EINVAL);
		}
	}

	// WHEN: the writer gives the lock back
	state = 2;
	owner.join();

	// THEN: the time does not matter
	const timespec past = in_ms(timed.clock, -1000);
	EXPECT_EQ(timed.read(lock, &past), 0);
	EXPECT_EQ(timed.read(lock, &past), 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
	EXPECT_EQ(timed.write(lock, &past), 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
}

INSTANTIATE_TEST_SUITE_P(RwLock, RwLockTimeout, testing::ValuesIn(timed_locks), timed_lock_name);

TEST(RwLock, ClockVariantsRefuseOtherClocks)
{
	Lock lock;
	const timespec deadline = in_ms(CLOCK_MONOTONIC, 1000);
	EXPECT_EQ(pthread_rwlock_clockrdlock(lock, CLOCK_PROCESS_CPUTIME_ID, &deadline), EINVAL);
	EXPECT_EQ(pthread_rwlock_clockwrlock(lock, conformance::kNoClock, &deadline), EINVAL);
	EXPECT_EQ(pthread_rwlock_trywrlock(lock), 0);
	EXPECT_EQ(pthread_rwlock_unlock(lock), 0);
}

#endif // LACKS_TIMED_LOCKS
