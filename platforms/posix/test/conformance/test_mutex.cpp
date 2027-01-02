/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_mutex.cpp
 *
 * Mutexes of every type, with time limits and with owners that die.
 */

#include "clocks.h"
#include "reference_gaps.h"
#include "threads.h"

#include <string.h>

#include <atomic>
#include <mutex>
#include <shared_mutex>

using conformance::in_ms;
using conformance::reached;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

/** A mutex of a given type that is destroyed at the end of the scope. */
struct Mutex {
	explicit Mutex(int type = PTHREAD_MUTEX_DEFAULT, [[maybe_unused]] bool robust = false)
	{
		pthread_mutexattr_t attributes;
		EXPECT_EQ(pthread_mutexattr_init(&attributes), 0);
		EXPECT_EQ(pthread_mutexattr_settype(&attributes, type), 0);
#ifndef LACKS_ROBUST_MUTEX
		EXPECT_EQ(pthread_mutexattr_setrobust(&attributes, robust ? PTHREAD_MUTEX_ROBUST : PTHREAD_MUTEX_STALLED), 0);
#endif
		EXPECT_EQ(pthread_mutex_init(&value, &attributes), 0);
		EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
	}

	~Mutex() { EXPECT_EQ(pthread_mutex_destroy(&value), 0); }

	operator pthread_mutex_t *() { return &value; }

	pthread_mutex_t value;
};

/** What another thread gets from a call. */
int elsewhere(const std::function<int()> &call)
{
	int result = -1;
	Thread([&] { result = call(); }).join();
	return result;
}

constexpr int kTypes[] {PTHREAD_MUTEX_NORMAL, PTHREAD_MUTEX_ERRORCHECK, PTHREAD_MUTEX_RECURSIVE, PTHREAD_MUTEX_DEFAULT};

#ifndef LACKS_ROBUST_MUTEX
int lock_within_a_minute(pthread_mutex_t *mutex)
{
	const timespec deadline = in_ms(CLOCK_REALTIME, 60000);
	return pthread_mutex_timedlock(mutex, &deadline);
}

int lock_with_a_clock(pthread_mutex_t *mutex)
{
	const timespec deadline = in_ms(CLOCK_MONOTONIC, 60000);
	return pthread_mutex_clocklock(mutex, CLOCK_MONOTONIC, &deadline);
}

/** The functions that lock. The one without waiting comes last: with glibc 2.35 a wait after it hangs. */
constexpr int (*kLocks[])(pthread_mutex_t *) {pthread_mutex_lock, lock_within_a_minute, lock_with_a_clock, pthread_mutex_trylock};
#endif

} // namespace

TEST(Mutex, ExcludesOtherThreads)
{
	for (int type : kTypes) {
		Mutex mutex(type);

		// WHEN: this thread has the mutex
		EXPECT_EQ(pthread_mutex_lock(mutex), 0);

		// THEN: another one does not get it until it is given back
		EXPECT_EQ(elsewhere([&] { return pthread_mutex_trylock(mutex); }), EBUSY);
		EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
		EXPECT_EQ(elsewhere([&] { return pthread_mutex_trylock(mutex) + pthread_mutex_unlock(mutex); }), 0);
	}
}

TEST(Mutex, KeepsEveryUpdateUnderContention)
{
	for (int type : kTypes) {
		// GIVEN: a counter that only one thread may change at a time
		Mutex mutex(type);
		long counter = 0;
		std::atomic<int> inside{0}, violations{0};
		std::vector<Thread> threads;
		threads.reserve(8);

		// WHEN: eight threads change it
		for (int i = 0; i < 8; i++) {
			threads.emplace_back([&] {
				for (int n = 0; n < 5000; n++)
				{
					EXPECT_EQ(pthread_mutex_lock(mutex), 0);
					violations += inside++ != 0;
					counter++;
					inside--;
					EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
				}
			});
		}

		threads.clear();

		// THEN: no change is lost
		EXPECT_EQ(counter, 8 * 5000);
		EXPECT_EQ(violations, 0);
	}
}

TEST(Mutex, StaticallyInitializedOnesWork)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	std::vector<Thread> threads;
	threads.reserve(8);
	static int counter;
	counter = 0;

	// WHEN: several threads use it for the first time at once
	for (int i = 0; i < 8; i++) {
		threads.emplace_back([] {
			for (int n = 0; n < 1000; n++)
			{
				EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
				counter++;
				EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
			}
		});
	}

	threads.clear();
	EXPECT_EQ(counter, 8 * 1000);
	EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
	EXPECT_EQ(pthread_mutex_trylock(&mutex), EBUSY);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
}

TEST(Mutex, AnErrorCheckingOneReportsMisuse)
{
	Mutex mutex(PTHREAD_MUTEX_ERRORCHECK);
	EXPECT_EQ(pthread_mutex_unlock(mutex), EPERM);
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	EXPECT_EQ(pthread_mutex_lock(mutex), EDEADLK);
	EXPECT_EQ(pthread_mutex_trylock(mutex), EBUSY);
	EXPECT_EQ(elsewhere([&] { return pthread_mutex_unlock(mutex); }), EPERM);
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
	EXPECT_EQ(pthread_mutex_unlock(mutex), EPERM);
}

TEST(Mutex, ARecursiveOneCountsItsLocks)
{
	Mutex mutex(PTHREAD_MUTEX_RECURSIVE);
	EXPECT_EQ(pthread_mutex_unlock(mutex), EPERM);

	// WHEN: the owner locks it three times
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	EXPECT_EQ(pthread_mutex_trylock(mutex), 0);
	EXPECT_EQ(elsewhere([&] { return pthread_mutex_unlock(mutex); }), EPERM);

	// THEN: others get it after the third unlock
	for (int i = 0; i < 3; i++) {
		EXPECT_EQ(elsewhere([&] { return pthread_mutex_trylock(mutex); }), EBUSY);
		EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
	}

	EXPECT_EQ(elsewhere([&] { return pthread_mutex_trylock(mutex) + pthread_mutex_unlock(mutex); }), 0);
	EXPECT_EQ(pthread_mutex_unlock(mutex), EPERM);
}

TEST(Mutex, ANormalOneIsNotRecursive)
{
	Mutex mutex(PTHREAD_MUTEX_NORMAL);
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	EXPECT_EQ(pthread_mutex_trylock(mutex), EBUSY);
#ifndef LACKS_TIMED_LOCKS
	// THEN: the owner waits for itself until the time is over
	const timespec deadline = in_ms(CLOCK_REALTIME, 30);
	EXPECT_EQ(pthread_mutex_timedlock(mutex, &deadline), ETIMEDOUT);
	EXPECT_TRUE(reached(CLOCK_REALTIME, deadline));
#endif
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
}

TEST(Mutex, CanBeDestroyedAsSoonAsItIsUnlocked)
{
	// GIVEN: an object whose last user frees it, as in the rationale of pthread_mutex_destroy()
	struct Object {
		pthread_mutex_t mutex;
		int users;
	};

	auto release = [](Object * object) {
		pthread_mutex_lock(&object->mutex);
		const bool last = --object->users == 0;
		pthread_mutex_unlock(&object->mutex);

		if (last) {
			EXPECT_EQ(pthread_mutex_destroy(&object->mutex), 0);
			memset(static_cast<void *>(object), 0xa5, sizeof(*object));
			delete object;
		}
	};

	// WHEN: two threads give it up at the same time, many times
	std::atomic<Object *> shared{nullptr};
	Thread other([&] {
		for (int i = 0; i < 5000; i++)
		{
			Object *object;

			while (!(object = shared.exchange(nullptr))) {
				std::this_thread::yield();
			}

			release(object);
		}
	});

	for (int i = 0; i < 5000; i++) {
		Object *const object = new Object{};
		ASSERT_EQ(pthread_mutex_init(&object->mutex, nullptr), 0);
		object->users = 2;
		shared = object;
		release(object);

		while (shared) {
			std::this_thread::yield();
		}
	}

	// THEN: neither touches the memory after the other has freed it
	other.join();
}

TEST(MutexAttribute, KnowsItsTypes)
{
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	int type = -1;
	EXPECT_EQ(pthread_mutexattr_gettype(&attributes, &type), 0);
	EXPECT_EQ(type, PTHREAD_MUTEX_DEFAULT);

	for (int wanted : kTypes) {
		EXPECT_EQ(pthread_mutexattr_settype(&attributes, wanted), 0);
		EXPECT_EQ(pthread_mutexattr_gettype(&attributes, &type), 0);
		EXPECT_EQ(type, wanted);
	}

	EXPECT_EQ(pthread_mutexattr_settype(&attributes, 99), EINVAL);
	EXPECT_EQ(pthread_mutexattr_gettype(&attributes, &type), 0);
	EXPECT_EQ(type, PTHREAD_MUTEX_DEFAULT);
	EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
}

#ifndef LACKS_TIMED_LOCKS

namespace
{

struct TimedLock {
	const char *name;
	clockid_t clock;
	int (*lock)(pthread_mutex_t *mutex, const timespec *deadline);
};

const TimedLock timed_locks[] {
	{"Timedlock", CLOCK_REALTIME, pthread_mutex_timedlock},
	{"ClocklockRealtime", CLOCK_REALTIME, [](pthread_mutex_t *m, const timespec * t) { return pthread_mutex_clocklock(m, CLOCK_REALTIME, t); }},
	{"ClocklockMonotonic", CLOCK_MONOTONIC, [](pthread_mutex_t *m, const timespec * t) { return pthread_mutex_clocklock(m, CLOCK_MONOTONIC, t); }},
};

std::string timed_lock_name(const testing::TestParamInfo<TimedLock> &lock) { return lock.param.name; }

} // namespace

class MutexTimeout : public testing::TestWithParam<TimedLock>
{
};

TEST_P(MutexTimeout, GivesUpAtTheDeadlineButNeverBefore)
{
	const auto [name, clock, lock] = GetParam();

	for (int type : kTypes) {
		// GIVEN: a mutex that another thread keeps
		Mutex mutex(type);
		std::atomic<int> state{0};
		Thread owner([&] {
			pthread_mutex_lock(mutex);
			state = 1;

			while (state != 2)
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}

			pthread_mutex_unlock(mutex);
		});

		while (state != 1) {
			std::this_thread::yield();
		}

		// WHEN: this thread waits for it for a while
		for (double ms : {0.5, 3., 20.}) {
			const timespec deadline = in_ms(clock, ms);
			const Stopwatch time;
			EXPECT_EQ(lock(mutex, &deadline), ETIMEDOUT);
			EXPECT_TRUE(reached(clock, deadline)) << ms;
			EXPECT_LT(time.ms(), 2000);
		}

		// THEN: a deadline in the past ends the wait at once, and a time that is no time is an error
		const timespec past = in_ms(clock, -1000);
		EXPECT_EQ(lock(mutex, &past), ETIMEDOUT);

		for (long wrong : {-1L, 1000000000L}) {
			timespec invalid = in_ms(clock, 1000);
			invalid.tv_nsec = wrong;
			EXPECT_EQ(lock(mutex, &invalid), EINVAL);
		}

		// WHEN: the mutex is given back during the wait
		const timespec deadline = in_ms(clock, 10000);
		Thread release([&] {
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
			state = 2;
		});
		EXPECT_EQ(lock(mutex, &deadline), 0);
		EXPECT_FALSE(reached(clock, deadline));

		// THEN: a free mutex is locked whatever the time is
		EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
		EXPECT_EQ(lock(mutex, &past), 0);
		EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
	}
}

TEST_P(MutexTimeout, ChecksTheOwnerFirst)
{
	const auto [name, clock, lock] = GetParam();
	const timespec past = in_ms(clock, -1000);

	Mutex checking(PTHREAD_MUTEX_ERRORCHECK);
	EXPECT_EQ(lock(checking, &past), 0);
	EXPECT_EQ(lock(checking, &past), EDEADLK);
	EXPECT_EQ(pthread_mutex_unlock(checking), 0);

	Mutex recursive(PTHREAD_MUTEX_RECURSIVE);
	EXPECT_EQ(lock(recursive, &past), 0);
	EXPECT_EQ(lock(recursive, &past), 0);
	EXPECT_EQ(pthread_mutex_unlock(recursive), 0);
	EXPECT_EQ(pthread_mutex_unlock(recursive), 0);
}

INSTANTIATE_TEST_SUITE_P(Mutex, MutexTimeout, testing::ValuesIn(timed_locks), timed_lock_name);

TEST(Mutex, ClocklockRefusesOtherClocks)
{
	Mutex mutex;
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	const timespec deadline = in_ms(CLOCK_MONOTONIC, 10);
	EXPECT_EQ(pthread_mutex_clocklock(mutex, CLOCK_PROCESS_CPUTIME_ID, &deadline), EINVAL);
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
}

#endif // LACKS_TIMED_LOCKS

#ifndef LACKS_ROBUST_MUTEX

TEST(RobustMutex, TellsTheNextOwnerThatTheLastOneDied)
{
	for (int type : kTypes) {
		Mutex mutex(type, true);

		for (const auto &lock : kLocks) {
			// GIVEN: a thread that ends with the mutex locked
			EXPECT_EQ(elsewhere([&] { return lock(mutex); }), 0);

			// WHEN: this thread wants it
			// THEN: it gets the mutex and the news
			EXPECT_EQ(lock(mutex), EOWNERDEAD);
			EXPECT_EQ(elsewhere([&] { return pthread_mutex_trylock(mutex); }), EBUSY);

			// WHEN: it repairs the state
			// THEN: the mutex is as good as new
			EXPECT_EQ(pthread_mutex_consistent(mutex), 0);
			EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
			EXPECT_EQ(lock(mutex), 0);
			EXPECT_EQ(pthread_mutex_consistent(mutex), EINVAL);
			EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
		}
	}
}

TEST(RobustMutex, IsLostWhenNobodyRepairsIt)
{
	Mutex mutex(PTHREAD_MUTEX_NORMAL, true);
	EXPECT_EQ(elsewhere([&] { return pthread_mutex_lock(mutex); }), 0);
	EXPECT_EQ(pthread_mutex_trylock(mutex), EOWNERDEAD);

	// WHEN: it is unlocked without repair
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);

	// THEN: nobody gets it any more
	EXPECT_EQ(elsewhere([&] { return pthread_mutex_lock(mutex); }), ENOTRECOVERABLE);

	for (const auto &lock : kLocks) {
		EXPECT_EQ(lock(mutex), ENOTRECOVERABLE);
	}
}

TEST(RobustMutex, WakesAThreadThatAlreadyWaits)
{
	Mutex mutex(PTHREAD_MUTEX_NORMAL, true);
	std::atomic<bool> locked{false};
	Thread owner([&] {
		EXPECT_EQ(pthread_mutex_lock(mutex), 0);
		locked = true;
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
	});

	while (!locked) {
		std::this_thread::yield();
	}

	EXPECT_EQ(pthread_mutex_lock(mutex), EOWNERDEAD);
	EXPECT_EQ(pthread_mutex_consistent(mutex), 0);
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);
}

TEST(RobustMutex, ChecksItsOwnerForEveryType)
{
	Mutex mutex(PTHREAD_MUTEX_NORMAL, true);
	EXPECT_EQ(pthread_mutex_unlock(mutex), EPERM);
	EXPECT_EQ(pthread_mutex_lock(mutex), 0);
	EXPECT_EQ(elsewhere([&] { return pthread_mutex_unlock(mutex); }), EPERM);
	EXPECT_EQ(pthread_mutex_unlock(mutex), 0);

	Mutex stalled;
	EXPECT_EQ(pthread_mutex_consistent(stalled), EINVAL);

	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	int robust = -1;
	EXPECT_EQ(pthread_mutexattr_getrobust(&attributes, &robust), 0);
	EXPECT_EQ(robust, PTHREAD_MUTEX_STALLED);
	EXPECT_EQ(pthread_mutexattr_setrobust(&attributes, PTHREAD_MUTEX_ROBUST), 0);
	EXPECT_EQ(pthread_mutexattr_getrobust(&attributes, &robust), 0);
	EXPECT_EQ(robust, PTHREAD_MUTEX_ROBUST);
	EXPECT_EQ(pthread_mutexattr_setrobust(&attributes, 99), EINVAL);
	EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
}

#endif // LACKS_ROBUST_MUTEX

TEST(Mutex, TheCppLibraryBuildsOnIt)
{
	// GIVEN: the mutexes of the C++ library, which are pthread mutexes with GCC
	std::mutex plain;
	std::recursive_mutex recursive;
	std::timed_mutex timed;
	std::shared_mutex shared;

	// WHEN: this thread has all of them
	const std::lock_guard<std::mutex> a(plain);
	const std::lock_guard<std::recursive_mutex> b(recursive);
	const std::lock_guard<std::recursive_mutex> again(recursive);
	const std::lock_guard<std::timed_mutex> c(timed);
	const std::shared_lock<std::shared_mutex> d(shared);

	// THEN: another one gets none, except the shared one for reading, and the timed one gives up in time
	std::thread([&] {
		EXPECT_FALSE(plain.try_lock());
		EXPECT_FALSE(recursive.try_lock());
		const Stopwatch time;
		EXPECT_FALSE(timed.try_lock_for(std::chrono::milliseconds(20)));
		EXPECT_GE(time.ms(), 20);
		EXPECT_FALSE(shared.try_lock());
		EXPECT_TRUE(shared.try_lock_shared());
		shared.unlock_shared();
	}).join();

	static std::once_flag once;
	int calls = 0;
	std::call_once(once, [&] { calls++; });
	std::call_once(once, [&] { calls++; });
	EXPECT_EQ(calls, 1);
}
