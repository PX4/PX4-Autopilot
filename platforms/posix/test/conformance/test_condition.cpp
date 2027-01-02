/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_condition.cpp
 *
 * Condition variables: waiting, waking, time limits on both clocks and the end of their life.
 */

#include "clocks.h"
#include "reference_gaps.h"
#include "threads.h"

#include <string.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>

using conformance::in_ms;
using conformance::reached;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

/** A state that threads change and wait for. */
struct Monitor {
	explicit Monitor([[maybe_unused]] clockid_t clock = CLOCK_REALTIME)
	{
		pthread_condattr_t attributes;
		EXPECT_EQ(pthread_condattr_init(&attributes), 0);
#ifndef LACKS_CONDATTR_CLOCK
		EXPECT_EQ(pthread_condattr_setclock(&attributes, clock), 0);
#endif
		EXPECT_EQ(pthread_cond_init(&changed, &attributes), 0);
		EXPECT_EQ(pthread_condattr_destroy(&attributes), 0);
	}

	~Monitor()
	{
		EXPECT_EQ(pthread_cond_destroy(&changed), 0);
		EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	}

	void lock() { EXPECT_EQ(pthread_mutex_lock(&mutex), 0); }
	void unlock() { EXPECT_EQ(pthread_mutex_unlock(&mutex), 0); }

	/** Waits with the mutex locked until the number of waiting threads is reached. */
	void wait_for_waiters(int count)
	{
		const Stopwatch time;

		while (waiting < count && time.seconds() < 20) {
			unlock();
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			lock();
		}

		EXPECT_GE(waiting, count);
	}

	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t changed;
	int waiting{0};
	int state{0};
};

} // namespace

TEST(Condition, WaitGivesTheMutexBackAndTakesItAgain)
{
	// GIVEN: a mutex that knows its owner
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	ASSERT_EQ(pthread_mutexattr_settype(&attributes, PTHREAD_MUTEX_ERRORCHECK), 0);
	pthread_mutex_t mutex;
	ASSERT_EQ(pthread_mutex_init(&mutex, &attributes), 0);
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	bool ready = false;

	// WHEN: this thread waits, another one can lock the mutex and change the state
	EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
	Thread other([&] {
		EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
		ready = true;
		EXPECT_EQ(pthread_cond_signal(&condition), 0);
		EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	});

	while (!ready) {
		EXPECT_EQ(pthread_cond_wait(&condition, &mutex), 0);
	}

	// THEN: this thread owns the mutex again
	EXPECT_EQ(pthread_mutex_lock(&mutex), EDEADLK);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);

#ifndef LACKS_COND_WAIT_EPERM
	// THEN: without it, waiting is an error
	EXPECT_EQ(pthread_cond_wait(&condition, &mutex), EPERM);
	const timespec deadline = in_ms(CLOCK_REALTIME, 1000);
	EXPECT_EQ(pthread_cond_timedwait(&condition, &mutex, &deadline), EPERM);
	EXPECT_EQ(pthread_cond_clockwait(&condition, &mutex, CLOCK_REALTIME, &deadline), EPERM);
#endif

	other.join();
	EXPECT_EQ(pthread_cond_destroy(&condition), 0);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
}

TEST(Condition, SignalWakesOneAndBroadcastWakesAll)
{
	constexpr int kWaiters = 20;
	Monitor monitor;
	std::vector<Thread> threads;
	threads.reserve(kWaiters);

	for (int i = 0; i < kWaiters; i++) {
		threads.emplace_back([&] {
			monitor.lock();
			monitor.waiting++;

			while (monitor.state == 0)
			{
				EXPECT_EQ(pthread_cond_wait(&monitor.changed, &monitor.mutex), 0);
			}

			monitor.state--;
			monitor.waiting--;
			monitor.unlock();
		});
	}

	monitor.lock();
	monitor.wait_for_waiters(kWaiters);

	// WHEN: one thread may go on
	monitor.state = 1;
	EXPECT_EQ(pthread_cond_signal(&monitor.changed), 0);
	const Stopwatch time;

	while (monitor.waiting == kWaiters && time.seconds() < 20) {
		monitor.unlock();
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
		monitor.lock();
	}

	// THEN: one of them does
	EXPECT_EQ(monitor.waiting, kWaiters - 1);

	// WHEN: all may go on
	monitor.state = kWaiters - 1;
	EXPECT_EQ(pthread_cond_broadcast(&monitor.changed), 0);
	monitor.unlock();

	// THEN: all do
	threads.clear();
	EXPECT_EQ(monitor.waiting, 0);
	EXPECT_EQ(monitor.state, 0);
}

TEST(Condition, ASignalWithoutAWaiterIsNotKept)
{
	Monitor monitor;
	monitor.lock();
	EXPECT_EQ(pthread_cond_signal(&monitor.changed), 0);
	EXPECT_EQ(pthread_cond_broadcast(&monitor.changed), 0);
	const timespec deadline = in_ms(CLOCK_REALTIME, 30);
	int result = 0;

	while (result == 0) {
		result = pthread_cond_timedwait(&monitor.changed, &monitor.mutex, &deadline);
	}

	EXPECT_EQ(result, ETIMEDOUT);
	EXPECT_TRUE(reached(CLOCK_REALTIME, deadline));
	monitor.unlock();
}

TEST(Condition, HandsOverThousandsOfTimes)
{
	// GIVEN: two threads that take turns, so that one lost signal stops both
	constexpr int kTurns = 20000;
	Monitor monitor;
	auto play = [&](int me) {
		monitor.lock();

		for (int i = 0; i < kTurns; i++) {
			while (monitor.state % 2 != me) {
				EXPECT_EQ(pthread_cond_wait(&monitor.changed, &monitor.mutex), 0);
			}

			monitor.state++;

			// The signal may come with the mutex locked or not
			if (i % 2) {
				EXPECT_EQ(pthread_cond_signal(&monitor.changed), 0);

			} else {
				monitor.unlock();
				EXPECT_EQ(pthread_cond_signal(&monitor.changed), 0);
				monitor.lock();
			}
		}

		monitor.unlock();
	};
	Thread other([&] { play(1); });
	play(0);
	other.join();
	EXPECT_EQ(monitor.state, 2 * kTurns);
}

TEST(Condition, FeedsManyConsumersFromManyProducers)
{
	// GIVEN: a short queue between four producers and four consumers, half of whom wait with a time limit
	constexpr int kItems = 4000;
	Monitor room(CLOCK_MONOTONIC);
	pthread_cond_t filled = PTHREAD_COND_INITIALIZER;
	std::deque<int> queue;
	long long produced = 0, consumed = 0;
	int left = 4 * kItems;
	std::vector<Thread> threads;

	for (int t = 0; t < 4; t++) {
		threads.emplace_back([ &, t] {
			long long sum = 0;

			for (int i = 0; i < kItems; i++)
			{
				room.lock();

				while (queue.size() >= 8) {
					EXPECT_EQ(pthread_cond_wait(&room.changed, &room.mutex), 0);
				}

				queue.push_back(t * kItems + i);
				sum += t * kItems + i;
				EXPECT_EQ(pthread_cond_signal(&filled), 0);
				room.unlock();
			}

			room.lock();
			produced += sum;
			room.unlock();
		});
		threads.emplace_back([ &, t] {
			room.lock();

			while (left > 0)
			{
				while (queue.empty() && left > 0) {
					if (t % 2) {
						const timespec soon = in_ms(CLOCK_REALTIME, 0.2);
						const int result = pthread_cond_timedwait(&filled, &room.mutex, &soon);
						EXPECT_TRUE(result == 0 || result == ETIMEDOUT) << result;

					} else {
						EXPECT_EQ(pthread_cond_wait(&filled, &room.mutex), 0);
					}
				}

				if (!queue.empty()) {
					consumed += queue.front();
					queue.pop_front();
					left--;
					EXPECT_EQ(pthread_cond_signal(&room.changed), 0);
				}
			}

			EXPECT_EQ(pthread_cond_broadcast(&filled), 0);
			room.unlock();
		});
	}

	// THEN: everything arrives once
	threads.clear();
	EXPECT_EQ(consumed, produced);
	EXPECT_EQ(left, 0);
	EXPECT_EQ(pthread_cond_destroy(&filled), 0);
}

#ifndef LACKS_SAFE_COND_DESTROY
TEST(Condition, CanBeDestroyedRightAfterABroadcast)
{
	// GIVEN: threads that wait for an object which is about to go away
	for (int i = 0; i < 200; i++) {
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t *const condition = new pthread_cond_t;
		ASSERT_EQ(pthread_cond_init(condition, nullptr), 0);
		bool gone = false;
		int waiting = 0;
		std::vector<Thread> threads;
		threads.reserve(2);

		for (int t = 0; t < 2; t++) {
			threads.emplace_back([&] {
				pthread_mutex_lock(&mutex);
				waiting++;

				while (!gone)
				{
					pthread_cond_wait(condition, &mutex);
				}

				pthread_mutex_unlock(&mutex);
			});
		}

		pthread_mutex_lock(&mutex);

		while (waiting < 2) {
			pthread_mutex_unlock(&mutex);
			std::this_thread::yield();
			pthread_mutex_lock(&mutex);
		}

		// WHEN: they are woken and the object is destroyed at once, before or after they can have the mutex
		gone = true;
		EXPECT_EQ(pthread_cond_broadcast(condition), 0);

		if (i % 2) {
			pthread_mutex_unlock(&mutex);
		}

		EXPECT_EQ(pthread_cond_destroy(condition), 0);
		memset(static_cast<void *>(condition), 0xa5, sizeof(pthread_cond_t));
		delete condition;

		if (i % 2 == 0) {
			pthread_mutex_unlock(&mutex);
		}

		// THEN: they come back all the same
		threads.clear();
		EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	}
}
#endif

namespace
{

struct TimedWait {
	const char *name;
	clockid_t condition_clock;
	clockid_t clock;
	int (*wait)(pthread_cond_t *condition, pthread_mutex_t *mutex, const timespec *deadline);
};

const TimedWait timed_waits[] {
	{"DefaultClock", CLOCK_REALTIME, CLOCK_REALTIME, pthread_cond_timedwait},
#ifndef LACKS_CONDATTR_CLOCK
	{"MonotonicClock", CLOCK_MONOTONIC, CLOCK_MONOTONIC, pthread_cond_timedwait},
#endif
#ifndef LACKS_COND_CLOCKWAIT
	{"ClockwaitRealtime", CLOCK_MONOTONIC, CLOCK_REALTIME, [](pthread_cond_t *c, pthread_mutex_t *m, const timespec * t) { return pthread_cond_clockwait(c, m, CLOCK_REALTIME, t); }},
	{"ClockwaitMonotonic", CLOCK_REALTIME, CLOCK_MONOTONIC, [](pthread_cond_t *c, pthread_mutex_t *m, const timespec * t) { return pthread_cond_clockwait(c, m, CLOCK_MONOTONIC, t); }},
#endif
};

std::string timed_wait_name(const testing::TestParamInfo<TimedWait> &wait) { return wait.param.name; }

} // namespace

class ConditionTimeout : public testing::TestWithParam<TimedWait>
{
};

TEST_P(ConditionTimeout, GivesUpAtTheDeadlineButNeverBefore)
{
	const auto [name, condition_clock, clock, wait] = GetParam();
	Monitor monitor(condition_clock);
	monitor.lock();

	// WHEN: nobody sends a signal
	for (double ms : {0.1, 1., 2.5, 7., 16., 30.}) {
		for (int i = 0; i < 5; i++) {
			const timespec deadline = in_ms(clock, ms);
			const Stopwatch time;
			int result = 0;

			while (result == 0) {
				result = wait(&monitor.changed, &monitor.mutex, &deadline);
			}

			// THEN: the wait ends with the time, and the mutex is locked again
			EXPECT_EQ(result, ETIMEDOUT);
			EXPECT_TRUE(reached(clock, deadline)) << ms;
			EXPECT_LT(time.ms(), 2000);
			EXPECT_EQ(pthread_mutex_trylock(&monitor.mutex), EBUSY);
		}
	}

	// WHEN: the time is over already
	const timespec past = in_ms(clock, -5000);
	EXPECT_EQ(wait(&monitor.changed, &monitor.mutex, &past), ETIMEDOUT);
	const timespec epoch{};
	EXPECT_EQ(wait(&monitor.changed, &monitor.mutex, &epoch), ETIMEDOUT);

	// WHEN: the time is no time
	for (long wrong : {-1L, 1000000000L}) {
		timespec invalid = in_ms(clock, 1000);
		invalid.tv_nsec = wrong;
		EXPECT_EQ(wait(&monitor.changed, &monitor.mutex, &invalid), EINVAL);
		EXPECT_EQ(pthread_mutex_trylock(&monitor.mutex), EBUSY);
	}

	monitor.unlock();
}

TEST_P(ConditionTimeout, ASignalEndsTheWaitEarly)
{
	const auto [name, condition_clock, clock, wait] = GetParam();
	Monitor monitor(condition_clock);

	Thread signaller([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(30));
		monitor.lock();
		monitor.state = 1;
		EXPECT_EQ(pthread_cond_signal(&monitor.changed), 0);
		monitor.unlock();
	});

	// WHEN: the time limit is far away
	const timespec deadline = in_ms(clock, 10000);
	monitor.lock();

	while (monitor.state == 0) {
		EXPECT_EQ(wait(&monitor.changed, &monitor.mutex, &deadline), 0);
	}

	monitor.unlock();

	// THEN: it is still far away
	EXPECT_FALSE(reached(clock, deadline));
}

INSTANTIATE_TEST_SUITE_P(Condition, ConditionTimeout, testing::ValuesIn(timed_waits), timed_wait_name);

#ifndef LACKS_COND_CLOCKWAIT
TEST(Condition, ClockwaitRefusesOtherClocks)
{
	Monitor monitor;
	monitor.lock();
	const timespec deadline = in_ms(CLOCK_MONOTONIC, 1000);
	EXPECT_EQ(pthread_cond_clockwait(&monitor.changed, &monitor.mutex, CLOCK_PROCESS_CPUTIME_ID, &deadline), EINVAL);
	EXPECT_EQ(pthread_cond_clockwait(&monitor.changed, &monitor.mutex, conformance::kNoClock, &deadline), EINVAL);
	monitor.unlock();
}
#endif

#ifndef LACKS_CONDATTR_CLOCK
TEST(ConditionAttribute, KeepsTheClock)
{
	pthread_condattr_t attributes;
	ASSERT_EQ(pthread_condattr_init(&attributes), 0);
	clockid_t clock = conformance::kNoClock;
	EXPECT_EQ(pthread_condattr_getclock(&attributes, &clock), 0);
	EXPECT_EQ(clock, CLOCK_REALTIME);
	EXPECT_EQ(pthread_condattr_setclock(&attributes, CLOCK_MONOTONIC), 0);
	EXPECT_EQ(pthread_condattr_getclock(&attributes, &clock), 0);
	EXPECT_EQ(clock, CLOCK_MONOTONIC);

	// THEN: the time of a processor is no clock to wait on
	EXPECT_EQ(pthread_condattr_setclock(&attributes, CLOCK_PROCESS_CPUTIME_ID), EINVAL);
	EXPECT_EQ(pthread_condattr_setclock(&attributes, CLOCK_THREAD_CPUTIME_ID), EINVAL);
	EXPECT_EQ(pthread_condattr_setclock(&attributes, conformance::kNoClock), EINVAL);
	EXPECT_EQ(pthread_condattr_getclock(&attributes, &clock), 0);
	EXPECT_EQ(clock, CLOCK_MONOTONIC);
	EXPECT_EQ(pthread_condattr_destroy(&attributes), 0);
}
#endif

TEST(Condition, ADeadlineBefore1970HasPassed)
{
	const timespec early{-1, 0};
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	ASSERT_EQ(pthread_mutex_lock(&mutex), 0);
	EXPECT_EQ(pthread_cond_timedwait(&condition, &mutex, &early), ETIMEDOUT);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
}

#ifndef LACKS_ROBUST_MUTEX
namespace
{

/** One of the three functions that wait, with a deadline that nobody reaches. */
int wait_with(int function, pthread_cond_t *condition, pthread_mutex_t *mutex)
{
	const timespec deadline = in_ms(CLOCK_REALTIME, 60000);

	switch (function) {
	case 0:
		return pthread_cond_wait(condition, mutex);

	case 1:
		return pthread_cond_timedwait(condition, mutex, &deadline);

	default:
		return pthread_cond_clockwait(condition, mutex, CLOCK_REALTIME, &deadline);
	}
}

} // namespace

TEST(Condition, ReportsThatTheOwnerOfTheMutexDied)
{
	// GIVEN: a robust mutex
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	ASSERT_EQ(pthread_mutexattr_setrobust(&attributes, PTHREAD_MUTEX_ROBUST), 0);
	pthread_mutex_t mutex;
	ASSERT_EQ(pthread_mutex_init(&mutex, &attributes), 0);
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;

	for (int wait = 0; wait < 3; wait++) {
		ASSERT_EQ(pthread_mutex_lock(&mutex), 0);

		// WHEN: a thread sends a signal and ends without giving the mutex back
		Thread other([&] {
			EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
			EXPECT_EQ(pthread_cond_signal(&condition), 0);
		});

		// THEN: the waiting thread gets the mutex and the news
		EXPECT_EQ(wait_with(wait, &condition, &mutex), EOWNERDEAD) << wait;
		EXPECT_EQ(pthread_mutex_consistent(&mutex), 0);
		EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	}

	// WHEN: the thread that hears of it gives the mutex back as it is
	// THEN: the mutex is lost for the other one that waits. With a third one glibc 2.35 sometimes forgets it
	for (int wait = 0; wait < 3; wait++) {
		pthread_mutex_t lost_mutex;
		EXPECT_EQ(pthread_mutex_init(&lost_mutex, &attributes), 0);
		std::atomic<int> waiting{0}, died{0}, lost{0};
		const auto wait_once = [&] {
			EXPECT_EQ(pthread_mutex_lock(&lost_mutex), 0);
			waiting++;
			const int error = wait_with(wait, &condition, &lost_mutex);
			died += error == EOWNERDEAD;
			lost += error == ENOTRECOVERABLE;

			if (error == EOWNERDEAD)
			{
				EXPECT_EQ(pthread_mutex_unlock(&lost_mutex), 0);
			}
		};
		Thread first(wait_once), second(wait_once);

		while (waiting < 2) {
			std::this_thread::yield();
		}

		Thread([&] {
			EXPECT_EQ(pthread_mutex_lock(&lost_mutex), 0);
			EXPECT_EQ(pthread_cond_broadcast(&condition), 0);
		}).join();
		first.join();
		second.join();
		EXPECT_EQ(died, 1) << wait;
		EXPECT_EQ(lost, 1) << wait;
		EXPECT_EQ(pthread_mutex_destroy(&lost_mutex), 0);
	}

	EXPECT_EQ(pthread_cond_destroy(&condition), 0);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
}
#endif

TEST(Condition, TheCppLibraryBuildsOnIt)
{
	std::mutex mutex;
	std::condition_variable condition;
	std::condition_variable_any any;
	bool ready = false;

	// WHEN: nothing happens
	std::unique_lock<std::mutex> lock(mutex);
	const Stopwatch time;
	EXPECT_FALSE(condition.wait_for(lock, std::chrono::milliseconds(20), [] { return false; }));
	EXPECT_FALSE(any.wait_for(lock, std::chrono::milliseconds(20), [] { return false; }));
	EXPECT_GE(time.ms(), 40);
	const auto deadline = std::chrono::system_clock::now() + std::chrono::milliseconds(20);
	EXPECT_FALSE(condition.wait_until(lock, deadline, [] { return false; }));
	EXPECT_GE(std::chrono::system_clock::now(), deadline);

	// WHEN: another thread notifies
	std::thread other([&] {
		const std::lock_guard<std::mutex> guard(mutex);
		ready = true;
		condition.notify_all();
		any.notify_all();
	});
	condition.wait(lock, [&] { return ready; });
	any.wait(lock, [&] { return ready; });
	lock.unlock();
	other.join();
}
