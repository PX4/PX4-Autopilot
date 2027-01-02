/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_barrier.cpp
 *
 * Barriers and spin locks.
 */

#include "reference_gaps.h"
#include "threads.h"

#include <string.h>

#include <atomic>

using conformance::Thread;

#ifndef LACKS_BARRIERS

TEST(Barrier, LetsEverybodyGoWhenTheLastOneArrives)
{
	// GIVEN: eight threads that meet a hundred times
	constexpr int kThreads = 8, kRounds = 100;
	pthread_barrier_t barrier;
	ASSERT_EQ(pthread_barrier_init(&barrier, nullptr, kThreads), 0);
	std::atomic<int> arrived{0}, serial{0}, early{0}, other{0};
	std::vector<Thread> threads;
	threads.reserve(kThreads);

	for (int t = 0; t < kThreads; t++) {
		threads.emplace_back([&] {
			for (int round = 1; round <= kRounds; round++)
			{
				arrived++;
				const int result = pthread_barrier_wait(&barrier);

				// THEN: nobody passes before all have arrived
				early += arrived < round * kThreads;
				serial += result == PTHREAD_BARRIER_SERIAL_THREAD;
				other += result == 0;
			}
		});
	}

	threads.clear();
	EXPECT_EQ(early, 0);

	// THEN: one thread of each round gets the special value
	EXPECT_EQ(serial, kRounds);
	EXPECT_EQ(other, kRounds * (kThreads - 1));
	EXPECT_EQ(pthread_barrier_destroy(&barrier), 0);
}

TEST(Barrier, CanBeDestroyedAsSoonAsTheWaitReturns)
{
	for (int i = 0; i < 500; i++) {
		pthread_barrier_t *const barrier = new pthread_barrier_t;
		ASSERT_EQ(pthread_barrier_init(barrier, nullptr, 2), 0);
		Thread other([barrier] { pthread_barrier_wait(barrier); });
		pthread_barrier_wait(barrier);

		// WHEN: the other thread may still be on its way out
		EXPECT_EQ(pthread_barrier_destroy(barrier), 0);
		memset(static_cast<void *>(barrier), 0xa5, sizeof(*barrier));
		delete barrier;
	}
}

TEST(Barrier, NeedsACount)
{
	pthread_barrierattr_t attributes;
	ASSERT_EQ(pthread_barrierattr_init(&attributes), 0);
	pthread_barrier_t barrier;
	EXPECT_EQ(pthread_barrier_init(&barrier, &attributes, 0), EINVAL);
	ASSERT_EQ(pthread_barrier_init(&barrier, &attributes, 1), 0);
	EXPECT_EQ(pthread_barrierattr_destroy(&attributes), 0);
	EXPECT_EQ(pthread_barrier_wait(&barrier), PTHREAD_BARRIER_SERIAL_THREAD);
	EXPECT_EQ(pthread_barrier_destroy(&barrier), 0);
}

#endif // LACKS_BARRIERS

#ifndef LACKS_SPIN_LOCKS

TEST(SpinLock, KeepsEveryUpdateUnderContention)
{
	// GIVEN: more threads than most machines have processors, so that an owner loses its processor now and then
	pthread_spinlock_t lock;
	ASSERT_EQ(pthread_spin_init(&lock, PTHREAD_PROCESS_PRIVATE), 0);
	long counter = 0;
	std::vector<Thread> threads;
	threads.reserve(16);

	for (int t = 0; t < 16; t++) {
		threads.emplace_back([&] {
			for (int i = 0; i < 2000; i++)
			{
				EXPECT_EQ(pthread_spin_lock(&lock), 0);
				counter++;
				EXPECT_EQ(pthread_spin_unlock(&lock), 0);
			}
		});
	}

	threads.clear();
	EXPECT_EQ(counter, 16 * 2000);
	EXPECT_EQ(pthread_spin_destroy(&lock), 0);
}

TEST(SpinLock, CanBeTried)
{
	pthread_spinlock_t lock;
	ASSERT_EQ(pthread_spin_init(&lock, PTHREAD_PROCESS_PRIVATE), 0);
	EXPECT_EQ(pthread_spin_trylock(&lock), 0);
	EXPECT_EQ(pthread_spin_trylock(&lock), EBUSY);
	Thread([&] { EXPECT_EQ(pthread_spin_trylock(&lock), EBUSY); }).join();
	EXPECT_EQ(pthread_spin_unlock(&lock), 0);
	Thread([&] { EXPECT_EQ(pthread_spin_trylock(&lock), 0); EXPECT_EQ(pthread_spin_unlock(&lock), 0); }).join();
	EXPECT_EQ(pthread_spin_destroy(&lock), 0);
}

#endif // LACKS_SPIN_LOCKS
