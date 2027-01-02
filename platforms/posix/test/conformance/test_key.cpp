/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_key.cpp
 *
 * Values that each thread has for itself.
 */

#include "threads.h"

#include <limits.h>

#include <atomic>

using conformance::Thread;

namespace
{

std::atomic<int> destroyed{0};
void *last_value;

void destroy(void *value)
{
	last_value = value;
	destroyed++;
}

} // namespace

TEST(Key, HasOneValuePerThread)
{
	pthread_key_t key, second;
	ASSERT_EQ(pthread_key_create(&key, nullptr), 0);
	ASSERT_EQ(pthread_key_create(&second, nullptr), 0);
	EXPECT_NE(key, second);
	int mine = 0, theirs = 0;

	// THEN: every key starts with a null pointer in every thread
	EXPECT_EQ(pthread_getspecific(key), nullptr);
	EXPECT_EQ(pthread_setspecific(key, &mine), 0);
	EXPECT_EQ(pthread_getspecific(second), nullptr);

	const auto check = [&] {
		EXPECT_EQ(pthread_getspecific(key), nullptr);
		EXPECT_EQ(pthread_setspecific(key, &theirs), 0);
		EXPECT_EQ(pthread_getspecific(key), &theirs);
	};
	Thread(check).join();
	std::thread(check).join();
	EXPECT_EQ(pthread_getspecific(key), &mine);
	EXPECT_EQ(pthread_key_delete(key), 0);
	EXPECT_EQ(pthread_key_delete(second), 0);
}

TEST(Key, TheDestructorGetsTheValueAtTheEndOfTheThread)
{
	pthread_key_t key;
	ASSERT_EQ(pthread_key_create(&key, destroy), 0);
	int value;

	// WHEN: a thread returns, exits, or comes from the C++ library
	destroyed = 0;
	Thread([&] { EXPECT_EQ(pthread_setspecific(key, &value), 0); }).join();
	EXPECT_EQ(destroyed, 1);
	EXPECT_EQ(last_value, &value);
	Thread([&] { EXPECT_EQ(pthread_setspecific(key, &value), 0); pthread_exit(nullptr); }).join();
	EXPECT_EQ(destroyed, 2);
	std::thread([&] { EXPECT_EQ(pthread_setspecific(key, &value), 0); }).join();

	// THEN: the destructor has run when the join returns
	EXPECT_EQ(destroyed, 3);

	// THEN: a null pointer has no destructor
	Thread([&] {
		EXPECT_EQ(pthread_setspecific(key, &value), 0);
		EXPECT_EQ(pthread_setspecific(key, nullptr), 0);
	}).join();
	EXPECT_EQ(destroyed, 3);
	EXPECT_EQ(pthread_key_delete(key), 0);
}

TEST(Key, TheValueIsNullWhileItsDestructorRuns)
{
	static pthread_key_t key;
	static void *seen;
	seen = &key;
	ASSERT_EQ(pthread_key_create(&key, [](void *) { seen = pthread_getspecific(key); destroyed++; }), 0);
	destroyed = 0;
	Thread([] { EXPECT_EQ(pthread_setspecific(key, &key), 0); }).join();
	EXPECT_EQ(seen, nullptr);
	EXPECT_EQ(destroyed, 1);
	EXPECT_EQ(pthread_key_delete(key), 0);
}

TEST(Key, DestructorsRunAgainForNewValuesButNotForEver)
{
	// GIVEN: a destructor that sets the value again a few times, and one that always does
	static pthread_key_t twice, always;
	static std::atomic<int> calls_twice, calls_always;
	calls_twice = calls_always = 0;
	ASSERT_EQ(pthread_key_create(&twice, [](void *value) {
		if (++calls_twice < 2) {
			pthread_setspecific(twice, value);
		}
	}), 0);
	ASSERT_EQ(pthread_key_create(&always, [](void *value) {
		calls_always++;
		pthread_setspecific(always, value);
	}), 0);

	// WHEN: the thread ends
	Thread([] {
		EXPECT_EQ(pthread_setspecific(twice, &twice), 0);
		EXPECT_EQ(pthread_setspecific(always, &always), 0);
	}).join();

	// THEN: there are several rounds, at least four and not endless
	static_assert(PTHREAD_DESTRUCTOR_ITERATIONS >= 4, "the minimum of POSIX");
	EXPECT_EQ(calls_twice, 2);
	EXPECT_EQ(calls_always, PTHREAD_DESTRUCTOR_ITERATIONS);
	EXPECT_EQ(pthread_key_delete(twice), 0);
	EXPECT_EQ(pthread_key_delete(always), 0);
}

TEST(Key, ADeletedKeyRunsNoDestructorAndLeavesNoValue)
{
	pthread_key_t key;
	ASSERT_EQ(pthread_key_create(&key, destroy), 0);
	destroyed = 0;
	std::atomic<int> state{0};
	int value;
	pthread_key_t next{};

	// GIVEN: a thread with a value
	Thread other([&] {
		EXPECT_EQ(pthread_setspecific(key, &value), 0);
		state = 1;

		while (state != 2)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		// THEN: a key that takes the old place has no value yet
		EXPECT_EQ(pthread_getspecific(next), nullptr);
	});

	while (state != 1) {
		std::this_thread::yield();
	}

	// WHEN: the key is deleted and another one is made
	EXPECT_EQ(pthread_key_delete(key), 0);
	ASSERT_EQ(pthread_key_create(&next, destroy), 0);
	state = 2;
	other.join();

	// THEN: the destructor does not run
	EXPECT_EQ(destroyed, 0);
	EXPECT_EQ(pthread_key_delete(next), 0);
}

TEST(Key, ThereAreEnoughButNotEndlesslyMany)
{
	// GIVEN: what is left of the limit after the libraries have taken theirs
	static_assert(PTHREAD_KEYS_MAX >= _POSIX_THREAD_KEYS_MAX, "the minimum of POSIX");
	std::vector<pthread_key_t> keys;
	pthread_key_t key;
	int result;

	while ((result = pthread_key_create(&key, nullptr)) == 0 && keys.size() <= PTHREAD_KEYS_MAX) {
		keys.push_back(key);
	}

	EXPECT_EQ(result, EAGAIN);
	EXPECT_GE(keys.size(), static_cast<size_t>(PTHREAD_KEYS_MAX) / 2);

	// THEN: each of them works
	for (pthread_key_t &each : keys) {
		EXPECT_EQ(pthread_setspecific(each, &each), 0);
	}

	for (pthread_key_t &each : keys) {
		EXPECT_EQ(pthread_getspecific(each), &each);
	}

	for (const pthread_key_t &each : keys) {
		EXPECT_EQ(pthread_key_delete(each), 0);
	}

	EXPECT_EQ(pthread_key_create(&key, nullptr), 0);
	EXPECT_EQ(pthread_getspecific(key), nullptr);
	EXPECT_EQ(pthread_key_delete(key), 0);

	// THEN: a number that is no key is refused
	EXPECT_EQ(pthread_key_delete(static_cast<pthread_key_t>(PTHREAD_KEYS_MAX + 100)), EINVAL);
	EXPECT_EQ(pthread_setspecific(static_cast<pthread_key_t>(PTHREAD_KEYS_MAX + 100), &key), EINVAL);
}
