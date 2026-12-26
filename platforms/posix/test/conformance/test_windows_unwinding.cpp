/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_windows_unwinding.cpp
 *
 * What becomes of the objects on the stack of a thread that pthread_exit() or a cancellation ends. As with glibc their
 * destructors run, so that a lock guard frees its lock. POSIX says nothing about C++.
 */

#include "conformance.h"

#include <pthread.h>
#include <semaphore.h>

#include <atomic>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace
{

#ifdef _MSC_VER
constexpr bool enters_catch_all = false; // Microsoft's longjmp() passes a catch (...) without entering it
#else
constexpr bool enters_catch_all = true; // an exception of the layer goes through the functions of the thread
#endif

// Not with Microsoft's C++ library and a GCC with the thread model win32. pthread.h documents what that means
constexpr bool std_thread_is_a_pthread = std::is_same<std::thread::native_handle_type, pthread_t>::value;

std::atomic<int> alive{0};

/** Counts how many of it exist, and uses the stack in its destructor as other objects do. */
struct Object {
	Object() { alive++; }

	~Object()
	{
		volatile char used[2000];

		for (volatile char &c : used) {
			c = 1;
		}

		alive--;
	}

	Object(const Object &) = delete;
};

/** Calls a function from below several frames with an object in each. */
void below(int frames, const std::function<void()> &function)
{
	const Object object;
	frames > 1 ? below(frames - 1, function) : function();
}

/** Runs a function in a thread and returns the result of the thread. */
void *result_of(std::function<void()> function)
{
	pthread_t thread;
	void *result = nullptr;
	EXPECT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		(*static_cast<std::function<void()> *>(argument))();
		return static_cast<void *>(nullptr);
	}, &function), 0);
	EXPECT_EQ(pthread_join(thread, &result), 0);
	return result;
}

int value;
void *const kResult = &value;

void leave() { pthread_exit(kResult); }

} // namespace

TEST(WindowsUnwinding, ExitDestroysTheObjectsOnTheStack)
{
	alive = 0;
	EXPECT_EQ(result_of([] { below(30, leave); }), kResult);
	EXPECT_EQ(alive, 0);

	// THEN: also in a function that handles an exception at that moment
	EXPECT_EQ(result_of([] {
		try
		{
			throw std::runtime_error("one of the program");

		} catch (const std::exception &)
		{
			below(3, leave);
		}
	}), kResult);
	EXPECT_EQ(alive, 0);
}

TEST(WindowsUnwinding, CancellationFreesALock)
{
	// GIVEN: a thread that waits, while it holds a lock with a guard
	static std::mutex mutex;
	static sem_t waits, never;
	ASSERT_EQ(sem_init(&waits, 0, 0), 0);
	ASSERT_EQ(sem_init(&never, 0, 0), 0);
	alive = 0;
	pthread_t thread;
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		const std::lock_guard<std::mutex> lock(mutex);
		below(5, [] {
			sem_post(&waits);
			sem_wait(&never);
		});
		return argument;
	}, nullptr), 0);
	EXPECT_EQ(sem_wait(&waits), 0);

	// WHEN: it is cancelled
	void *result = nullptr;
	EXPECT_EQ(pthread_cancel(thread), 0);
	EXPECT_EQ(pthread_join(thread, &result), 0);

	// THEN: its objects are gone, and somebody else gets the lock
	EXPECT_EQ(result, PTHREAD_CANCELED);
	EXPECT_EQ(alive, 0);
	EXPECT_TRUE(mutex.try_lock());
	mutex.unlock();
}

TEST(WindowsUnwinding, NoHandlerForExceptionsKeepsAThread)
{
	static int caught, wrong;
	caught = wrong = alive = 0;

	// WHEN: a thread ends inside of a catch (...) that does not throw the exception again
	EXPECT_EQ(result_of([] {
		const Object outer;

		for (int i = 0; i < 3; i++)
		{
			try {
				below(3, leave);

			} catch (...) {
				const Object inner;
				caught++;
			}
		}

		wrong++;
	}), kResult);

	// THEN: it ends there all the same, and all objects are gone
	EXPECT_EQ(caught, enters_catch_all ? 1 : 0);
	EXPECT_EQ(wrong, 0);
	EXPECT_EQ(alive, 0);

	// THEN: the same is true for one that throws it again, and a handler for exceptions of C++ does not see it
	EXPECT_EQ(result_of([] {
		try
		{
			try {
				below(3, leave);

			} catch (const std::exception &) {
				wrong++;
			}

		} catch (...)
		{
			throw;
		}
	}), kResult);
	EXPECT_EQ(wrong, 0);
	EXPECT_EQ(alive, 0);
}

TEST(WindowsUnwinding, AnExceptionRunsTheCleanupHandlersOnItsWay)
{
	static int handled;
	handled = 0;

	// WHEN: an exception leaves the block of a cleanup handler, and the thread ends later
	EXPECT_EQ(result_of([] {
		try
		{
			const std::function<void()> throws = [] { throw std::runtime_error("one of the program"); };
			pthread_cleanup_push([](void *) { handled++; }, nullptr);
			throws();
			pthread_cleanup_pop(0);

		} catch (const std::exception &)
		{
			handled *= 10;
		}

		below(3, leave);
	}), kResult);

	// THEN: the handler has run once, before the exception was caught
	EXPECT_EQ(handled, 10);
}

TEST(WindowsUnwinding, HasALimit)
{
	// WHEN: a std::thread ends itself with pthread_exit()
	alive = 0;
	std::thread([] { below(5, leave); }).join();

	// THEN: where the layer has not started it, nobody unwinds its stack
	EXPECT_EQ(alive, std_thread_is_a_pthread ? 0 : 5);
}

TEST(WindowsUnwinding, ReachesAFunctionThatCallsOnlyC)
{
	// GIVEN: a thread that waits in such a function. cl.exe and clang-cl need /EHs for it, as pthread.h says
	static sem_t waits, never;
	ASSERT_EQ(sem_init(&waits, 0, 0), 0);
	ASSERT_EQ(sem_init(&never, 0, 0), 0);
	alive = 0;
	pthread_t thread;
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		const Object object;
		sem_post(&waits);
		sem_wait(&never);
		return argument;
	}, nullptr), 0);
	EXPECT_EQ(sem_wait(&waits), 0);
	EXPECT_EQ(alive, 1);

	// WHEN: it is cancelled
	EXPECT_EQ(pthread_cancel(thread), 0);
	EXPECT_EQ(pthread_join(thread, nullptr), 0);

	// THEN: its object is destroyed
	EXPECT_EQ(alive, 0);
}
