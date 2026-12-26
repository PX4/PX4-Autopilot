/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_thread.cpp
 *
 * Threads: creation, identity, results, detaching, attributes and scheduling.
 */

#include "known_limits.h"
#include "reference_gaps.h"
#include "threads.h"

#include <limits.h>
#include <sched.h>
#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <atomic>

using conformance::Stopwatch;
using conformance::Thread;

namespace
{

void *next_byte(void *argument)
{
	return static_cast<char *>(argument) + 1;
}

/** Waits for something that another thread does, for a time that is long enough on any machine. */
bool eventually(const std::function<bool()> &condition)
{
	const Stopwatch time;

	while (!condition() && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	return condition();
}

struct Attributes {
	Attributes() { EXPECT_EQ(pthread_attr_init(&value), 0); }
	~Attributes() { EXPECT_EQ(pthread_attr_destroy(&value), 0); }
	pthread_attr_t value;
};

} // namespace

TEST(Thread, TheNumberOfProcessorsIsKnown)
{
	const unsigned int number = std::thread::hardware_concurrency();
	EXPECT_GE(number, 1u);
	EXPECT_LE(number, static_cast<unsigned int>(sysconf(_SC_NPROCESSORS_ONLN)));
}

TEST(Thread, JoinReturnsTheWholePointer)
{
	// GIVEN: a thread that returns a pointer which does not fit into 32 bits
	pthread_t thread;
	void *const argument = reinterpret_cast<void *>(static_cast<uintptr_t>(0x123456789abcULL));
	ASSERT_EQ(pthread_create(&thread, nullptr, next_byte, argument), 0);

	// WHEN: it is joined
	void *result = nullptr;
	ASSERT_EQ(pthread_join(thread, &result), 0);

	// THEN: no bit is missing
	EXPECT_EQ(result, next_byte(argument));

	// THEN: nobody has to look at the result
	ASSERT_EQ(pthread_create(&thread, nullptr, next_byte, argument), 0);
	EXPECT_EQ(pthread_join(thread, nullptr), 0);
}

TEST(Thread, JoinWaitsForTheEnd)
{
	std::atomic<bool> done{false};
	const Stopwatch time;
	Thread thread([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		done = true;
	});
	thread.join();
	EXPECT_TRUE(done);
	EXPECT_GE(time.ms(), 100);
}

TEST(Thread, JoinAndDetachNeedAJoinableThread)
{
	// WHEN: a thread joins itself while nobody else does
	std::atomic<int> result{-1};
	Thread self([&] { result = pthread_join(pthread_self(), nullptr); });
	EXPECT_TRUE(eventually([&] { return result != -1; }));
	EXPECT_EQ(result, EDEADLK);
	self.join();

	// WHEN: a thread that still runs is detached
	static std::atomic<int> state;
	state = 0;
	pthread_t thread;
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		EXPECT_TRUE(eventually([] { return state == 1; }));
		state = 2;
		return argument;
	}, nullptr), 0);
	EXPECT_EQ(pthread_detach(thread), 0);

	// THEN: it can be neither joined nor detached again
	EXPECT_EQ(pthread_join(thread, nullptr), EINVAL);
	EXPECT_EQ(pthread_detach(thread), EINVAL);
	state = 1;
	EXPECT_TRUE(eventually([] { return state == 2; }));
}

TEST(Thread, ExitEndsTheThreadFromAnyDepth)
{
	// WHEN: a function deep in the thread ends it
	pthread_t thread;
	char data[2];
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		const std::function<void(int)> nested = [&](int depth) {
			if (depth == 0) {
				pthread_exit(next_byte(argument));
			}

			nested(depth - 1);
		};
		nested(20);
		return argument;
	}, data), 0);

	// THEN: its argument is the result
	void *result = nullptr;
	ASSERT_EQ(pthread_join(thread, &result), 0);
	EXPECT_EQ(result, next_byte(data));
}

TEST(Thread, HasAnIdentityOfItsOwn)
{
	// GIVEN: the id that the creator got and the one that the thread sees
	pthread_t created, seen{};
	ASSERT_EQ(pthread_create(&created, nullptr, [](void *argument) {
		*static_cast<pthread_t *>(argument) = pthread_self();
		return argument;
	}, &seen), 0);
	ASSERT_EQ(pthread_join(created, nullptr), 0);

	// THEN: they are equal, and differ from that of the creator
	EXPECT_NE(pthread_equal(created, seen), 0);
	EXPECT_EQ(pthread_equal(created, pthread_self()), 0);
	EXPECT_NE(pthread_equal(pthread_self(), pthread_self()), 0);

	// WHEN: the C++ library makes a thread
	// THEN: it has an id too, always the same one
	std::thread([creator = pthread_self()] {
		const pthread_t first = pthread_self();
		EXPECT_NE(pthread_equal(first, pthread_self()), 0);
		EXPECT_EQ(pthread_equal(first, creator), 0);
	}).join();
}

TEST(Thread, TheCreatorsIdIsStoredBeforeAnyoneNeedsIt)
{
	// THEN: a thread can be joined from another one with the id that its creator got, as soon as create returns
	for (int i = 0; i < 200; i++) {
		pthread_t first;
		ASSERT_EQ(pthread_create(&first, nullptr, next_byte, nullptr), 0);
		Thread second([first] { EXPECT_EQ(pthread_join(first, nullptr), 0); });
		second.join();
	}
}

TEST(Thread, RunsWhileOthersWait)
{
	// GIVEN: many threads at the same time
	constexpr int kCount = 200;
	std::atomic<int> started{0};
	std::atomic<bool> release{false};
	std::vector<Thread> threads;
	threads.reserve(kCount);

	for (int i = 0; i < kCount; i++) {
		threads.emplace_back([&] {
			started++;

			while (!release)
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
		});
	}

	// THEN: all of them run
	eventually([&] { return started == kCount; });
	EXPECT_EQ(started, kCount);

	// THEN: no two of them have the same id
	for (int i = 0; i < kCount; i++) {
		for (int j = 0; j < i; j++) {
			EXPECT_EQ(pthread_equal(threads[i].id(), threads[j].id()), 0);
		}
	}

	release = true;
}

TEST(Thread, ThousandsCanComeAndGo)
{
	std::atomic<int> count{0};

	for (int i = 0; i < 3000; i++) {
		Thread thread([&] { count++; });
	}

	EXPECT_EQ(count, 3000);
}

TEST(Thread, DetachedThreadsFinishOnTheirOwn)
{
	static std::atomic<int> count;
	count = 0;
	auto increment = [](void *argument) { count++; return argument; };

	// WHEN: threads are detached after their creation or by their attributes
	Attributes attributes;
	EXPECT_EQ(pthread_attr_setdetachstate(&attributes.value, PTHREAD_CREATE_DETACHED), 0);

	for (int i = 0; i < 500; i++) {
		pthread_t thread;
		ASSERT_EQ(pthread_create(&thread, nullptr, increment, nullptr), 0);
		EXPECT_EQ(pthread_detach(thread), 0);
		ASSERT_EQ(pthread_create(&thread, &attributes.value, increment, nullptr), 0);
	}

	// THEN: they all run without anybody joining them
	eventually([] { return count == 1000; });
	EXPECT_EQ(count, 1000);
}

TEST(Thread, CanDetachItself)
{
	static std::atomic<int> result;
	result = -1;
	pthread_t thread;
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		result = pthread_detach(pthread_self());
		return argument;
	}, nullptr), 0);
	EXPECT_TRUE(eventually([] { return result == 0; }));
}

TEST(Thread, OnceRunsOnceAndEverybodyWaitsForIt)
{
	// GIVEN: a slow initialisation and threads that all need it
	static pthread_once_t once = PTHREAD_ONCE_INIT;
	static std::atomic<int> calls, finished;
	calls = finished = 0;
	std::vector<Thread> threads;
	threads.reserve(16);

	for (int i = 0; i < 16; i++) {
		threads.emplace_back([] {
			// WHEN: they start at the same time
			EXPECT_EQ(pthread_once(&once, [] {
				calls++;
				std::this_thread::sleep_for(std::chrono::milliseconds(50));
				finished++;
			}), 0);

			// THEN: nobody goes on before it is finished
			EXPECT_EQ(finished, 1);
		});
	}

	threads.clear();
	EXPECT_EQ(calls, 1);
}

TEST(Thread, CleanupHandlersRunInReverseOrder)
{
	static std::string order;
	order.clear();
	auto handler = [](void *name) { order += static_cast<const char *>(name); };

	// WHEN: a thread leaves handlers behind when it exits
	pthread_t thread;
	static void (*const run)(void *) = handler;
	static char names[][2] {"a", "b", "c", "d"};
	ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		pthread_cleanup_push(run, names[0]);
		pthread_cleanup_push(run, names[1]);
		pthread_cleanup_push(run, names[2]);
		pthread_cleanup_pop(0);
		pthread_cleanup_push(run, names[3]);
		pthread_cleanup_pop(1);
		pthread_exit(argument);
		pthread_cleanup_pop(0);
		pthread_cleanup_pop(0);
		return argument;
	}, nullptr), 0);
	ASSERT_EQ(pthread_join(thread, nullptr), 0);

	// THEN: one taken off without execution does not run, one with execution runs at once, the rest from the last on
	EXPECT_EQ(order, "dba");
}

TEST(ThreadAttribute, HasDefaultsThatWork)
{
	Attributes attributes;
	int value = -1;
	EXPECT_EQ(pthread_attr_getdetachstate(&attributes.value, &value), 0);
	EXPECT_EQ(value, PTHREAD_CREATE_JOINABLE);
	size_t size = 0;
	EXPECT_EQ(pthread_attr_getstacksize(&attributes.value, &size), 0);
	EXPECT_GE(size, static_cast<size_t>(PTHREAD_STACK_MIN));

	pthread_t thread;
	ASSERT_EQ(pthread_create(&thread, &attributes.value, next_byte, nullptr), 0);
	EXPECT_EQ(pthread_join(thread, nullptr), 0);

	// THEN: the object can be used again after a new initialisation
	EXPECT_EQ(pthread_attr_destroy(&attributes.value), 0);
	EXPECT_EQ(pthread_attr_init(&attributes.value), 0);
	EXPECT_EQ(pthread_attr_getdetachstate(&attributes.value, &value), 0);
	EXPECT_EQ(value, PTHREAD_CREATE_JOINABLE);
}

TEST(ThreadAttribute, KeepsWhatIsSetAndRefusesTheRest)
{
	Attributes attributes;
	pthread_attr_t *const attr = &attributes.value;
	int value = -1;

	for (int state : {PTHREAD_CREATE_DETACHED, PTHREAD_CREATE_JOINABLE}) {
		EXPECT_EQ(pthread_attr_setdetachstate(attr, state), 0);
		EXPECT_EQ(pthread_attr_getdetachstate(attr, &value), 0);
		EXPECT_EQ(value, state);
	}

	EXPECT_EQ(pthread_attr_setdetachstate(attr, 77), EINVAL);
	EXPECT_EQ(pthread_attr_getdetachstate(attr, &value), 0);
	EXPECT_EQ(value, PTHREAD_CREATE_JOINABLE);

	for (int inherit : {PTHREAD_EXPLICIT_SCHED, PTHREAD_INHERIT_SCHED}) {
		EXPECT_EQ(pthread_attr_setinheritsched(attr, inherit), 0);
	}

	EXPECT_EQ(pthread_attr_setinheritsched(attr, 77), EINVAL);

	EXPECT_EQ(pthread_attr_setscope(attr, PTHREAD_SCOPE_SYSTEM), 0);
	EXPECT_EQ(pthread_attr_setscope(attr, PTHREAD_SCOPE_PROCESS), ENOTSUP);
	EXPECT_EQ(pthread_attr_setscope(attr, 77), EINVAL);

	size_t size = 0;
	const size_t page = sysconf(_SC_PAGESIZE);

	for (size_t guard : {size_t(0), page, 4 * page}) {
		EXPECT_EQ(pthread_attr_setguardsize(attr, guard), 0);
		EXPECT_EQ(pthread_attr_getguardsize(attr, &size), 0);
		EXPECT_EQ(size, guard);
	}

#ifndef LACKS_EXACT_GUARD_SIZE
	EXPECT_EQ(pthread_attr_setguardsize(attr, 1000), 0);
	EXPECT_EQ(pthread_attr_getguardsize(attr, &size), 0);
	EXPECT_EQ(size, 1000u);
#endif

	EXPECT_EQ(pthread_attr_setstacksize(attr, 1), EINVAL);
	EXPECT_EQ(pthread_attr_setstacksize(attr, PTHREAD_STACK_MIN), 0);
	EXPECT_EQ(pthread_attr_getstacksize(attr, &size), 0);
	EXPECT_EQ(size, static_cast<size_t>(PTHREAD_STACK_MIN));
}

TEST(ThreadAttribute, TakesPoliciesAndPriorities)
{
	Attributes attributes;
	pthread_attr_t *const attr = &attributes.value;

	for (int policy : {SCHED_FIFO, SCHED_RR}) {
		const int lowest = sched_get_priority_min(policy), highest = sched_get_priority_max(policy);
		EXPECT_EQ(pthread_attr_setschedpolicy(attr, policy), 0);

		for (int priority : {lowest, (lowest + highest) / 2, highest}) {
			sched_param parameter{};
			parameter.sched_priority = priority;
			EXPECT_EQ(pthread_attr_setschedparam(attr, &parameter), 0);
			parameter.sched_priority = -1;
			EXPECT_EQ(pthread_attr_getschedparam(attr, &parameter), 0);
			EXPECT_EQ(parameter.sched_priority, priority);
		}
	}

	EXPECT_EQ(pthread_attr_setschedpolicy(attr, 77), EINVAL);
#ifndef LACKS_SCHEDULING_CHECKS
	sched_param out_of_range {};
	out_of_range.sched_priority = sched_get_priority_max(SCHED_RR) + 1;
	EXPECT_EQ(pthread_attr_setschedparam(attr, &out_of_range), EINVAL);
#endif
}

TEST(ThreadAttribute, TheStackHasTheSizeThatWasAskedFor)
{
	// Uses the stack in steps of 16 KB until the rest is a quarter
	static int (*volatile use)(size_t) = [](size_t steps) {
		volatile char block[16384];
		memset(const_cast<char *>(block), static_cast<int>(steps), sizeof(block));
		return steps == 0 ? block[0] : use(steps - 1) + block[sizeof(block) - 1];
	};

	for (size_t size : {size_t(0), size_t(256 * 1024), size_t(4 * 1024 * 1024)}) {
		Attributes attributes;

		if (size) {
			ASSERT_EQ(pthread_attr_setstacksize(&attributes.value, size), 0);
		}

		EXPECT_EQ(pthread_attr_getstacksize(&attributes.value, &size), 0);
		size_t steps = std::min<size_t>(size, 8 * 1024 * 1024) / 16384 * 3 / 4;
		pthread_t thread;
		ASSERT_EQ(pthread_create(&thread, &attributes.value, [](void *argument) {
			use(*static_cast<size_t *>(argument));
			return argument;
		}, &steps), 0);
		EXPECT_EQ(pthread_join(thread, nullptr), 0);
	}

	// WHEN: the size is more than any address space has
	// THEN: it is an error instead of a small stack
	Attributes attributes;

	if (pthread_attr_setstacksize(&attributes.value, size_t(1) << 50) == 0) {
		pthread_t thread;
		EXPECT_EQ(pthread_create(&thread, &attributes.value, next_byte, nullptr), EAGAIN);
	}
}

TEST(ThreadAttribute, TooMuchStackGivesNoThread)
{
	pthread_attr_t attributes;
	pthread_t thread;
	ASSERT_EQ(pthread_attr_init(&attributes), 0);

	if (pthread_attr_setstacksize(&attributes, static_cast<size_t>(1) << 47) == 0) {
		EXPECT_EQ(pthread_create(&thread, &attributes, [](void *argument) { return argument; }, nullptr), EAGAIN);
	}

	EXPECT_EQ(pthread_attr_destroy(&attributes), 0);
}

TEST(Scheduling, PrioritiesHaveARange)
{
	for (int policy : {SCHED_FIFO, SCHED_RR}) {
		EXPECT_GE(sched_get_priority_max(policy) - sched_get_priority_min(policy), 31);
	}

	EXPECT_LE(sched_get_priority_min(SCHED_OTHER), sched_get_priority_max(SCHED_OTHER));
#ifndef LACKS_SCHEDULING_CHECKS
	EXPECT_ERRNO(sched_get_priority_max(77), EINVAL);
	EXPECT_ERRNO(sched_get_priority_min(77), EINVAL);
#endif
	EXPECT_EQ(sched_yield(), 0);
}

TEST(Scheduling, AThreadKeepsItsPolicyWithoutPermission)
{
	// GIVEN: the policy and priority of this thread
	int policy = -1;
	sched_param parameter{};
	EXPECT_EQ(pthread_getschedparam(pthread_self(), &policy, &parameter), 0);
	EXPECT_EQ(policy, SCHED_OTHER);

	// WHEN: the same values are set
	// THEN: nothing changes
	EXPECT_EQ(pthread_setschedparam(pthread_self(), policy, &parameter), 0);

	// WHEN: they make no sense
	EXPECT_EQ(pthread_setschedparam(pthread_self(), 77, &parameter), EINVAL);

	// WHEN: a real-time policy is asked for, as px4_task_spawn_cmd() does
	sched_param highest{};
	highest.sched_priority = sched_get_priority_max(SCHED_FIFO);
	const int result = pthread_setschedparam(pthread_self(), SCHED_FIFO, &highest);

	// THEN: it is refused or it is in effect
	EXPECT_TRUE(result == EPERM || result == 0) << result;
	int seen = -1;
	EXPECT_EQ(pthread_getschedparam(pthread_self(), &seen, &highest), 0);
	EXPECT_EQ(seen, result == 0 ? SCHED_FIFO : policy);
	EXPECT_EQ(highest.sched_priority, result == 0 ? sched_get_priority_max(SCHED_FIFO) : parameter.sched_priority);
	EXPECT_EQ(pthread_setschedparam(pthread_self(), policy, &parameter), 0);
}

#ifndef LACKS_PROCESS_SCHEDULING
TEST(Scheduling, AProcessKeepsItsPolicyWithoutPermission)
{
	// GIVEN: the priority of this process, which drivers read before they lower it for a while
	const int policy = SCHED_OTHER;
	sched_param parameter{};
	EXPECT_EQ(sched_getparam(0, &parameter), 0);
	EXPECT_GE(parameter.sched_priority, sched_get_priority_min(policy));
	EXPECT_LE(parameter.sched_priority, sched_get_priority_max(policy));

	// WHEN: the same values are set
	// THEN: nothing changes
	EXPECT_EQ(sched_setparam(0, &parameter), 0);
	const int former = sched_setscheduler(0, policy, &parameter);
#ifndef LACKS_FORMER_POLICY
	EXPECT_EQ(former, policy);
#else
	EXPECT_EQ(former, 0);
#endif

	// WHEN: they make no sense
	sched_param wrong{};
	wrong.sched_priority = sched_get_priority_max(policy) + 1;
	EXPECT_ERRNO(sched_setparam(0, &wrong), EINVAL);
	EXPECT_ERRNO(sched_setscheduler(0, policy, &wrong), EINVAL);
	EXPECT_ERRNO(sched_setscheduler(0, 77, &parameter), EINVAL);

	// WHEN: there is no such process
	EXPECT_ERRNO(sched_getparam(0x7ffffff0, &wrong), ESRCH);
	EXPECT_ERRNO(sched_setparam(0x7ffffff0, &parameter), ESRCH);
	EXPECT_ERRNO(sched_setscheduler(0x7ffffff0, policy, &parameter), ESRCH);

	// WHEN: a real-time policy is asked for
	// THEN: it is refused or it is in effect
	sched_param real_time{};
	real_time.sched_priority = sched_get_priority_min(SCHED_RR);
	const bool allowed = sched_setscheduler(0, SCHED_RR, &real_time) != -1;
	EXPECT_TRUE(allowed || errno == EPERM) << strerror(errno);
	EXPECT_NE(sched_setscheduler(0, policy, &parameter), -1);
}
#endif

TEST(Scheduling, ANewThreadCanAskForARealTimePolicy)
{
	// GIVEN: the attributes that PX4 uses for its tasks
	Attributes attributes;
	sched_param parameter{};
	parameter.sched_priority = sched_get_priority_max(SCHED_FIFO) - 5;
	EXPECT_EQ(pthread_attr_setinheritsched(&attributes.value, PTHREAD_EXPLICIT_SCHED), 0);
	EXPECT_EQ(pthread_attr_setschedpolicy(&attributes.value, SCHED_FIFO), 0);
	EXPECT_EQ(pthread_attr_setschedparam(&attributes.value, &parameter), 0);

	// THEN: the thread is refused, or it has the policy
	pthread_t thread;
	const int result = pthread_create(&thread, &attributes.value, [](void *argument) {
		int policy = -1;
		sched_param seen{};
		EXPECT_EQ(pthread_getschedparam(pthread_self(), &policy, &seen), 0);
		EXPECT_EQ(policy, SCHED_FIFO);
		EXPECT_EQ(seen.sched_priority, sched_get_priority_max(SCHED_FIFO) - 5);
		return argument;
	}, nullptr);

	if (result == 0) {
		EXPECT_EQ(pthread_join(thread, nullptr), 0);

	} else {
		EXPECT_EQ(result, EPERM);
	}

	// WHEN: the scheduling is inherited
	// THEN: the attributes do not matter, and the thread starts
	EXPECT_EQ(pthread_attr_setinheritsched(&attributes.value, PTHREAD_INHERIT_SCHED), 0);
	ASSERT_EQ(pthread_create(&thread, &attributes.value, next_byte, nullptr), 0);
	EXPECT_EQ(pthread_join(thread, nullptr), 0);
}

#ifndef LACKS_THREAD_NAMES
TEST(ThreadName, CanBeSetForAnyThread)
{
	std::atomic<bool> release{false};
	Thread other([&] { eventually([&] { return release.load(); }); });
	char name[16] {};

	// WHEN: names are given to this thread and another one
	EXPECT_EQ(pthread_setname_np(pthread_self(), "wq:rate_ctrl"), 0);
	EXPECT_EQ(pthread_setname_np(other.id(), "fifteen_letters"), 0);

	// THEN: each keeps its own
	EXPECT_EQ(pthread_getname_np(pthread_self(), name, sizeof(name)), 0);
	EXPECT_STREQ(name, "wq:rate_ctrl");
	EXPECT_EQ(pthread_getname_np(other.id(), name, sizeof(name)), 0);
	EXPECT_STREQ(name, "fifteen_letters");

	// THEN: a new thread has the name of the one that starts it, until it gets one of its own
	Thread([] {
		char inherited[16] {};
		EXPECT_EQ(pthread_getname_np(pthread_self(), inherited, sizeof(inherited)), 0);
		EXPECT_STREQ(inherited, "wq:rate_ctrl");
	}).join();

	// THEN: a longer name is refused as a whole, and so is a short buffer
	EXPECT_EQ(pthread_setname_np(pthread_self(), "sixteen_letters_"), ERANGE);
	EXPECT_EQ(pthread_getname_np(pthread_self(), name, sizeof(name)), 0);
	EXPECT_STREQ(name, "wq:rate_ctrl");
	EXPECT_EQ(pthread_getname_np(pthread_self(), name, 4), ERANGE);
	release = true;
}
#endif
