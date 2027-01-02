/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_timer.cpp
 *
 * Timers that send a signal or start a thread.
 */

#include "clocks.h"
#include "reference_gaps.h"
#include "signals.h"

#include <algorithm>
#include <atomic>
#include <limits>
#include <thread>

#ifndef LACKS_TIMERS

using conformance::Blocked;
using conformance::from_nanoseconds;
using conformance::Handler;
using conformance::in_ms;
using conformance::nanoseconds;
using conformance::set_of;
using conformance::Stopwatch;

namespace
{

/** A timer that is deleted at the end of the scope. */
struct Timer {
	/** Sends a signal with this object as its value. */
	explicit Timer(int number, clockid_t clock = CLOCK_MONOTONIC) : _number(number)
	{
		sigevent event{};
		event.sigev_notify = SIGEV_SIGNAL;
		event.sigev_signo = number;
		event.sigev_value.sival_ptr = this;
		EXPECT_EQ(timer_create(clock, &event, &id), 0);
	}

	/** Calls a function in a thread. */
	explicit Timer(void (*function)(sigval), clockid_t clock = CLOCK_MONOTONIC)
	{
		sigevent event{};
		event.sigev_notify = SIGEV_THREAD;
		event.sigev_notify_function = function;
		event.sigev_value.sival_int = 4321;
		EXPECT_EQ(timer_create(clock, &event, &id), 0);
	}

	~Timer()
	{
		EXPECT_EQ(timer_delete(id), 0);

		// A signal that still waits would end the program when the test unblocks it
		sigset_t pending;

		while (_number != 0 && sigpending(&pending) == 0 && sigismember(&pending, _number) == 1) {
			const sigset_t set = set_of({_number});
			int taken;
			EXPECT_EQ(sigwait(&set, &taken), 0);
		}
	}

	void set(double first_ms, double interval_ms = 0) const
	{
		const itimerspec value{from_nanoseconds(static_cast<long long>(interval_ms * 1e6)),
				       from_nanoseconds(static_cast<long long>(first_ms * 1e6))};
		EXPECT_EQ(timer_settime(id, 0, &value, nullptr), 0);
	}

	double remaining_ms() const
	{
		itimerspec value{};
		EXPECT_EQ(timer_gettime(id, &value), 0);
		return static_cast<double>(nanoseconds(value.it_value)) / 1e6;
	}

	timer_t id{};

private:
	const int _number{0};
};

/** Waits for a blocked signal and returns its information. */
siginfo_t next_signal(int number, int limit_s = 10)
{
	const sigset_t set = set_of({number});
	const timespec limit{limit_s, 0};
	siginfo_t info{};
	EXPECT_EQ(sigtimedwait(&set, &info, &limit), number);
	return info;
}

bool stays_silent(int number, double ms)
{
	const sigset_t set = set_of({number});
	const timespec limit = from_nanoseconds(static_cast<long long>(ms * 1e6));
	return sigtimedwait(&set, nullptr, &limit) == -1 && errno == EAGAIN;
}

} // namespace

TEST(Timer, SendsOneSignalWhenTheTimeIsOver)
{
	const Blocked blocked{SIGUSR1};

	for (clockid_t clock : {CLOCK_MONOTONIC, CLOCK_REALTIME}) {
		const Timer timer(SIGUSR1, clock);
		EXPECT_LE(timer.remaining_ms(), 0);

		for (double ms : {1., 20.}) {
			// WHEN: the timer is started
			const Stopwatch time;
			timer.set(ms);
			const siginfo_t info = next_signal(SIGUSR1);

			// THEN: the signal comes no earlier, and it says where it comes from
			EXPECT_GE(time.ms(), ms);
			EXPECT_LT(time.ms(), ms + 2000);
			EXPECT_EQ(info.si_signo, SIGUSR1);
			EXPECT_EQ(info.si_code, SI_TIMER);
			EXPECT_EQ(info.si_value.sival_ptr, &timer);
		}

		// THEN: there is only one
		EXPECT_TRUE(stays_silent(SIGUSR1, 50));
		EXPECT_LE(timer.remaining_ms(), 0);
	}
}

TEST(Timer, RepeatsWithItsInterval)
{
	const Handler handler(SIGUSR1);
	const Timer timer(SIGUSR1);
	const Stopwatch time;
	timer.set(20, 10);

	// WHEN: ten expirations have been handled
	int expirations = 0;

	while (Handler::calls < 10 && time.seconds() < 20) {
		usleep(1000);
	}

	expirations = Handler::calls;

	// THEN: nine intervals have passed since the first one, not less
	EXPECT_GE(time.ms(), 20 + (expirations - 1) * 10);
	itimerspec value{};
	EXPECT_EQ(timer_gettime(timer.id, &value), 0);
	EXPECT_EQ(nanoseconds(value.it_interval), 10000000);
	EXPECT_LE(nanoseconds(value.it_value), 10000000);

	// WHEN: it is stopped
	timer.set(0);
	usleep(20000);
	const int calls = Handler::calls;
	usleep(50000);

	// THEN: it is silent
	EXPECT_EQ(Handler::calls, calls);
	EXPECT_LE(timer.remaining_ms(), 0);
}

TEST(Timer, CountsWhatNobodyTook)
{
	// GIVEN: a timer that expires every 5 ms while its signal is blocked
	const Blocked blocked{SIGUSR1};
	const Timer timer(SIGUSR1);
	timer.set(5, 5);
	const Stopwatch time;
	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	// WHEN: the signal is taken
	next_signal(SIGUSR1);

	// THEN: only one was waiting, and the others are counted
	const int missed = timer_getoverrun(timer.id);
	EXPECT_GE(missed, 5);
	EXPECT_LE(missed, time.ms() / 5);
	timer.set(0);
}

TEST(Timer, TellsWhatIsLeft)
{
	const Blocked blocked{SIGUSR1};
	const Timer timer(SIGUSR1);
	timer.set(10000, 500);
	const double first = timer.remaining_ms();
	EXPECT_LE(first, 10000);
	EXPECT_GT(first, 5000);
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_LE(timer.remaining_ms(), first - 20);

	// WHEN: it is set again
	// THEN: the old setting is returned
	const itimerspec next{{0, 0}, {20, 0}};
	itimerspec old{};
	EXPECT_EQ(timer_settime(timer.id, 0, &next, &old), 0);
	EXPECT_EQ(nanoseconds(old.it_interval), 500000000);
	EXPECT_GT(nanoseconds(old.it_value), 5000000000);
	EXPECT_GT(timer.remaining_ms(), 15000);
}

TEST(Timer, TakesAPointInTime)
{
	const Blocked blocked{SIGUSR1};

	for (clockid_t clock : {CLOCK_MONOTONIC, CLOCK_REALTIME}) {
		const Timer timer(SIGUSR1, clock);
		itimerspec value{};
		value.it_value = in_ms(clock, 30);
		EXPECT_EQ(timer_settime(timer.id, TIMER_ABSTIME, &value, nullptr), 0);

		// THEN: the time that is left is relative
		EXPECT_LE(timer.remaining_ms(), 30);
		next_signal(SIGUSR1);
		EXPECT_TRUE(conformance::reached(clock, value.it_value));

		// WHEN: the point is in the past
		// THEN: the timer expires at once
		value.it_value = in_ms(clock, -1000);
		const Stopwatch time;
		EXPECT_EQ(timer_settime(timer.id, TIMER_ABSTIME, &value, nullptr), 0);
		next_signal(SIGUSR1);
		EXPECT_LT(time.ms(), 2000);
	}
}

TEST(Timer, SendsSigalrmUnlessToldOtherwise)
{
	// GIVEN: a timer without a description of what it does
	const Blocked blocked{SIGALRM};
	timer_t timer;
	ASSERT_EQ(timer_create(CLOCK_MONOTONIC, nullptr, &timer), 0);
	const itimerspec soon{{0, 0}, {0, 1000000}};
	EXPECT_EQ(timer_settime(timer, 0, &soon, nullptr), 0);

	// THEN: it sends SIGALRM
	EXPECT_EQ(next_signal(SIGALRM).si_code, SI_TIMER);
	EXPECT_EQ(timer_delete(timer), 0);
}

TEST(Timer, StartsItsThreadWithAttributes)
{
	// GIVEN: a timer that calls a function in a thread with a large stack
	static std::atomic<size_t> size;
	size = 0;
	pthread_attr_t attributes;
	ASSERT_EQ(pthread_attr_init(&attributes), 0);
	ASSERT_EQ(pthread_attr_setstacksize(&attributes, 6000000), 0);
	sigevent event{};
	event.sigev_notify = SIGEV_THREAD;
	event.sigev_notify_attributes = &attributes;
	event.sigev_notify_function = [](sigval) {
		// THEN: 5 MB of it can be used
		volatile char large[5000000];

		for (size_t i = 0; i < sizeof(large); i += 4096) {
			large[i] = 1;
		}

		size = sizeof(large);
	};
	timer_t timer;
	ASSERT_EQ(timer_create(CLOCK_MONOTONIC, &event, &timer), 0);
	const itimerspec soon{{0, 0}, {0, 1000000}};
	EXPECT_EQ(timer_settime(timer, 0, &soon, nullptr), 0);
	const Stopwatch time;

	while (size == 0 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(size, 5000000u);
	EXPECT_EQ(timer_delete(timer), 0);
	EXPECT_EQ(pthread_attr_destroy(&attributes), 0);
}

TEST(Timer, CanCallAFunctionInAThread)
{
	static std::atomic<int> calls, value;
	static std::atomic<pthread_t> thread;
	calls = 0;
	{
		const Timer timer([](sigval argument) {
			value = argument.sival_int;
			thread = pthread_self();
			calls++;
		});
		const Stopwatch time;
		timer.set(20, 5);

		while (calls < 5 && time.seconds() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		// THEN: the function gets the value, and it runs somewhere else
		EXPECT_GE(calls, 5);
		EXPECT_GE(time.ms(), 20 + 4 * 5);
		EXPECT_EQ(value, 4321);
		EXPECT_EQ(pthread_equal(thread, pthread_self()), 0);
	}

	// THEN: after the end of the timer no new call begins, while the last ones may still be on their way
	std::this_thread::sleep_for(std::chrono::milliseconds(30));
	const int after = calls;
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	EXPECT_LT(calls - after, 20);
}

TEST(Timer, CanWorkWithoutANotification)
{
	sigevent event{};
	event.sigev_notify = SIGEV_NONE;
	timer_t timer;
	ASSERT_EQ(timer_create(CLOCK_MONOTONIC, &event, &timer), 0);
	const itimerspec value{{0, 0}, {5, 0}};
	EXPECT_EQ(timer_settime(timer, 0, &value, nullptr), 0);
	itimerspec left{};
	EXPECT_EQ(timer_gettime(timer, &left), 0);
	EXPECT_GT(nanoseconds(left.it_value), 1000000000);
	EXPECT_EQ(timer_delete(timer), 0);
}

TEST(Timer, ManyCanRunAtTheSameTime)
{
	// GIVEN: thirty timers with different times, set in no order
	const Blocked blocked{SIGRTMIN};
	std::vector<std::unique_ptr<Timer>> timers;
	const Stopwatch time;

	for (int i = 0; i < 30; i++) {
		timers.emplace_back(new Timer(SIGRTMIN));
		timers.back()->set(5 + (i * 7) % 30);
	}

	// THEN: each one arrives once, and none too early
	std::vector<const void *> seen;

	for (int i = 0; i < 30; i++) {
		const siginfo_t info = next_signal(SIGRTMIN);
		seen.push_back(info.si_value.sival_ptr);

		for (int k = 0; k < 30; k++) {
			if (timers[k].get() == seen.back()) {
				EXPECT_GE(time.ms(), 5 + (k * 7) % 30) << k;
			}
		}
	}

	for (const auto &timer : timers) {
		EXPECT_EQ(std::count(seen.begin(), seen.end(), timer.get()), 1);
	}
}

TEST(Timer, AnIntervalCanBeLongerThanTheTimeThatIsLeft)
{
	// GIVEN: a timer that has expired once, and whose next time no clock can show
	const Handler handler(SIGUSR1);
	const Timer timer(SIGUSR1), other(SIGUSR2);
	const itimerspec value{{std::numeric_limits<time_t>::max(), 0}, {0, 1000000}};
	EXPECT_EQ(timer_settime(timer.id, 0, &value, nullptr), 0);

	while (Handler::calls == 0) {
		usleep(1000);
	}

	// WHEN: somebody sets another timer
	other.set(100000);
	usleep(20000);

	// THEN: the first one does not expire again
	EXPECT_EQ(Handler::calls, 1);
}

TEST(Timer, RefusesWhatMakesNoSense)
{
	timer_t id;
	sigevent event{};
	event.sigev_notify = SIGEV_NONE;
	EXPECT_ERRNO(timer_create(conformance::kNoClock, &event, &id), EINVAL);

	const Timer timer(SIGUSR1);
	itimerspec wrong{{0, 0}, {1, 1000000000}};
	EXPECT_ERRNO(timer_settime(timer.id, 0, &wrong, nullptr), EINVAL);
	wrong.it_value = {1, -1};
	EXPECT_ERRNO(timer_settime(timer.id, 0, &wrong, nullptr), EINVAL);
	EXPECT_LE(timer.remaining_ms(), 0);
}

#endif // LACKS_TIMERS
