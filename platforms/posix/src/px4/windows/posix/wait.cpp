/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file wait.cpp
 *
 * How a thread blocks and how others end that, see wait.h and Wakeup in thread.h.
 */

#include "thread.h"

#include <errno.h>
#include <time.h>

#include <algorithm>

#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002 // Windows 10 1803
#endif

namespace px4_posix
{

namespace threads
{

void Wakeup::notify()
{
	_notifications.fetch_add(1);

	if (is_alone()) {
		return;
	}

	if (_on_objects.load()) {
		// A timer set to a time in the past takes half a millisecond on Windows 11 if another one has just expired
		SetEvent(_event);

	} else {
		WakeByAddressSingle(&_notifications);
	}
}

DWORD Wakeup::wait(uint32_t seen, const Deadline &deadline, const HANDLE *objects, DWORD count)
{
	if (count == 0 && deadline.ns == NEVER.ns) {
		if (is_alone()) { // this wait has no end
			TerminateProcess(GetCurrentProcess(), EXIT_BY_SIGNAL | SIGABRT);
		}

		WaitOnAddress(&_notifications, &seen, sizeof(seen), INFINITE);
		return count;
	}

	if (!_timer) {
		// Wine accepts the flag and ignores it, its timers are precise anyway
		_timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
	}

	if (!_event) {
		_event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
	}

	if (!_timer || !_event) { // also if Windows is out of memory: look again every millisecond
		Sleep(1);
		const DWORD result = count ? WaitForMultipleObjects(count, objects, FALSE, 0) : WAIT_TIMEOUT;
		return result == WAIT_TIMEOUT ? count : result;
	}

	const bool has_deadline = deadline.ns != NEVER.ns;

	if (has_deadline) {
		const int64_t left = deadline.ns - clock_ns(deadline.clock);

		if (left <= 0) {
			return count;
		}

		// A waiting thread is not told that the system time was set, or that the computer has slept, which
		// QueryPerformanceCounter() counts and a relative timer does not: look again every second
		LARGE_INTEGER due;
		due.QuadPart = -((std::min(left, NS_PER_S) + 99) / 100);
		SetWaitableTimer(_timer, &due, 0, nullptr, nullptr, FALSE);
	}

	HANDLE all[MAXIMUM_WAIT_OBJECTS];
	std::copy(objects, objects + count, all);
	all[count] = _event;
	all[count + 1] = _timer;
	DWORD result = count;
	_on_objects.store(true);

	if (_notifications.load() == seen) {
		result = WaitForMultipleObjects(count + 1 + has_deadline, all, FALSE, INFINITE);
	}

	_on_objects.store(false);
	return result;
}

} // namespace threads

using namespace threads;

namespace
{

/** Blocks other signals than usual until the end of the scope. */
class Mask
{
public:
	Mask(Thread &self, const sigset_t *mask) : _self(self), _blocked(self.blocked)
	{
		if (mask) {
			_self.blocked = *mask;
		}
	}

	~Mask() { _self.blocked = _blocked; }

	Mask(const Mask &) = delete;
	Mask &operator=(const Mask &) = delete;

private:
	Thread &_self;
	const sigset_t _blocked;
};

} // namespace

bool run_handlers(Restart restart, const sigset_t *mask)
{
	Thread &self = current();
	const Mask during_the_wait(self, mask);
	const Handled handled = is_cancelled(self) ? Handled::interrupting : run_signal_handlers(self);
	return handled == Handled::interrupting || (handled == Handled::restartable && restart == Restart::never);
}

int wait_for(const HANDLE *objects, DWORD count, const Deadline &deadline, Restart restart, const sigset_t *mask,
	     Handlers handlers)
{
	Thread &self = current();
	const Mask during_the_wait(self, mask);

	for (;;) {
		const uint32_t seen = self.wakeup.notifications();
		int end = 0;

		if (handlers == Handlers::run ? run_handlers(restart) : is_cancelled(self) || has_signals(self)) {
			end = WAIT_INTERRUPTED;

		} else if (has_passed(deadline)) {
			end = WAIT_TIMED_OUT;
		}

		// The objects come first: they are looked at once more before the wait ends for another reason
		const DWORD result = !end ? self.wakeup.wait(seen, deadline, objects, count)
				     : count ? WaitForMultipleObjects(count, objects, FALSE, 0) : WAIT_TIMEOUT;

		if (result < count) {
			return static_cast<int>(result);
		}

		if (result == WAIT_FAILED) {
			return WAIT_BROKEN;
		}

		if (end) {
			return end;
		}
	}
}

int interrupted()
{
	pthread_testcancel();
	errno = EINTR;
	return -1;
}

} // namespace px4_posix
