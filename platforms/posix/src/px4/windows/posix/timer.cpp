/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file timer.cpp
 *
 * timer_create() and its relatives.
 *
 * One thread of the layer waits for the next expiration of all timers. The first timer that is set
 * starts it. It is no thread of the program: it takes no signals, and the program ends without it.
 *
 * A timer has a place for its signal of its own, so its signal never fails for lack of memory. While the
 * signal has not been delivered, further expirations only count, for timer_getoverrun().
 */

#include "thread.h"

#include <errno.h>
#include <stdlib.h>
#include <time.h>

#include <algorithm>
#include <iterator>

using namespace px4_posix;
using namespace px4_posix::threads;

namespace
{

struct Timer {
	uintptr_t id{0};             ///< 0 while the entry is free
	clockid_t clock;
	struct sigevent event;
	Deadline due;                ///< NEVER if the timer is not armed
	int64_t interval;
	QueuedSignal signal;
};

SRWLOCK timers_lock = SRWLOCK_INIT; ///< taken before all other locks of the layer
Timer timers[TIMER_MAX];
uintptr_t created = 0;
Thread *service = nullptr;

/** What the thread of a SIGEV_THREAD timer gets. */
struct Notification {
	void (*function)(union sigval);
	union sigval value;
};

void *notify(void *argument)
{
	const Notification notification = *static_cast<Notification *>(argument);
	free(argument);
	sigset_t none;
	sigemptyset(&none);
	pthread_sigmask(SIG_SETMASK, &none, nullptr); // the thread that started this one takes no signals
	notification.function(notification.value);
	return nullptr;
}

/** Tells the program that a timer has expired. More than one expiration if the service thread is late. */
void expire(Timer &timer, int expirations)
{
	if (timer.event.sigev_notify == SIGEV_SIGNAL) {
		send_signal_of_timer(timer.signal, expirations);

	} else if (timer.event.sigev_notify == SIGEV_THREAD) {
		Notification *notification = static_cast<Notification *>(malloc(sizeof(Notification)));
		pthread_attr_t attr;
		pthread_attr_init(&attr);

		if (timer.event.sigev_notify_attributes) {
			attr = *timer.event.sigev_notify_attributes;
		}

		pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED); // its id stays unknown
		pthread_t thread;

		if (notification) {
			*notification = {timer.event.sigev_notify_function, timer.event.sigev_value};

			if (pthread_create(&thread, &attr, notify, notification) != 0) {
				free(notification);
			}
		}
	}
}

void *serve(void *)
{
	Thread &self = current();

	for (;;) {
		const uint32_t seen = self.wakeup.notifications();
		int64_t left = INT64_MAX;
		{
			const LockGuard guard(timers_lock);

			for (Timer &timer : timers) {
				if (timer.id && timer.due.ns != NEVER.ns) {
					const int64_t now = clock_ns(timer.due.clock);

					if (timer.due.ns <= now) {
						const int64_t missed = timer.interval ? (now - timer.due.ns) / timer.interval : 0;
						expire(timer, static_cast<int>(std::min<int64_t>(missed + 1, DELAYTIMER_MAX)));
						const int64_t last = timer.due.ns + missed * timer.interval;
						timer.due.ns = timer.interval && timer.interval < NEVER.ns - last ? last + timer.interval : NEVER.ns;
					}

					if (timer.due.ns != NEVER.ns) {
						left = std::min(left, std::max<int64_t>(0, timer.due.ns - now));
					}
				}
			}
		}
		self.wakeup.wait(seen, deadline_after(left)); // for a second at most, to notice that the clock was set
	}
}

/** The timer with this id, or null. The caller holds the lock. */
Timer *find_timer(timer_t id)
{
	Timer *timer = std::find_if(std::begin(timers), std::end(timers), [id](const Timer & t) { return t.id == reinterpret_cast<uintptr_t>(id); });
	return id && timer != std::end(timers) ? timer : nullptr;
}

struct itimerspec remaining(const Timer &timer)
{
	struct itimerspec time {};

	if (timer.due.ns != NEVER.ns) {
		time.it_value = to_timespec(std::max<int64_t>(1, timer.due.ns - clock_ns(timer.due.clock))); // 0 means that it is not armed
		time.it_interval = to_timespec(timer.interval);
	}

	return time;
}

} // namespace

int timer_create(clockid_t clock, struct sigevent *event, timer_t *id)
{
	if (!can_wait_for(clock)) {
		return fail(clock == CLOCK_PROCESS_CPUTIME_ID || clock == CLOCK_THREAD_CPUTIME_ID ? ENOTSUP : EINVAL);
	}

	if (event && (event->sigev_notify < SIGEV_SIGNAL || event->sigev_notify > SIGEV_THREAD
		      || (event->sigev_notify == SIGEV_SIGNAL && (event->sigev_signo < 1 || event->sigev_signo >= NSIG)))) {
		return fail(EINVAL);
	}

	const LockGuard guard(timers_lock);
	Timer *timer = std::find_if(std::begin(timers), std::end(timers), [](const Timer & t) { return !t.id && !is_waiting(t.signal); });

	if (timer == std::end(timers)) {
		return fail(EAGAIN);
	}

	*timer = Timer{};
	timer->id = ++created;
	timer->clock = clock;
	timer->due = NEVER;
	*id = reinterpret_cast<timer_t>(timer->id);

	if (event) {
		timer->event = *event;

	} else {
		timer->event.sigev_notify = SIGEV_SIGNAL;
		timer->event.sigev_signo = SIGALRM;
		timer->event.sigev_value.sival_ptr = *id;
	}

	timer->signal.info.si_signo = timer->event.sigev_signo;
	timer->signal.info.si_code = SI_TIMER;
	timer->signal.info.si_value = timer->event.sigev_value;
	return 0;
}

int timer_delete(timer_t id)
{
	const LockGuard guard(timers_lock);
	Timer *timer = find_timer(id);

	if (!timer) {
		return fail(EINVAL);
	}

	timer->id = 0; // a signal that waits for delivery keeps the entry until then
	return 0;
}

int timer_settime(timer_t id, int flags, const struct itimerspec *value, struct itimerspec *old_value)
{
	if (!is_valid(&value->it_value) || !is_valid(&value->it_interval) || value->it_value.tv_sec < 0 || value->it_interval.tv_sec < 0) {
		return fail(EINVAL);
	}

	const LockGuard guard(timers_lock);
	Timer *timer = find_timer(id);

	if (!timer) {
		return fail(EINVAL);
	}

	if (old_value) {
		*old_value = remaining(*timer);
	}

	const Deadline time = deadline_at(timer->clock, value->it_value);
	timer->interval = deadline_at(timer->clock, value->it_interval).ns;
	timer->due = time.ns == 0 ? NEVER : flags & TIMER_ABSTIME ? time : deadline_after(time.ns);

	if (!service) {
		service = create_service_thread(serve);

		if (!service) {
			timer->due = NEVER;
			return fail(EAGAIN);
		}
	}

	service->wakeup.notify();
	return 0;
}

int timer_gettime(timer_t id, struct itimerspec *value)
{
	const LockGuard guard(timers_lock);
	const Timer *timer = find_timer(id);

	if (!timer) {
		return fail(EINVAL);
	}

	*value = remaining(*timer);
	return 0;
}

int timer_getoverrun(timer_t id)
{
	const LockGuard guard(timers_lock);
	const Timer *timer = find_timer(id);
	return timer ? overruns_of_timer(timer->signal) : fail(EINVAL);
}
