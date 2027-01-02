/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file poll.cpp
 *
 * Waiting for any number of objects of any kind.
 *
 * Every thread has two events. While the thread waits, each object that it waits for has Windows set one
 * of them when something changes, so two handles are enough for hundreds of descriptors. The events do
 * not say what has changed: the thread asks every object again.
 *
 * No change is lost, because of three rules:
 *
 *  1. Only the thread itself resets its events: the first one before it begins to watch, the second one
 *     by starting an operation. No thread starts an operation for another one.
 *  2. After the last start it asks every object, and looks for operations that have ended already.
 *  3. What comes later sets an event that stays set until the thread has waited for it.
 */

#include "descriptor.h"

#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sys/select.h>

#include <algorithm>
#include <memory>

namespace px4_posix
{

static_assert(READABLE == POLLIN, "same value as in <poll.h>");
static_assert(URGENT == POLLPRI, "same value as in <poll.h>");
static_assert(WRITABLE == POLLOUT, "same value as in <poll.h>");
static_assert(BROKEN == POLLERR, "same value as in <poll.h>");
static_assert(HUNG_UP == POLLHUP, "same value as in <poll.h>");
static_assert(CLOSED == POLLNVAL, "same value as in <poll.h>");

/** One object that the calling thread waits for. */
class Watch
{
public:
	/**
	 * @param events conditions that the thread waits for
	 * @param always conditions that also count if they are not among `events`
	 */
	void set(Reference<Object> object, short events, short always)
	{
		_object = std::move(object);
		_waiter.events = events;
		_always = always;
	}

	/** Has Windows report changes with the events of this thread. Returns what Object::watch() returns. */
	DWORD start(HANDLE event, HANDLE operation_event);
	void stop();

	/** Finds out which conditions hold now. */
	bool check()
	{
		_result = !_object ? 0 : _object->_closed ? CLOSED : _object->poll(_waiter.events) & (_waiter.events | _always);
		return _result;
	}

	short result() const { return _result; }

	/** What the thread has to wait for besides its events, or null. */
	HANDLE handle() const { return _handle; }

	/** Whether an operation has been started for this watch, and whether it has ended. */
	bool has_operation() const { return _waiter.operation.hEvent != nullptr; }
	bool has_ended() const { return has_operation() && HasOverlappedIoCompleted(&_waiter.operation); }

private:
	Reference<Object> _object;
	Waiter _waiter{};
	HANDLE _handle{nullptr};
	short _always{0};
	short _result{0};
};

DWORD Watch::start(HANDLE event, HANDLE operation_event)
{
	_waiter.operation = OVERLAPPED{};
	_waiter.handle = _handle = nullptr;

	if (!_object) {
		return INFINITE;
	}

	Object &object = *_object;
	_waiter.event = event;
	_waiter.operation_event = operation_event;
	const LockGuard guard(object._waiters_lock);
	_waiter.next = object._waiters;
	object._waiters = &_waiter;
	const short events = object._watched ? object._watched_events | _waiter.events : _waiter.events;

	if (!object._watched || events != object._watched_events) {
		if (object._watched) { // from here on that thread hears of a change when this one stops
			object.unwatch(*object._watched);
		}

		object._watched = &_waiter;
		object._watched_events = events;
		object._look_again = object.watch(_waiter, events);
	}

	_handle = _waiter.handle;
	return object._look_again;
}

void Watch::stop()
{
	if (!_object) {
		return;
	}

	Object &object = *_object;
	const LockGuard guard(object._waiters_lock);
	Waiter **link = &object._waiters;

	while (*link != &_waiter) {
		link = &(*link)->next;
	}

	*link = _waiter.next;

	if (object._watched == &_waiter) {
		object.unwatch(_waiter);
		object._watched = nullptr;

		// The others start again, and Windows watches for the first that does
		for (Waiter *waiter = object._waiters; waiter; waiter = waiter->next) {
			SetEvent(waiter->event);
		}
	}
}

DWORD Object::watch(Waiter &, short)
{
	return INFINITE;
}

void Object::unwatch(Waiter &)
{
}

void Object::wake()
{
	const SharedLockGuard guard(_waiters_lock);

	for (Waiter *waiter = _waiters; waiter; waiter = waiter->next) {
		SetEvent(waiter->event);
	}
}

void Object::send_away_waiters()
{
	const Deadline deadline = deadline_after(NS_PER_S); // on a busy computer a thread can wait 200 ms for a processor

	for (wake(); clock_ns(CLOCK_MONOTONIC) < deadline.ns; Sleep(1)) {
		const SharedLockGuard guard(_waiters_lock);

		if (!_waiters) {
			return;
		}
	}
}

namespace
{

/** Where each thread keeps an event. Windows closes it when the thread ends. */
DWORD new_slot()
{
	return FlsAlloc([](void *event) { CloseHandle(event); });
}

DWORD event_slot()
{
	static const DWORD slot = new_slot();
	return slot;
}

DWORD operation_event_slot()
{
	static const DWORD slot = new_slot();
	return slot;
}

HANDLE event_in(DWORD slot)
{
	HANDLE event = FlsGetValue(slot);

	if (!event) {
		event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
		FlsSetValue(slot, event);
	}

	return event;
}

} // namespace

HANDLE this_threads_event() { return event_in(operation_event_slot()); }

void operation_started(Waiter &waiter, BOOL result)
{
	if (result || GetLastError() != ERROR_IO_PENDING) {
		waiter.operation.Internal = 0; // it runs no more
	}
}

void end_operation(HANDLE handle, OVERLAPPED &operation)
{
	if (!HasOverlappedIoCompleted(&operation)) {
		CancelIoEx(handle, &operation);
	}

	// Takes microseconds. The event does not help: something else may have set it
	while (!HasOverlappedIoCompleted(&operation)) {
		SwitchToThread(); // mostly it has ended already
	}
}

namespace
{

int check(Watch *watches, size_t count)
{
	int ready = 0;

	for (size_t i = 0; i < count; ++i) {
		ready += watches[i].check();
	}

	return ready;
}

/**
 * Waits until a condition holds for at least one of the objects.
 *
 * @param mask signals that the thread blocks during the wait, or null for those that it blocks anyway
 * @param had_signal see wait_until_ready()
 * @return for how many objects one does, 0 after the deadline, -1 with errno, or INTERRUPTED
 */
int wait_for_any(Watch *watches, size_t count, const Deadline &deadline, Restart restart, const sigset_t *mask = nullptr,
		 bool *had_signal = nullptr)
{
	int ready = check(watches, count);

	while (ready == 0 && clock_ns(deadline.clock) < deadline.ns) {
		const HANDLE event = event_in(event_slot());
		const HANDLE operation_event = event_in(operation_event_slot());
		HANDLE handles[WAIT_OBJECTS_MAX] {event};
		DWORD handle_count = 1;
		DWORD look_again = INFINITE;
		int result = 0;
		bool has_operation = false;
		bool has_ended = false;
		ResetEvent(event); // no object has this thread in its list at the moment

		for (size_t i = 0; i < count; ++i) {
			look_again = std::min(look_again, watches[i].start(event, operation_event));

			if (watches[i].handle() && handle_count < WAIT_OBJECTS_MAX - 1) {
				handles[handle_count++] = watches[i].handle();
			}
		}

		// What happened before Windows began to watch
		ready = check(watches, count);

		// An operation that ended before the last one began has set the event in vain
		for (size_t i = 0; i < count; ++i) {
			has_operation |= watches[i].has_operation();
			has_ended |= watches[i].has_ended();
		}

		if (has_operation) { // otherwise the event can still be set by an operation of the last round
			handles[handle_count++] = operation_event;
		}

		if (ready == 0 && !has_ended) {
			const Deadline next = look_again == INFINITE ? NEVER : deadline_after(look_again * INT64_C(1000000));
			result = wait_for(handles, handle_count, next.ns < deadline.ns ? next : deadline, restart, mask, Handlers::left);
		}

		for (size_t i = 0; i < count; ++i) {
			watches[i].stop();
		}

		// A signal handler can do everything: wait for the same objects, take a second to end, or end the thread
		const bool is_interrupted = run_handlers(restart, mask);

		if (ready == 0) {
			ready = check(watches, count);
		}

		if (ready == 0 && is_interrupted) {
			return INTERRUPTED;
		}

		if (had_signal) {
			*had_signal = is_interrupted;
		}

		if (ready == 0 && result == WAIT_BROKEN) {
			return fail_windows(); // the console that the thread waits for is gone
		}
	}

	return ready;
}

/** Room for the watches of one call. A few need no memory from the heap. */
class Watches
{
public:
	explicit Watches(size_t count) : _many(count > FEW ? new Watch[count] : nullptr) {}

	Watch *data() { return _many ? _many.get() : _few; }

private:
	static constexpr size_t FEW = 8;

	Watch _few[FEW];
	std::unique_ptr<Watch[]> _many;
};

bool is_valid(const struct timespec &time)
{
	return time.tv_sec >= 0 && time.tv_nsec >= 0 && time.tv_nsec < NS_PER_S;
}

int64_t nanoseconds(const struct timespec &time)
{
	return time.tv_sec < INT64_MAX / NS_PER_S ? time.tv_sec * NS_PER_S + time.tv_nsec : INT64_MAX;
}

/** Each condition has a second name in <poll.h>, for data of a certain priority. */
constexpr struct {
	short condition;
	short names;
} NAMES[] {{READABLE, POLLIN | POLLRDNORM}, {URGENT, POLLPRI | POLLRDBAND}, {WRITABLE, POLLOUT | POLLWRNORM | POLLWRBAND}};

short conditions_for(short events)
{
	short conditions = 0;

	for (const auto &name : NAMES) {
		conditions |= (events & name.names) ? name.condition : 0;
	}

	return conditions;
}

/** The events that a caller sees who has asked for `events`. */
short events_for(short conditions, short events)
{
	short result = conditions & (POLLERR | POLLHUP | POLLNVAL);

	for (const auto &name : NAMES) {
		result |= (conditions & name.condition) ? events & name.names : 0;
	}

	return result;
}

int poll_entries(struct pollfd *entries, unsigned long count, const Deadline &deadline, const sigset_t *mask)
{
	if (count > OPEN_MAX) { // more than there are descriptors
		return fail(EINVAL);
	}

	Watches watches(count);

	int closed = 0;

	for (unsigned long i = 0; i < count; ++i) {
		entries[i].revents = 0;

		if (entries[i].fd >= 0) {
			Reference<Object> object = find(entries[i].fd);

			if (!object) {
				entries[i].revents = POLLNVAL;
				++closed;
			}

			watches.data()[i].set(std::move(object), conditions_for(entries[i].events), POLLERR | POLLHUP | POLLNVAL);
		}
	}

	// A closed descriptor is a result, so there is no reason to wait for others
	const int ready = closed ? check(watches.data(), count) : wait_for_any(watches.data(), count, deadline, Restart::never, mask);

	if (ready < 0) {
		return ready;
	}

	for (unsigned long i = 0; i < count; ++i) {
		entries[i].revents |= events_for(watches.data()[i].result(), entries[i].events);
	}

	return ready + closed;
}

/** One of the three sets of select(). */
struct Selection {
	uint64_t *words;
	short event;      ///< what its descriptors are waited for
	short conditions; ///< what leaves a descriptor in the set

	bool has(int fd) const { return words && (words[fd / 64] >> (fd % 64) & 1); }
};

using Selections = Selection[3];

/** Calls a function with every descriptor below `count` that is in one of the sets. */
template<class Function>
void for_each_selected(int count, const Selections &sets, Function function)
{
	for (int fd = 0; fd < count; ++fd) {
		if (sets[0].has(fd) || sets[1].has(fd) || sets[2].has(fd)) {
			function(fd);
		}
	}
}

int select_descriptors(int count, const Selections &sets, const Deadline &deadline, const sigset_t *mask)
{
	size_t used = 0;
	for_each_selected(count, sets, [&](int) { ++used; });
	Watches watches(used);

	Watch *watch = watches.data();
	bool closed = false;

	for_each_selected(count, sets, [&](int fd) {
		short events = 0;
		short conditions = POLLNVAL;

		for (const Selection &set : sets) {
			if (set.has(fd)) {
				events |= set.event;
				conditions |= set.conditions;
			}
		}

		Reference<Object> object = find(fd);
		closed |= !object;
		(watch++)->set(std::move(object), events, conditions);
	});

	const int ready = closed ? fail(EBADF) : wait_for_any(watches.data(), used, deadline, Restart::never, mask);

	if (ready < 0) {
		return ready;
	}

	int result = 0;
	watch = watches.data();

	for_each_selected(count, sets, [&](int fd) {
		const short conditions = (watch++)->result();
		closed |= conditions == POLLNVAL;

		for (const Selection &set : sets) {
			if (set.has(fd)) {
				if (conditions & set.conditions) {
					++result;

				} else {
					set.words[fd / 64] &= ~(UINT64_C(1) << (fd % 64));
				}
			}
		}
	});

	return closed ? fail(EBADF) : result;
}

} // namespace

int wait_until_ready(Object &object, short events, const Deadline &deadline, Restart restart, bool *had_signal)
{
	Watch watch;
	watch.set(object.reference(), events, POLLERR | POLLHUP | POLLNVAL);
	const int ready = wait_for_any(&watch, 1, deadline, restart, nullptr, had_signal);
	return ready > 0 && watch.result() == CLOSED ? fail(EBADF) : ready;
}

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_poll(struct pollfd *entries, unsigned long count, int timeout_ms)
{
	pthread_testcancel();
	const Deadline deadline = timeout_ms < 0 ? NEVER : deadline_after(timeout_ms * INT64_C(1000000));
	const int result = poll_entries(entries, count, deadline, nullptr);
	return result == INTERRUPTED ? interrupted() : result;
}

int px4_posix_ppoll(struct pollfd *entries, unsigned long count, const struct timespec *timeout, const sigset_t *mask)
{
	pthread_testcancel();

	if (timeout && !is_valid(*timeout)) {
		return fail(EINVAL);
	}

	const int result = poll_entries(entries, count, timeout ? deadline_after(nanoseconds(*timeout)) : NEVER, mask);
	return result == INTERRUPTED ? interrupted() : result;
}

int px4_posix_select(int count, uint64_t *readable, uint64_t *writable, uint64_t *exceptional,
		     const struct timespec *timeout, const sigset_t *mask)
{
	pthread_testcancel();

	if (count < 0 || count > FD_SETSIZE || (timeout && !is_valid(*timeout))) {
		return fail(EINVAL);
	}

	// The end of a stream and an error end the wait of a reader, and an error that of a writer
	const Selections sets {
		{readable, POLLIN, POLLIN | POLLHUP | POLLERR},
		{writable, POLLOUT, POLLOUT | POLLERR},
		{exceptional, POLLPRI, POLLPRI},
	};
	const int result = select_descriptors(count, sets, timeout ? deadline_after(nanoseconds(*timeout)) : NEVER, mask);
	return result == INTERRUPTED ? interrupted() : result;
}
