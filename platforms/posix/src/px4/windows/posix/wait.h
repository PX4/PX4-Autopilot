/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file wait.h
 *
 * The only way in which a function of this layer blocks.
 *
 * In POSIX a signal handler and a cancellation request end a blocking call. Windows knows neither,
 * so pthread_kill(), kill() and pthread_cancel() have to find the thread and wake it. They find it
 * in wait_for(). A thread that blocks anywhere else cannot be interrupted.
 *
 * A function that blocks looks like this:
 *
 *	pthread_testcancel();                                  // 1
 *	const Deadline deadline = deadline_after(timeout);     // 2
 *	... start the operation, which signals `event` when it is done ...
 *	const int result = wait_for(&event, 1, deadline, Restart::allowed);
 *
 *	if (result < 0) {
 *		... undo what was started ...                  // 3
 *		return result == WAIT_TIMED_OUT ? fail(EAGAIN) : interrupted(); // 4
 *	}
 *
 *  1. POSIX ends a cancelled thread in every function that is a cancellation point, also when the
 *     function would not have to block.
 *  2. Once per call, before a loop, so that waiting again does not start the time again.
 *  3. After CancelIoEx() an operation ends at once, so GetOverlappedResult() may wait for it. If it
 *     was successful after all, its result counts and not the interruption: bytes would be lost.
 *  4. As the last statement. interrupted() does not return if the thread is cancelled.
 *
 * Sections under an SRWLOCK that only move memory do not count as blocking. Never call wait_for()
 * with such a lock held: it may run a signal handler, which may call any function of the layer.
 */

#pragma once

#include <px4_posix/threads.h>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <stdint.h>

struct timespec;

namespace px4_posix
{

constexpr int64_t NS_PER_S = 1000000000;

/**
 * A point in time on a clock of <time.h>, in nanoseconds since the epoch of that clock.
 *
 * A wait ends when this clock has reached the time and never because Windows reports a timeout:
 * Windows measures timeouts in ticks and can be a tick early. If CLOCK_REALTIME is set, or the
 * computer has slept, which CLOCK_MONOTONIC counts, a wait notices that within a second.
 */
struct Deadline {
	clockid_t clock;
	int64_t ns;
};

/** The deadline of a wait without a timeout. */
constexpr Deadline NEVER{1 /* CLOCK_MONOTONIC */, INT64_MAX};

/** The time `ns` nanoseconds from now on CLOCK_MONOTONIC. Nothing overflows: more than 292 years are NEVER. */
Deadline deadline_after(int64_t ns);

/** An absolute time as the functions of POSIX take it. The caller has checked tv_nsec. */
Deadline deadline_at(clockid_t clock, const struct timespec &time);

/** Now on a clock, in nanoseconds since its epoch. The clock must be valid. */
int64_t clock_ns(clockid_t clock);

/** Whether a wait goes on after a signal handler that was installed with SA_RESTART. */
enum class Restart {
	allowed, ///< read(), write(), send(), recv(), accept(), connect(), waitpid(), flock(), ...
	never    ///< poll(), select(), all sleeps, and a socket call with SO_RCVTIMEO or SO_SNDTIMEO
};

constexpr int WAIT_TIMED_OUT = -1;   ///< the deadline has passed
constexpr int WAIT_INTERRUPTED = -2; ///< a signal handler ran, or the thread is cancelled: see interrupted()
constexpr int WAIT_BROKEN = -3;      ///< an object is not valid, GetLastError() has the reason

/** So many objects fit into one wait_for(). The thread's own event and timer take the last places of Windows' 64. */
constexpr DWORD WAIT_OBJECTS_MAX = MAXIMUM_WAIT_OBJECTS - 2;

/** What wait_for() does with the handlers of signals that arrive. */
enum class Handlers {
	run, ///< they run inside of it
	left ///< for run_handlers(): it ends with WAIT_INTERRUPTED as soon as there is one to run
};

/**
 * Blocks the calling thread until one of the objects is signalled, the deadline has passed, a signal
 * handler ran or the thread is cancelled.
 *
 * Handlers of signals that arrive for this thread run inside this function, one after the other.
 * They may call every function of the layer, this one too. A signal that arrived shortly before the
 * call also ends it, so no signal is lost between a check of the caller and the wait.
 *
 * The objects come first: if one of them is signalled, the result is its index, even if the deadline
 * has passed or a signal arrived as well. A deadline in the past therefore asks for the state of the
 * objects without blocking. As with WaitForMultipleObjects(), an auto-reset event is reset if its
 * index is returned, and only then.
 *
 * @param objects handles with SYNCHRONIZE access: events, processes, threads, semaphores, timers
 * @param count 0 to WAIT_OBJECTS_MAX. With 0 this is a sleep that signals interrupt
 * @param mask signals that the thread blocks during the wait instead of those of pthread_sigmask(), for
 *        ppoll(), pselect() and sigsuspend(). A signal that is pending and not in this mask ends the wait
 * @param handlers Handlers::left if other threads can see that this one waits, as in the list of an object. A
 *        handler can take long, wait for the same object or end the thread, so the caller first leaves the list
 *
 * @return the lowest index of a signalled object, or WAIT_TIMED_OUT, WAIT_INTERRUPTED or WAIT_BROKEN
 */
int wait_for(const HANDLE *objects, DWORD count, const Deadline &deadline, Restart restart,
	     const sigset_t *mask = nullptr, Handlers handlers = Handlers::run);

/**
 * Runs the handlers of the signals that have arrived for the calling thread, with the same mask as the wait.
 *
 * @return whether the function that has waited ends with interrupted(), because of a handler or a cancellation
 */
bool run_handlers(Restart restart, const sigset_t *mask = nullptr);

/**
 * Ends a function whose wait was interrupted, as in `return interrupted();`.
 *
 * If the thread is cancelled, it ends here: its cleanup handlers run, and this function does not
 * return. Otherwise errno becomes EINTR.
 *
 * @return -1
 */
int interrupted();

/** The exit code of a process that a signal has ended is this value plus the number of the signal. */
constexpr DWORD EXIT_BY_SIGNAL = 0xE0535000;

/**
 * For Ctrl+C, before its signal is sent. POSIX discards what is typed already, unless the terminal has NOFLSH.
 * Windows takes the key out of the input itself. In console.cpp.
 */
void on_interrupt_key();

/** For waitpid(), once for each child that has ended: times() reports the sum. */
void add_child_time(HANDLE process);

} // namespace px4_posix
