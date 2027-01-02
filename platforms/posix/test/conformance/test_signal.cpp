/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_signal.cpp
 *
 * Signals within the process: handlers, masks, waiting, and calls that a signal ends early.
 */

#include "blocking.h"
#include "clocks.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"
#include "sockets.h"
#include "threads.h"

#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <string.h>
#include <sys/select.h>

#include <functional>
#include <set>
#include <stdexcept>

using conformance::Blocked;
using conformance::BlockingCall;
using conformance::exit_code;
using conformance::Fd;
using conformance::from_nanoseconds;
using conformance::Handler;
using conformance::Pipe;
using conformance::Silence;
using conformance::set_of;
using conformance::spawn;
using conformance::status_of_child;
using conformance::Stopwatch;
using conformance::Thread;

namespace
{

bool is_pending(int number)
{
	sigset_t set;
	EXPECT_EQ(sigpending(&set), 0);
	return sigismember(&set, number) == 1;
}

bool is_blocked(int number)
{
	sigset_t set;
	EXPECT_EQ(pthread_sigmask(SIG_BLOCK, nullptr, &set), 0);
	return sigismember(&set, number) == 1;
}

/** Writes and returns what goes to the standard error output meanwhile. */
std::string captured_errors(const std::function<void()> &write_something)
{
	Pipe pipe;
	const Fd saved{dup(STDERR_FILENO)};
	EXPECT_EQ(fflush(stderr), 0);
	EXPECT_EQ(dup2(pipe.writer, STDERR_FILENO), STDERR_FILENO);
	write_something();
	fflush(stderr);
	EXPECT_EQ(dup2(saved, STDERR_FILENO), STDERR_FILENO);
	pipe.writer.reset();
	char text[1000] {};
	EXPECT_GE(read(pipe.reader, text, sizeof(text) - 1), 0);
	return text;
}

} // namespace

TEST(SignalSet, HoldsEverySignal)
{
	sigset_t set;
	EXPECT_EQ(sigemptyset(&set), 0);

	for (int number : {SIGHUP, SIGINT, SIGKILL, SIGUSR1, SIGTERM, SIGCHLD}) {
		EXPECT_EQ(sigismember(&set, number), 0);
		EXPECT_EQ(sigaddset(&set, number), 0);
		EXPECT_EQ(sigismember(&set, number), 1);
		EXPECT_EQ(sigismember(&set, SIGUSR2), 0);
	}

	EXPECT_EQ(sigdelset(&set, SIGINT), 0);
	EXPECT_EQ(sigismember(&set, SIGINT), 0);
	EXPECT_EQ(sigismember(&set, SIGTERM), 1);
	EXPECT_EQ(sigfillset(&set), 0);
	EXPECT_EQ(sigismember(&set, SIGUSR2), 1);

#ifndef LACKS_SIGNAL_SET_CHECKS

	for (int number : {0, -1, 1000}) {
		EXPECT_ERRNO(sigaddset(&set, number), EINVAL);
		EXPECT_ERRNO(sigdelset(&set, number), EINVAL);
		EXPECT_ERRNO(sigismember(&set, number), EINVAL);
	}

#endif
}

TEST(Signal, RaiseReturnsAfterTheHandler)
{
	const Handler handler(SIGUSR1);
	EXPECT_EQ(raise(SIGUSR1), 0);
	EXPECT_EQ(Handler::calls, 1);
	EXPECT_NE(pthread_equal(Handler::thread, pthread_self()), 0);
	errno = 0;
	EXPECT_NE(raise(1000), 0);
	EXPECT_EQ(errno, EINVAL);
	EXPECT_EQ(raise(0), 0);
	EXPECT_EQ(Handler::calls, 1);
}

TEST(Signal, HandlersCanBeAskedForAndChanged)
{
	// GIVEN: a signal with its default action
	struct sigaction before {};
	EXPECT_EQ(sigaction(SIGUSR1, nullptr, &before), 0);
	EXPECT_EQ(before.sa_handler, SIG_DFL);
	{
		const Handler handler(SIGUSR1, SA_RESTART);

		// THEN: the present handler can be read without a change
		struct sigaction now {};
		EXPECT_EQ(sigaction(SIGUSR1, nullptr, &now), 0);
		EXPECT_NE(now.sa_handler, SIG_DFL);
		EXPECT_TRUE(now.sa_flags & SA_RESTART);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(Handler::calls, 1);

		// WHEN: the signal is ignored
		const auto counting = signal(SIGUSR1, SIG_IGN);
		EXPECT_EQ(counting, now.sa_handler);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(Handler::calls, 1);

		// THEN: the older function returns the handler before it too
		EXPECT_EQ(signal(SIGUSR1, counting), SIG_IGN);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(Handler::calls, 3);
	}
	EXPECT_EQ(sigaction(SIGUSR1, nullptr, &before), 0);
	EXPECT_EQ(before.sa_handler, SIG_DFL);

	// THEN: two signals cannot have handlers, and other numbers are no signals
	struct sigaction action {};
	action.sa_handler = SIG_IGN;

	for (int number : {SIGKILL, SIGSTOP, 0, -1, 1000}) {
		EXPECT_ERRNO(sigaction(number, &action, nullptr), EINVAL);
		errno = 0;
		EXPECT_EQ(signal(number, SIG_IGN), SIG_ERR);
		EXPECT_EQ(errno, EINVAL);
	}
}

TEST(Signal, FlagsChangeWhatHappensDuringAHandler)
{
	static std::string order;
	auto nested = [](int) {
		order += "(";

		if (order.size() < 3) {
			raise(SIGUSR1);
		}

		order += ")";
	};

	// WHEN: a handler raises its own signal
	// THEN: the second call waits for the end of the first, or not with SA_NODEFER
	order.clear();
	{
		const Handler handler(SIGUSR1, 0, nested);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(order, "()()");
	}
	order.clear();
	{
		const Handler handler(SIGUSR1, SA_NODEFER, nested);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(order, "((()))");
	}

	// WHEN: the mask of the handler has another signal
	// THEN: that one waits as well
	order.clear();
	{
		const Handler other(SIGUSR2, 0, [](int) { order += "2"; });
		struct sigaction action {};
		action.sa_handler = [](int) { order += "("; raise(SIGUSR2); order += ")"; };
		action.sa_mask = set_of({SIGUSR2});
		const Handler first(SIGUSR1);
		EXPECT_EQ(sigaction(SIGUSR1, &action, nullptr), 0);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(order, "()2");
		EXPECT_FALSE(is_blocked(SIGUSR2));
	}

	// WHEN: the handler is for one signal only
	const Handler once(SIGUSR1, SA_RESETHAND);
	EXPECT_EQ(raise(SIGUSR1), 0);
	EXPECT_EQ(Handler::calls, 1);
	struct sigaction now {};
	EXPECT_EQ(sigaction(SIGUSR1, nullptr, &now), 0);
	EXPECT_EQ(now.sa_handler, SIG_DFL);
}

TEST(Signal, ABlockedOneWaits)
{
	const Handler handler(SIGUSR1);
	{
		const Blocked blocked{SIGUSR1};
		EXPECT_TRUE(is_blocked(SIGUSR1));
		EXPECT_FALSE(is_pending(SIGUSR1));

		// WHEN: it is raised twice
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_EQ(raise(SIGUSR1), 0);
		EXPECT_TRUE(is_pending(SIGUSR1));
		EXPECT_EQ(Handler::calls, 0);
	}

	// THEN: it is delivered once, before the call that unblocks it returns
	EXPECT_EQ(Handler::calls, 1);
	EXPECT_FALSE(is_pending(SIGUSR1));
	EXPECT_FALSE(is_blocked(SIGUSR1));
}

CHILD(unblocks_a_signal)
{
	const sigset_t set = set_of({SIGTERM});

	if (pthread_sigmask(SIG_BLOCK, &set, nullptr) != 0 || raise(SIGTERM) != 0 || !is_pending(SIGTERM)) {
		return 1;
	}

	pthread_sigmask(SIG_UNBLOCK, &set, nullptr);
	return 2;
}

TEST(Signal, ABlockedOneEndsTheProcessLater)
{
	// WHEN: a signal that ends the process comes while it is blocked
	const int status = conformance::status_of_child(conformance::spawn("unblocks_a_signal"));

	// THEN: the process ends when it unblocks the signal, and not before
	EXPECT_TRUE(WIFSIGNALED(status));
	EXPECT_EQ(WTERMSIG(status), SIGTERM);
}

namespace
{

/** Extends, reduces and sets the mask. Returns the number of the first step that fails, or 0. */
int change_mask(int (*change)(int, const sigset_t *, sigset_t *))
{
	const sigset_t first = set_of({SIGUSR1}), second = set_of({SIGUSR2});
	const auto blocks = [](bool one, bool two) { return is_blocked(SIGUSR1) == one && is_blocked(SIGUSR2) == two; };
	sigset_t saved;

	if (change(SIG_BLOCK, &first, &saved) != 0 || !blocks(true, false)) {
		return 1;
	}

	if (change(SIG_BLOCK, &second, nullptr) != 0 || !blocks(true, true)) {
		return 2;
	}

	if (change(SIG_UNBLOCK, &first, nullptr) != 0 || !blocks(false, true)) {
		return 3;
	}

	if (change(SIG_SETMASK, &first, nullptr) != 0 || !blocks(true, false)) {
		return 4;
	}

	return change(SIG_SETMASK, &saved, nullptr) != 0 || !blocks(false, false) ? 5 : 0;
}

} // namespace

/** sigprocmask() is for programs with one thread. macOS changes the masks of all threads with it. */
CHILD(changes_its_mask)
{
	const int failed = change_mask(sigprocmask);
	const sigset_t set = set_of({SIGUSR1});
	return failed ? failed : sigprocmask(77, &set, nullptr) == -1 && errno == EINVAL && !is_blocked(SIGUSR1) ? 0 : 6;
}

TEST(Signal, TheMaskCanBeExtendedReducedAndSet)
{
	EXPECT_EQ(change_mask(pthread_sigmask), 0);
	EXPECT_EQ(exit_code(status_of_child(spawn("changes_its_mask"))), 0);

	// THEN: an unknown request changes nothing
	const sigset_t first = set_of({SIGUSR1});
	EXPECT_EQ(pthread_sigmask(77, &first, nullptr), EINVAL);
	EXPECT_FALSE(is_blocked(SIGUSR1));
	{
		// THEN: a new thread starts with the mask of its creator
		const Blocked blocked{SIGUSR1};
		Thread([] { EXPECT_TRUE(is_blocked(SIGUSR1)); }).join();
	}

	// THEN: two signals cannot be blocked, and asking for it is no error
	sigset_t saved;
	const sigset_t impossible = set_of({SIGKILL, SIGSTOP});
	EXPECT_EQ(pthread_sigmask(SIG_BLOCK, &impossible, &saved), 0);
	EXPECT_FALSE(is_blocked(SIGKILL) || is_blocked(SIGSTOP));
	EXPECT_EQ(pthread_sigmask(SIG_SETMASK, &saved, nullptr), 0);
}

TEST(Signal, ReachesTheThreadItIsSentTo)
{
	const Handler handler(SIGUSR1);
	std::atomic<bool> stop{false};
	Thread target([&] {
		while (!stop)
		{
			usleep(1000);
		}
	});

	// WHEN: this thread sends signals to another one
	for (int i = 1; i <= 50; i++) {
		EXPECT_EQ(pthread_kill(target.id(), SIGUSR1), 0);
		const Stopwatch time;

		while (Handler::calls < i && time.seconds() < 20) {
			std::this_thread::yield();
		}

		// THEN: the handler runs there
		ASSERT_EQ(Handler::calls, i);
		EXPECT_NE(pthread_equal(Handler::thread, target.id()), 0);
	}

	// THEN: number 0 only asks whether the thread is there. It is, until somebody joins it
	EXPECT_EQ(pthread_kill(target.id(), 0), 0);
	EXPECT_EQ(pthread_kill(pthread_self(), 1000), EINVAL);
	stop = true;
#ifndef LACKS_ZOMBIE_THREADS
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	EXPECT_EQ(pthread_kill(target.id(), 0), 0);
#endif
}

TEST(Signal, ReachesAThreadThatOnlyComputes)
{
	// GIVEN: a thread that waits for the handler without calling any function that blocks
	const Handler handler(SIGUSR1);
	std::atomic<bool> running{false}, sent{false};
	Thread target([&] {
		running = true;
		const Stopwatch time;

		if (applies(conformance::limits::signal_delivery))
		{
			while (!sent && time.seconds() < 20) {}

			EXPECT_EQ(Handler::calls, 0);
			usleep(1);

		} else
		{
			while (Handler::calls == 0 && time.seconds() < 20) {}
		}

		EXPECT_EQ(Handler::calls, 1);
	});

	while (!running) {
		std::this_thread::yield();
	}

	EXPECT_EQ(pthread_kill(target.id(), SIGUSR1), 0);
	sent = true;
}

TEST(Signal, KillSendsToTheProcess)
{
	const Handler handler(SIGUSR1);
	EXPECT_EQ(kill(getpid(), 0), 0);

	// THEN: a signal for the own process has been handled when the call returns, as no other thread takes it
	EXPECT_EQ(kill(getpid(), SIGUSR1), 0);
	EXPECT_EQ(Handler::calls, 1);
	EXPECT_ERRNO(kill(getpid(), 1000), EINVAL);
	EXPECT_ERRNO(kill(0x7ffffff0, 0), ESRCH);

	// WHEN: this thread blocks the signal and another one does not
	std::atomic<bool> ready{false}, stop{false};
	Thread other([&] {
		ready = true;

		while (!stop)
		{
			usleep(1000);
		}
	});

	while (!ready) {
		std::this_thread::yield();
	}

	const Blocked blocked{SIGUSR1};
	EXPECT_EQ(kill(getpid(), SIGUSR1), 0);
	const Stopwatch time;

	while (Handler::calls < 2 && time.seconds() < 20) {
		std::this_thread::yield();
	}

	// THEN: the other one handles it
	EXPECT_EQ(Handler::calls, 2);
	EXPECT_NE(pthread_equal(Handler::thread, other.id()), 0)
			<< (pthread_equal(Handler::thread, pthread_self()) ? "handled by the thread that blocks it" : "handled by a third thread");
	stop = true;
}

TEST(Signal, SuspendWaitsWithAMaskOfItsOwn)
{
	// GIVEN: two blocked signals, one of them pending
	const Handler first(SIGUSR1), second(SIGUSR2);
	const Blocked blocked{SIGUSR1, SIGUSR2};
	EXPECT_EQ(raise(SIGUSR2), 0);

	// WHEN: the thread waits for the other one
	sigset_t wait_for_first;
	EXPECT_EQ(sigfillset(&wait_for_first), 0);
	EXPECT_EQ(sigdelset(&wait_for_first, SIGUSR1), 0);
	const Stopwatch time;
	Thread sender([target = pthread_self()] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		EXPECT_EQ(pthread_kill(target, SIGUSR1), 0);
	});
	EXPECT_ERRNO(sigsuspend(&wait_for_first), EINTR);

	// THEN: only that one ends the wait, and the old mask is back
	EXPECT_GE(time.ms(), 50);
	EXPECT_EQ(Handler::calls, 1);
	EXPECT_TRUE(is_blocked(SIGUSR1));
	EXPECT_TRUE(is_pending(SIGUSR2));
}

TEST(Signal, WaitTakesABlockedSignalWithoutAHandler)
{
	const Handler handler(SIGUSR1);
	const Blocked blocked{SIGUSR1, SIGUSR2};
	const sigset_t both = set_of({SIGUSR1, SIGUSR2});
	int number = 0;

	// WHEN: a signal is pending already
	EXPECT_EQ(raise(SIGUSR1), 0);
	EXPECT_EQ(sigwait(&both, &number), 0);
	EXPECT_EQ(number, SIGUSR1);
	EXPECT_FALSE(is_pending(SIGUSR1));

	// WHEN: it arrives during the wait, for the thread or for the process
	for (bool process : {false, true}) {
		Thread sender([process, target = pthread_self()] {
			std::this_thread::sleep_for(std::chrono::milliseconds(30));
			EXPECT_EQ(process ? kill(getpid(), SIGUSR2) : pthread_kill(target, SIGUSR2), 0);
		});
		EXPECT_EQ(sigwait(&both, &number), 0);
		EXPECT_EQ(number, SIGUSR2);
	}

	// THEN: the handler is never called
	EXPECT_EQ(Handler::calls, 0);
}

#ifndef LACKS_REALTIME_SIGNALS

TEST(Signal, WaitCanHaveATimeLimit)
{
	const Blocked blocked{SIGUSR1};
	const sigset_t set = set_of({SIGUSR1});

	for (double ms : {1., 20.}) {
		const timespec limit = from_nanoseconds(static_cast<long long>(ms * 1e6));
		const Stopwatch time;
		EXPECT_ERRNO(sigtimedwait(&set, nullptr, &limit), EAGAIN);
		EXPECT_GE(time.ms(), ms);
		EXPECT_LT(time.ms(), 2000);
	}

	const timespec wrong{0, 1000000000}, long_time{10, 0};
	EXPECT_ERRNO(sigtimedwait(&set, nullptr, &wrong), EINVAL);
	sigval value{};
	value.sival_int = 42;
	EXPECT_EQ(sigqueue(getpid(), SIGUSR1, value), 0);
	siginfo_t info{};
	EXPECT_EQ(sigtimedwait(&set, &info, &long_time), SIGUSR1);
	EXPECT_EQ(info.si_signo, SIGUSR1);
	EXPECT_EQ(info.si_value.sival_int, 42);
}

/** Waits for a signal, and again if the thread has come back without one. */
static int take_one(const sigset_t &set, siginfo_t &info)
{
	const timespec long_time{10, 0};
	int number = sigtimedwait(&set, &info, &long_time);

#ifdef LACKS_ONE_WAKEUP_PER_SIGNAL

	while (number == -1 && errno == EINTR) {
		number = sigtimedwait(&set, &info, &long_time);
	}

#endif

	return number;
}

TEST(Signal, EachWaitingThreadGetsOne)
{
	// GIVEN: four threads that wait for the same signal
	const Blocked blocked{SIGRTMIN};
	static std::atomic<int> waiting, values;
	waiting = values = 0;
	std::vector<Thread> threads;
	threads.reserve(4);

	for (int i = 0; i < 4; i++) {
		threads.emplace_back([] {
			const sigset_t set = set_of({SIGRTMIN});
			siginfo_t info{};
			waiting++;
			EXPECT_EQ(take_one(set, info), SIGRTMIN);
			values += info.si_value.sival_int;
		});
	}

	while (waiting < 4) {
		usleep(1000);
	}

	usleep(20000);

	// WHEN: the process gets four signals at once
	for (int value : {1, 10, 100, 1000}) {
		sigval each{};
		each.sival_int = value;
		EXPECT_EQ(sigqueue(getpid(), SIGRTMIN, each), 0);
	}

	// THEN: every thread comes back with one of them
	threads.clear();
	EXPECT_EQ(values, 1111);
}

TEST(Signal, RealTimeSignalsAreQueuedWithTheirValues)
{
	static_assert(_POSIX_RTSIG_MAX >= 8, "the minimum of POSIX");
	EXPECT_GE(SIGRTMAX - SIGRTMIN, _POSIX_RTSIG_MAX - 1);
	const int low = SIGRTMIN, high = SIGRTMIN + 1;
	const Blocked blocked{low, high};
	const sigset_t both = set_of({low, high});

	// WHEN: signals are sent faster than they are taken
	for (int i = 0; i < 3; i++) {
		sigval value{};
		value.sival_int = 10 + i;
		EXPECT_EQ(sigqueue(getpid(), high, value), 0);
		value.sival_int = 20 + i;
		EXPECT_EQ(sigqueue(getpid(), low, value), 0);
	}

	// THEN: none is lost, the lower number comes first, and values keep their order
	for (int i = 0; i < 6; i++) {
		siginfo_t info{};
		EXPECT_EQ(sigwaitinfo(&both, &info), i < 3 ? low : high);
		EXPECT_EQ(info.si_signo, i < 3 ? low : high);
		EXPECT_EQ(info.si_code, SI_QUEUE);
		EXPECT_EQ(info.si_value.sival_int, i < 3 ? 20 + i : 10 + i - 3);
		EXPECT_EQ(info.si_pid, getpid());
	}

	EXPECT_FALSE(is_pending(low) || is_pending(high));
	EXPECT_ERRNO(sigqueue(getpid(), 1000, sigval{}), EINVAL);
	EXPECT_ERRNO(sigqueue(0x7ffffff0, 0, sigval{}), ESRCH);
}

TEST(Signal, AHandlerCanGetTheValue)
{
	static siginfo_t seen;
	struct sigaction action {}, saved {};
	action.sa_sigaction = [](int, siginfo_t *info, void *) { seen = *info; };
	action.sa_flags = SA_SIGINFO;
	EXPECT_EQ(sigaction(SIGUSR1, &action, &saved), 0);

	// WHEN: a pointer is sent along
	sigval value{};
	value.sival_ptr = &seen;
	EXPECT_EQ(sigqueue(getpid(), SIGUSR1, value), 0);
	EXPECT_EQ(seen.si_signo, SIGUSR1);
	EXPECT_EQ(seen.si_code, SI_QUEUE);
	EXPECT_EQ(seen.si_value.sival_ptr, &seen);

	// WHEN: the signal comes from kill()
	EXPECT_EQ(kill(getpid(), SIGUSR1), 0);
	EXPECT_EQ(seen.si_code, SI_USER);
	EXPECT_EQ(seen.si_pid, getpid());
	EXPECT_EQ(sigaction(SIGUSR1, &saved, nullptr), 0);
}

#endif // LACKS_REALTIME_SIGNALS

class Interruption : public testing::TestWithParam<BlockingCall>
{
};

TEST_P(Interruption, EndsTheCallWithEintr)
{
	// GIVEN: a thread that waits for something that does not happen
	const Handler handler(SIGUSR1);
	const Blocked blocked{SIGUSR2};
	Silence silence{GetParam().needs_child()};
	std::atomic<int> result{-1};
	const Stopwatch time;
	Thread waiting([&] { result = GetParam().call(silence); });

	// WHEN: it gets signals until the call returns. The first one may come before the call has begun, the last one
	// after the end of the thread
	while (result == -1 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		pthread_kill(waiting.id(), SIGUSR1);
	}

	// THEN: the handler has run and the call says why it ended
	EXPECT_EQ(result, EINTR);
	EXPECT_GE(Handler::calls, 1);
}

TEST_P(Interruption, RestartsTheCallIfTheHandlerWantsIt)
{
	const Handler handler(SIGUSR1, SA_RESTART);
	const Blocked blocked{SIGUSR2};
	Silence silence{GetParam().needs_child()};
	std::atomic<int> result{-1};
	Thread waiting([&] { result = GetParam().call(silence); });

	if (GetParam().finish) {
		// WHEN: a call without a time limit is interrupted
		for (int i = 0; i < 5; i++) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			EXPECT_EQ(pthread_kill(waiting.id(), SIGUSR1), 0);
		}

		const Stopwatch time;

		while (Handler::calls == 0 && time.seconds() < 20) {
			std::this_thread::yield();
		}

		// THEN: it goes on waiting, and succeeds in the end
		EXPECT_EQ(result, -1);
		GetParam().finish(silence);
		waiting.join();
		EXPECT_EQ(result, 0);
		return;
	}

	// THEN: sleeps and calls that wait for descriptors end all the same
	const Stopwatch time;

	while (result == -1 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		pthread_kill(waiting.id(), SIGUSR1);
	}

	EXPECT_EQ(result, EINTR);
}

static int other_side = -1;

TEST(Signal, EndsACallThatHasMovedAPart)
{
	// GIVEN: a call that sends more than there is room for, or that wants more than there is. A signal comes together with some
	// room or data, because the handler sees to that
	const conformance::UnixPair pair;
	other_side = pair.second;
	EXPECT_EQ(fcntl(other_side, F_SETFL, O_NONBLOCK), 0);
	std::vector<char> data(1 << 20);
	const ssize_t size = data.size();

	for (const bool sends : {true, false}) {
		const Handler handler(SIGUSR1, 0, [](int) {
			char part[10000] {};
			EXPECT_NE(read(other_side, part, sizeof(part)), 0);
			EXPECT_NE(write(other_side, part, sizeof(part)), 0);
		});
		std::atomic<ssize_t> result{0};
		const Thread waiting([&] { result = sends ? send(pair.first, data.data(), size, 0) : recv(pair.first, data.data(), size, MSG_WAITALL); });

		// WHEN: signals come until the call returns
		while (result == 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			pthread_kill(waiting.id(), SIGUSR1);
		}

		// THEN: that is before everything has gone through
		EXPECT_NE(result, size) << (sends ? "send()" : "recv()");
	}
}

static std::atomic<bool> handler_waits;

TEST_P(Interruption, LetsItsHandlerWaitToo)
{
	if (!GetParam().finish) {
		return; // the call ends with EINTR anyway
	}

	// GIVEN: a call that goes on after a handler, and a handler that waits a moment itself
	handler_waits = false;
	const Handler handler(SIGUSR1, SA_RESTART, [](int) {
		handler_waits = true;
		EXPECT_EQ(poll(nullptr, 0, 200), 0);
	});
	const Handler way_out(SIGUSR2);
	Silence silence{GetParam().needs_child()};
	std::atomic<int> result{-1};
	Thread waiting([&] { result = GetParam().call(silence); });
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_EQ(pthread_kill(waiting.id(), SIGUSR1), 0);

	while (!handler_waits) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	// WHEN: what the call waits for comes while the handler runs
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	GetParam().finish(silence);
	const Stopwatch time;

	while (result == -1 && time.seconds() < 5) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	// THEN: the call takes it when the handler has ended
	EXPECT_EQ(result, 0);

	if (result == -1) {
		EXPECT_EQ(pthread_kill(waiting.id(), SIGUSR2), 0); // so that the test ends
	}
}

INSTANTIATE_TEST_SUITE_P(Signal, Interruption, testing::ValuesIn(conformance::blocking_calls()), conformance::call_name);

TEST(Signal, AnInterruptedCallEndsWhateverWakesItsThread)
{
	// GIVEN: two threads that wait for the same pipe, the first one for a limited time
	const Pipe pipe;
	const Handler handler(SIGUSR1, 0, [](int) { usleep(400000); });
	Thread first([&pipe] {
		pollfd entry{pipe.reader, POLLIN, 0};
		EXPECT_EQ(poll(&entry, 1, 200), 0);
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	std::atomic<int> error{-1};
	Thread second([&pipe, &error] {
		char data;
		error = read(pipe.reader, &data, 1) == -1 ? errno : 0;
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	// WHEN: a signal interrupts the second one, and the wait of the first one ends while the handler runs
	EXPECT_EQ(pthread_kill(second.id(), SIGUSR1), 0);
	const Stopwatch time;

	while (error == -1 && time.seconds() < 5) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	// THEN: the call has ended because of the signal
	EXPECT_EQ(error, EINTR);
	EXPECT_EQ(write(pipe.writer, "x", 1), 1); // so that the test ends in any case
}

TEST(Signal, AnInterruptedSleepTellsTheRest)
{
	// GIVEN: a thread that sends signals every 60 ms
	const Handler handler(SIGUSR1);
	std::atomic<bool> stop{false};
	Thread sender([&stop, target = pthread_self()] {
		while (!stop)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(60));
			EXPECT_EQ(pthread_kill(target, SIGUSR1), 0);
		}
	});
	const timespec length{10, 0};
	double remaining = 10;

	// WHEN: a sleep of 10 s is interrupted after some time. A busy machine may begin the sleep late, so one of several
	// attempts has to last
	for (int attempt = 0; attempt < 20 && remaining > 10 - 0.05; attempt++) {
		timespec rest{};
		const Stopwatch time;
		EXPECT_ERRNO(nanosleep(&length, &rest), EINTR);

		// THEN: both parts make up the whole
		const double slept = time.seconds();
		remaining = static_cast<double>(conformance::nanoseconds(rest)) * 1e-9;
		EXPECT_GE(slept + remaining, 10 - 0.001);
		EXPECT_LE(remaining, 10);
		EXPECT_LT(slept, 5);
	}

	EXPECT_LE(remaining, 10 - 0.05);

	// THEN: the function for whole seconds returns them
	const unsigned seconds = sleep(10);
	EXPECT_GE(seconds, 5u);
	EXPECT_LE(seconds, 10u);
	stop = true;
}

TEST(Signal, AnIgnoredOneInterruptsNothing)
{
	// GIVEN: a signal that is ignored, and those that do nothing by default
	const Handler handler(SIGUSR1, 0, SIG_IGN);
	std::atomic<bool> finished{false}, stop{false};
	Thread sleeper([&] {
		const Stopwatch time;
		EXPECT_EQ(usleep(200000), 0);
		EXPECT_GE(time.ms(), 200);
		finished = true;

		for (; !stop; usleep(1000)) {} // a thread that has ended may refuse a signal
	});

	// WHEN: a sleeping thread gets them. PX4 wakes its threads with SIGCONT and has no handler for it
	while (!finished) {
		for (int number : {SIGUSR1, SIGCONT, SIGCHLD, SIGURG}) {
			EXPECT_EQ(pthread_kill(sleeper.id(), number), 0);
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}

	// THEN: it sleeps on, and it is still alive
	stop = true;
	sleeper.join();
}

TEST(Signal, LocksAreNotInterrupted)
{
	// GIVEN: threads that wait for a mutex, a condition variable and the end of another thread
	const Handler handler(SIGUSR1);
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER, held = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	std::atomic<bool> go{false};
	std::atomic<int> wrong{0};
	EXPECT_EQ(pthread_mutex_lock(&held), 0);
	Thread locker([&] {
		wrong += pthread_mutex_lock(&held) != 0;
		wrong += pthread_mutex_unlock(&held) != 0;
	});
	Thread waiter([&] {
		wrong += pthread_mutex_lock(&mutex) != 0;

		while (!go)
		{
			wrong += pthread_cond_wait(&condition, &mutex) != 0;
		}

		wrong += pthread_mutex_unlock(&mutex) != 0;
	});
	std::unique_ptr<Thread> joined(new Thread([&] {
		while (!go)
		{
			usleep(1000);
		}
	}));
	Thread joiner([&] { joined->join(); });

	// WHEN: they get signals. On a busy computer the first ones can be earlier than the waits
	const Stopwatch time;

	for (int i = 0; i < 10 || (Handler::calls < 3 && time.seconds() < 20); i++) {
		for (const Thread *thread : {&locker, &waiter, &joiner}) {
			EXPECT_EQ(pthread_kill(thread->id(), SIGUSR1), 0);
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}

	// THEN: handlers run, and no call returns an error because of them
	EXPECT_GE(Handler::calls, 3);
	EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
	go = true;
	EXPECT_EQ(pthread_cond_broadcast(&condition), 0);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	EXPECT_EQ(pthread_mutex_unlock(&held), 0);
	locker.join();
	waiter.join();
	joiner.join();
	EXPECT_EQ(wrong, 0);
}

TEST(Signal, AHandlerCanWaitForAThreadThatNeedsTheSameLock)
{
	// GIVEN: a thread that waits for a mutex, and a handler that interrupts it and reads from a pipe
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static int reader;
	static std::atomic<bool> reads;
	const Pipe pipe;
	reader = pipe.reader;
	reads = false;
	const Handler handler(SIGUSR1, SA_RESTART, [](int) {
		char c;
		reads = true;
		EXPECT_EQ(read(reader, &c, 1), 1);
	});
	const auto lock_and_unlock = [] {
		EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
		EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	};
	ASSERT_EQ(pthread_mutex_lock(&mutex), 0);
	const Thread first(lock_and_unlock);
	usleep(20000);
	EXPECT_EQ(pthread_kill(first.id(), SIGUSR1), 0);

	while (!reads) {
		usleep(1000);
	}

	// WHEN: another thread wants the mutex as well, and somebody unlocks it
	std::atomic<bool> has_had_it{false};
	const Thread second([&] {
		lock_and_unlock();
		has_had_it = true;
	});
	usleep(20000);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);

	// THEN: it gets the mutex, although the thread in the handler has waited for a longer time
	for (int i = 0; i < 2000 && !has_had_it; i++) {
		usleep(1000);
	}

	EXPECT_TRUE(has_had_it);
	EXPECT_EQ(write(pipe.writer, "x", 1), 1); // ends the handler
}

CHILD(ends_its_main_thread)
{
	// GIVEN: a thread that could handle a signal
	static std::atomic<bool> handled{false}, is_sent{false};
	pthread_t thread;
	struct sigaction action {};
	action.sa_handler = [](int) { handled = true; };
	EXPECT_EQ(sigaction(SIGUSR1, &action, nullptr), 0);
	EXPECT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		for (int i = 0; i < 5000 && !handled; i++) {
			usleep(1000);
		}

		_exit(handled ? 0 : 1);
		return argument;
	}, nullptr), 0);

	// WHEN: the process gets the signal while its main thread computes, and that thread ends then
	EXPECT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		const sigset_t set = set_of({SIGUSR1});
		EXPECT_EQ(pthread_sigmask(SIG_BLOCK, &set, nullptr), 0);
		EXPECT_EQ(kill(getpid(), SIGUSR1), 0);
		is_sent = true;
		return argument;
	}, nullptr), 0);

	while (!is_sent) {}

	pthread_exit(nullptr);
}

TEST(Signal, OneForTheProcessOutlivesTheMainThread)
{
	// THEN: one of the threads handles it
	EXPECT_EQ(exit_code(status_of_child(spawn("ends_its_main_thread"))), 0);
}

CHILD(throws)
{
	// GIVEN: a program that handles a signal, as px4 does
	struct sigaction action {};
	action.sa_handler = [](int) {};
	EXPECT_EQ(sigaction(SIGTERM, &action, nullptr), 0);

	// WHEN: nobody catches an exception
	if (args[0] == "thread") {
		Thread([] { throw std::runtime_error("nobody catches this one"); }).join();
	}

	throw std::runtime_error("nobody catches this one");
}

TEST(Signal, AnExceptionThatNobodyCatchesIsAnAbort)
{
	// THEN: std::terminate() ends the program, and not Windows with a code of its own
	for (const char *where : {"main", "thread"}) {
		const int status = status_of_child(spawn("throws", {where}));
		EXPECT_TRUE(WIFSIGNALED(status)) << where;
		EXPECT_EQ(WTERMSIG(status), SIGABRT) << where;
	}
}

TEST(Signal, PollCanTakeAMaskForItsTime)
{
	// GIVEN: a blocked signal that has arrived already
	const Handler handler(SIGUSR1);
	const Blocked blocked{SIGUSR1};
	EXPECT_EQ(raise(SIGUSR1), 0);
	sigset_t nothing;
	EXPECT_EQ(sigemptyset(&nothing), 0);
	const timespec long_time{10, 0};

	// WHEN: the mask of the call lets it in
	// THEN: it is handled and ends the call, and the mask is the old one
	EXPECT_ERRNO(pselect(0, nullptr, nullptr, nullptr, &long_time, &nothing), EINTR);
	EXPECT_EQ(Handler::calls, 1);
	EXPECT_TRUE(is_blocked(SIGUSR1));
#ifndef LACKS_PPOLL
	EXPECT_EQ(raise(SIGUSR1), 0);
	EXPECT_ERRNO(ppoll(nullptr, 0, &long_time, &nothing), EINTR);
	EXPECT_EQ(Handler::calls, 2);
	EXPECT_TRUE(is_blocked(SIGUSR1));
#endif
}

TEST(SignalText, NamesTheSignalOnTheErrorOutput)
{
	const std::string text = captured_errors([] { psignal(SIGINT, "stopped"); });
	EXPECT_EQ(text.find("stopped: "), 0u);
	EXPECT_EQ(text.back(), '\n');
#ifndef LACKS_PSIGNAL_TEXT
	EXPECT_EQ(text, std::string("stopped: ") + strsignal(SIGINT) + "\n");
#endif
#ifndef LACKS_PSIGINFO
	siginfo_t info {};
	info.si_signo = SIGINT;
	info.si_code = SI_USER;
	const std::string more = captured_errors([&] { psiginfo(&info, "stopped"); });
	EXPECT_EQ(more.find("stopped: "), 0u);
	EXPECT_NE(more.find(strsignal(SIGINT)), std::string::npos);
#endif
}

#ifndef LACKS_SIG2STR
TEST(SignalText, TranslatesNumbersAndNames)
{
	char name[SIG2STR_MAX];
	int number = 0;
	const std::pair<int, const char *> known[] {{SIGHUP, "HUP"}, {SIGINT, "INT"}, {SIGKILL, "KILL"}, {SIGUSR1, "USR1"}, {SIGCHLD, "CHLD"},
		{SIGRTMIN, "RTMIN"}, {SIGRTMIN + 1, "RTMIN+1"}, {SIGRTMAX, "RTMAX"}, {SIGRTMAX - 1, "RTMAX-1"}
	};

	for (const auto &signal : known) {
		EXPECT_EQ(sig2str(signal.first, name), 0);
		EXPECT_STREQ(name, signal.second);
		EXPECT_EQ(str2sig(signal.second, &number), 0);
		EXPECT_EQ(number, signal.first);
	}

	EXPECT_EQ(str2sig(std::to_string(SIGTERM).c_str(), &number), 0);
	EXPECT_EQ(number, SIGTERM);
	EXPECT_EQ(sig2str(1000, name), -1);
	EXPECT_EQ(str2sig("SIGINT", &number), -1);
	EXPECT_EQ(str2sig("nonsense", &number), -1);
}
#endif
