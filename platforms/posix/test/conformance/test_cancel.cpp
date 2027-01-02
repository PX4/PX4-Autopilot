/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_cancel.cpp
 *
 * Cancellation of threads. The server of the px4 shell ends the thread of a client this way when the client is gone.
 */

#include "blocking.h"
#include "files.h"
#include "known_limits.h"
#include "threads.h"

#include <sys/wait.h>
#include <termios.h>

using conformance::BlockingCall;
using conformance::Fd;
using conformance::in_ms;
using conformance::set_of;
using conformance::Silence;
using conformance::Stopwatch;

namespace
{

/** A thread that can be cancelled. The Thread of threads.h expects its function to return. */
class Cancellable
{
public:
	Cancellable(void *(*function)(void *), void *argument)
	{
		EXPECT_EQ(pthread_create(&_id, nullptr, function, argument), 0);
	}

	void cancel() const { EXPECT_EQ(pthread_cancel(_id), 0); }

	void *join() const
	{
		void *result = nullptr;
		EXPECT_EQ(pthread_join(_id, &result), 0);
		return result;
	}

	pthread_t id() const { return _id; }

private:
	pthread_t _id{};
};

std::atomic<int> cleanups{0};

void count_cleanup(void *)
{
	cleanups++;
}

/** Waits until a thread has said that it is about to block, and a little longer. */
void wait_for(const std::atomic<int> &state, int value)
{
	const Stopwatch time;

	while (state != value && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(state, value);
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
}

std::atomic<int> state{0};

} // namespace

class CancelledWait : public testing::TestWithParam<BlockingCall>
{
};

TEST_P(CancelledWait, EndsTheThread)
{
	// GIVEN: a thread that waits for something that does not happen
	struct Job {
		const BlockingCall &call;
		Silence silence;
	} job{GetParam(), Silence(GetParam().needs_child())};
	state = 0;
	cleanups = 0;
	const Cancellable thread([](void *argument) {
		Job *const mine = static_cast<Job *>(argument);
		pthread_cleanup_push(count_cleanup, nullptr);
		state = 1;
		mine->call.call(mine->silence);
		state = 2;
		pthread_cleanup_pop(0);
		return argument;
	}, &job);
	wait_for(state, 1);

	// WHEN: it is cancelled
	const Stopwatch time;
	thread.cancel();

	// THEN: it ends at once, says so to the joining thread and has run its handler
	EXPECT_EQ(thread.join(), PTHREAD_CANCELED);
	EXPECT_LT(time.ms(), 5000);
	EXPECT_EQ(cleanups, 1);
	EXPECT_EQ(state, 1);
}

INSTANTIATE_TEST_SUITE_P(Cancel, CancelledWait, testing::ValuesIn(conformance::blocking_calls()), conformance::call_name);

namespace
{

/** What the functions below use. All of them would succeed or fail at once. */
struct Ready : Silence {
	explicit Ready(const std::string &file) : name(file), regular(open(file.c_str(), O_CREAT | O_RDWR, 0644))
	{
		EXPECT_EQ(write(regular, "data", 4), 4);
		EXPECT_EQ(write(pipe.writer, "data", 4), 4);
		EXPECT_EQ(write(datagram.second, "data", 4), 4);
	}

	std::string name;
	Fd regular;
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
};

struct Point {
	const char *name;
	void (*call)(Ready &ready);
};

std::vector<Point> points()
{
	std::vector<Point> list;
	const auto add = [&](const char *name, void (*call)(Ready &)) { list.push_back({name, call}); };
	add("Testcancel", [](Ready &) { pthread_testcancel(); });
#ifndef LACKS_PENDING_CANCEL
	static char byte = 'x';
	static const iovec part{&byte, 1};
	static msghdr message{};
	message.msg_iov = const_cast<iovec *>(&part);
	message.msg_iovlen = 1;
	static const timespec no_time{};

	add("Close", [](Ready &) { close(-1); });
	add("Creat", [](Ready & r) { const Fd fd{creat((r.name + "2").c_str(), 0644)}; });
	add("Open", [](Ready & r) { const Fd fd{open(r.name.c_str(), O_RDONLY)}; });
	add("Openat", [](Ready & r) { const Fd fd{openat(AT_FDCWD, r.name.c_str(), O_RDONLY)}; });
	add("Read", [](Ready & r) { (void)!read(r.pipe.reader, &byte, 1); });
	add("ReadFile", [](Ready & r) { (void)!read(r.regular, &byte, 1); });
	add("Pread", [](Ready & r) { (void)!pread(r.regular, &byte, 1, 0); });
	add("Readv", [](Ready & r) { (void)!readv(r.pipe.reader, &part, 1); });
	add("Write", [](Ready & r) { (void)!write(r.pipe.writer, &byte, 1); });
	add("WriteFile", [](Ready & r) { (void)!write(r.regular, &byte, 1); });
	add("Pwrite", [](Ready & r) { (void)!pwrite(r.regular, &byte, 1, 0); });
	add("Writev", [](Ready & r) { (void)!writev(r.pipe.writer, &part, 1); });
	add("Fsync", [](Ready & r) { fsync(r.regular); });
	add("Connect", [](Ready & r) {
		sockaddr_in address = conformance::address_of(r.listener);
		const Fd fd{socket(AF_INET, SOCK_STREAM, 0)};
		(void)!connect(fd, conformance::generic(address), sizeof(address));
	});
	add("Recv", [](Ready & r) { recv(r.datagram.first, &byte, 1, 0); });
	add("Recvfrom", [](Ready & r) { recvfrom(r.datagram.first, &byte, 1, 0, nullptr, nullptr); });
	add("Recvmsg", [](Ready & r) { (void)!recvmsg(r.datagram.first, &message, 0); });
	add("Send", [](Ready & r) { send(r.datagram.first, &byte, 1, 0); });
	add("Sendmsg", [](Ready & r) { sendmsg(r.datagram.first, &message, 0); });
	add("Sendto", [](Ready & r) {
		sockaddr_in address = conformance::address_of(r.datagram.second);
		sendto(r.datagram.first, &byte, 1, 0, conformance::generic(address), sizeof(address));
	});
	add("Poll", [](Ready & r) {
		pollfd entry{r.pipe.reader, POLLIN, 0};
		poll(&entry, 1, 0);
	});
	add("Select", [](Ready &) {
		timeval none{0, 0};
		select(0, nullptr, nullptr, nullptr, &none);
	});
	add("Nanosleep", [](Ready &) { nanosleep(&no_time, nullptr); });
	add("Sleep", [](Ready &) { sleep(0); });
	add("CondTimedwait", [](Ready & r) { pthread_cond_timedwait(&r.condition, &r.mutex, &no_time); });
	add("Waitpid", [](Ready &) { waitpid(-1, nullptr, WNOHANG); });
	add("Tcdrain", [](Ready & r) { tcdrain(r.regular); });
#ifndef LACKS_FDATASYNC
	add("Fdatasync", [](Ready & r) { fdatasync(r.regular); });
#endif
#ifndef LACKS_CLOCK_NANOSLEEP
	add("ClockNanosleep", [](Ready &) { clock_nanosleep(CLOCK_MONOTONIC, 0, &no_time, nullptr); });
#endif
#ifndef LACKS_REALTIME_SIGNALS
	add("Sigtimedwait", [](Ready &) {
		const sigset_t set = set_of({SIGUSR2});
		sigtimedwait(&set, nullptr, &no_time);
	});
#endif
#endif // LACKS_PENDING_CANCEL
	return list;
}

std::string point_name(const testing::TestParamInfo<Point> &point) { return point.param.name; }

} // namespace

class CancellationPoint : public conformance::TempDirectory, public testing::WithParamInterface<Point>
{
};

TEST_P(CancellationPoint, ActsOnAnEarlierRequest)
{
	// GIVEN: a thread that does not let itself be cancelled for the moment
	struct Job {
		const Point &point;
		Ready ready;
	} job{GetParam(), Ready(path("file"))};
	state = 0;
	const Cancellable thread([](void *argument) {
		Job *const mine = static_cast<Job *>(argument);
		pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, nullptr);
		state = 1;

		while (state != 2) {
			usleep(1000);
		}

		// WHEN: it allows it again and calls a function that would not block
		pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
		state = 3;
		pthread_mutex_lock(&mine->ready.mutex);
		mine->point.call(mine->ready);
		state = 4;
		return argument;
	}, &job);
	wait_for(state, 1);
	thread.cancel();
	state = 2;

	// THEN: the function does not return
	EXPECT_EQ(thread.join(), PTHREAD_CANCELED);
	EXPECT_EQ(state, 3);
}

INSTANTIATE_TEST_SUITE_P(Cancel, CancellationPoint, testing::ValuesIn(points()), point_name);

TEST(Cancel, WaitsWhileItIsDisabled)
{
	state = 0;
	const Cancellable thread([](void *argument) {
		// THEN: threads start with cancellation enabled and deferred, and each call returns the value before it
		int old = -1;
		EXPECT_EQ(pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &old), 0);
		EXPECT_EQ(old, PTHREAD_CANCEL_ENABLE);
		EXPECT_EQ(pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, &old), 0);
		EXPECT_EQ(old, PTHREAD_CANCEL_DEFERRED);
		EXPECT_EQ(pthread_setcancelstate(77, &old), EINVAL);
		EXPECT_EQ(pthread_setcanceltype(77, &old), EINVAL);
		state = 1;

		while (state != 2) {
			usleep(1000);
		}

		pthread_testcancel();
		EXPECT_EQ(pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &old), 0);
		EXPECT_EQ(old, PTHREAD_CANCEL_DISABLE);
		return argument;
	}, nullptr);
	wait_for(state, 1);
	thread.cancel();
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	state = 2;

	// THEN: the thread comes to its regular end
	EXPECT_EQ(thread.join(), nullptr);
}

TEST(Cancel, TheMutexIsLockedAgainWhenAWaitIsCancelled)
{
	// GIVEN: a thread that waits for a condition with a mutex that knows its owner
	static pthread_mutex_t mutex;
	static pthread_cond_t condition;
	static std::atomic<int> unlock_result;
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	ASSERT_EQ(pthread_mutexattr_settype(&attributes, PTHREAD_MUTEX_ERRORCHECK), 0);
	ASSERT_EQ(pthread_mutex_init(&mutex, &attributes), 0);
	ASSERT_EQ(pthread_cond_init(&condition, nullptr), 0);

	for (bool timed : {false, true}) {
		static bool with_limit;
		with_limit = timed;
		unlock_result = -1;
		state = 0;
		const Cancellable thread([](void *argument) {
			pthread_mutex_lock(&mutex);
			pthread_cleanup_push([](void *) { unlock_result = pthread_mutex_unlock(&mutex); }, nullptr);
			state = 1;
			const timespec deadline = in_ms(CLOCK_REALTIME, 30000);

			while (true) {
				with_limit ? pthread_cond_timedwait(&condition, &mutex, &deadline) : pthread_cond_wait(&condition, &mutex);
			}

			pthread_cleanup_pop(0);
			return argument;
		}, nullptr);
		wait_for(state, 1);

		// WHEN: it is cancelled
		thread.cancel();
		EXPECT_EQ(thread.join(), PTHREAD_CANCELED);

		// THEN: its cleanup handler owns the mutex, and everybody else can have it afterwards
		EXPECT_EQ(unlock_result, 0);
		EXPECT_EQ(pthread_mutex_trylock(&mutex), 0);
		EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	}

	EXPECT_EQ(pthread_cond_destroy(&condition), 0);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	EXPECT_EQ(pthread_mutexattr_destroy(&attributes), 0);
}

#ifndef LACKS_SIGNAL_AFTER_CANCEL
TEST(Cancel, ACancelledWaiterTakesNoSignalFromOthers)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	static struct {
		int waiting, tokens;
	} count;

	for (int round = 0; round < 200; round++) {
		// GIVEN: two threads that wait for one token
		count = {0, 0};
		void *(*const take)(void *) = [](void *argument) {
			pthread_mutex_lock(&mutex);
			pthread_cleanup_push([](void *) { pthread_mutex_unlock(&mutex); }, nullptr);
			count.waiting++;

			while (count.tokens == 0) {
				pthread_cond_wait(&condition, &mutex);
			}

			count.tokens--;
			pthread_cleanup_pop(1);
			return argument;
		};
		const Cancellable first(take, nullptr), second(take, nullptr);
		bool both = false;

		while (!both) {
			std::this_thread::yield();
			pthread_mutex_lock(&mutex);
			both = count.waiting == 2;
			pthread_mutex_unlock(&mutex);
		}

		// WHEN: one is cancelled at the moment of the signal
		first.cancel();
		pthread_mutex_lock(&mutex);
		count.tokens = 1;
		pthread_cond_signal(&condition);
		pthread_mutex_unlock(&mutex);

		// THEN: the token is taken by one of them, so that the other one ends in any case
		if (first.join() == nullptr) {
			pthread_mutex_lock(&mutex);
			count.tokens = 1;
			pthread_cond_signal(&condition);
			pthread_mutex_unlock(&mutex);
		}

		EXPECT_EQ(second.join(), nullptr);
		EXPECT_EQ(count.tokens, 0);
	}
}
#endif

TEST(Cancel, InAHandlerItLeavesNothingBehindInACall)
{
	struct Case {
		const char *name;
		int reader;
		int writer;
	};
	const conformance::Pipe pipe;
	const conformance::TcpPair tcp;
	const conformance::UnixPair local;

	for (const Case &c : {Case{"pipe", pipe.reader, pipe.writer}, Case{"TCP", tcp.first, tcp.second}, Case{"AF_UNIX", local.first, local.second}}) {
		// GIVEN: a thread that waits in read(), and a handler that interrupts it and waits itself
		state = 0;
		const conformance::Handler handler(SIGUSR1, SA_RESTART, [](int) {
			state = 1;
			usleep(20000000);
		});
		const Cancellable reader([](void *descriptor) {
			char data;
			return read(*static_cast<const int *>(descriptor), &data, 1) == 1 ? descriptor : nullptr;
		}, const_cast<int *>(&c.reader));
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
		EXPECT_EQ(pthread_kill(reader.id(), SIGUSR1), 0);
		wait_for(state, 1);

		// WHEN: the thread is cancelled in the handler
		reader.cancel();
		EXPECT_EQ(reader.join(), PTHREAD_CANCELED);

		// THEN: the next thread that waits for the same descriptor hears of the data when it comes
		conformance::Thread writer([&c] {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
			EXPECT_EQ(write(c.writer, "x", 1), 1);
		});
		const Stopwatch time;
		pollfd entry{c.reader, POLLIN, 0};
		EXPECT_EQ(poll(&entry, 1, 10000), 1) << c.name;
		EXPECT_LT(time.seconds(), 5) << c.name;
	}
}

TEST(Cancel, AJoinCanBeCancelled)
{
	// GIVEN: a thread that waits for the end of another one
	static std::atomic<bool> stop;
	static pthread_t target;
	stop = false;
	ASSERT_EQ(pthread_create(&target, nullptr, [](void *argument) {
		while (!stop) {
			usleep(1000);
		}

		return argument;
	}, nullptr), 0);
	state = 0;
	const Cancellable joiner([](void *argument) {
		state = 1;
		pthread_join(target, nullptr);
		return argument;
	}, nullptr);
	wait_for(state, 1);

	// WHEN: it is cancelled
	joiner.cancel();
	EXPECT_EQ(joiner.join(), PTHREAD_CANCELED);

	// THEN: the other one can still be joined
	stop = true;
	EXPECT_EQ(pthread_join(target, nullptr), 0);
}

TEST(Cancel, ALockIsNoCancellationPoint)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	ASSERT_EQ(pthread_mutex_lock(&mutex), 0);
	state = 0;
	const Cancellable thread([](void *argument) {
		state = 1;
		pthread_mutex_lock(&mutex);
		state = 2;
		pthread_mutex_unlock(&mutex);
		pthread_testcancel();
		state = 3;
		return argument;
	}, nullptr);
	wait_for(state, 1);

	// WHEN: the thread waits for a mutex and is cancelled
	thread.cancel();
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_EQ(state, 1);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);

	// THEN: it gets the mutex first and ends at the next point
	EXPECT_EQ(thread.join(), PTHREAD_CANCELED);
	EXPECT_EQ(state, 2);
}

TEST(Cancel, RunsHandlersInReverseOrderAndThenDestructors)
{
	static std::string order;
	static pthread_key_t key;
	order.clear();
	ASSERT_EQ(pthread_key_create(&key, [](void *) { order += "k"; }), 0);
	state = 0;
	const Cancellable thread([](void *argument) {
		pthread_setspecific(key, &key);
		pthread_cleanup_push([](void *) { order += "a"; }, nullptr);
		pthread_cleanup_push([](void *) { order += "b"; }, nullptr);
		state = 1;

		while (true) {
			usleep(1000000);
		}

		pthread_cleanup_pop(0);
		pthread_cleanup_pop(0);
		return argument;
	}, nullptr);
	wait_for(state, 1);
	thread.cancel();
	EXPECT_EQ(thread.join(), PTHREAD_CANCELED);
	EXPECT_EQ(order, "bak");
	EXPECT_EQ(pthread_key_delete(key), 0);
}

TEST(Cancel, CanComeBeforeTheThreadHasBegun)
{
	// WHEN: threads are cancelled as soon as they exist, half of them detached like those of the px4 server
	cleanups = 0;
	static std::atomic<int> begun;
	begun = 0;
	constexpr int kThreads = 1000;

	for (int i = 0; i < kThreads; i++) {
		pthread_t thread;
		ASSERT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
			begun++;
			pthread_cleanup_push(count_cleanup, nullptr);

			while (true) {
				usleep(1000);
			}

			pthread_cleanup_pop(0);
			return argument;
		}, nullptr), 0);

		if (i % 2 == 0) {
			EXPECT_EQ(pthread_detach(thread), 0);
			EXPECT_EQ(pthread_cancel(thread), 0);
			continue;
		}

		void *result = nullptr;
		EXPECT_EQ(pthread_cancel(thread), 0);
		EXPECT_EQ(pthread_join(thread, &result), 0);
		EXPECT_EQ(result, PTHREAD_CANCELED);
	}

	// THEN: each has begun and has run its handler, because it ends only in a function that is a cancellation point
	const Stopwatch time;

	while (cleanups < kThreads && time.seconds() < 20) {
		usleep(1000);
	}

	EXPECT_EQ(begun, kThreads);
	EXPECT_EQ(cleanups, kThreads);
}

TEST(Cancel, AnInitialisationIsDoneAgainByTheNextThread)
{
	// GIVEN: a thread that initialises something, and another one that waits for that
	static pthread_once_t once = PTHREAD_ONCE_INIT;
	static std::atomic<int> calls, done;
	calls = done = 0;
	void *(*const use)(void *) = [](void *argument) {
		pthread_once(&once, [] {
			if (calls++ == 0)
			{
				while (true) {
					usleep(1000);
				}
			}
		});
		done++;
		return argument;
	};
	const Cancellable first(use, nullptr);
	wait_for(calls, 1);
	const Cancellable second(use, nullptr);
	std::this_thread::sleep_for(std::chrono::milliseconds(20));
	EXPECT_EQ(done, 0);

	// WHEN: the first one is cancelled
	first.cancel();

	// THEN: the second one does it again
	EXPECT_EQ(first.join(), PTHREAD_CANCELED);
	EXPECT_EQ(second.join(), nullptr);
	EXPECT_EQ(calls, 2);
	EXPECT_EQ(done, 1);
}

TEST(Cancel, AThreadThatHasEndedIsNoError)
{
	const Cancellable thread([](void *argument) { return argument; }, &state);
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	thread.cancel();
	EXPECT_EQ(thread.join(), &state);
}
