/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_poll.cpp
 *
 * Waiting for descriptors with poll(), ppoll(), select() and pselect().
 */

#include "reference_gaps.h"
#include "sockets.h"
#include "threads.h"

#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <sys/select.h>
#include <sys/time.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <functional>
#include <thread>

using conformance::Fd;
using conformance::fill;
using conformance::Pipe;
using conformance::Stopwatch;

using Poll = conformance::TempDirectory;
using Select = conformance::TempDirectory;

namespace
{

short events_of(int fd, short events, int timeout_ms = 0)
{
	pollfd entry{fd, events, 0};
	const int result = poll(&entry, 1, timeout_ms);
	EXPECT_EQ(result, entry.revents != 0 ? 1 : 0);
	return entry.revents;
}

/**
 * A time from 0 to `longest`, for something that has to happen while a thread begins to wait. Most of the times are
 * short, because that takes some microseconds on Windows and a hundred times as long under Wine.
 */
double short_time(int round, double longest)
{
	const double part = round % 100 * 0.01;
	return longest * part * part;
}

/** Runs a function in another thread after some time. */
class Later
{
public:
	Later(int ms, const std::function<void()> &action) :
		_thread([ms, action] { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); action(); })
	{}

	~Later() { _thread.join(); }

private:
	std::thread _thread;
};

} // namespace

TEST_F(Poll, WaitsAtLeastAsLongAsAsked)
{
	const Pipe pipe;

	// WHEN: nothing happens for some milliseconds, often enough to meet every phase of the system's clock
	// THEN: poll() returns 0, and never before the time is over
	for (int ms : {1, 2, 3, 5, 10, 16, 25}) {
		for (int i = 0; i < 5; i++) {
			pollfd entry{pipe.reader, POLLIN, 0};
			const Stopwatch time;
			EXPECT_EQ(poll(&entry, 1, ms), 0);
			EXPECT_GE(time.ms(), ms);
			EXPECT_LT(time.ms(), ms + 2000);
			EXPECT_EQ(entry.revents, 0);
		}
	}

	// WHEN: there is nothing to wait for
	// THEN: the time still passes
	const Stopwatch time;
	EXPECT_EQ(poll(nullptr, 0, 20), 0);
	EXPECT_GE(time.ms(), 20);
	EXPECT_EQ(poll(nullptr, 0, 0), 0);
}

TEST_F(Poll, WithoutATimeoutWaitsForTheEvent)
{
	const Pipe pipe;
	const Stopwatch time;
	const Later later(100, [&pipe] { EXPECT_EQ(write(pipe.writer, "x", 1), 1); });

	EXPECT_EQ(events_of(pipe.reader, POLLIN, -1), POLLIN);
	EXPECT_GE(time.ms(), 50);
}

TEST_F(Poll, WakesForEachKindOfDescriptor)
{
	// GIVEN: a pipe, a datagram socket, a connection, a listening socket and a local socket, all silent
	const Pipe pipe;
	const conformance::UdpPair datagram;
	const conformance::TcpPair stream;
	const conformance::UnixPair local;
	const Fd listener = conformance::listening_socket();
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};

	struct {
		int fd;
		std::function<void()> cause;
	} const cases[] {
		{pipe.reader, [&] { EXPECT_EQ(write(pipe.writer, "x", 1), 1); }},
		{datagram.first, [&] { EXPECT_EQ(write(datagram.second, "x", 1), 1); }},
		{stream.first, [&] { EXPECT_EQ(write(stream.second, "x", 1), 1); }},
		{local.first, [&] { EXPECT_EQ(write(local.second, "x", 1), 1); }},
		{listener, [&] { EXPECT_EQ(conformance::connect_to(client, conformance::address_of(listener)), 0); }},
	};
	constexpr int kCount = sizeof(cases) / sizeof(cases[0]);

	for (int active = 0; active < kCount; active++) {
		pollfd entries[kCount] {};

		for (int i = 0; i < kCount; i++) {
			entries[i] = {cases[i].fd, POLLIN, 0};
		}

		// WHEN: one of them gets something to read while all are watched
		EXPECT_EQ(poll(entries, kCount, 0), active);
		const Stopwatch time;
		const Later later(20, cases[active].cause);

		// The descriptors of the earlier rounds are still readable
		for (int i = 0; i < active; i++) {
			entries[i].fd = -1;
		}

		EXPECT_EQ(poll(entries, kCount, 10000), 1);

		// THEN: the call returns soon and names it
		EXPECT_LT(time.ms(), 2000);

		for (int i = 0; i < kCount; i++) {
			EXPECT_EQ(entries[i].revents, i == active ? POLLIN : 0) << i << " " << active;
		}
	}
}

TEST_F(Poll, IgnoresNegativeDescriptorsAndReportsClosedOnes)
{
	const Pipe pipe;
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	const int closed = Fd{dup(STDOUT_FILENO)};

	// WHEN: entries are unused, closed, readable and never descriptors at all
	pollfd entries[] {{-1, POLLIN, 0x7f}, {closed, POLLIN, 0}, {pipe.reader, POLLIN, 0}, {1000000, POLLOUT, 0}, {-7, POLLOUT, 0x7f}};

	// THEN: only the negative ones are skipped, and a closed one does not wait for the timeout
	const Stopwatch time;
	EXPECT_EQ(poll(entries, 5, 5000), 3);
	EXPECT_LT(time.ms(), 2000);
	EXPECT_EQ(entries[0].revents, 0);
	EXPECT_EQ(entries[1].revents, POLLNVAL);
	EXPECT_EQ(entries[2].revents, POLLIN);
	EXPECT_EQ(entries[3].revents, POLLNVAL);
	EXPECT_EQ(entries[4].revents, 0);
	EXPECT_EQ(entries[2].events, POLLIN);

#ifndef LACKS_POLL_WITHOUT_EVENTS
	EXPECT_EQ(events_of(closed, 0), POLLNVAL);
#endif
}

TEST_F(Poll, ReportsTheStatesOfAPipe)
{
	Pipe pipe;

	// WHEN: the pipe is empty
	EXPECT_EQ(events_of(pipe.reader, POLLIN), 0);
	EXPECT_EQ(events_of(pipe.writer, POLLOUT), POLLOUT);

	// WHEN: it is full
	fill(pipe.writer);
	EXPECT_EQ(events_of(pipe.reader, POLLIN), POLLIN);
	EXPECT_EQ(events_of(pipe.reader, POLLRDNORM), POLLRDNORM);
	EXPECT_EQ(events_of(pipe.writer, POLLOUT), 0);

	// WHEN: the reader has made room
	std::string data(1 << 20, '\0');
	EXPECT_GT(read(pipe.reader, data.data(), data.size()), 0);
	EXPECT_EQ(events_of(pipe.writer, POLLOUT), POLLOUT);
	EXPECT_EQ(events_of(pipe.writer, POLLWRNORM), POLLWRNORM);

	// WHEN: the writer is gone and data is left
	pipe.writer.reset();
	EXPECT_EQ(fcntl(pipe.reader, F_SETFL, O_NONBLOCK), 0);

	while (read(pipe.reader, data.data(), data.size()) > 0) {}

	// THEN: the end is reported even if nobody asked for it
	EXPECT_TRUE(events_of(pipe.reader, POLLIN) & POLLHUP);
#ifndef LACKS_POLL_WITHOUT_EVENTS
	EXPECT_EQ(events_of(pipe.reader, 0), POLLHUP);
#endif

	// WHEN: the reader is gone
	Pipe broken;
	broken.reader.reset();
	EXPECT_TRUE(events_of(broken.writer, POLLOUT) & (POLLERR | POLLHUP));
}

TEST_F(Poll, DataBeforeTheEndIsReported)
{
	Pipe pipe;
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	pipe.writer.reset();

	// THEN: both the data and the end can be seen
	EXPECT_EQ(events_of(pipe.reader, POLLIN) & POLLIN, POLLIN);
	char data[4];
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 1);
	EXPECT_TRUE(events_of(pipe.reader, POLLIN) & POLLHUP);
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 0);
}

TEST_F(Poll, TheEndOfAPipeShowsBesidesUnreadData)
{
	// GIVEN: a pipe with a byte that nobody reads
	Pipe pipe;
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
#ifndef LACKS_POLL_WITHOUT_EVENTS

	// WHEN: a thread waits for the end only, and the writer closes
	const clock_t before = clock();
	{
		const Stopwatch time;
		const Later close(500, [&] { pipe.writer.reset(); });
		EXPECT_EQ(events_of(pipe.reader, 0, 5000), POLLHUP);
		EXPECT_LT(time.ms(), 2000);
	}

	// THEN: it hears of the end, and has slept until then
	EXPECT_LT(static_cast<double>(clock() - before) / CLOCKS_PER_SEC, 0.2);
#endif

	// THEN: one call shows both
	pipe.writer.reset();
	EXPECT_EQ(events_of(pipe.reader, POLLIN), POLLIN | POLLHUP);
}

TEST_F(Poll, ReportsTheStatesOfASocket)
{
	conformance::TcpPair pair;
	EXPECT_EQ(events_of(pair.first, POLLIN | POLLOUT), POLLOUT);

	// WHEN: the send buffer is full. There can be room again after a moment, when the other side has taken data over
	short events = POLLOUT;

	for (int i = 0; i < 100 && events != 0; i++) {
		fill(pair.first);
		events = events_of(pair.first, POLLOUT);
	}

	EXPECT_EQ(events, 0);

	// WHEN: the peer sends its last byte
	conformance::TcpPair ending;
	EXPECT_EQ(shutdown(ending.second, SHUT_WR), 0);

	// THEN: the end of the stream is readable, and writing is still possible
	EXPECT_TRUE(events_of(ending.first, POLLIN, 5000) & POLLIN);
	EXPECT_TRUE(events_of(ending.first, POLLOUT) & POLLOUT);

	// WHEN: both directions are closed
	// THEN: the server of px4, which asks for nothing else, sees the hangup
	EXPECT_EQ(shutdown(ending.first, SHUT_WR), 0);
	EXPECT_TRUE(events_of(ending.first, POLLHUP, 5000) & POLLHUP);

	// WHEN: a datagram socket has something
	const conformance::UdpPair datagram;
	EXPECT_EQ(events_of(datagram.first, POLLIN | POLLOUT), POLLOUT);
	EXPECT_EQ(send(datagram.second, "", 0, 0), 0);
	EXPECT_EQ(events_of(datagram.first, POLLIN, 5000), POLLIN);
}

TEST_F(Poll, AShutdownInAnotherThreadWakesTheServer)
{
	// GIVEN: a thread that waits for the hangup of a client, as the server of px4 does
	const conformance::UnixPair pair;
	const Later later(50, [&pair] { EXPECT_EQ(shutdown(pair.first, SHUT_RDWR), 0); });

	// WHEN: the thread that serves the client has finished and shuts the connection down
	// THEN: the waiting thread hears of it on the same descriptor
	const Stopwatch time;
	EXPECT_TRUE(events_of(pair.first, POLLHUP, 10000) & POLLHUP);
	EXPECT_LT(time.ms(), 2000);
}

#ifndef LACKS_HANGUP_WAKEUP
TEST_F(Poll, HearsOfTheEndOfAClientWhoseDataAnotherThreadTakes)
{
	bool is_missed = false;

	for (int round = 0; round < 400 && !is_missed; round++) {
		// GIVEN: a thread that waits for the end of its clients, as in the server of px4, and one that reads from a client
		conformance::UnixPair clients[3];
		pollfd entries[] {{clients[0].first, POLLHUP, 0}, {clients[1].first, POLLHUP, 0}, {clients[2].first, POLLHUP, 0}};
		std::atomic<bool> begins{false};
		std::atomic<int> ready{-1};
		conformance::Thread server([&] {
			begins = true;
			ready = poll(entries, 3, 2000);
		});
		conformance::Thread reader([&] {
			char data;
			EXPECT_EQ(read(clients[0].first, &data, 1), 1);
		});

		while (!begins) {
			std::this_thread::yield();
		}

		// WHEN: the client sends something at some moment in which the first thread begins to wait, and ends later
		conformance::spin(short_time(round, 0.5));
		EXPECT_EQ(write(clients[0].second, "x", 1), 1);
		reader.join();
		usleep(1000);
		const Stopwatch time;
		clients[0].second.reset();
		server.join();

		// THEN: the first thread hears of it
		EXPECT_EQ(ready, 1);
		is_missed = time.ms() > 1000;
	}

	EXPECT_FALSE(is_missed);
}
#endif

TEST_F(Poll, FilesAreAlwaysReady)
{
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR, 0600)};
	EXPECT_EQ(events_of(file, POLLIN | POLLOUT, 5000), POLLIN | POLLOUT);
}

TEST_F(Poll, TakesAsManyEntriesAsThereCanBeDescriptors)
{
	const long limit = sysconf(_SC_OPEN_MAX);

	if (limit <= 0 || limit > 10000000) {
		GTEST_SKIP() << "the number of descriptors has no limit worth trying";
	}

	std::vector<pollfd> entries(limit + 1, pollfd{-1, POLLIN, 0});
	EXPECT_EQ(poll(entries.data(), limit, 0), 0);
	EXPECT_ERRNO(poll(entries.data(), limit + 1, 0), EINVAL);
}

TEST_F(Poll, WatchesHundredsOfDescriptors)
{
	// GIVEN: more descriptors than one wait of any system takes
	constexpr int kCount = 150;
	std::vector<Pipe> pipes(kCount);
	std::vector<conformance::UdpPair> sockets(kCount / 3);
	std::vector<pollfd> entries;
	entries.reserve(pipes.size() + sockets.size());

	for (const Pipe &pipe : pipes) {
		entries.push_back({pipe.reader, POLLIN, 0});
	}

	for (const conformance::UdpPair &pair : sockets) {
		entries.push_back({pair.first, POLLIN, 0});
	}

	EXPECT_EQ(poll(entries.data(), static_cast<nfds_t>(entries.size()), 0), 0);

	// WHEN: the last pipe and the last socket get data
	{
		const Stopwatch time;
		const Later later(20, [&] { EXPECT_EQ(write(pipes.back().writer, "x", 1), 1); });
		EXPECT_EQ(poll(entries.data(), static_cast<nfds_t>(entries.size()), 10000), 1);
		EXPECT_EQ(entries[kCount - 1].revents, POLLIN);
		EXPECT_LT(time.ms(), 2000);
	}
	EXPECT_EQ(write(sockets.back().second, "x", 1), 1);

	// THEN: both are found, and no other
	int ready = 0;

	while (ready < 2) {
		ready = poll(entries.data(), static_cast<nfds_t>(entries.size()), 10000);
		ASSERT_GT(ready, 0);
	}

	EXPECT_EQ(ready, 2);
	EXPECT_EQ(entries[kCount - 1].revents, POLLIN);
	EXPECT_EQ(entries.back().revents, POLLIN);
}

TEST_F(Poll, SeveralThreadsCanWaitForTheSameDescriptor)
{
	const Pipe pipe;
	std::vector<std::thread> threads;
	threads.reserve(4);

	for (int i = 0; i < 4; i++) {
		threads.emplace_back([&pipe] { EXPECT_EQ(events_of(pipe.reader, POLLIN, 10000), POLLIN); });
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);

	for (std::thread &thread : threads) {
		thread.join();
	}
}

TEST_F(Poll, AThreadThatWaitsForTheSameDescriptorTakesNoEventAway)
{
	// GIVEN: a thread that waits for five pipes
	constexpr int kRounds = 300;
	const Pipe active;
	const std::vector<Pipe> quiet(4);
	std::vector<pollfd> entries{{active.reader, POLLIN, 0}};

	for (const Pipe &pipe : quiet) {
		entries.push_back({pipe.reader, POLLIN, 0});
	}

	// WHEN: one gets data at any moment of that wait, and another thread begins to wait for something else of a quiet one
	std::atomic<int> round{0};
	const conformance::Thread other([&] {
		const int shared = quiet.back().reader;

		for (int i = 1; i <= kRounds; i++)
		{
			while (round < i) {
				std::this_thread::yield();
			}

			conformance::spin(short_time(i, 0.3));
			EXPECT_EQ(write(active.writer, "x", 1), 1);
			EXPECT_EQ(events_of(shared, POLLPRI, 1), 0);
		}
	});

	// THEN: the data always ends the wait
	double longest = 0;

	for (int i = 1; i <= kRounds && longest < 2000; i++) {
		const Stopwatch time;
		round = i;
		EXPECT_EQ(poll(entries.data(), static_cast<nfds_t>(entries.size()), 4000), 1);
		longest = std::max(longest, time.ms());
		char byte;
		EXPECT_EQ(read(active.reader, &byte, 1), 1);
	}

	EXPECT_LT(longest, 2000);
	round = kRounds;
}

#ifndef LACKS_PPOLL
TEST_F(Poll, PpollTakesATimeInNanoseconds)
{
	const Pipe pipe;
	pollfd entry{pipe.reader, POLLIN, 0};
	const timespec short_time{0, 3500000};
	const Stopwatch time;
	EXPECT_EQ(ppoll(&entry, 1, &short_time, nullptr), 0);
	EXPECT_GE(time.ms(), 3.5);
	EXPECT_LT(time.ms(), 2000);

	const timespec none{0, 0};
	EXPECT_EQ(ppoll(&entry, 1, &none, nullptr), 0);

	// WHEN: there is no time limit
	const Later later(50, [&pipe] { EXPECT_EQ(write(pipe.writer, "x", 1), 1); });
	EXPECT_EQ(ppoll(&entry, 1, nullptr, nullptr), 1);
	EXPECT_EQ(entry.revents, POLLIN);

	const timespec too_many_nanoseconds{0, 1000000000};
	EXPECT_ERRNO(ppoll(&entry, 1, &too_many_nanoseconds, nullptr), EINVAL);
}
#endif

TEST_F(Select, SetsHoldEveryNumberUpToTheirSize)
{
	static_assert(FD_SETSIZE >= 1024, "PX4 has more than 64 descriptors open in flight");
	fd_set set;
	FD_ZERO(&set);

	for (int fd : {0, 1, 31, 32, 63, 64, FD_SETSIZE - 1}) {
		EXPECT_FALSE(FD_ISSET(fd, &set)) << fd;
		FD_SET(fd, &set);
		EXPECT_TRUE(FD_ISSET(fd, &set)) << fd;
	}

	FD_CLR(63, &set);
	EXPECT_FALSE(FD_ISSET(63, &set));
	EXPECT_TRUE(FD_ISSET(64, &set));
	fd_set copy = set;
	FD_ZERO(&set);
	EXPECT_FALSE(FD_ISSET(64, &set));
	EXPECT_TRUE(FD_ISSET(64, &copy));
}

TEST_F(Select, LeavesTheReadyDescriptorsInTheSets)
{
	// GIVEN: a readable pipe, a silent socket, and their other ends, which can be written
	const Pipe pipe;
	const conformance::UdpPair pair;
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	fd_set reading, writing;
	FD_ZERO(&reading);
	FD_ZERO(&writing);
	FD_SET(pipe.reader, &reading);
	FD_SET(pair.first, &reading);
	FD_SET(pipe.writer, &writing);
	FD_SET(pair.first, &writing);

	// WHEN: all are watched
	timeval timeout{5, 0};
	const int ready = select(FD_SETSIZE, &reading, &writing, nullptr, &timeout);

	// THEN: the sets have only what is ready, and the result counts the entries of all sets
	EXPECT_EQ(ready, 3);
	EXPECT_TRUE(FD_ISSET(pipe.reader, &reading));
	EXPECT_FALSE(FD_ISSET(pair.first, &reading));
	EXPECT_TRUE(FD_ISSET(pipe.writer, &writing));
	EXPECT_TRUE(FD_ISSET(pair.first, &writing));
}

TEST_F(Select, ClearsTheSetsAfterTheTime)
{
	const Pipe pipe;
	fd_set reading;
	FD_ZERO(&reading);
	FD_SET(pipe.reader, &reading);

	timeval timeout{0, 20000};
	const Stopwatch time;
	EXPECT_EQ(select(pipe.reader + 1, &reading, nullptr, nullptr, &timeout), 0);
	EXPECT_GE(time.ms(), 20);
	EXPECT_LT(time.ms(), 2000);
	EXPECT_FALSE(FD_ISSET(pipe.reader, &reading));

	// WHEN: the sets are null pointers
	// THEN: it is a sleep
	timeout = {0, 5000};
	const Stopwatch sleeping;
	EXPECT_EQ(select(0, nullptr, nullptr, nullptr, &timeout), 0);
	EXPECT_GE(sleeping.ms(), 5);
}

TEST_F(Select, WaitsWithoutATimeForTheEvent)
{
	const conformance::TcpPair pair;
	fd_set reading;
	FD_ZERO(&reading);
	FD_SET(pair.first, &reading);
	const Later later(50, [&pair] { EXPECT_EQ(write(pair.second, "x", 1), 1); });
	EXPECT_EQ(select(pair.first + 1, &reading, nullptr, nullptr, nullptr), 1);
	EXPECT_TRUE(FD_ISSET(pair.first, &reading));
}

TEST_F(Select, RefusesClosedDescriptorsAndWrongArguments)
{
	const int closed = Fd{dup(STDOUT_FILENO)};
	fd_set reading;
	FD_ZERO(&reading);
	FD_SET(closed, &reading);
	timeval timeout{0, 0};
	EXPECT_ERRNO(select(closed + 1, &reading, nullptr, nullptr, &timeout), EBADF);

	// THEN: a number at or above the first argument is not looked at
	EXPECT_EQ(select(closed, &reading, nullptr, nullptr, &timeout), 0);

	EXPECT_ERRNO(select(-1, nullptr, nullptr, nullptr, &timeout), EINVAL);
	timeval negative{-1, 0};
	EXPECT_ERRNO(select(0, nullptr, nullptr, nullptr, &negative), EINVAL);
}

TEST_F(Select, PselectTakesATimeInNanosecondsAndKeepsIt)
{
	const Pipe pipe;
	fd_set reading;
	FD_ZERO(&reading);
	FD_SET(pipe.reader, &reading);
	const timespec timeout{0, 3500000};
	const Stopwatch time;
	EXPECT_EQ(pselect(pipe.reader + 1, &reading, nullptr, nullptr, &timeout, nullptr), 0);
	EXPECT_GE(time.ms(), 3.5);
	EXPECT_EQ(timeout.tv_nsec, 3500000);

	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	FD_SET(pipe.reader, &reading);
	EXPECT_EQ(pselect(pipe.reader + 1, &reading, nullptr, nullptr, nullptr, nullptr), 1);
	EXPECT_TRUE(FD_ISSET(pipe.reader, &reading));

#ifndef LACKS_PSELECT_EINVAL
	const timespec too_many_nanoseconds {0, 1000000000};
	EXPECT_ERRNO(pselect(0, nullptr, nullptr, nullptr, &too_many_nanoseconds, nullptr), EINVAL);
#endif
}
