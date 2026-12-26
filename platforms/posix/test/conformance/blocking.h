/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file blocking.h
 *
 * The functions that can block for ever, for tests that end them from outside: by a signal or by a cancellation.
 */

#pragma once

#include "clocks.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"
#include "sockets.h"

#include <fcntl.h>
#include <poll.h>
#include <semaphore.h>
#include <string.h>
#include <sys/select.h>
#include <sys/uio.h>
#include <sys/wait.h>

#include <memory>
#include <thread>

namespace conformance
{

/** A program that ends when its input does. */
CHILD(waits_for_the_end)
{
	char c;
	return read(STDIN_FILENO, &c, 1) == 0 ? 0 : 1;
}

/** What blocking functions wait for. Nothing of it ever happens by itself. */
struct Silence {
	explicit Silence(bool with_child = false)
	{
		if (with_child) {
			child = std::make_unique<PipedChild>("waits_for_the_end");
		}

		for (int fd : {static_cast<int>(full_pipe.writer), static_cast<int>(full_stream.first)}) {
			fill(fd);
			EXPECT_EQ(fcntl(fd, F_SETFL, 0), 0);
		}

#ifndef LACKS_UNNAMED_SEMAPHORES
		EXPECT_EQ(sem_init(&semaphore, 0, 0), 0);
#endif
	}

	Pipe pipe, full_pipe;
	UdpPair datagram;
	TcpPair stream;
	UnixPair full_stream;
	Fd listener = listening_socket();
	sem_t semaphore;
	std::unique_ptr<PipedChild> child;
};

struct BlockingCall {
	const char *name;
	/** Calls the function and returns its error, 0 for success. */
	int (*call)(Silence &silence);
	/** What lets the call succeed. A call without it ends with EINTR even for handlers with SA_RESTART. */
	void (*finish)(Silence &silence);

	/** Whether the call waits for a child, which costs too much for all the others. */
	bool needs_child() const { return strncmp(name, "Wait", 4) == 0; }
};

template<class Result>
int error_of(Result result)
{
	return result == static_cast<Result>(-1) ? errno : 0;
}

/** Reads for a while so that the other side has room again. */
inline void drain(int fd)
{
	EXPECT_EQ(fcntl(fd, F_SETFL, O_NONBLOCK), 0);
	std::vector<char> data(1 << 20);

	for (int i = 0; i < 20; i++) {
		while (read(fd, data.data(), data.size()) > 0) {}

		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}

inline std::vector<BlockingCall> blocking_calls()
{
	std::vector<BlockingCall> calls;
	const auto add = [&](const char *name, int (*call)(Silence &), void (*finish)(Silence &) = nullptr) {
		calls.push_back({name, call, finish});
	};
	static char byte;
	static const timespec long_time{30, 0};

	add("Nanosleep", [](Silence &) { return error_of(nanosleep(&long_time, nullptr)); });
	add("Usleep", [](Silence &) { return error_of(usleep(30000000)); });
	add("Pause", [](Silence &) { return error_of(pause()); });
	add("Poll", [](Silence & s) {
		pollfd entry{s.pipe.reader, POLLIN, 0};
		return error_of(poll(&entry, 1, 30000));
	});
	add("PollWithoutTimeout", [](Silence & s) {
		pollfd entry{s.datagram.first, POLLIN, 0};
		return error_of(poll(&entry, 1, -1));
	});
	add("Select", [](Silence &) {
		timeval time{30, 0};
		return error_of(select(0, nullptr, nullptr, nullptr, &time));
	});
	add("Pselect", [](Silence &) { return error_of(pselect(0, nullptr, nullptr, nullptr, &long_time, nullptr)); });
#ifndef LACKS_PPOLL
	add("Ppoll", [](Silence & s) {
		pollfd entry{s.pipe.reader, POLLIN, 0};
		return error_of(ppoll(&entry, 1, &long_time, nullptr));
	});
#endif
#ifndef LACKS_CLOCK_NANOSLEEP
	add("ClockNanosleep", [](Silence &) { return clock_nanosleep(CLOCK_MONOTONIC, 0, &long_time, nullptr); });
	add("ClockNanosleepUntil", [](Silence &) {
		const timespec deadline = in_ms(CLOCK_REALTIME, 30000);
		return clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &deadline, nullptr);
	});
#endif
#ifndef LACKS_REALTIME_SIGNALS
	add("Sigtimedwait", [](Silence &) {
		const sigset_t set = set_of({SIGUSR2});
		return error_of(sigtimedwait(&set, nullptr, &long_time));
	});
#endif

	const auto to_pipe = [](Silence & s) { EXPECT_EQ(write(s.pipe.writer, "x", 1), 1); };
	const auto to_datagram = [](Silence & s) { EXPECT_EQ(write(s.datagram.second, "x", 1), 1); };
	const auto to_stream = [](Silence & s) { EXPECT_EQ(write(s.stream.second, "x", 1), 1); };
	add("ReadPipe", [](Silence & s) { return error_of(read(s.pipe.reader, &byte, 1)); }, to_pipe);
	add("ReadvPipe", [](Silence & s) {
		const iovec part{&byte, 1};
		return error_of(readv(s.pipe.reader, &part, 1));
	}, to_pipe);
	add("ReadSocket", [](Silence & s) { return error_of(read(s.stream.first, &byte, 1)); }, to_stream);
	add("Recv", [](Silence & s) { return error_of(recv(s.datagram.first, &byte, 1, 0)); }, to_datagram);
	add("Recvfrom", [](Silence & s) { return error_of(recvfrom(s.stream.first, &byte, 1, 0, nullptr, nullptr)); }, to_stream);
	add("Recvmsg", [](Silence & s) {
		iovec part{&byte, 1};
		msghdr message{};
		message.msg_iov = &part;
		message.msg_iovlen = 1;
		return error_of(recvmsg(s.datagram.first, &message, 0));
	}, to_datagram);
	add("WritePipe", [](Silence & s) { return error_of(write(s.full_pipe.writer, "x", 1)); },
	[](Silence & s) { drain(s.full_pipe.reader); });
	add("Send", [](Silence & s) { return error_of(send(s.full_stream.first, "x", 1, 0)); },
	[](Silence & s) { drain(s.full_stream.second); });
	add("Sendto", [](Silence & s) { return error_of(sendto(s.full_stream.first, "x", 1, 0, nullptr, 0)); },
	[](Silence & s) { drain(s.full_stream.second); });
	add("Sendmsg", [](Silence & s) {
		iovec part{&byte, 1};
		msghdr message{};
		message.msg_iov = &part;
		message.msg_iovlen = 1;
		return error_of(sendmsg(s.full_stream.first, &message, 0));
	}, [](Silence & s) { drain(s.full_stream.second); });
	const auto to_listener = [](Silence & s) {
		EXPECT_EQ(connect_to(Fd{socket(AF_INET, SOCK_STREAM, 0)}, address_of(s.listener)), 0);
	};
	add("Accept", [](Silence & s) { return error_of(int(Fd{accept(s.listener, nullptr, nullptr)})); }, to_listener);
#ifndef LACKS_ACCEPT4
	add("Accept4", [](Silence & s) { return error_of(int(Fd {accept4(s.listener, nullptr, nullptr, 0)})); }, to_listener);
#endif
	const auto end_of_child = [](Silence & s) { s.child->to_child.reset(); };
	add("Wait", [](Silence & s) { return s.child->reaped_by(error_of(wait(nullptr))); }, end_of_child);
	add("Waitpid", [](Silence & s) { return s.child->reaped_by(error_of(waitpid(s.child->pid, nullptr, 0))); }, end_of_child);
	add("Waitid", [](Silence & s) {
		siginfo_t info{};
		return s.child->reaped_by(error_of(waitid(P_PID, s.child->pid, &info, WEXITED)));
	}, end_of_child);
#ifndef LACKS_UNNAMED_SEMAPHORES
	add("SemWait", [](Silence & s) { return error_of(sem_wait(&s.semaphore)); },
	[](Silence & s) { EXPECT_EQ(sem_post(&s.semaphore), 0); });
	add("SemTimedwait", [](Silence & s) {
		const timespec deadline = in_ms(CLOCK_REALTIME, 30000);
		return error_of(sem_timedwait(&s.semaphore, &deadline));
	});
#endif
	return calls;
}

inline std::string call_name(const testing::TestParamInfo<BlockingCall> &call) { return call.param.name; }

} // namespace conformance
