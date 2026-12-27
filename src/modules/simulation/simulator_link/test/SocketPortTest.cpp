/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file SocketPortTest.cpp
 *
 * The connection of px4 to the program that has started it: how it is found, and turns that arrive in any pieces.
 */

#include "LinkTest.hpp"
#include "SocketPort.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <thread>

using namespace simulator_link;

class SocketPortTest : public ::testing::Test
{
protected:
	SocketPortTest()
	{
		signal(SIGPIPE, SIG_IGN); // as px4 does
		unsetenv("PX4_SIM_FD");
		unsetenv("PX4_SIM_PORT");
		EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, _pair), 0);
	}

	~SocketPortTest() override { hang_up(); }

	/** The program sends this */
	void send(const Bytes &bytes) { EXPECT_EQ(::send(_pair[0], bytes.data(), bytes.size(), 0), static_cast<ssize_t>(bytes.size())); }

	/** The program goes, or a process that holds its end of the connection */
	void hang_up()
	{
		if (_pair[0] >= 0) { ::close(_pair[0]); }

		_pair[0] = -1;
	}

	int _pair[2]; ///< of the program, of px4. The port closes that of px4
};

static Bytes turn_with(size_t size)
{
	Turn turn;

	while (size > 0) {
		const size_t part = std::min<size_t>(size, 60000);
		turn.message('?', Bytes(part, 'x'));
		size -= part;
	}

	return turn.end(1);
}

TEST_F(SocketPortTest, TakesTheDescriptorThatPx4HasInherited)
{
	// GIVEN: a connection that px4 has inherited
	setenv("PX4_SIM_FD", std::to_string(_pair[1]).c_str(), 1);

	// WHEN: it looks for the program
	const int connection = SocketPort::connect();

	// THEN: it is that one, and no program that px4 starts gets it
	EXPECT_EQ(connection, _pair[1]);
	EXPECT_EQ(fcntl(connection, F_GETFD), FD_CLOEXEC);
	::close(connection);
}

TEST_F(SocketPortTest, RefusesWhatIsNoStreamSocket)
{
	// GIVEN: texts that are no number, descriptors that are closed, or belong to something else
	int datagrams[2];
	ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM, 0, datagrams), 0);
	const int file = open("/dev/null", O_RDWR);

	for (const std::string &text : {
		     std::string{"abc"}, std::string{"3x"}, std::string{"-1"}, std::string{"1000"},
		     std::string{"99999999999"}, std::to_string(datagrams[0]), std::to_string(file)
	     }) {
		// WHEN: px4 finds one of them in PX4_SIM_FD
		setenv("PX4_SIM_FD", text.c_str(), 1);

		// THEN: it does not use it
		EXPECT_EQ(SocketPort::connect(), -1) << text;
	}

	::close(datagrams[0]);
	::close(datagrams[1]);
	::close(file);
	::close(_pair[1]);
}

TEST_F(SocketPortTest, ConnectsToThePortOfTheProgram)
{
	// GIVEN: a program that listens on a port of this computer
	const int listener = socket(AF_INET, SOCK_STREAM, 0);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	socklen_t size = sizeof(address);
	ASSERT_EQ(bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
	ASSERT_EQ(listen(listener, 1), 0);
	ASSERT_EQ(getsockname(listener, reinterpret_cast<sockaddr *>(&address), &size), 0);
	setenv("PX4_SIM_PORT", std::to_string(ntohs(address.sin_port)).c_str(), 1);
	setenv("PX4_SIM_FD", "", 1); // the same as not set

	// WHEN: px4 looks for it
	const int connection = SocketPort::connect();

	// THEN: they are connected, and small turns go out at once
	ASSERT_GE(connection, 0);
	int no_delay = 0;
	size = sizeof(no_delay);
	EXPECT_EQ(getsockopt(connection, IPPROTO_TCP, TCP_NODELAY, &no_delay, &size), 0);
	EXPECT_NE(no_delay, 0);
	EXPECT_EQ(fcntl(connection, F_GETFD), FD_CLOEXEC);
	const int program = accept(listener, nullptr, nullptr);
	SocketPort port{connection};
	EXPECT_TRUE(port.send({'x'}));
	char byte = 0;
	EXPECT_EQ(recv(program, &byte, 1, 0), 1);
	EXPECT_EQ(byte, 'x');

	// WHEN: nobody listens any more
	::close(program);
	::close(listener);

	// THEN: px4 can say so
	EXPECT_EQ(SocketPort::connect(), -1);
	::close(_pair[1]);
}

TEST_F(SocketPortTest, RefusesWhatIsNoPort)
{
	for (const char *text : {"", "0", "65536", "70000", "-1", "4560x", "localhost"}) {
		// WHEN: px4 finds this in PX4_SIM_PORT
		setenv("PX4_SIM_PORT", text, 1);

		// THEN: it does not try to connect
		EXPECT_EQ(SocketPort::connect(), -1) << text;
	}

	// WHEN: there is neither a descriptor nor a port
	unsetenv("PX4_SIM_PORT");

	// THEN: there is no connection
	EXPECT_EQ(SocketPort::connect(), -1);
	::close(_pair[1]);
}

TEST_F(SocketPortTest, FindsATurnThatComesInSingleBytes)
{
	// GIVEN: a program that sends one byte after the other
	SocketPort port{_pair[1]};
	const Bytes sent = turn_with(100);
	std::thread program{[&]()
	{
		for (const uint8_t byte : sent) {
			send({byte});
			std::this_thread::sleep_for(std::chrono::microseconds(100));
		}
	}};

	// WHEN: px4 waits for a turn
	const uint8_t *turn = nullptr;
	const size_t size = port.receive(turn);
	program.join();

	// THEN: it gets the whole one
	EXPECT_EQ(Bytes(turn, turn + size), sent);
}

TEST_F(SocketPortTest, KeepsWhatComesAfterTheTurn)
{
	// GIVEN: a program that does not wait for the answer, and sends two turns and a piece of the third one
	SocketPort port{_pair[1]};
	const Bytes first = turn_with(10), second = turn_with(20), third = turn_with(30);
	Bytes all = first;
	all.insert(all.end(), second.begin(), second.end());
	all.insert(all.end(), third.begin(), third.begin() + 25);
	send(all);
	const uint8_t *turn = nullptr;

	// WHEN: px4 takes them
	// THEN: it gets one after the other
	size_t size = port.receive(turn);
	EXPECT_EQ(Bytes(turn, turn + size), first);
	size = port.receive(turn);
	EXPECT_EQ(Bytes(turn, turn + size), second);
	send(Bytes(third.begin() + 25, third.end()));
	size = port.receive(turn);
	EXPECT_EQ(Bytes(turn, turn + size), third);
}

TEST_F(SocketPortTest, TakesTheLargestTurnAndNoLargerOne)
{
	for (const bool is_too_large : {false, true}) {
		// GIVEN: a program with a turn of 1 MB, or a little more. Messages of 60,000 bytes have a header of 3 bytes, Sync has 11 and the end 16
		int pair[2];
		ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), 0);
		const Bytes sent = turn_with(MAX_TURN_SIZE - 11 - 16 - 18 * 3 + (is_too_large ? 1 : 0));
		ASSERT_EQ(sent.size(), MAX_TURN_SIZE + (is_too_large ? 1 : 0));
		std::thread program{[&]()
		{
			for (size_t begin = 0; begin < sent.size();) {
				const ssize_t size = ::send(pair[0], sent.data() + begin, sent.size() - begin, 0);

				if (size <= 0) { break; }

				begin += static_cast<size_t>(size);
			}
		}};

		// WHEN: px4 takes it
		size_t size = 0;
		{
			SocketPort port{pair[1]};
			const uint8_t *turn = nullptr;
			size = port.receive(turn);
			EXPECT_EQ(port.is_broken(), is_too_large);
		}
		program.join();
		::close(pair[0]);

		// THEN: it has a limit
		EXPECT_EQ(size, is_too_large ? 0 : MAX_TURN_SIZE);
	}

	::close(_pair[1]);
}

TEST_F(SocketPortTest, NoticesAnotherProtocol)
{
	// GIVEN: somebody else at the other end
	SocketPort port{_pair[1]};
	send({'G', 'E', 'T', ' ', '/'});
	const uint8_t *turn = nullptr;

	// WHEN: px4 waits for a turn
	// THEN: it does not wait for more of this, and never takes anything from there again
	EXPECT_EQ(port.receive(turn), 0u);
	EXPECT_TRUE(port.is_broken());
	send(turn_with(1));
	EXPECT_EQ(port.receive(turn), 0u);
	EXPECT_TRUE(port.is_broken());
}

TEST_F(SocketPortTest, EndsWithTheProgram)
{
	for (const size_t sent : {0, 1, 11, 12, 30}) {
		// GIVEN: a program that goes in the middle of a turn
		int pair[2];
		ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), 0);
		SocketPort port{pair[1]};
		EXPECT_TRUE(port.is_open());
		const Bytes bytes = turn_with(40);
		EXPECT_EQ(::send(pair[0], bytes.data(), sent, 0), static_cast<ssize_t>(sent));
		EXPECT_TRUE(port.is_open());
		::close(pair[0]);
		const uint8_t *turn = nullptr;

		// WHEN: px4 waits for the rest
		// THEN: it learns that there is none, and that this is no mistake in the protocol
		EXPECT_EQ(port.receive(turn), 0u);
		EXPECT_FALSE(port.is_broken());
		EXPECT_FALSE(port.is_open());
		EXPECT_FALSE(port.send(Bytes(10, 'x')));
	}

	::close(_pair[1]);
}

TEST_F(SocketPortTest, ASignalDoesNotEndTheConnection)
{
	// GIVEN: px4 waits for a turn
	struct sigaction action {};
	action.sa_handler = [](int) {}; // without SA_RESTART: system calls end with EINTR
	sigaction(SIGUSR1, &action, nullptr);
	SocketPort port{_pair[1]};
	const Bytes sent = turn_with(5);
	size_t size = 0;
	std::atomic<bool> is_waiting{false};
	std::thread px4{[&]()
	{
		const uint8_t *turn = nullptr;
		is_waiting = true;
		size = port.receive(turn);
	}};

	while (!is_waiting) { std::this_thread::yield(); }

	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	// WHEN: a signal comes before the turn
	pthread_kill(px4.native_handle(), SIGUSR1);
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	send(sent);
	px4.join();

	// THEN: px4 gets the turn
	EXPECT_EQ(size, sent.size());
}

TEST_F(SocketPortTest, ASignalDoesNotHideTheProgram)
{
	// GIVEN: a program that is there and sends nothing, while px4 looks for it again and again
	struct sigaction action {};
	action.sa_handler = [](int) {}; // px4 has a handler for SIGCONT
	sigaction(SIGUSR1, &action, nullptr);
	SocketPort port{_pair[1]};
	std::atomic<bool> is_over{false}, has_ended{false};
	int missed = 0;
	std::thread px4{[&]()
	{
		while (!is_over) { missed += !port.is_open(); }

		has_ended = true;
	}};

	// WHEN: signals come at any moment
	for (int i = 0; i < 1000; i++) { pthread_kill(px4.native_handle(), SIGUSR1); }

	is_over = true;

	for (int i = 0; i < 1000 && !has_ended; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); }

	hang_up(); // for a px4 that waits for a turn now
	px4.join();

	// THEN: px4 finds the program each time, and never waits
	EXPECT_EQ(missed, 0);
}

TEST_F(SocketPortTest, SendsMoreThanTheSocketCanHold)
{
	// GIVEN: an answer of 4 MB, and a program that takes its time
	struct sigaction action {};
	action.sa_handler = [](int) {};
	sigaction(SIGUSR1, &action, nullptr);
	SocketPort port{_pair[1]};
	Bytes answer(4 << 20);

	for (size_t i = 0; i < answer.size(); i++) { answer[i] = static_cast<uint8_t>(i * 7 + i / 251); }

	bool is_sent = false;
	std::thread px4{[&]() { is_sent = port.send(answer); }};
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	pthread_kill(px4.native_handle(), SIGUSR1);
	Bytes received;
	Bytes part(50000);

	// WHEN: it reads
	while (received.size() < answer.size()) {
		const ssize_t size = ::recv(_pair[0], part.data(), part.size(), 0);
		ASSERT_GT(size, 0);
		received.insert(received.end(), part.begin(), part.begin() + size);
	}

	px4.join();

	// THEN: it gets all of it
	EXPECT_TRUE(is_sent);
	EXPECT_EQ(received, answer);
}
