/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "sockets.hpp"

#include <gtest/gtest.h>

#include <thread>

#if !defined(_WIN32)
#include <csignal>
#include <sys/time.h>
#include <sys/wait.h>
#endif

using namespace px4_sitl;
using namespace std::chrono_literals;
using Event = Connection::Event;

namespace
{

Deadline in(std::chrono::milliseconds time) { return std::chrono::steady_clock::now() + time; }

/** A turn with one sample of this size */
Bytes turn_of(std::size_t size)
{
	Bytes turn;
	simulator_link::Writer<Bytes> writer{turn};
	writer.add(simulator_link::Type::Sync, simulator_link::Sync{});

	for (std::size_t part; size > 0; size -= part) {
		part = std::min<std::size_t>(size, 60000);
		writer.add(simulator_link::Type::Data, simulator_link::Data{}, Bytes(part, 'x').data(), part);
	}

	writer.add(simulator_link::Type::EndOfTurn, simulator_link::EndOfTurn{});
	return turn;
}

} // namespace

class SocketTest : public testing::Test
{
protected:
	SocketTest() { connect_again(); }

	void connect_again()
	{
		Ends ends = connect();
		px4 = std::move(ends.px4);
		connection = std::make_unique<SocketConnection>(Socket{ends.program});
	}

	Event receive(Deadline deadline = in(10s))
	{
		const uint8_t *bytes = nullptr;
		std::size_t size = 0;
		const Event event = connection->receive(deadline, bytes, size);

		if (event == Event::Answer) { answer.assign(bytes, bytes + size); }

		return event;
	}

	void greet()
	{
		send_all(px4, FakePx4{} .greet());
		ASSERT_EQ(receive(), Event::Answer);
	}

	Socket px4{};
	std::unique_ptr<SocketConnection> connection{};
	Bytes answer{};
};

TEST_F(SocketTest, PutsAnAnswerTogether)
{
	// GIVEN: a greeting that arrives byte by byte
	const Bytes greeting = FakePx4{} .greet();
	std::thread sender{[&] { for (const uint8_t byte : greeting) { send_all(px4, {byte}); } }};

	// WHEN: the program waits for it
	const Event event = receive();
	sender.join();

	// THEN: it gets the whole of it
	EXPECT_EQ(event, Event::Answer);
	EXPECT_EQ(answer, greeting);
}

TEST_F(SocketTest, TakesOneAnswerAtATime)
{
	// GIVEN: two answers that arrive together, the first one larger than the buffer at the start
	greet();
	const Bytes first = turn_of(200000), second = turn_of(10);
	Bytes both = first;
	both.insert(both.end(), second.begin(), second.end());
	std::thread sender{[&] { send_all(px4, both); }};

	// WHEN: the program asks twice
	// THEN: it gets one after the other
	EXPECT_EQ(receive(), Event::Answer);
	EXPECT_EQ(answer, first);
	EXPECT_EQ(receive(), Event::Answer);
	EXPECT_EQ(answer, second);
	sender.join();
}

TEST_F(SocketTest, SendsATurnThatIsLargerThanTheBuffersOfTheSystem)
{
	// GIVEN: a turn of a megabyte, and a PX4 that is busy
	greet();
	const Bytes turn = turn_of(1000000), short_answer = turn_of(10);
	Bytes received;
	const auto begin = std::chrono::steady_clock::now();
	connection->send(turn);
	const auto time_to_send = std::chrono::steady_clock::now() - begin;

	// WHEN: it reads the turn later, and answers
	std::thread reader{[&] { received = receive_turn(px4); send_all(px4, short_answer); }};
	const Event event = receive();
	reader.join();

	// THEN: send() has not waited for that, and nothing is lost
	EXPECT_LT(time_to_send, 5s);
	EXPECT_EQ(event, Event::Answer);
	EXPECT_EQ(answer, short_answer);
	EXPECT_EQ(received, turn);
}

TEST_F(SocketTest, IsLateAndGoesOnWaiting)
{
	// GIVEN: a PX4 that needs longer than the program wants to wait
	greet();
	const auto begin = std::chrono::steady_clock::now();

	// WHEN: the time is over
	const Event late = receive(in(50ms));
	const auto time = std::chrono::steady_clock::now() - begin;
	send_all(px4, turn_of(10));

	// THEN: the program has waited that long, not much longer, and gets the answer with the next call
	EXPECT_EQ(late, Event::Late);
	EXPECT_GE(time, 50ms);
	EXPECT_LT(time, 5s);
	EXPECT_EQ(receive(), Event::Answer);
}

TEST_F(SocketTest, WaitsWithoutALimit)
{
	// GIVEN: a PX4 that takes its time
	std::thread sender{[&] { std::this_thread::sleep_for(50ms); send_all(px4, FakePx4{} .greet()); }};

	// WHEN: the program waits as long as it takes, for a debugger
	const Event event = receive(Deadline::max());
	sender.join();

	// THEN: it gets the answer
	EXPECT_EQ(event, Event::Answer);
}

TEST_F(SocketTest, NoticesThatPx4IsGone)
{
	// GIVEN: a PX4 that ends in the middle of an answer
	greet();
	const Bytes whole = turn_of(100);
	send_all(px4, {whole.begin(), whole.begin() + 50});
	px4.close();

	// WHEN: the program waits for the rest, and when it sends the next turn all the same
	const Event at_first = receive();
	connection->send(turn_of(1000000));
	const Event later = receive();

	// THEN: it learns that, and no signal ends it
	EXPECT_EQ(at_first, Event::Closed);
	EXPECT_EQ(later, Event::Closed);
}

TEST_F(SocketTest, NoticesThatPx4IsGoneWithoutHavingRead)
{
	// GIVEN: a turn that PX4 has not read
	greet();
	connection->send(turn_of(100));

	// WHEN: PX4 crashes, so that the system resets the connection
	px4.close();

	// THEN: the program learns that it is gone
	EXPECT_EQ(receive(), Event::Closed);
}

TEST_F(SocketTest, TellsNonsenseFromAnswers)
{
	// GIVEN: a program that listens to something else than PX4
	send_all(px4, {'H', 'T', 'T', 'P'});

	// WHEN: that says something
	// THEN: it is no answer
	EXPECT_EQ(receive(), Event::Nonsense);
}

TEST_F(SocketTest, StopsAnAnswerThatNeverEnds)
{
	// GIVEN: messages of which each one is right, and no end, once as the greeting and once as an answer
	for (const bool is_greeted : {false, true}) {
		connect_again();
		Bytes endless = FakePx4{} .greet();
		endless.resize(endless.size() - sizeof(simulator_link::EndOfTurn));

		if (is_greeted) {
			greet();
			endless.clear();
		}

		const Bytes messages = turn_of(simulator_link::MAX_TURN_SIZE + 100000);
		endless.insert(endless.end(), messages.begin(), messages.end());
		std::thread sender{[&] { send_all(px4, endless); }};

		// WHEN: the program waits for the end
		const Event event = receive();
		connection.reset();
		sender.join();

		// THEN: it gives up before that has filled its memory
		EXPECT_EQ(event, Event::Nonsense) << is_greeted;
	}
}

#if !defined(_WIN32)

TEST_F(SocketTest, WaitsOnAfterASignal)
{
	// GIVEN: a program with a timer of its own, whose signal interrupts every call of the system
	greet();
	struct sigaction action {}, before {};
	action.sa_handler = [](int) {};
	sigaction(SIGALRM, &action, &before);
	const itimerval often{{0, 2000}, {0, 2000}}, never{};
	setitimer(ITIMER_REAL, &often, nullptr);

	// WHEN: it waits
	const auto begin = std::chrono::steady_clock::now();
	const Event event = receive(in(50ms));
	const auto time = std::chrono::steady_clock::now() - begin;
	setitimer(ITIMER_REAL, &never, nullptr);
	sigaction(SIGALRM, &before, nullptr);

	// THEN: it waits as long as without the signals
	EXPECT_EQ(event, Event::Late);
	EXPECT_GE(time, 50ms);
}

TEST_F(SocketTest, StaysOpenWhenACopyOfTheProgramEnds)
{
	// GIVEN: a program that makes a copy of itself with fork()
	greet();
	const pid_t copy = fork();

	if (copy == 0) {
		connection.reset(); // as the destructors of that copy do
		_exit(0);
	}

	waitpid(copy, nullptr, 0);

	// WHEN: PX4 answers after the end of the copy
	const bool is_sent = send_all(px4, turn_of(10));

	// THEN: the connection of the program is still there
	EXPECT_TRUE(is_sent);
	EXPECT_EQ(receive(), Event::Answer);
}

TEST_F(SocketTest, EndsForPx4AlthoughACopyOfTheProgramGoesOn)
{
	// GIVEN: a copy of the program that has the connection too, and never uses it
	greet();
	const pid_t copy = fork();

	if (copy == 0) {
		pause();
		_exit(0);
	}

	// WHEN: the program ends the connection
	connection.reset();
	const Bytes turn = receive_turn(px4);
	kill(copy, SIGKILL);
	waitpid(copy, nullptr, 0);

	// THEN: PX4 notices
	EXPECT_TRUE(turn.empty());
}

#endif

TEST(PortTest, IsNotFreeWhileAnotherPx4HasIt)
{
	for (const uint32_t address : {uint32_t{INADDR_ANY}, uint32_t{INADDR_LOOPBACK}}) {
		// GIVEN: a PX4 that has a UDP port, for all computers or only for programs on this one
		Socket other = take_port(0, address);
		sockaddr_in place{};
		socklen_t size = sizeof(place);
		ASSERT_EQ(getsockname(native(other), reinterpret_cast<sockaddr *>(&place), &size), 0);
		const uint16_t port = ntohs(place.sin_port);

		// WHEN: somebody asks whether another one can have it
		// THEN: it cannot, whoever is to reach it
		EXPECT_FALSE(is_free(port, false)) << address;
		EXPECT_FALSE(is_free(port, true)) << address;

		// WHEN: the first one is gone
		other.close();

		// THEN: the port is free, and asking has not taken it
		EXPECT_TRUE(is_free(port, false));
		EXPECT_TRUE(is_free(port, true));
	}

#if defined(__linux__) // where the computer has every address 127.x.y.z
	// GIVEN: a program that has a port at another address of the computer
	const Socket other = take_port(18819 + 250, INADDR_LOOPBACK + 1);

	// WHEN: somebody asks whether px4 can have it
	// THEN: only at its own address
	EXPECT_TRUE(is_free(18819 + 250, false));
	EXPECT_FALSE(is_free(18819 + 250, true));
#endif
}
