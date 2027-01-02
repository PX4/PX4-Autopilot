/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file BadTurnsTest.cpp
 *
 * A program that breaks the rules of the link in every way that it can think of. PX4 may refuse a turn or hang up, but it always
 * says which, and an honest step works afterwards. The address and undefined behaviour sanitizers watch when this runs with them.
 */

#include "BadTurns.hpp"
#include "LinkSession.hpp"
#include "SocketPort.hpp"

#include <errno.h>
#include <signal.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <uORB/topics/sensor_accel.h>

#include <thread>

using namespace simulator_link;

/** px4's end of a connection, as simulator_link.cpp has it */
static void serve(int connection, LinkSession &session)
{
	SocketPort port{connection};
	bool is_open = port.send(session.greet());

	while (is_open) {
		const uint8_t *turn = nullptr;
		const size_t size = port.receive(turn);
		is_open = size > 0 && port.send(session.answer(turn, size));
	}
}

/** A connection of the program. All of them go to the same session, or else there would be a new barometer with each one */
class Program
{
public:
	/** @param sequence number of the last turn */
	Program(LinkSession &session, uint32_t &sequence) : _sequence(sequence)
	{
		int pair[2];
		EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), 0);
		const timeval limit{10, 0}; // of a PX4 that hangs
		setsockopt(pair[0], SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof(limit));
		_connection = pair[0];
		_px4 = std::thread{serve, pair[1], std::ref(session)};
		EXPECT_TRUE(Answer(receive(greeting_size), true).is_ok);
	}

	~Program()
	{
		::close(_connection);
		_px4.join();
	}

	uint32_t next() const { return _sequence + 1; }

	void open_sensors()
	{
		Turn turn;

		for (const char *sensor : SENSORS) { turn.want(Access::WriteInstance, sensor); }

		const Bytes &wants = turn.end(++_sequence);
		::send(_connection, wants.data(), wants.size(), 0);
		EXPECT_EQ(Answer(receive(turn_size)).topics.size(), std::size(SENSORS));
	}

	/** Send anything, and see that PX4 does with it what the protocol says. @return false if the connection is of no use any more */
	bool send(const Bytes &bytes)
	{
		EXPECT_EQ(::send(_connection, bytes.data(), bytes.size(), 0), static_cast<ssize_t>(bytes.size()));

		for (size_t begin = 0; begin < bytes.size();) {
			const size_t size = turn_size(bytes.data() + begin, bytes.size() - begin);

			if (size == BROKEN) {
				EXPECT_TRUE(receive(turn_size).empty()) << "PX4 has to hang up";
				hung_up++;
				return false;
			}

			if (size == 0) {
				return false; // PX4 waits for the rest of the turn, that is its right
			}

			const Answer answer{receive(turn_size)};
			EXPECT_TRUE(answer.is_complete);
			EXPECT_TRUE(answer.is_ok || answer.texts.size() == 1) << "PX4 has to say why it refuses a turn";
			refused += !answer.is_ok;
			_sequence += answer.sequence == next();
			begin += size;
		}

		return true;
	}

	void make_an_honest_step()
	{
		sensor_accel_s sample{};
		sample.z = -9.81f;
		const uint64_t time = hrt_absolute_time() + 4000;
		const orb_metadata *const topic = ORB_ID(sensor_accel);
		const Bytes turn = Turn{}.data(0, sample, topic->o_size_no_padding).end(++_sequence, time);
		::send(_connection, turn.data(), turn.size(), 0);
		const Answer answer{receive(turn_size)};
		EXPECT_TRUE(answer.is_ok) << (answer.texts.empty() ? "no answer" : answer.texts[0]);
		EXPECT_EQ(answer.time, time);
		EXPECT_EQ(answer.sequence, _sequence);
	}

	static int refused, hung_up;

private:
	/** @return a turn of PX4, empty if it has hung up */
	Bytes receive(size_t (*size_of)(const uint8_t *, size_t))
	{
		Bytes bytes = std::move(_received);
		_received.clear();
		Bytes part(100000);

		while (bytes.empty() || size_of(bytes.data(), bytes.size()) == 0) {
			const ssize_t size = ::recv(_connection, part.data(), part.size(), 0);

			if (size < 0 && errno != ECONNRESET) { ADD_FAILURE() << "PX4 hangs: " << strerror(errno); }

			if (size <= 0) { return {}; }

			bytes.insert(bytes.end(), part.begin(), part.begin() + size);
		}

		// If the program has sent two turns at once, the second answer can be here as well
		const size_t size = size_of(bytes.data(), bytes.size());

		if (size < bytes.size()) {
			_received.assign(bytes.begin() + size, bytes.end());
			bytes.resize(size);
		}

		return bytes;
	}

	uint32_t &_sequence;
	int _connection{-1};
	Bytes _received{};
	std::thread _px4{};
};

int Program::refused = 0;
int Program::hung_up = 0;

TEST(BadTurnsTest, DoNoHarm)
{
	signal(SIGPIPE, SIG_IGN); // as px4 does
	LinkSession::set_booted(); // there is no startup script here
	LinkSession session;
	uint32_t sequence = 0;
	Program{session, sequence}.open_sensors();
	std::vector<size_t> sizes;

	for (const char *sensor : SENSORS) {
		const orb_metadata *const *const topics = orb_get_topics();
		sizes.push_back((*std::find_if(topics, topics + orb_topics_count(), [&](const orb_metadata * topic) { return strcmp(topic->o_name, sensor) == 0; }))->o_size_no_padding);
	}

	BadTurns bad{sizes};

	for (int turns = 0; turns < 1500;) {
		// GIVEN: a program that flies
		Program program{session, sequence};
		program.make_an_honest_step();

		// WHEN: it sends a bad turn
		// THEN: PX4 refuses it or hangs up, and goes on with the next good one
		for (int i = 0; i < 7; i++) {
			turns++;

			if (!program.send(bad.make(program.next(), hrt_absolute_time()))) { break; }

			program.make_an_honest_step();
		}

		ASSERT_FALSE(HasFailure()) << "bad turn " << turns;
	}

	// The test has not been harmless itself
	EXPECT_GT(Program::refused, 300);
	EXPECT_GT(Program::hung_up, 100);
	RecordProperty("refused", Program::refused);
	RecordProperty("hung up", Program::hung_up);
}
