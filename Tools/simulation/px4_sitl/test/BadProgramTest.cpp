/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file BadProgramTest.cpp
 *
 * A program that breaks the rules of the link in every way that it can think of, against a whole px4. BadTurnsTest.cpp of PX4's module
 * does the same to the link alone. Here the noise in the samples reaches the rest of PX4 too, so this is worth most with a px4 that has
 * the address or the undefined behaviour sanitizer.
 */

#include "test_vehicle.hpp"

#include <BadTurns.hpp>

#include <optional>

using namespace std::chrono_literals;
using simulator_link::Answer;
using simulator_link::Bytes;
using simulator_link::Turn;

class BadProgram : public VehicleTest
{
protected:
	/** Start a px4. @param words variables for the startup script */
	void connect(const std::vector<std::string> &words)
	{
		const std::filesystem::path program = px4_sitl::to_path(PX4_PROGRAM);
		px4_sitl::Process::Command command;
		command.program = program;
		command.arguments = {PX4_PROGRAM, "-d", "-i", "19", "-w", text_of(folder), text_of(program.parent_path().parent_path() / "etc")};
		command.variables = px4_sitl::own_variables();
		command.variables.insert(command.variables.end(), {"PX4_SIM_MODEL=none_iris", "PX4_ROS2_MIDDLEWARE=none", "PX4_RUNTIME_DIR=."});
		command.variables.insert(command.variables.end(), words.begin(), words.end());
		command.variables.push_back("ASAN_OPTIONS=detect_leaks=0"); // what is left when px4 ends is not the question here
		command.output = folder / "px4.log";
		std::filesystem::create_directories(folder);
		std::string problem;
		_process.emplace();
		_connection.emplace(_process->start(command, std::chrono::steady_clock::now() + 60s, problem));
		ASSERT_TRUE(Answer(receive(), true).is_ok) << problem << testing::PrintToString(log_in(folder));
		sequence = 0;
		time = 0;
	}

	/** With ten sensors, until PX4 has booted */
	void start()
	{
		connect({"PX4_SIM_NETWORK=none"});

		if (HasFatalFailure()) { return; }

		Turn turn;

		for (const char *sensor : simulator_link::SENSORS) { turn.want(simulator_link::Access::WriteInstance, sensor); }

		const Answer answer = exchange(turn);
		ASSERT_EQ(answer.topics.size(), std::size(simulator_link::SENSORS));
		sizes.clear();

		for (const auto &topic : answer.topics) {
			const std::string &fields = answer.formats.at(topic.second.name);
			const size_t last = fields.rfind(';', fields.size() - 2) + 1; // padding at the end does not go over the link
			const bool has_padding = fields.find("_padding", last) != std::string::npos;
			sizes.push_back(simulator_link::size_in(has_padding ? fields.substr(0, last) : fields, answer.formats));
		}

		ASSERT_TRUE(exchange({}).is_ok); // PX4 has booted
	}

	/** End the program. @return how px4 has ended */
	px4_sitl::ExitStatus stop()
	{
		_connection.reset();
		_process->end(std::chrono::steady_clock::now() + 30s);
		return _process->status();
	}

	void send(const Bytes &bytes) { _connection->send(bytes); }

	/** @return the next turn of PX4, empty if it has hung up */
	Bytes receive()
	{
		const uint8_t *answer = nullptr;
		size_t size = 0;
		const auto event = _connection->receive(std::chrono::steady_clock::now() + 30s, answer, size);
		EXPECT_TRUE(event == px4_sitl::Connection::Event::Answer || event == px4_sitl::Connection::Event::Closed) << "PX4 hangs, or says nonsense";
		return (event == px4_sitl::Connection::Event::Answer) ? Bytes(answer, answer + size) : Bytes{};
	}

	/** A good turn */
	Answer exchange(Turn turn, uint64_t to = 0)
	{
		send(turn.end(++sequence, to));
		return Answer{receive()};
	}

	uint32_t sequence{0};
	uint64_t time{0};
	std::vector<size_t> sizes{};

private:
	std::optional<px4_sitl::Process> _process{};
	std::optional<px4_sitl::SocketConnection> _connection{};
};

TEST_F(BadProgram, DoesNoHarm)
{
	start();
	simulator_link::BadTurns bad{sizes};
	int refused = 0, hung_up = 0;

	for (int turns = 0; turns < 1190 && !HasFailure();) {
		// GIVEN: a program that flies
		time += 4000;
		const Answer honest = exchange(Turn{}.message('D', Bytes(2 + sizes[0])), time);
		ASSERT_TRUE(honest.is_ok) << (honest.texts.empty() ? "no answer" : honest.texts[0]) << ", bad turn " << turns;
		ASSERT_EQ(honest.time, time);

		// WHEN: it sends a bad turn. One that ends the connection costs a new px4, so there are only 20 of them
		const Bytes bytes = bad.make(sequence + 1, time);
		size_t size = simulator_link::turn_size(bytes.data(), bytes.size()), end = 0;
		int complete = 0;

		while (size > 0 && size != simulator_link::BROKEN) {
			complete++;
			end += size;
			size = simulator_link::turn_size(bytes.data() + end, bytes.size() - end);
		}

		const bool ends_the_connection = end < bytes.size();

		if (ends_the_connection && hung_up == 20) { continue; }

		turns++;
		send(bytes);

		// THEN: PX4 answers each turn, and says why if it refuses one
		for (int i = 0; i < complete; i++) {
			const Answer answer{receive()};
			EXPECT_TRUE(answer.is_complete);
			EXPECT_TRUE(answer.is_ok || answer.texts.size() == 1);
			refused += !answer.is_ok;
			sequence += answer.sequence == sequence + 1;
			time = answer.time;
		}

		// THEN: or it ends, with an error if this is not the protocol of the link
		if (ends_the_connection) {
			hung_up++;

			if (size == simulator_link::BROKEN) { EXPECT_TRUE(receive().empty()); }

			const px4_sitl::ExitStatus status = stop();
			EXPECT_EQ(status.signal, 0);
			EXPECT_EQ(status.code, size == simulator_link::BROKEN ? 1 : 0);
			start();
		}
	}

	EXPECT_EQ(stop().code, 0);
	EXPECT_GT(refused, 300);
	EXPECT_EQ(hung_up, 20);

	for (const std::string &line : log_in(folder)) {
		const bool is_report = line.find("AddressSanitizer") != std::string::npos || line.find("runtime error") != std::string::npos;
		EXPECT_TRUE(!is_report
			    || line.find("division by zero") != std::string::npos) << line; // noise can be an air density of 0, and the result is infinite
	}
}

TEST_F(BadProgram, LearnsWhichWordThisPX4DoesNotKnow)
{
	const char *const network = "ERROR [init] Unknown PX4_SIM_NETWORK 'local', expected localhost or none";
	const char *const sensors = "ERROR [init] Unknown sensor 'gnss' in PX4_SIM_SENSORS, expected baro, gps, mag or airspeed";

	for (const auto &[words, error] : {
		     std::pair{std::vector<std::string>{"PX4_SIM_NETWORK=local"}, network},
		     std::pair{std::vector<std::string>{"PX4_SIM_NETWORK=none", "PX4_SIM_SENSORS=mag gnss"}, sensors}
	     }) {
		// GIVEN: a program that wants PX4's ports for itself, or a sensor from PX4, and has the word wrong
		connect(words);

		// WHEN: PX4 boots
		EXPECT_TRUE(exchange({}).is_ok);
		send(Turn{}.end(++sequence));

		// THEN: it does not open the ports for everybody, or fly without the sensor. It ends and says which word it is
		EXPECT_TRUE(receive().empty());
		EXPECT_EQ(stop().code, 255);
		EXPECT_TRUE(log_has(error)) << testing::PrintToString(log_in(folder));
	}
}

TEST_F(BadProgram, LearnsWhichParameterThisPX4DoesNotHave)
{
	// GIVEN: a program that sets a parameter which PX4 has renamed, between two others
	options.px4 = PX4_PROGRAM;
	options.environment = {"PX4_PARAM_MIS_TAKEOFF_ALT=5", "PX4_PARAM_MIS_OLD_NAME=1", "PX4_PARAM_COM_DISARM_LAND=2"};

	// WHEN: it starts this PX4
	const px4_sitl::Result result = vehicle.start(options);

	// THEN: it learns the name, and no other vehicle than the one it has asked for flies
	EXPECT_EQ(result, px4_sitl::Result::Ended);
	const std::string problem = vehicle.problem();
	EXPECT_NE(problem.find("Parameter MIS_OLD_NAME not found"), std::string::npos) << problem;
}
