/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_vehicle.hpp"

#include <limits>
#include <thread>

using namespace px4_sitl;

TEST_F(VehicleTest, FliesAndStops)
{
	// GIVEN: a program that writes a topic and reads it back
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	EXPECT_FALSE(vehicle.exit_status().running);
	EXPECT_EQ(vehicle.process_id(), -1);
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	EXPECT_TRUE(vehicle.exit_status().running);
	EXPECT_GT(vehicle.process_id(), 0);
	EXPECT_STREQ(vehicle.px4_version(), "v1.19.0");

	// WHEN: it makes a step in two halves and one as a whole
	writer.write({0, 1.f, {}});
	ASSERT_EQ(vehicle.begin_step(4000), Result::Ok);
	ASSERT_EQ(vehicle.finish_step(), Result::Ok);
	EXPECT_TRUE(reader.updated());
	writer.write({0, 2.f, {}});
	writer.write({0, 3.f, {}});
	ASSERT_EQ(vehicle.step(8000), Result::Ok);

	// THEN: it reads what each step has brought
	std::vector<float> values;

	for (const Accel &sample : reader) { values.push_back(sample.x); }

	EXPECT_EQ(values, (std::vector<float> {2.f, 3.f}));
	EXPECT_EQ(reader.latest().timestamp, 8000u);
	EXPECT_EQ(reader.lost(), 0u);
	EXPECT_EQ(vehicle.time_us(), 8000u);

	// WHEN: it stops PX4
	vehicle.stop();

	// THEN: px4 has ended by itself, and what it has said last is still there
	EXPECT_FALSE(vehicle.exit_status().running);
	EXPECT_EQ(vehicle.exit_status().code, 0);
	EXPECT_EQ(vehicle.exit_status().signal, 0);
	EXPECT_EQ(vehicle.process_id(), -1);
	EXPECT_EQ(reader.latest().x, 3.f);
	EXPECT_EQ(vehicle.step(12000), Result::Ended);
	EXPECT_EQ(vehicle.finish_step(), Result::Ended);
	EXPECT_STREQ(vehicle.problem(), "PX4 has been stopped");
}

TEST_F(VehicleTest, StartsAgainAtTimeZero)
{
	// GIVEN: a program that has made a flight
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	writer.write({0, 1.f, {}});
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	writer.write({0, 2.f, {}}); // for a step that never comes
	vehicle.stop();

	// WHEN: it starts the next one
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	const float at_start = reader.latest().x;
	const uint64_t time_at_start = vehicle.time_us();
	ASSERT_EQ(vehicle.step(4000), Result::Ok);

	// THEN: nothing of the first one is left
	EXPECT_EQ(at_start, 0.f);
	EXPECT_EQ(time_at_start, 0u);
	EXPECT_FALSE(reader.updated());
}

TEST_F(VehicleTest, KeepsWhatIsWrittenBeforeTheStart)
{
	// GIVEN: a program that has written something while no PX4 runs
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	writer.write({0, 1.f, {}});
	writer.write({0, 2.f, {}});

	// WHEN: PX4 starts and makes the first step
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);

	// THEN: the last sample is there
	EXPECT_EQ(reader.latest().x, 2.f);
	EXPECT_EQ(reader.end() - reader.begin(), 1);

	// WHEN: the program writes after the end, and stops once more before the next start
	vehicle.stop();
	writer.write({0, 3.f, {}});
	vehicle.stop();
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);

	// THEN: that sample is gone
	EXPECT_FALSE(reader.updated());
}

TEST_F(VehicleTest, DoesNotStartWhileItRuns)
{
	// GIVEN: a flight
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	const int process = vehicle.process_id();

	// WHEN: the program starts it again
	const Result result = vehicle.start(options);

	// THEN: that is refused, and the flight goes on
	EXPECT_EQ(result, Result::Refused);
	EXPECT_STREQ(vehicle.problem(), "PX4 is running already, stop() ends it");
	EXPECT_EQ(vehicle.process_id(), process);
	EXPECT_EQ(vehicle.step(8000), Result::Ok);
}

TEST_F(VehicleTest, TellsThatATopicComesTooLate)
{
	// GIVEN: a flight with one topic
	auto accel = vehicle.reader<Accel>();
	ASSERT_EQ(vehicle.start(options), Result::Ok);

	// WHEN: the program names that one again, which is fine, and then a new one
	(void)vehicle.reader<Accel>();
	EXPECT_EQ(vehicle.step(4000), Result::Ok);
	auto status = vehicle.reader<ArmingState>();
	vehicle.writer<Accel>().write({});

	// THEN: each step tells the first one, until PX4 starts again
	EXPECT_EQ(vehicle.step(8000), Result::Refused);
	EXPECT_EQ(vehicle.step(8000), Result::Refused);
	EXPECT_STREQ(vehicle.problem(), "vehicle_status has been named after start(), so PX4 does not know it. Name every topic before");
	EXPECT_EQ(status.latest().arming_state, 0);
	vehicle.stop();
	EXPECT_EQ(vehicle.start(options), Result::Ok);
	EXPECT_EQ(vehicle.step(4000), Result::Ok);
	EXPECT_FALSE(accel.updated());
}

TEST_F(VehicleTest, FliesBesideOthersThatHaveThreadsOfTheirOwn)
{
	// GIVEN: a program for batches, with a thread for each vehicle
	std::vector<std::string> problems(8);
	std::vector<std::thread> threads;

	for (std::size_t i = 0; i < problems.size(); i++) {
		threads.emplace_back([this, i, &problems] {
			Vehicle batch;
			auto writer = batch.writer<Accel>();
			auto reader = batch.reader<Accel>();
			Options own = options;
			own.folder += "/" + std::to_string(i);

			// WHEN: all of them start, step and stop at the same time, twice
			for (int flight = 0; flight < 2; flight++)
			{
				Result result = batch.start(own);

				for (uint64_t time = 4000; result == Result::Ok && time <= 400000; time += 4000) {
					writer.write({0, static_cast<float>(time), {}});
					result = batch.step(time);

					if (reader.latest().x != static_cast<float>(time)) { problems[i] += "a sample of somebody else"; }
				}

				if (result != Result::Ok) { problems[i] += batch.problem(); }

				batch.stop();
			}
		});
	}

	for (std::thread &thread : threads) { thread.join(); }

	// THEN: none has noticed the others
	EXPECT_EQ(problems, std::vector<std::string>(problems.size()));
}

TEST_F(VehicleTest, TellsAProgramWithoutTemplatesItsMistakes)
{
	// GIVEN: a program that uses numbers, as one in C does
	const int accel = vehicle.add_topic(Accel::topic, Access::Read, 0, Accel::fields, sizeof(Accel));
	const Accel sample{};

	// WHEN: it writes a topic that it only reads before the start, and one that does not exist after it
	vehicle.write(accel, &sample);
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	const Result first = vehicle.step(4000);
	const std::string first_problem = vehicle.problem();
	vehicle.write(77, &sample);
	const Result second = vehicle.step(4000);

	// THEN: the next step tells it once, and nothing else happens
	EXPECT_EQ(first, Result::Refused);
	EXPECT_EQ(first_problem, "write() for topic number 0, which this program does not write");
	EXPECT_EQ(second, Result::Refused);
	EXPECT_STREQ(vehicle.problem(), "write() for topic number 77, which this program does not write");
	EXPECT_EQ(vehicle.step(4000), Result::Ok);

	// WHEN: it reads one that does not exist
	// THEN: there is nothing
	EXPECT_EQ(vehicle.received(77), 0);
	EXPECT_EQ(vehicle.samples(77), nullptr);
	EXPECT_EQ(vehicle.latest(77), nullptr);
	EXPECT_EQ(vehicle.lost(77), 0u);
	EXPECT_NE(vehicle.latest(accel), nullptr);
}

TEST_F(VehicleTest, ConnectsToAPx4ThatSomethingElseHasStarted)
{
	// GIVEN: a PX4 at the other end of a connection
	Ends ends = connect();
	std::thread other{[&] { FakePx4 px4; serve(ends.px4, px4); }};
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	options.place = Place::Connection;
	options.connection = static_cast<int>(ends.program);

	// WHEN: the program flies with it
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	writer.write({0, 1.f, {}});
	EXPECT_EQ(vehicle.step(4000), Result::Ok);

	// THEN: it is the same as with a px4 of its own, but for the process
	EXPECT_EQ(reader.latest().x, 1.f);
	EXPECT_TRUE(vehicle.exit_status().running);
	EXPECT_EQ(vehicle.process_id(), -1);
	vehicle.stop();
	other.join();

	// WHEN: such a PX4 says nothing, or is gone before the program begins
	const auto problem_with = [this](bool is_there) {
		Ends next = connect();

		if (!is_there) { next.px4.close(); }

		options.connection = static_cast<int>(next.program);
		options.start_timeout_ms = 50;
		EXPECT_EQ(vehicle.start(options), Result::Ended);
		return std::string{vehicle.problem()};
	};

	// THEN: the program learns that. There is no log of it
	EXPECT_EQ(problem_with(true), "PX4 has not greeted within 50 ms. An older PX4, or one without the module simulator_link, never does");
	EXPECT_EQ(problem_with(false), "PX4 has ended");
}

TEST_F(VehicleTest, WaitsWithoutALimitForADebugger)
{
	// GIVEN: a program in a debugger, and a px4 that once takes longer than usual
	options.airframe = "is_slow";
	options.start_timeout_ms = options.step_timeout_ms = -1;

	// WHEN: it flies
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// THEN: it waits as long as that takes
	for (uint64_t time = 4000; time <= 12000; time += 4000) { EXPECT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem(); }
}

/*
 * What the options say, and what px4 gets
 */

struct WrongOption {
	const char *text;
	void (*change)(Options &options);
	const char *problem;
};

class WrongOptionTest : public VehicleTest, public testing::WithParamInterface<WrongOption> {};

TEST_P(WrongOptionTest, IsToldWithWhatToDo)
{
	// GIVEN: a program with a mistake in its options
	GetParam().change(options);

	// WHEN: it starts PX4
	const Result result = vehicle.start(options);

	// THEN: nothing has happened, and the sentence names the option
	EXPECT_EQ(result, Result::Refused);
	EXPECT_STREQ(vehicle.problem(), GetParam().problem);
	EXPECT_FALSE(vehicle.exit_status().running);
	EXPECT_FALSE(std::filesystem::exists(folder));
}

INSTANTIATE_TEST_SUITE_P(VehicleTest, WrongOptionTest, testing::Values(
WrongOption{"NoPx4", [](Options & options) { options.px4 = ""; }, "Options::px4 is empty: set it to the program bin/px4 of a build of PX4"},
WrongOption{"NoFolder", [](Options & options) { options.folder = ""; }, "Options::folder is empty: set it to a folder for the parameters and logs of this vehicle"},
WrongOption{"NoSpeed", [](Options & options) { options.speed_factor = 0.f; }, "Options::speed_factor has to be 0.1 to 1000"},
WrongOption{"UnknownSpeed", [](Options & options) { options.speed_factor = std::numeric_limits<float>::quiet_NaN(); }, "Options::speed_factor has to be 0.1 to 1000"},
WrongOption{"TooSlow", [](Options & options) { options.speed_factor = .09f; }, "Options::speed_factor has to be 0.1 to 1000"},
WrongOption{"AsFastAsPossible", [](Options & options) { options.speed_factor = std::numeric_limits<float>::max(); }, "Options::speed_factor has to be 0.1 to 1000"},
WrongOption{"NegativeInstance", [](Options & options) { options.instance = -1; }, "Options::instance has to be 0 or more"},
WrongOption{"InstanceWithThePortsOfAnother", [](Options & options) { options.ports = Ports::Localhost; options.instance = 250; },
"Options::instance has to be 0 to 249 with open ports: vehicle 250 has ports that vehicle 0 has too"},
WrongOption{"NoConnection", [](Options & options) { options.place = Place::Connection; }, "Options::connection has to be a socket that is connected with PX4"},
WrongOption{"RepeatableOnLocalhost", [](Options & options) { options.repeatable = true; options.ports = Ports::Localhost; },
"a flight cannot repeat with open ports, because what comes in there comes when it comes: set Options::ports to Ports::Closed"},
WrongOption{"RepeatableInANetwork", [](Options & options) { options.repeatable = true; options.ports = Ports::Network; },
"a flight cannot repeat with open ports, because what comes in there comes when it comes: set Options::ports to Ports::Closed"},
WrongOption{"VariableWithoutValue", [](Options & options) { options.environment = {"PX4_HOME_LAT"}; },
"Options::environment has \"PX4_HOME_LAT\", which is not NAME=value"},
WrongOption{"VariableOfAnotherOption", [](Options & options) { options.environment = {"PX4_HOME_LAT=1", "PX4_SIM_MODEL=iris"}; },
"Options::environment has \"PX4_SIM_MODEL=iris\", and the object sets that itself: use the other options"},
WrongOption{"NoGroundTruth", [](Options & options) { options.sensors_from_ground_truth = true; },
"Options::sensors_from_ground_truth needs a writer() for vehicle_attitude_groundtruth, and this program has none"}
			 ), [](const testing::TestParamInfo<WrongOption> &test) { return test.param.text; });

TEST_F(VehicleTest, TellsWhichPathIsWrong)
{
	// GIVEN: paths that lead nowhere, or to something else
	const std::string px4 = options.px4, nowhere = text_of(folder / "nowhere"), file = text_of(folder / "file"),
			  full = text_of(folder / "full");
	std::filesystem::create_directories(folder / "full" / "px4.log");
	std::ofstream{to_path(file)} << "text";

	const auto problem_with = [&](const std::string & wrong_px4, const std::string & wrong_etc, const std::string & wrong_folder) {
		options.px4 = wrong_px4;
		options.etc = wrong_etc;
		options.folder = wrong_folder;

		// WHEN: a program starts PX4 with them
		EXPECT_EQ(vehicle.start(options), Result::Refused);
		return std::string{vehicle.problem()};
	};

	// THEN: it learns which option it is
	EXPECT_EQ(problem_with(nowhere, "", full).find("there is no " + nowhere + " (Options::px4): "), 0u) << vehicle.problem();
	EXPECT_EQ(problem_with(px4, nowhere, full),
		  "there is no startup script of PX4 in " + nowhere + ": set Options::etc to the folder etc of a build of PX4");
	EXPECT_EQ(problem_with(px4, "", file).find("cannot create the folder " + file + " (Options::folder): "), 0u) << vehicle.problem();
	EXPECT_EQ(problem_with(px4, "", full), "cannot write " + text_of(std::filesystem::canonical(folder / "full") / "px4.log")
		  + ": this program has to be allowed to write in Options::folder");
}

TEST_F(VehicleTest, GivesPx4WhatTheOptionsSay)
{
	// GIVEN: a program with options of all kinds
	options.airframe = "none_iris";
	options.instance = 7;
	options.speed_factor = 2.5f;
	options.environment = {"PX4_HOME_LAT=47.4", "PX4_PARAM_MIS_TAKEOFF_ALT=10"};

	// WHEN: it starts PX4
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	vehicle.stop();

	// THEN: px4 gets them
	const std::vector<std::string> lines = log_in(folder);
	std::vector<std::string> arguments;
	std::copy_if(lines.begin(), lines.end(), std::back_inserter(arguments), [](const std::string & line) { return line.find("argument ") == 0; });
	const std::filesystem::path px4 = std::filesystem::canonical(to_path(options.px4));
	EXPECT_EQ(arguments, (std::vector<std::string> {"argument " + text_of(px4), "argument -d", "argument -i", "argument 7", "argument -w",
			      "argument " + text_of(std::filesystem::canonical(folder)), "argument " + text_of(px4.parent_path().parent_path() / "etc")
						       }));

	for (const char *variable : {"PX4_SIM_MODEL=none_iris", "PX4_SIM_SPEED_FACTOR=2.500", "PX4_HOME_LAT=47.4", "PX4_PARAM_MIS_TAKEOFF_ALT=10", "PX4_RUNTIME_DIR=."}) {
		EXPECT_TRUE(log_has(std::string{"variable "} + variable)) << variable;
	}

	// THEN: and nothing that the program has not asked for
	for (const std::string &line : lines) { EXPECT_EQ(line.find("PX4_SIM_SENSORS"), std::string::npos); }
}

TEST_F(VehicleTest, WritesTheLimitsOfTheSpeedAsNumbers)
{
	for (const auto &[speed, text] : {std::pair<float, const char *> {.1f, "0.100"}, {1000.f, "1000.000"}}) {
		// GIVEN: a program at one end of the range
		options.speed_factor = speed;

		// WHEN: it starts PX4
		ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
		vehicle.stop();

		// THEN: the startup script gets a number with which it can calculate
		EXPECT_TRUE(log_has(std::string{"variable PX4_SIM_SPEED_FACTOR="} + text));
	}
}

TEST_F(VehicleTest, FindsPx4WithTheSamePathOnEverySystem)
{
	// GIVEN: a program that says bin/px4, also on Windows, where the file is px4.exe
	options.px4 = text_of(to_path(STAND_IN).replace_extension());

	// WHEN: it starts PX4
	// THEN: that works, as in a shell
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
}

TEST_F(VehicleTest, TellsPx4WhoCanConnect)
{
	// GIVEN: a program that wants no ports, one that says nothing about them, and one for a whole network
	const auto variables_with = [this](Ports ports) {
		options.ports = ports;
		options.instance = 249;

		// WHEN: it starts PX4
		EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
		vehicle.stop();
		std::vector<std::string> variables;

		for (const char *variable : {"PX4_ROS2_MIDDLEWARE=none", "PX4_SIM_NETWORK=none", "PX4_SIM_NETWORK=localhost"}) {
			if (log_has(std::string{"variable "} + variable)) { variables.push_back(variable); }
		}

		return variables;
	};

	// THEN: px4 opens no port, neither for MAVLink nor for ROS 2, or those for this computer, or all as in every SITL
	EXPECT_EQ(variables_with(Ports::Closed), (std::vector<std::string> {"PX4_ROS2_MIDDLEWARE=none", "PX4_SIM_NETWORK=none"}));
	EXPECT_EQ(variables_with(Options{}.ports), (std::vector<std::string> {"PX4_SIM_NETWORK=localhost"}));
	EXPECT_EQ(variables_with(Ports::Network), (std::vector<std::string> {}));
}

TEST_F(VehicleTest, TakesAnyNumberWithoutPorts)
{
	// GIVEN: a program for batches that counts its flights with Options::instance
	options.instance = 70000;

	// WHEN: it starts PX4
	// THEN: that is fine, because this number stands for no port
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
}

TEST_F(VehicleTest, AsksPx4ToRepeatAFlight)
{
	// GIVEN: a program that wants the same flight every time
	options.repeatable = true;

	// WHEN: it starts PX4
	ASSERT_EQ(vehicle.start(options), Result::Ok);

	// THEN: px4 gets to know that
	EXPECT_TRUE(log_has("variable PX4_SIM_REPEAT=1"));
}

TEST_F(VehicleTest, AsksPx4ForTheSensorsThatTheProgramDoesNotHave)
{
	// GIVEN: a program that writes the ground truth, and a barometer of its own
	(void)vehicle.writer<Accel>("vehicle_attitude_groundtruth");
	(void)vehicle.writer<Accel>("vehicle_local_position_groundtruth");
	(void)vehicle.writer<Accel>("vehicle_global_position_groundtruth");
	(void)vehicle.writer<Accel>("sensor_baro");
	options.sensors_from_ground_truth = true;

	// WHEN: it starts PX4. The stand-in does not know the ground truth and refuses it, but has got the variables
	EXPECT_EQ(vehicle.start(options), Result::Refused);

	// THEN: these are the names of the other sensors
	EXPECT_TRUE(log_has("variable PX4_SIM_SENSORS=gps mag airspeed"));
}

TEST_F(VehicleTest, KeepsThePx4VariablesOfAShellAway)
{
	// GIVEN: a program that somebody starts in a terminal in which PX4 has been configured
	const Variable home{"PX4_HOME_LAT", "10"}, model{"PX4_SIM_MODEL", "gz_x500"}, other{"TEST_OTHER", "a = b"}, twice{"TEST_TWICE", "of the shell"};
	options.environment = {"TEST_TWICE=of the program"};

	// WHEN: it starts PX4
	ASSERT_EQ(vehicle.start(options), Result::Ok);

	// THEN: px4 gets the other variables, those of the options first, and the log says what it does not get
	EXPECT_TRUE(log_has("variable TEST_OTHER=a = b"));
	EXPECT_TRUE(log_has("variable TEST_TWICE=of the program"));
	EXPECT_FALSE(log_has("variable TEST_TWICE=of the shell"));
	EXPECT_FALSE(log_has("variable PX4_HOME_LAT=10"));
	EXPECT_FALSE(log_has("variable PX4_SIM_MODEL=gz_x500"));
	EXPECT_TRUE(
		log_has("INFO  [px4_sitl] PX4 does not get PX4_HOME_LAT=10 from the environment of the program, Options::environment is for that"));
}

#if defined(_WIN32)

TEST_F(VehicleTest, PrefersItsOptionsWhateverTheCaseOfAName)
{
	// GIVEN: a program with a variable, and an option for the same one, which Windows does not tell apart from it
	const Variable own{"TEST_CASE", "of the shell"};
	options.environment = {"test_case=of the program"};

	// WHEN: it starts PX4
	ASSERT_EQ(vehicle.start(options), Result::Ok);

	// THEN: px4 gets that of the program
	EXPECT_TRUE(log_has("variable test_case=of the program"));
	EXPECT_FALSE(log_has("variable TEST_CASE=of the shell"));
}

#endif

/*
 * Another PX4 on the same computer
 */

TEST_F(VehicleTest, TellsThatAnotherPx4UsesItsFolder)
{
	// GIVEN: a flight
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	const std::vector<std::string> log = log_in(folder);
	Vehicle other;

	// WHEN: another vehicle starts in the same folder
	const Result while_it_flies = other.start(options);

	// THEN: it learns that, and the flight and its log go on
	EXPECT_EQ(while_it_flies, Result::InUse);
	EXPECT_EQ(other.problem(), text_of(std::filesystem::canonical(folder) / "px4.log")
		  + " is taken, probably by another PX4: each vehicle needs an Options::folder of its own");
	EXPECT_EQ(log_in(folder), log);
	EXPECT_EQ(vehicle.step(4000), Result::Ok);

	// WHEN: that flight is over
	vehicle.stop();

	// THEN: the folder is free
	EXPECT_EQ(other.start(options), Result::Ok) << other.problem();
}

TEST_F(VehicleTest, TellsThatAnotherProgramUsesItsPort)
{
	// GIVEN: a program that has the port on which instance 248 waits for a ground station
	Socket other = take_port(18818);
	options.instance = 248;
	options.ports = Ports::Localhost;

	// WHEN: a vehicle starts with this number
	const Result result = vehicle.start(options);

	// THEN: it learns that, and what to do. PX4 would fly, and no ground station would ever find it
	EXPECT_EQ(result, Result::InUse);
	EXPECT_STREQ(vehicle.problem(), "UDP port 18818 of this Options::instance is taken, probably by another PX4: use the next number");
	EXPECT_FALSE(std::filesystem::exists(folder / "px4.log"));

	// WHEN: it opens no ports, or the port is free again
	// THEN: it starts
	options.ports = Ports::Closed;
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	vehicle.stop();
	other.close();
	options.ports = Ports::Localhost;
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
}

/*
 * A px4 that does not start, stops answering or dies
 */

struct Failure {
	const char *airframe;
	const char *problem; ///< the path of the log comes behind it
};

class FailingStartTest : public VehicleTest, public testing::WithParamInterface<Failure> {};

TEST_P(FailingStartTest, IsExplained)
{
	// GIVEN: a px4 that does not get to its first step
	options.airframe = GetParam().airframe;
	options.start_timeout_ms = 3000;

	// WHEN: a program starts it
	const Result result = vehicle.start(options);

	// THEN: it learns the reason in px4's words, and where to read more
	EXPECT_EQ(result, Result::Ended);
	EXPECT_EQ(vehicle.problem(), GetParam().problem + (". Its log is " + text_of(std::filesystem::canonical(folder) / "px4.log")));
	EXPECT_FALSE(vehicle.exit_status().running);
	EXPECT_EQ(vehicle.process_id(), -1);

	// WHEN: the mistake is repaired
	options.airframe = "none_iris";
	options.start_timeout_ms = 10000;

	// THEN: the same object starts
	EXPECT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
}

#if defined(_WIN32) // px4 connects to a port there. Everywhere else it has the connection from the start
constexpr char NEVER_CONNECTS[] = "px4 has not connected within 3000 ms";
#else
constexpr char NEVER_CONNECTS[] = "PX4 has not greeted within 3000 ms. An older PX4, or one without the module simulator_link, never does";
#endif

INSTANTIATE_TEST_SUITE_P(VehicleTest, FailingStartTest, testing::Values(
				 Failure{"unknown", "px4 has ended with exit code 255: ERROR [init] Unknown model"},
				 Failure{"ends_in_boot", "px4 has ended with exit code 1: error: no space left"},
				 Failure{"never_connects", NEVER_CONNECTS},
				 Failure{"is_mute", "PX4 has not greeted within 3000 ms. An older PX4, or one without the module simulator_link, never does"},
				 Failure{"has_no_topics", "PX4 has not described its topics within 3000 ms"}
), [](const testing::TestParamInfo<Failure> &test) { return test.param.airframe; });

TEST_F(VehicleTest, TellsTheLastLineOfAPx4ThatDoesNotSayWhyItEnds)
{
	// GIVEN: a px4 that ends without a word about it
	options.airframe = "ends_without_a_word";

	// WHEN: a program starts it
	const Result result = vehicle.start(options);

	// THEN: it learns the exit code, and the last line that there is
	EXPECT_EQ(result, Result::Ended);
	EXPECT_EQ(std::string{vehicle.problem()} .find("px4 has ended with exit code 3. Its last line is: INFO  [init] found the airframe. Its log is "),
		  0u)
			<< vehicle.problem();
	EXPECT_EQ(vehicle.exit_status().code, 3);
}

TEST_F(VehicleTest, SurvivesACrashOfPx4)
{
	// GIVEN: a px4 that crashes in its third step, and a sample that has gone with the first one
	auto writer = vehicle.writer<Accel>();
	auto reader = vehicle.reader<Accel>();
	writer.write({0, 1.f, {}});
	options.airframe = "crashes";
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	ASSERT_EQ(vehicle.step(8000), Result::Ok);

	// WHEN: that step comes
	const Result result = vehicle.step(12000);

	// THEN: the program learns how it has ended, and can start another one
	EXPECT_EQ(result, Result::Ended);
	EXPECT_EQ(std::string{vehicle.problem()} .find("px4 has crashed with signal "), 0u) << vehicle.problem();
	EXPECT_NE(vehicle.exit_status().signal, 0);
	EXPECT_EQ(vehicle.time_us(), 8000u);
	options.airframe = "none_iris";
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	EXPECT_FALSE(reader.updated());
}

TEST_F(VehicleTest, NoticesThatPx4HasEnded)
{
	// GIVEN: a px4 that a ground station shuts down in the third step, and that has complained about something else in its boot
	options.airframe = "ends";
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	ASSERT_EQ(vehicle.step(8000), Result::Ok);

	// WHEN: that step comes, and the program goes on
	// THEN: each step tells it
	EXPECT_EQ(vehicle.step(12000), Result::Ended);
	EXPECT_EQ(vehicle.step(12000), Result::Ended);
	EXPECT_EQ(std::string{vehicle.problem()} .find("px4 has ended with exit code 0. Its last line is: INFO  [px4] Exiting NOW."),
		  0u) << vehicle.problem();
}

TEST_F(VehicleTest, FinishesASlowStepLater)
{
	// GIVEN: a program with frames, and a px4 that once takes longer than one of them
	options.airframe = "is_slow";
	options.step_timeout_ms = 200;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	ASSERT_EQ(vehicle.step(8000), Result::Ok);

	// WHEN: that step comes
	const Result result = vehicle.step(12000);
	const std::string problem = vehicle.problem();
	int frames = 0;

	while (vehicle.finish_step() == Result::Late) { frames++; }

	// THEN: the frames go on without PX4, and a later one gets the step
	EXPECT_EQ(result, Result::Late);
	EXPECT_EQ(problem, "PX4 has not finished the step to 12000 us within 200 ms");
	EXPECT_GT(frames, 1);
	EXPECT_EQ(vehicle.time_us(), 12000u);
}

TEST_F(VehicleTest, EndsAPx4ThatHangs)
{
	// GIVEN: a px4 that never finishes its third step
	options.airframe = "hangs";
	options.step_timeout_ms = 500;
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	ASSERT_EQ(vehicle.step(8000), Result::Ok);
	ASSERT_EQ(vehicle.step(12000), Result::Late);

	// WHEN: the program gives up
	vehicle.stop();

	// THEN: px4 is gone
	EXPECT_FALSE(vehicle.exit_status().running);
}

TEST_F(VehicleTest, KillsAPx4ThatDoesNotEnd)
{
	// GIVEN: a px4 that goes on without its program
	options.airframe = "never_ends";
	options.stop_timeout_ms = 300;
	ASSERT_EQ(vehicle.start(options), Result::Ok);

	// WHEN: the program stops it
	const double seconds = seconds_of([this] { vehicle.stop(); });

	// THEN: it is made to end when the time is over, and not earlier. The clock of Windows has ticks of 16 ms
	EXPECT_FALSE(vehicle.exit_status().running);
	EXPECT_NE(vehicle.exit_status().signal, 0);
	EXPECT_GE(seconds, .28);
	EXPECT_LT(seconds, 5.);
}

TEST_F(VehicleTest, WaitsInAStepNoLongerForTheEndOfPx4)
{
	// GIVEN: a px4 that closes its connection in the third step and does not end
	options.airframe = "leaves";
	options.stop_timeout_ms = 300;
	ASSERT_EQ(vehicle.start(options), Result::Ok);
	ASSERT_EQ(vehicle.step(4000), Result::Ok);
	ASSERT_EQ(vehicle.step(8000), Result::Ok);

	// WHEN: that step comes
	Result result = Result::Ok;
	const double seconds = seconds_of([&] { result = vehicle.step(12000); });

	// THEN: px4 has the same time to end by itself as in a stop
	EXPECT_EQ(result, Result::Ended);
	EXPECT_NE(vehicle.exit_status().signal, 0);
	EXPECT_GE(seconds, .28);
	EXPECT_LT(seconds, 5.);
}

TEST_F(VehicleTest, TakesNoLongerToStartThanTheProgramAllows)
{
	// GIVEN: a px4 that does not connect and does not end, and a program that gives its flights much time to close their logs
	options.airframe = "never_connects";
	options.start_timeout_ms = 300;
	options.stop_timeout_ms = 30000;

	// WHEN: it starts
	Result result = Result::Ok;
	const double seconds = seconds_of([&] { result = vehicle.start(options); });

	// THEN: there is no log to wait for
	EXPECT_EQ(result, Result::Ended);
	EXPECT_GE(seconds, .28);
	EXPECT_LT(seconds, 5.);
}
