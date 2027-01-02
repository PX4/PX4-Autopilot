/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file Px4LibraryTest.cpp
 *
 * Programs with PX4 inside. PX4 runs once for each process, so CTest starts this file again for every test. A test ends while
 * PX4 runs, so each of them also shows that the program ends by itself, with its own exit code.
 */

#include "px4_library.h"

#include <gtest/gtest.h>
#include <link_protocol.hpp>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/vehicle_command.h>

#include <dlfcn.h>
#include <fcntl.h>
#include <fenv.h>
#include <locale.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

using namespace simulator_link;

#ifdef __APPLE__
extern char **environ; // its headers leave this to the program
#endif

namespace
{

const std::string bin = PX4_BINARY_DIR "/bin";

class Px4Library : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// If PX4 ends the program, the exit code 0 would look like a test that has passed
		atexit([] { if (!_has_finished) { _exit(1); } });

		_folder = std::string(PX4_BINARY_DIR) + "/library_test/" + ::testing::UnitTest::GetInstance()->current_test_info()->name();
		std::filesystem::remove_all(_folder);
		std::filesystem::create_directories(_folder);
	}

	void TearDown() override { _has_finished = true; }

	/** Arguments as for px4, with more of them in front of the folder with the startup scripts */
	std::vector<std::string> arguments(std::vector<std::string> more = {}) const
	{
		std::vector<std::string> words{bin + "/px4", "-d", "-w", _folder};
		words.insert(words.end(), more.begin(), more.end());
		words.emplace_back(PX4_BINARY_DIR "/etc");
		return words;
	}

	static std::vector<char *> pointers_to(std::vector<std::string> &words)
	{
		std::vector<char *> pointers;
		pointers.reserve(words.size() + 1);

		for (std::string &word : words) { pointers.push_back(word.data()); }

		pointers.push_back(nullptr);
		return pointers;
	}

	int call(int (*function)(int, char **, char **), std::vector<std::string> words)
	{
		return function(static_cast<int>(words.size()), pointers_to(words).data(), pointers_to(_variables).data());
	}

	/** MAVLink opens its four ports in threads of its own, which takes a while on a busy computer */
	static void wait_for_ports(int instance)
	{
		while (taken_ports(instance).size() < 4) { usleep(1000); }
	}

	/** On a busy computer a thread of MAVLink holds its old socket a little longer than the stop takes */
	static bool become_free(int instance)
	{
		for (int ms = 0; ms < 1000 && !taken_ports(instance).empty(); ms++) { usleep(1000); }

		return taken_ports(instance).empty();
	}

	/** @return those of MAVLink's four ports that nobody else can open now */
	static std::vector<int> taken_ports(int instance)
	{
		std::vector<int> taken;

		for (const int port : {18570, 14580, 14280, 13030}) {
			const int descriptor = socket(AF_INET, SOCK_DGRAM, 0);
			sockaddr_in address{};
			address.sin_family = AF_INET;
			address.sin_port = htons(static_cast<uint16_t>(port + instance));

			if (bind(descriptor, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0) { taken.push_back(port); }

			close(descriptor);
		}

		return taken;
	}

	/** @return the socket of PX4's DDS client, as soon as its thread has opened it. No other one has a partner */
	static int connection_of_px4()
	{
		for (int descriptor = 3; ; descriptor = (descriptor + 1) % 256) {
			sockaddr_in partner{};
			socklen_t size = sizeof(partner);

			if (getpeername(descriptor, reinterpret_cast<sockaddr *>(&partner), &size) == 0 && partner.sin_family == AF_INET) { return descriptor; }
		}
	}

	static std::vector<std::string> variables_of_program()
	{
		std::vector<std::string> variables;

		for (char **variable = environ; *variable != nullptr; variable++) { variables.emplace_back(*variable); }

		return variables;
	}

	/** A startup script of the test, in place of rcS */
	std::string script(const std::string &text) const
	{
		const std::string path = _folder + "/script";
		std::ofstream(path) << ". px4-alias.sh\n" << text;
		return path;
	}

	static void want(std::vector<uint8_t> &turn, Access access, const char *topic)
	{
		Want message{};
		message.access = static_cast<uint8_t>(access);
		Writer<std::vector<uint8_t>>(turn).add(Type::Want, message, topic, strlen(topic));
	}

	/** Finish a turn and hand it over. @return the status in the answer, or -1 if PX4 has ended */
	int exchange(uint64_t time_us = 0, const std::vector<uint8_t> &messages = {})
	{
		std::vector<uint8_t> turn;
		Writer<std::vector<uint8_t>> writer{turn};
		writer.add(Type::Sync, Sync{});
		writer.append(messages.data(), messages.size());
		EndOfTurn end{};
		end.time = time_us;
		end.sequence = ++_sequence;
		writer.add(Type::EndOfTurn, end);
		const uint8_t *answer = nullptr;
		size_t size = 0;

		if (px4_sitl_exchange(turn.data(), turn.size(), &answer, &size) != 0) { return -1; }

		end = {};
		memcpy(&end, answer + size - sizeof(end), sizeof(end));
		EXPECT_EQ(turn_size(answer, size), size);
		EXPECT_EQ(end.sequence, _sequence);
		EXPECT_TRUE(time_us == 0 || end.status != 0 || end.time == time_us);
		return end.status;
	}

	/** The first two turns. @param topics that the program wants first, so their numbers begin with 0 */
	void boot(std::vector<uint8_t> topics = {})
	{
		want(topics, Access::WriteInstance, "sensor_accel");
		want(topics, Access::WriteInstance, "sensor_gyro");
		want(topics, Access::Read, "actuator_outputs_sim");
		ASSERT_EQ(exchange(0, topics), 0);
		ASSERT_EQ(exchange(), 0);
	}

	void outlive_the_vehicle()
	{
		// GIVEN: a vehicle that shuts down in the middle of its flight, as a ground station can order it
		ASSERT_EQ(call(px4_sitl_start, arguments({"-s", script("simulator_link start\nsimulator_link boot_complete\nsleep 0.05\nshutdown\n")})), 0);
		ASSERT_EQ(exchange(), 0);

		// WHEN: the program goes on with its steps
		uint64_t n = 0;

		while (exchange(++n * 4000) == 0) {}

		// THEN: they end, and the program does not
		EXPECT_GT(n, 1u);
		EXPECT_EQ(exchange(), -1);
		EXPECT_EQ(px4_sitl_stop(10000), 0);
	}

	static bool _has_finished;
	std::string _folder;
	std::vector<std::string> _variables{"PX4_SIM_MODEL=none_iris", "PX4_SIM_NETWORK=none", "PX4_ROS2_MIDDLEWARE=none", "PX4_RUNTIME_DIR=."};
	uint32_t _sequence{0};
};

bool Px4Library::_has_finished = false;

} // namespace

#ifdef __GLIBC__
static std::atomic<int> numbers, numbers_in_the_locale_of_the_program;

/** PX4 calls this one in place of that of the system. It sees the locale of PX4's threads, also on a system that has no German */
extern "C" __EXPORT double strtod(const char *text, char **end)
{
	static const auto system_strtod = reinterpret_cast<decltype(&strtod)>(dlsym(RTLD_NEXT, "strtod"));
	(uselocale(nullptr) == LC_GLOBAL_LOCALE ? numbers_in_the_locale_of_the_program : numbers)++;
	return system_strtod(text, end);
}
#endif

TEST_F(Px4Library, AnswersEveryStep)
{
	// GIVEN: a program that has started PX4 and got its greeting
	ASSERT_EQ(call(px4_sitl_start, arguments()), 0);
	const uint8_t *greeting = nullptr;
	size_t size = 0;
	ASSERT_EQ(px4_sitl_exchange(nullptr, 0, &greeting, &size), 0);
	EXPECT_EQ(greeting_size(greeting, size), size);
	boot();

	// WHEN: it makes steps, a part of them from another thread
	for (uint64_t n = 1; n <= 500; n++) { ASSERT_EQ(exchange(n * 4000), 0); }

	std::thread([this] { for (uint64_t n = 501; n <= 1000; n++) { ASSERT_EQ(exchange(n * 4000), 0); } }).join();

	// THEN: a wrong turn is refused, and the next one is answered again
	EXPECT_EQ(exchange(4000), 1);
	EXPECT_EQ(exchange(1001 * 4000), 0);
}

TEST_F(Px4Library, StartsOnce)
{
	// GIVEN: a program without PX4, so there is nobody to answer and nothing to stop
	const uint8_t *answer = nullptr;
	size_t size = 0;
	EXPECT_EQ(px4_sitl_exchange(nullptr, 0, &answer, &size), -1);
	EXPECT_EQ(px4_sitl_stop(0), 0);

	// WHEN: it starts PX4 twice
	EXPECT_EQ(call(px4_sitl_start, arguments()), 0);
	EXPECT_NE(call(px4_sitl_start, arguments()), 0);

	// THEN: the first one goes on
	boot();
}

TEST_F(Px4Library, HasOneProgram)
{
	// GIVEN: a startup script that waits for the program twice
	const std::string twice = script("simulator_link start\nsimulator_link start && exit 1\nsimulator_link boot_complete\n");

	// WHEN: PX4 boots with it
	ASSERT_EQ(call(px4_sitl_start, arguments({"-s", twice})), 0);
	ASSERT_EQ(exchange(), 0);

	// THEN: the second time is refused, and the boot goes on
	EXPECT_EQ(exchange(), 0);
}

TEST_F(Px4Library, ReturnsTheExitCodeOfPx4)
{
	// GIVEN: an airframe that PX4 does not have
	_variables.emplace_back("PX4_SIM_MODEL=no_such_airframe");

	// WHEN: the program starts PX4
	const int exit_code = call(px4_sitl_start, arguments());

	// THEN: PX4 has ended with the exit code of px4, and the program goes on
	EXPECT_EQ(exit_code, 255);
	EXPECT_EQ(exchange(), -1);

	// THEN: what it has started in its boot can be stopped
	EXPECT_EQ(px4_sitl_stop(10000), 0);
}

TEST_F(Px4Library, TellsWhenThePx4EndsInItsBoot)
{
	// GIVEN: a startup script that fails after the first turn
	ASSERT_EQ(call(px4_sitl_start, arguments({"-s", script("simulator_link start\nexit 1\n")})), 0);
	EXPECT_EQ(exchange(), 0);

	// WHEN: the program asks for the end of the boot
	// THEN: it gets an answer
	EXPECT_EQ(exchange(), -1);
}

TEST_F(Px4Library, OutlivesTheVehicle) { outlive_the_vehicle(); }

TEST_F(Px4Library, OutlivesAVehicleWhoseFlightRepeats)
{
	_variables.emplace_back("PX4_SIM_REPEAT=1");
	outlive_the_vehicle();
}

TEST_F(Px4Library, ClosesItsPortsWhenItStops)
{
	// GIVEN: a vehicle with open ports
	_variables = {"PX4_SIM_MODEL=none_iris", "PX4_RUNTIME_DIR=."};
	ASSERT_EQ(call(px4_sitl_start, arguments({"-i", "241"})), 0);
	boot();
	wait_for_ports(241);

	// WHEN: the program stops PX4, and has no time to wait
	// THEN: it is told that PX4 needs longer
	EXPECT_EQ(px4_sitl_stop(0), -1);

	// WHEN: it asks again and again
	while (px4_sitl_stop(0) != 0) {}

	// THEN: somebody else can have the ports, and PX4 answers no turn
	EXPECT_TRUE(become_free(241));
	EXPECT_EQ(exchange(), -1);
}

TEST_F(Px4Library, ClosesItsPortsAfterItHasEndedByItself)
{
	// GIVEN: a vehicle with open ports, and somebody who shuts it down as a ground station does
	_variables = {"PX4_SIM_MODEL=none_iris", "PX4_RUNTIME_DIR=."};
	std::vector<uint8_t> topics, order;
	want(topics, Access::Write, "vehicle_command");
	vehicle_command_s command{};
	command.command = vehicle_command_s::VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN;
	command.param1 = 2.f;
	Writer<std::vector<uint8_t>>(order).add(Type::Data, Data{}, &command, offsetof(vehicle_command_s, _padding0));
	ASSERT_EQ(call(px4_sitl_start, arguments({"-i", "242"})), 0);
	boot(topics);
	wait_for_ports(242);
	ASSERT_EQ(exchange(4000, order), 0);

	for (uint64_t n = 2; exchange(n * 4000) == 0; n++) {}

	// WHEN: the program stops it
	EXPECT_EQ(px4_sitl_stop(10000), 0);

	// THEN: somebody else can have the ports
	EXPECT_TRUE(become_free(242));
}

TEST_F(Px4Library, ClosesItsPortsWithoutAnotherDescriptor)
{
	// GIVEN: a vehicle with open ports, in a program that has as many files open as it may
	_variables = {"PX4_SIM_MODEL=none_iris", "PX4_RUNTIME_DIR=."};
	ASSERT_EQ(call(px4_sitl_start, arguments({"-i", "244"})), 0);
	boot();
	wait_for_ports(244);
	rlimit limit{};
	getrlimit(RLIMIT_NOFILE, &limit);
	const rlimit none{0, limit.rlim_max};
	setrlimit(RLIMIT_NOFILE, &none);

	// WHEN: the program stops PX4
	px4_sitl_stop(10000);

	// THEN: somebody else can have the ports
	setrlimit(RLIMIT_NOFILE, &limit);
	EXPECT_TRUE(become_free(244));
}

TEST_F(Px4Library, StopsAfterAShutdownInItsBoot)
{
	// GIVEN: a startup script that does not go on
	ASSERT_EQ(call(px4_sitl_start, arguments({"-s", script("simulator_link start\nshutdown\n")})), 0);
	ASSERT_EQ(exchange(), 0);
	EXPECT_EQ(exchange(), -1);

	// WHEN: the program stops PX4
	// THEN: it does not wait for the script
	EXPECT_EQ(px4_sitl_stop(10000), 0);
}

TEST_F(Px4Library, WaitsForItsStartupScriptWhenItStops)
{
	// GIVEN: a startup script that still works in the folder of the vehicle
	const std::string text = "simulator_link start\nsleep 0.2\necho done > done\nsimulator_link boot_complete\n";
	ASSERT_EQ(call(px4_sitl_start, arguments({"-s", script(text)})), 0);
	ASSERT_EQ(exchange(), 0);

	// WHEN: the program stops PX4
	EXPECT_EQ(px4_sitl_stop(10000), 0);

	// THEN: the script has ended, so the program can go back to its own folder
	EXPECT_TRUE(std::filesystem::exists(_folder + "/done"));
}

TEST_F(Px4Library, LeavesTheFilesOfTheProgramAlone)
{
	// GIVEN: a vehicle that closes its only connection in flight
	const std::string text = "simulator_link start\nuxrce_dds_client start -t udp -h 127.0.0.1 -p 8888\nsimulator_link boot_complete\n"
				 "sleep 0.1\nuxrce_dds_client stop\necho closed > closed\n";
	ASSERT_EQ(call(px4_sitl_start, arguments({"-s", script(text)})), 0);
	ASSERT_EQ(exchange(), 0);
	ASSERT_EQ(exchange(), 0);
	const int connection = connection_of_px4();
	shutdown(connection, SHUT_RDWR); // or the client waits for an answer first

	for (uint64_t n = 1; !std::filesystem::exists(_folder + "/closed"); n++) {
		ASSERT_EQ(exchange(n * 4000), 0);
		usleep(1000);
	}

	// GIVEN: a file of the program, which gets the number of the connection
	dup2(open((_folder + "/file").c_str(), O_CREAT | O_RDWR, 0600), connection);

	// WHEN: the program stops PX4
	EXPECT_EQ(px4_sitl_stop(10000), 0);

	// THEN: it still has its file
	struct stat info {};
	fstat(connection, &info);
	EXPECT_TRUE(S_ISREG(info.st_mode));
}

TEST_F(Px4Library, OpensNoPortsAfterAStopInItsBoot)
{
	// GIVEN: a program that has only handed over its topics, so PX4 still boots
	_variables = {"PX4_SIM_MODEL=none_iris", "PX4_RUNTIME_DIR=."};
	ASSERT_EQ(call(px4_sitl_start, arguments({"-i", "243"})), 0);
	ASSERT_EQ(exchange(), 0);

	// WHEN: the program stops PX4
	EXPECT_EQ(px4_sitl_stop(10000), 0);

	// THEN: the startup script opens no ports after that
	usleep(500000);
	EXPECT_TRUE(become_free(243));
}

#ifdef __GLIBC__
TEST_F(Px4Library, ReadsNumbersWithADecimalPoint)
{
	// GIVEN: a program whose locale can have a decimal comma
	numbers = numbers_in_the_locale_of_the_program = 0;

	// WHEN: PX4 reads the numbers in its startup scripts
	ASSERT_EQ(call(px4_sitl_start, arguments()), 0);

	// THEN: its threads have the locale C
	EXPECT_GT(numbers, 0);
	EXPECT_EQ(numbers_in_the_locale_of_the_program, 0);
}

#if GTEST_HAS_DEATH_TEST
TEST_F(Px4Library, ReadsNumbersWithADecimalPointInAProcessOfItsOwn)
{
	// GIVEN: a process for PX4, whose locale can have a decimal comma
	_variables.emplace_back("PX4_SIM_FD=0"); // nobody uses it before `simulator_link start`
	const std::string text = script("param set MPC_THR_HOVER 0.25\nexit 1\n");

	// WHEN: PX4 runs in it
	const auto run = [&] {
		numbers = numbers_in_the_locale_of_the_program = 0;
		call(px4_sitl_run, arguments({"-s", text}));
		_exit(numbers > 0 && numbers_in_the_locale_of_the_program == 0 ? 7 : 1);
	};

	// THEN: the thread that runs the startup script has the locale C
	EXPECT_EXIT(run(), ::testing::ExitedWithCode(7), "");
}
#endif
#endif

TEST_F(Px4Library, LeavesSignalsToTheProgram)
{
	// GIVEN: a program with a handler for each signal, except for the one that PX4 uses itself
	static std::atomic<int> taken{0};
	std::vector<int> signals;

	for (int number = 1; number < NSIG; number++) {
		if (number != SIGCONT && signal(number, [](int) { taken++; }) != SIG_ERR) { signals.push_back(number); }
	}

	ASSERT_EQ(call(px4_sitl_start, arguments()), 0);
	boot();

	// WHEN: a signal comes that the program takes only when it asks for it
	sigset_t blocked;
	sigemptyset(&blocked);
	sigaddset(&blocked, SIGUSR1);
	pthread_sigmask(SIG_BLOCK, &blocked, nullptr);
	kill(getpid(), SIGUSR1);
	usleep(50000);

	// THEN: no thread of PX4 has taken it
	EXPECT_EQ(taken, 0);

	// THEN: the handlers are those of the program
	for (int number : signals) {
		struct sigaction action {};
		sigaction(number, nullptr, &action);
		EXPECT_TRUE(action.sa_handler != SIG_DFL && action.sa_handler != SIG_IGN) << number;
	}
}

TEST_F(Px4Library, HidesItsFunctions)
{
	// GIVEN: a program that is linked to PX4
	Dl_info px4{};
	ASSERT_NE(dladdr(dlsym(RTLD_DEFAULT, "px4_sitl_start"), &px4), 0);

	// WHEN: it looks for functions that both have
	// THEN: it finds those of the system
	for (const char *const name : {"exit", "pthread_create"}) {
		Dl_info system{};
		ASSERT_NE(dladdr(dlsym(RTLD_DEFAULT, name), &system), 0);
		EXPECT_STRNE(system.dli_fname, px4.dli_fname) << name;
	}

	// THEN: and none that only PX4 has
	EXPECT_EQ(dlsym(RTLD_DEFAULT, "param_get"), nullptr);
}

TEST_F(Px4Library, KeepsItsLockInTheFolderOfTheVehicle)
{
	// GIVEN: a program whose PX4_RUNTIME_DIR is the folder of the vehicle
	// WHEN: PX4 has started
	ASSERT_EQ(call(px4_sitl_start, arguments({"-i", "3"})), 0);

	// THEN: its lock is there, so a vehicle with the same number in another folder is not in the way
	EXPECT_EQ(access((_folder + "/px4_lock-3").c_str(), F_OK), 0);

	// THEN: nobody can connect to it with the commands of px4
	EXPECT_NE(access((_folder + "/px4-sock-3").c_str(), F_OK), 0);
}

TEST_F(Px4Library, LeavesTheEnvironmentToTheProgram)
{
	// GIVEN: a program that has variables of PX4 itself, and one that it hands to PX4 twice. The last one counts
	setenv("PX4_SIM_MODEL", "no_such_airframe", 1);
	setenv("PX4_RUNTIME_DIR", "/no/such/folder", 1);
	_variables.insert(_variables.begin(), "PX4_RUNTIME_DIR=/no/such/folder");

	// GIVEN: its threads read its environment all the time
	const std::vector<std::string> before = variables_of_program();
	std::atomic<bool> has_booted{false};
	std::vector<std::thread> readers;
	readers.reserve(3);

	for (int i = 0; i < 3; i++) {
		readers.emplace_back([&has_booted] { while (!has_booted) { EXPECT_EQ(getenv("NOBODY_HAS_THIS"), nullptr); } });
	}

	// WHEN: PX4 boots
	EXPECT_EQ(call(px4_sitl_start, arguments()), 0);
	boot();
	has_booted = true;

	for (std::thread &reader : readers) { reader.join(); }

	// THEN: it has read its own variables, and has not changed those of the program
	EXPECT_EQ(variables_of_program(), before);
}

#ifdef __GLIBC__
TEST_F(Px4Library, CalculatesWithoutTheTrapsOfTheProgram)
{
	// GIVEN: a program that stops at the first calculation without a result, to find its mistakes
	feenableexcept(FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);

	// GIVEN: its distance sensor sees nothing
	std::vector<uint8_t> topics, samples;
	want(topics, Access::WriteInstance, "distance_sensor");
	distance_sensor_s nothing{};
	nothing.current_distance = NAN;
	nothing.signal_quality = -1;
	Writer<std::vector<uint8_t>>(samples).add(Type::Data, Data{}, &nothing, sizeof(nothing));

	// WHEN: PX4 runs, for which such numbers are normal
	ASSERT_EQ(call(px4_sitl_start, arguments()), 0);
	boot(topics);

	for (uint64_t n = 1; n <= 500; n++) { ASSERT_EQ(exchange(n * 4000, samples), 0); }

	// THEN: nothing has stopped, and the program still has its traps
	EXPECT_EQ(fegetexcept(), FE_DIVBYZERO | FE_INVALID | FE_OVERFLOW);
}
#endif

#if GTEST_HAS_DEATH_TEST
TEST_F(Px4Library, EndsWithTheProgramAtAnyTime)
{
	// GIVEN: programs whose first turn starts the modules of PX4
	const auto end_after = [this](useconds_t us) {
		if (call(px4_sitl_start, arguments()) == 0 && exchange() == 0) {
			usleep(us);
			_has_finished = true;
			exit(7);
		}
	};

	// WHEN: they end earlier or later in the boot, and behind it
	// THEN: they end with their own exit code
	for (useconds_t us = 0; us < 60000; us += 600) { EXPECT_EXIT(end_after(us), ::testing::ExitedWithCode(7), "") << us; }
}

TEST_F(Px4Library, IsPx4InAProcessOfItsOwn)
{
	// GIVEN: a process for PX4, with a connection to its program
	int ends[2];
	ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, ends), 0);
	_variables.push_back("PX4_SIM_FD=" + std::to_string(ends[1]));

	// WHEN: the program has closed the connection
	shutdown(ends[0], SHUT_RDWR);

	// THEN: the process ends with the exit code of px4
	EXPECT_EXIT(call(px4_sitl_run, arguments()), ::testing::ExitedWithCode(0), "");

	// THEN: it goes on if PX4 cannot start
	EXPECT_EXIT(_exit(call(px4_sitl_run, arguments({"-s", script("exit 3\n")}))), ::testing::ExitedWithCode(255), "");
}
#endif
