/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file ProgramTest.cpp
 *
 * Programs that come and go, and a px4 that they have started.
 */

#include "flight.hpp"

#include <cstdio>
#include <thread>

#if defined(_WIN32)
#define popen _popen
#define pclose _pclose
#endif

using namespace px4_sitl;
using namespace std::chrono_literals;

namespace
{

/** @return the command lines of all px4 that run and have this text in them */
std::vector<std::string> px4_with(const std::string &text)
{
#if defined(_WIN32)
	const char *const command =
		"powershell -NoProfile -Command \"Get-CimInstance Win32_Process -Filter \\\"name='px4.exe'\\\" | ForEach-Object CommandLine\"";
#else
	const char *const command = "ps -A -ww -o args=";
#endif
	FILE *const processes = popen(command, "r");
	char line[4096];
	std::vector<std::string> found;

	while (std::fgets(line, sizeof(line), processes) != nullptr) {
		std::string arguments{line};
		arguments.erase(std::remove(arguments.begin(), arguments.end(), '"'), arguments.end()); // Windows has them in quotes

		if (arguments.find(" -d -i ") != std::string::npos && arguments.find(text) != std::string::npos) { found.push_back(arguments); }
	}

	pclose(processes);
	return found;
}

/** What an installer takes from a build of PX4 */
void copy_px4(const std::filesystem::path &to)
{
	namespace fs = std::filesystem;
	const fs::path px4 = fs::canonical(to_path(PX4_PROGRAM)), from = px4.parent_path().parent_path();
	fs::create_directories(to / "bin");
	fs::copy(px4, to / "bin");
	fs::copy(from / "bin" / "px4-alias.sh", to / "bin");
	fs::copy(from / "etc", to / "etc", fs::copy_options::recursive);
}

} // namespace

TEST_F(SimulationPrograms, FlyAPx4ThatIsInstalledAsAPartOfThem)
{
	// GIVEN: a product that has px4 and its files in a folder of its own, where nobody can write
	namespace fs = std::filesystem;
	const fs::path installed = folder / "installed";
	copy_px4(installed);
	std::vector<fs::path> all{installed};

	for (const fs::directory_entry &entry : fs::recursive_directory_iterator{installed}) { all.push_back(entry.path()); }

	const fs::perms write = fs::perms::owner_write | fs::perms::group_write | fs::perms::others_write;

	for (const fs::path &path : all) { fs::permissions(path, write, fs::perm_options::remove); }

	options.px4 = text_of(installed / "bin" / "px4");
	options.folder = text_of(folder / "of the user");

	// WHEN: a vehicle flies with it
	// THEN: it does so as with the one that has been built
	fly();
	vehicle.stop();

	for (const fs::path &path : all) { fs::permissions(path, fs::perms::owner_write, fs::perm_options::add); }
}

TEST_F(SimulationPrograms, LeaveNoPx4WhenTheyAreKilled)
{
	// GIVEN: a program with four vehicles. Their folders are other ones each time, because a px4 needs a moment to close its log
	std::filesystem::create_directories(folder);
	const std::string unique = "SimulationPrograms LeaveNoPx4WhenTheyAreKilled";
	std::chrono::steady_clock::duration time_to_start{};

	for (int time = 0; time < 40; time++) {
		Process::Command command{to_path(STAND_IN), {STAND_IN}, own_variables(), folder / "px4.log"};
		command.variables.insert(command.variables.end(), {"PX4_SIM_MODEL=owns_vehicles", "TEST_FOLDER=" + options.folder + '/' + std::to_string(time),
					 std::string{"TEST_PX4="} + PX4_PROGRAM
								  });
		std::string problem;
		Process program;
		const auto begin = std::chrono::steady_clock::now();
		SocketConnection connection{program.start(command, Deadline::max(), problem)};
		const uint8_t *greeting = nullptr;
		std::size_t size = 0;

		// WHEN: it is killed in flight, and 20 times at any moment while its vehicles start
		if (time < 20) {
			ASSERT_EQ(connection.receive(Deadline::max(), greeting, size),
				  Connection::Event::Answer) << problem << testing::PrintToString(log_in(folder));
			time_to_start = std::max(time_to_start, std::chrono::steady_clock::now() - begin);

			if (time == 0) { // the search has to find them
				const std::vector<std::string> flying = px4_with(unique);
				ASSERT_EQ(flying.size(), 4u) << testing::PrintToString(flying);
			}

		} else {
			std::this_thread::sleep_for(time_to_start * (time - 20) / 20);
		}

		program.end(Deadline{});
	}

	// THEN: a second after the last kill there is no px4 of any of these programs. One that boots notices the end only when it connects,
	// which takes longer on a busy computer
	std::vector<std::string> left{"unknown"};

	for (int seconds = 0; !left.empty() && seconds < 10; seconds++) {
		std::this_thread::sleep_for(1s);
		left = px4_with(unique);
	}

	EXPECT_EQ(left, std::vector<std::string> {});
}

/*
 * With open ports. The numbers are far from those that people use
 */

TEST_F(SimulationPrograms, OpenPx4AsFarAsTheyWant)
{
	options.instance = 240;

	for (const Ports ports : {Ports::Closed, Ports::Localhost, Ports::Network}) {
		// GIVEN: a program that lets nobody connect, programs on this computer, or everybody
		options.ports = ports;

		// WHEN: PX4 has started
		ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

		// THEN: nobody has the port for a ground station, or PX4 has it
		EXPECT_TRUE(ports == Ports::Closed ? is_free(18570 + 240, true) : opens_its_ports());
#if defined(__linux__) // where 127.0.0.2 is this computer as well, but no address of a px4 that is only for it

		if (ports == Ports::Network) {
			EXPECT_ANY_THROW((void)take_port(18570 + 240, INADDR_LOOPBACK + 1));

		} else {
			EXPECT_NO_THROW((void)take_port(18570 + 240, INADDR_LOOPBACK + 1)) << "other computers can connect";
		}

#endif
		vehicle.stop();
	}
}

TEST_F(SimulationPrograms, AreFoundByAGroundStationOnTheSameComputer)
{
	// GIVEN: a program that says nothing about ports, and a station that waits where PX4 sends to from instance 10 on
	const Socket station = take_port(14549, INADDR_LOOPBACK);
	options.ports = Options{}.ports;
	options.instance = 241;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// WHEN: the vehicle stands there for some seconds
	for (uint64_t time = 4000; time <= 5000000; time += 4000) { ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem(); }

	// THEN: a message of MAVLink 2 has come from this vehicle on this computer. Those of other tests come here too
	const Deadline end = std::chrono::steady_clock::now() + 10s;
	char message[300] {};
	sockaddr_in sender{};

	while (ntohs(sender.sin_port) != 14580 + 241) {
		ASSERT_TRUE(station.wait(end));
		socklen_t size = sizeof(sender);
		ASSERT_GT(recvfrom(native(station), message, sizeof(message), 0, reinterpret_cast<sockaddr *>(&sender), &size), 0);
	}

	EXPECT_EQ(message[0], '\xFD');
	EXPECT_EQ(ntohl(sender.sin_addr.s_addr), uint32_t{INADDR_LOOPBACK});
}

TEST_F(SimulationPrograms, TakeTheNextNumberWhenAnotherOneHasTheirs)
{
	// GIVEN: two programs that begin with the same number
	options.ports = Ports::Localhost;
	options.instance = 243;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	ASSERT_TRUE(opens_its_ports());
	Vehicle other;
	Options next = options;
	next.folder += "/other";

	// WHEN: the second one starts, and then with the next number
	const Result same_number = other.start(next);
	next.instance++;
	const Result next_number = other.start(next);

	// THEN: it has noticed the first one by the port that px4-rc.mavlink opens there
	EXPECT_EQ(same_number, Result::InUse) << "is the port in vehicle.cpp still the one in px4-rc.mavlink?";
	EXPECT_EQ(next_number, Result::Ok) << other.problem();

	for (int flight = 0; flight < 20; flight++) {
		// WHEN: the first one ends its flight and begins another one at once
		vehicle.stop();

		// THEN: its number is free
		ASSERT_EQ(vehicle.start(options), Result::Ok) << "flight " << flight << ": " << vehicle.problem();
	}
}

TEST_F(SimulationPrograms, HaveTheNumbersUpTo249)
{
	// GIVEN: the ports in the startup script, on which a vehicle listens or to which it sends. They count up with its number
	std::ifstream script{to_path(options.px4).parent_path().parent_path() / "etc" / "init.d-posix" / "px4-rc.mavlink"};
	std::vector<int> ports;

	for (std::string line; std::getline(script, line);) {
		const std::size_t number = line.find("=$((");

		// The display of SIH meets another one from number 40 on, and what goes to MAVSDK goes to one port from number 10 on
		if (number != std::string::npos && line.find("sihsim") == std::string::npos && line.find("offboard_port_remote") == std::string::npos) {
			ports.push_back(std::stoi(line.substr(number + 4)));
		}
	}

	ASSERT_GT(ports.size(), 1u);
	std::sort(ports.begin(), ports.end());
	int distance = ports.back();

	for (std::size_t i = 1; i < ports.size(); i++) { distance = std::min(distance, ports[i] - ports[i - 1]); }

	// WHEN: a vehicle has a number that is one less than the smallest distance between two of them
	// THEN: it is the last one that has no port in common with vehicle 0
	EXPECT_EQ(distance - 1, 249) << "write this number into vehicle.cpp and px4_sitl.hpp";
}

/** The program that people copy from the top of px4_sitl.hpp. It uses the ports of the first px4, so ctest runs it alone */
class HeaderExample : public SimulationPrograms {};

TEST_F(HeaderExample, FliesAsItStandsThere)
{
	// GIVEN: a build of PX4 where the program looks for it, and two of PX4's commands, which are px4 under another name
	namespace fs = std::filesystem;
	const fs::path px4 = to_path(PX4_PROGRAM), flight = folder / "flight", directory = fs::current_path();
	copy_px4(folder / "build" / "px4_sitl_sih");

	for (const char *command : {"px4-commander", "px4-shutdown"}) { fs::copy(px4, folder / (command + px4.extension().string())); }

	fs::current_path(folder);
	const Variable runtime{"PX4_RUNTIME_DIR", "."}; // where a command looks for its px4
	const auto run = [](const std::string & command) {
#if defined(_WIN32)
		return std::system(('"' + command + '"').c_str()) == 0; // the shell takes the outer quotes away
#else
		return std::system(command.c_str()) == 0;
#endif
	};
	const auto wait_until_px4_says = [&](const std::string & text, std::chrono::seconds time = 60s) { // of a computer that is busy
		const auto end = std::chrono::steady_clock::now() + time;

		while (std::chrono::steady_clock::now() < end) {
			const std::vector<std::string> lines = log_in(flight);

			if (std::any_of(lines.begin(), lines.end(), [&](const std::string & line) { return line.find(text) != std::string::npos; })) { return true; }

			std::this_thread::sleep_for(200ms);
		}

		return false;
	};
	const auto log = [&] {
		std::string text = "px4.log:\n";

		for (const std::string &line : log_in(flight)) { text += line + '\n'; }

		return text;
	};
	std::string problem;
	Process program;
	(void)program.start({to_path(HEADER_EXAMPLE), {HEADER_EXAMPLE}, own_variables(), folder / "output.txt"}, Deadline{}, problem);

	// WHEN: somebody tells PX4 to take off and to land, as a ground station does
	EXPECT_TRUE(wait_until_px4_says("Ready for takeoff!")) << problem << log();
	fs::current_path(flight);
	EXPECT_TRUE(run("\"../px4-commander\" takeoff"));
	EXPECT_TRUE(wait_until_px4_says("Takeoff detected")) << log();
	std::this_thread::sleep_for(3s);
	bool has_landed = false;

	for (int times = 0; !has_landed && times < 4; times++) { // PX4 forgets the command if it comes in the moment in which the takeoff ends
		EXPECT_TRUE(run("\"../px4-commander\" land"));
		has_landed = wait_until_px4_says("Landing detected", 15s);
	}

	// THEN: it flies
	EXPECT_TRUE(has_landed) << log();

	// WHEN: PX4 is shut down
	run("\"../px4-shutdown\""); // it is gone before it has answered
	program.end(std::chrono::steady_clock::now() + 20s);
	fs::current_path(directory);

	// THEN: the program ends too, and says why
	EXPECT_EQ(program.status().signal, 0);
	EXPECT_EQ(program.status().code, 0);
	std::string output;
	std::ifstream file{folder / "output.txt"};
	std::getline(file, output);
	EXPECT_EQ(output.find("px4 has ended with exit code 0"), 0u) << output;
}
