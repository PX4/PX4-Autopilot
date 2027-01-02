/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file ProcessTest.cpp
 *
 * What a px4 has in common with the program that has started it: the connection, and nothing else.
 */

#include "test_vehicle.hpp"

#include <thread>

#if defined(_WIN32)
#include <windows.h>
#else
#include <csignal>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#endif

#if defined(__APPLE__)
#include <crt_externs.h>
#endif

using namespace px4_sitl;
using namespace std::chrono_literals;

namespace
{

#if defined(_WIN32)

bool runs(int process_id)
{
	const HANDLE process = OpenProcess(SYNCHRONIZE, FALSE, static_cast<DWORD>(process_id));
	const bool runs = process != nullptr && WaitForSingleObject(process, 0) == WAIT_TIMEOUT;

	if (process != nullptr) { CloseHandle(process); }

	return runs;
}

/** @return a file that this program hands on to its children, as most C libraries open files */
long long open_for_children(const std::filesystem::path &path)
{
	SECURITY_ATTRIBUTES inheritable{sizeof(inheritable), nullptr, TRUE};
	return reinterpret_cast<long long>(CreateFileW(path.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &inheritable, CREATE_ALWAYS,
					   FILE_ATTRIBUTE_NORMAL, nullptr));
}

void close_file(long long file) { CloseHandle(reinterpret_cast<HANDLE>(file)); }

#else

/** One that has ended counts as gone, also if nobody has waited for it: a container without an init process keeps those */
bool runs(int process_id)
{
	std::ifstream file{"/proc/" + std::to_string(process_id) + "/stat"}; // of Linux
	std::string state;
	std::getline(file, state);
	return kill(process_id, 0) == 0 && state.find(") Z") == std::string::npos;
}

long long open_for_children(const std::filesystem::path &path) { return open(path.c_str(), O_WRONLY | O_CREAT, 0600); }
void close_file(long long file) { close(static_cast<int>(file)); }

/** @return the exit code of a copy of this program that does something, -1 if it crashes */
int in_a_copy(const std::function<bool()> &something)
{
	const pid_t copy = fork();

	if (copy == 0) { _exit(something() ? 0 : 1); }

	int status = 0;
	waitpid(copy, &status, 0);
	return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

#endif

} // namespace

class ProcessTest : public VehicleTest
{
protected:
	bool flies()
	{
		return vehicle.start(options) == Result::Ok && vehicle.step(4000) == Result::Ok;
	}
};

TEST_F(ProcessTest, GetsNoFileOfTheProgram)
{
	// GIVEN: a program that has a file open which its children inherit
	std::filesystem::create_directories(folder);
	const long long file = open_for_children(folder / "file");
	options.environment = {"TEST_FILE=" + std::to_string(file)};

	// WHEN: it starts PX4, which tries to write into it
	ASSERT_TRUE(flies()) << vehicle.problem();
	vehicle.stop();
	close_file(file);

	// THEN: px4 does not have it. It would keep files and ports of a program that has closed them
	EXPECT_EQ(std::filesystem::file_size(folder / "file"), 0u);
}

TEST_F(ProcessTest, EndsWithAProgramThatIsKilled)
{
	// GIVEN: a program with four vehicles in flight
	std::string problem;
	Process program;
	Process::Command command{to_path(STAND_IN), {STAND_IN}, own_variables(), folder / "px4.log"};
	command.variables.insert(command.variables.end(), {"PX4_SIM_MODEL=owns_vehicles", "TEST_FOLDER=" + options.folder, std::string{"TEST_PX4="} + STAND_IN});
	std::filesystem::create_directories(folder);
	SocketConnection connection{program.start(command, Deadline::max(), problem)};
	const uint8_t *greeting = nullptr;
	std::size_t size = 0;
	ASSERT_EQ(connection.receive(Deadline::max(), greeting, size), Connection::Event::Answer) << problem;
	std::vector<int> vehicles;

	for (const std::string &line : log_in(folder)) {
		if (line.find("owns ") == 0) { vehicles.push_back(std::stoi(line.substr(5))); }
	}

	ASSERT_EQ(vehicles.size(), 4u);
	ASSERT_TRUE(std::all_of(vehicles.begin(), vehicles.end(), runs));

	// WHEN: somebody kills it
	program.end(Deadline{});

	// THEN: a second later none of its PX4 is left
	const auto begin = std::chrono::steady_clock::now();

	while (std::any_of(vehicles.begin(), vehicles.end(), runs) && std::chrono::steady_clock::now() < begin + 1s) { std::this_thread::sleep_for(1ms); }

	EXPECT_TRUE(std::none_of(vehicles.begin(), vehicles.end(), runs));
}

TEST_F(ProcessTest, TellsWhyPx4CannotBeStarted)
{
	// GIVEN: a file in the place of px4 that is no program
	std::filesystem::create_directories(folder / "bin");
	std::filesystem::create_directories(folder / "etc" / "init.d-posix");
	std::ofstream{folder / "etc" / "init.d-posix" / "rcS"} << "";
	const std::filesystem::path px4 = folder / "bin" / to_path(STAND_IN).filename();
	std::ofstream{px4} << "text";
	options.px4 = text_of(px4);

	// WHEN: a program starts it
	const Result result = vehicle.start(options);

	// THEN: it learns the reason of the system
	EXPECT_EQ(result, Result::Ended);
	const std::string problem = "cannot start " + text_of(std::filesystem::canonical(px4)) + ": ";
	EXPECT_EQ(std::string{vehicle.problem()} .find(problem), 0u) << vehicle.problem();
	EXPECT_GT(std::string{vehicle.problem()} .size(), problem.size());
}

#if defined(_WIN32)

static DWORD priority_of(int process_id)
{
	const HANDLE process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, static_cast<DWORD>(process_id));
	const DWORD priority = GetPriorityClass(process);
	CloseHandle(process);
	return priority;
}

TEST_F(ProcessTest, IsFirstInLineOnlyWhileItBoots)
{
	// GIVEN: a program as usual, and one that somebody has put behind all others
	for (const DWORD priority : {DWORD{NORMAL_PRIORITY_CLASS}, DWORD{BELOW_NORMAL_PRIORITY_CLASS}}) {
		SetPriorityClass(GetCurrentProcess(), priority);

		// WHEN: it starts PX4
		ASSERT_TRUE(flies()) << vehicle.problem();

		// THEN: px4 begins before other programs only in the first case, and flies with the priority of its program in both
		EXPECT_EQ(log_has("first in line"), priority == NORMAL_PRIORITY_CLASS);
		EXPECT_EQ(priority_of(vehicle.process_id()), priority);
		vehicle.stop();
	}

	SetPriorityClass(GetCurrentProcess(), NORMAL_PRIORITY_CLASS);
}

TEST_F(ProcessTest, TellsThatSomebodyElseWritesItsLog)
{
	// GIVEN: a program that is no px4 and has px4.log open to write
	std::filesystem::create_directories(folder);
	const std::ofstream log{folder / "px4.log"};

	// WHEN: a vehicle starts in this folder
	const Result result = vehicle.start(options);

	// THEN: it learns the reason of Windows
	EXPECT_EQ(result, Result::Ended);
	EXPECT_NE(std::string{vehicle.problem()} .find("(32)"), std::string::npos) << vehicle.problem();
}

#else

/** @return the files that other children of this program would get */
std::vector<int> files_for_children()
{
	std::vector<int> files;

	for (int file = 0; file < 256; file++) {
		const int flags = fcntl(file, F_GETFD);

		if (flags != -1 && (flags & FD_CLOEXEC) == 0) { files.push_back(file); }
	}

	return files;
}

TEST_F(ProcessTest, SharesItsConnectionWithNoOtherChild)
{
	// GIVEN: a program that starts other programs as well, and those can live longer than itself
	const std::vector<int> before = files_for_children();

	// WHEN: a vehicle flies
	ASSERT_TRUE(flies()) << vehicle.problem();

	// THEN: they get nothing of it. With the connection they would keep px4 alive when the program is gone
	EXPECT_EQ(files_for_children(), before);
}

TEST_F(ProcessTest, IsLeftAloneByTheTerminalOfTheProgram)
{
	// GIVEN: a program that ignores a signal and blocks another one
	const auto handler = signal(SIGPIPE, SIG_IGN);
	sigset_t blocked, before;
	sigemptyset(&blocked);
	sigaddset(&blocked, SIGTERM);
	pthread_sigmask(SIG_BLOCK, &blocked, &before);

	// WHEN: it starts PX4
	const bool is_flying = flies();
	pthread_sigmask(SIG_SETMASK, &before, nullptr);
	signal(SIGPIPE, handler);

	// THEN: px4 has signals as usual and a group of its own, so that Ctrl-C reaches the program alone. And nothing else is open in it
	ASSERT_TRUE(is_flying) << vehicle.problem();
	EXPECT_TRUE(log_has("group of its own"));

	for (const std::string &line : log_in(folder)) {
		EXPECT_EQ(line.find("signal "), std::string::npos) << line;
		EXPECT_EQ(line.find("open "), std::string::npos) << line;
	}
}

TEST_F(ProcessTest, StartsFromAProgramWithoutStandardStreams)
{
	// GIVEN: a program that has closed its input and outputs, so that its next files get their numbers
	const int exit_code = in_a_copy([this] {
		for (const int stream : {STDIN_FILENO, STDOUT_FILENO, STDERR_FILENO}) { close(stream); }

		// WHEN: it starts PX4, and some library writes an error message as always
		const bool is_flying = flies() && log_has("group of its own");
		const char message[] = "nobody reads this";
		const bool is_written = write(STDERR_FILENO, message, sizeof(message)) > 0 || write(STDOUT_FILENO, message, sizeof(message)) > 0;

		// THEN: that goes nowhere, and above all not to PX4
		return is_flying && !is_written && vehicle.step(8000) == Result::Ok;
	});
	EXPECT_EQ(exit_code, 0);
}

TEST_F(ProcessTest, StartsFromAProgramWithoutEnvironment)
{
	// GIVEN: a program that has thrown its environment away, as careful services do
	// WHEN: it starts PX4
	const int exit_code = in_a_copy([this] {
#if defined(__APPLE__)
		*_NSGetEnviron() = nullptr;
#else
		clearenv();
#endif
		return flies() && log_has("variable PX4_SIM_MODEL=none_iris");
	});

	// THEN: px4 has what the object gives it, and nothing else
	EXPECT_EQ(exit_code, 0);
}

TEST_F(ProcessTest, StartsFromAProgramThatIgnoresItsChildren)
{
	// GIVEN: a program that does not want to know how its children end, so the system forgets it
	// WHEN: it starts PX4 and stops it
	const int exit_code = in_a_copy([this] {
		signal(SIGCHLD, SIG_IGN);
		const bool is_flying = flies();
		const int process = vehicle.process_id();
		vehicle.stop();
		return is_flying && !runs(process) && !vehicle.exit_status().running;
	});

	// THEN: that works, and px4 is gone
	EXPECT_EQ(exit_code, 0);
}

TEST_F(ProcessTest, TellsThatNobodyKnowsHowPx4HasEnded)
{
	// GIVEN: such a program again, and a px4 that crashes in its third step
	const int exit_code = in_a_copy([this] {
		signal(SIGCHLD, SIG_IGN);
		options.airframe = "crashes";
		const bool is_flying = flies() && vehicle.step(8000) == Result::Ok;

		// WHEN: that step comes
		const Result result = vehicle.step(12000);

		// THEN: nobody says that px4 has ended well
		const ExitStatus status = vehicle.exit_status();
		return is_flying && result == Result::Ended && !status.running && status.code == -1 && status.signal == 0
		&& std::string{vehicle.problem()} .find("so nobody can tell how") != std::string::npos;
	});
	EXPECT_EQ(exit_code, 0);
}

TEST_F(ProcessTest, StaysWhenACopyOfTheProgramEnds)
{
	// GIVEN: a flight
	ASSERT_TRUE(flies()) << vehicle.problem();

	// WHEN: the program makes a copy of itself with fork(), and that one ends as programs do
	const int exit_code = in_a_copy([this] {
		vehicle.stop();
		return true;
	});

	// THEN: the flight goes on in the program itself
	EXPECT_EQ(exit_code, 0);
	EXPECT_EQ(vehicle.step(8000), Result::Ok);
	EXPECT_TRUE(vehicle.exit_status().running);
}

TEST_F(ProcessTest, StartsAgainBesideACopyOfTheProgram)
{
	// GIVEN: a flight, and a copy of the program that fork() has made, which has all its files and goes on
	ASSERT_TRUE(flies()) << vehicle.problem();
	const pid_t copy = fork();

	if (copy == 0) {
		pause();
		_exit(0);
	}

	// WHEN: the program ends the flight and begins the next one in the same folder
	vehicle.stop();
	const Result result = vehicle.start(options);
	kill(copy, SIGKILL);
	waitpid(copy, nullptr, 0);

	// THEN: the folder is free, because no px4 is there
	EXPECT_EQ(result, Result::Ok) << vehicle.problem();
}

TEST_F(ProcessTest, TellsThatThereIsNoRoomForAConnection)
{
	// GIVEN: a program that has as many files open as it may
	rlimit before {};
	getrlimit(RLIMIT_NOFILE, &before);
	const int next = dup(STDIN_FILENO);
	close(next);

	for (int free = 1; free <= 3; free++) { // room for one end of it, for both, for both and the log, but not for the moment in which they move
		const rlimit limit{static_cast<rlim_t>(next + free), before.rlim_max};
		setrlimit(RLIMIT_NOFILE, &limit);

		// WHEN: it starts PX4
		const Result result = vehicle.start(options);
		setrlimit(RLIMIT_NOFILE, &before);

		// THEN: it learns why that does not work
		EXPECT_EQ(result, Result::Ended);
		EXPECT_EQ(vehicle.problem(), std::string{"no connection or no log for px4: "} + std::strerror(EMFILE));
	}

	// THEN: and nothing of these attempts has stayed open
	const int after = dup(STDIN_FILENO);
	close(after);
	EXPECT_EQ(after, next);
}

#endif
