/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_process.cpp
 *
 * Other processes: starting them, talking to them, waiting for them and how they end.
 */

#include "files.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"

#include <limits.h>
#include <stdlib.h>
#include <sys/utsname.h>

#include <atomic>
#include <filesystem>
#include <memory>
#include <thread>

using conformance::exit_code;
using conformance::Fd;
using conformance::PipedChild;
using conformance::read_file;
using conformance::spawn;
using conformance::status_of_child;
using conformance::Stopwatch;
using conformance::write_file;

using Process = conformance::TempDirectory;

CHILD(exit_with) { return std::stoi(args.at(0)); }

/** Prints its arguments, each with its length in front, so that nothing can hide. */
CHILD(print_arguments)
{
	for (const std::string &argument : args) {
		printf("%zu:%s\n", argument.size(), argument.c_str());
	}

	return 0;
}

CHILD(print_variable)
{
	const char *const value = getenv(args.at(0).c_str());
	printf("%s", value ? ("=" + std::string(value)).c_str() : "unset");
	return 0;
}

/** Says that it is ready and copies its input to its output until the end. */
CHILD(echo)
{
	char c = '!';

	do {
		if (write(STDOUT_FILENO, &c, 1) != 1) {
			return 1;
		}
	} while (read(STDIN_FILENO, &c, 1) == 1);

	return 0;
}

CHILD(sleep_long)
{
	const char ready = '!';
	(void)!write(STDOUT_FILENO, &ready, 1);
	sleep(60);
	return 0;
}

CHILD(parent_id)
{
	printf("%d %d", static_cast<int>(getppid()), static_cast<int>(getpid()));
	return 0;
}

/** Uses a descriptor of its parent as a directory. */
CHILD(opens_file_in)
{
	const int directory = std::stoi(args.at(0));
	return Fd{openat(directory, "file", O_RDONLY)} != -1 && fchdir(directory) == 0 && access("file", F_OK) == 0 ? 0 : 1;
}

/** Succeeds in this directory only. */
CHILD(is_in)
{
	char text[PATH_MAX];
	return getcwd(text, sizeof(text)) != nullptr && args.at(0) == text ? 0 : 1;
}

/** Tells for each number whether it is an open descriptor. */
CHILD(which_descriptors)
{
	for (const std::string &number : args) {
		printf("%d", fcntl(std::stoi(number), F_GETFD) != -1);
	}

	return 0;
}

CHILD(ends_early)
{
	static std::string how;
	how = args.at(0);
	atexit([] { printf("atexit "); });
	printf("buffered ");

	if (how == "_exit") {
		_exit(3);

	} else if (how == "_Exit") {
		_Exit(3);

	} else if (how == "exit") {
		exit(3);

	} else if (how == "exit in a thread") {
		std::thread([] { exit(3); }).join();

	} else if (how == "quick_exit") {
#ifndef LACKS_QUICK_EXIT
		at_quick_exit([] { (void)!write(STDOUT_FILENO, "quick", 5); });
		quick_exit(3);
#endif

	} else if (how == "abort") {
		abort();
	}

	return 3;
}

static std::atomic<bool> is_at_its_end{false};

/** The thread that uses it is at its end for 20 s. Then the program ends with 1. */
static thread_local struct SlowEnd {
	bool is_used{false};

	~SlowEnd()
	{
		if (is_used) {
			is_at_its_end = true;
			sleep(20);
			_exit(1);
		}
	}
} slow_end;

/** Ends with 3 while another thread is in exit(1), or in the destructor of a thread_local object. With 1 if it waits. */
CHILD(ends_before_another_thread)
{
	const bool exits = args.at(1) == "exit";
	atexit([] { is_at_its_end = true; sleep(20); });
	std::thread([exits] { exits ? exit(1) : void(slow_end.is_used = true); }).detach();

	while (!is_at_its_end) {
		usleep(1000);
	}

	if (args.at(0) == "_Exit") {
		_Exit(3);
	}

	_exit(3);
}

/** The first thread leaves, the others go on. */
CHILD(first_thread_leaves)
{
	atexit([] { printf("end"); });
	pthread_t thread;
	pthread_create(&thread, nullptr, [](void *argument) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		printf("still here, ");
		return argument;
	}, nullptr);
	pthread_exit(nullptr);
}

CHILD(only_thread_leaves)
{
	atexit([] { (void)!write(STDOUT_FILENO, "end", 3); });
	pthread_exit(nullptr);
}

CHILD(speaks_only_at_the_end)
{
	atexit([] { printf("last words"); });
	exit(0);
}

CHILD(aborts_with_handler)
{
	struct sigaction action {};
	action.sa_handler = [](int) { (void)!write(STDOUT_FILENO, "handler", 7); };
	sigaction(SIGABRT, &action, nullptr);
	abort();
}

CHILD(stops_on_request)
{
	struct sigaction action {};
	action.sa_handler = [](int) { (void)!write(STDOUT_FILENO, "bye", 3); _exit(5); };
	sigaction(SIGTERM, &action, nullptr);
	const char ready = '!';
	(void)!write(STDOUT_FILENO, &ready, 1);

	while (true) {
		pause();
	}
}

namespace
{

/** Runs a child with a file as its output and returns what it has written and its status. */
std::pair<std::string, int> output_of(const std::string &file, const char *child, const std::vector<std::string> &arguments = {},
				      char *const *environment = environ)
{
	posix_spawn_file_actions_t actions;
	EXPECT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, file.c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0644), 0);
	const pid_t pid = spawn(child, arguments, &actions, environment);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	const int status = pid == -1 ? -1 : status_of_child(pid);
	return {read_file(file), status};
}

/** What a child does before its program starts. */
class FileActions
{
public:
	FileActions() { EXPECT_EQ(posix_spawn_file_actions_init(&list), 0); }
	FileActions(const FileActions &) = delete;
	~FileActions() { EXPECT_EQ(posix_spawn_file_actions_destroy(&list), 0); }

	FileActions &chdir(const std::string &path) { return added(posix_spawn_file_actions_addchdir(&list, path.c_str())); }
	FileActions &close(int fd) { return added(posix_spawn_file_actions_addclose(&list, fd)); }
	FileActions &dup2(int fd, int wanted) { return added(posix_spawn_file_actions_adddup2(&list, fd, wanted)); }
	FileActions &fchdir(int fd) { return added(posix_spawn_file_actions_addfchdir(&list, fd)); }

	FileActions &open(int fd, const std::string &path)
	{
		return added(posix_spawn_file_actions_addopen(&list, fd, path.c_str(), O_RDONLY | O_DIRECTORY, 0));
	}

	posix_spawn_file_actions_t list;

private:
	FileActions &added(int error)
	{
		EXPECT_EQ(error, 0) << strerror(error);
		return *this;
	}
};

/** Starts this program by a name, and checks in which directory it runs. Returns what the function returns. */
int start(decltype(posix_spawn) *function, const std::string &name, const FileActions &actions, const std::string &directory)
{
	const std::unique_ptr<char, decltype(&free)> expected(realpath(directory.c_str(), nullptr), free);
	std::string program = name, option = "--child", child = "is_in";
	char *argv[] {program.data(), option.data(), child.data(), expected.get(), nullptr};
	pid_t pid = -1;
	const int error = function(&pid, name.c_str(), &actions.list, nullptr, argv, environ);

	if (error == 0) {
		EXPECT_EQ(exit_code(status_of_child(pid)), 0) << name << " does not run in " << directory;
	}

	return error;
}

} // namespace

TEST_F(Process, TheExitStatusArrives)
{
	for (int code : {0, 1, 7, 127, 255}) {
		const int status = status_of_child(spawn("exit_with", {std::to_string(code)}));
		EXPECT_TRUE(WIFEXITED(status));
		EXPECT_EQ(WEXITSTATUS(status), code);
		EXPECT_FALSE(WIFSIGNALED(status));
		EXPECT_FALSE(WIFSTOPPED(status));
	}

	// THEN: only the lower eight bits count
	EXPECT_EQ(exit_code(status_of_child(spawn("exit_with", {"258"}))), 2);
}

TEST_F(Process, ArgumentsArriveAsTheyAre)
{
	// GIVEN: arguments that a command line would tear apart or change
	const std::vector<std::string> arguments {"", "two words", "\"quoted\"", "a\\", "a\\\\\"b", "\\\\", "%PATH%", "$HOME", "*", "'",
			"--flag=x y", "line\nbreak", "\xc3\xa9\xe6\x97\xa5\xf0\x9f\x9a\x81", "tab\there", "^&|<>", std::string(5000, 'x')
						 };
	std::string expected;

	for (const std::string &argument : arguments) {
		expected += std::to_string(argument.size()) + ":" + argument + "\n";
	}

	EXPECT_EQ(output_of(path("output"), "print_arguments", arguments).first, expected);
}

TEST_F(Process, TheEnvironmentIsInheritedOrGiven)
{
	// WHEN: variables are set here, one of them empty
	EXPECT_EQ(setenv("CONFORMANCE_A", "one \xc3\xa9", 1), 0);
	EXPECT_EQ(setenv("CONFORMANCE_B", "", 1), 0);
	EXPECT_EQ(unsetenv("CONFORMANCE_C"), 0);

	// THEN: a child sees the same
	EXPECT_EQ(output_of(path("output"), "print_variable", {"CONFORMANCE_A"}).first, "=one \xc3\xa9");
	EXPECT_EQ(output_of(path("output"), "print_variable", {"CONFORMANCE_B"}).first, "=");
	EXPECT_EQ(output_of(path("output"), "print_variable", {"CONFORMANCE_C"}).first, "unset");

	// WHEN: it gets an environment of its own
	std::vector<char *> own;

	for (char **variable = environ; *variable; variable++) {
		if (strncmp(*variable, "CONFORMANCE_", 12) != 0) {
			own.push_back(*variable);
		}
	}

	char added[] = "CONFORMANCE_C=x=y";
	own.push_back(added);
	own.push_back(nullptr);

	// THEN: it sees only that
	EXPECT_EQ(output_of(path("output"), "print_variable", {"CONFORMANCE_A"}, own.data()).first, "unset");
	EXPECT_EQ(output_of(path("output"), "print_variable", {"CONFORMANCE_C"}, own.data()).first, "=x=y");
	EXPECT_EQ(unsetenv("CONFORMANCE_A"), 0);
	EXPECT_EQ(unsetenv("CONFORMANCE_B"), 0);
}

TEST_F(Process, TalksThroughPipes)
{
	PipedChild child("echo");
	EXPECT_EQ(child.hear(), '!');

	for (char c : {'a', '\n', '\r', '\x1a', '\x7f'}) {
		child.say(c);
		EXPECT_EQ(child.hear(), c);
	}

	// WHEN: its input ends
	EXPECT_EQ(child.finish(), 0);

	// THEN: its output ends too
	EXPECT_EQ(child.hear(), 0);
}

TEST_F(Process, FileActionsHappenInTheirOrder)
{
	// GIVEN: a list that opens a file, duplicates it to the error output and closes the input
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY | O_APPEND, 0644), 0);
	EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO), 0);
	EXPECT_EQ(posix_spawn_file_actions_addclose(&actions, STDIN_FILENO), 0);
	EXPECT_EQ(posix_spawn_file_actions_addclose(&actions, -1), EBADF);
	write_file(path("output"), "before ");
	const pid_t pid = spawn("which_descriptors", {"0", "1", "2"}, &actions);
	EXPECT_EQ(status_of_child(pid), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

	// THEN: the child starts with the result
	EXPECT_EQ(read_file(path("output")), "before 011");
}

TEST_F(Process, DescriptorsWithTheFlagStayHere)
{
	// GIVEN: two files, of which one is not for children
	const Fd shared{open(path("shared").c_str(), O_CREAT | O_RDWR, 0644)};
	const Fd kept{open(path("kept").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0644)};
	const auto result = output_of(path("output"), "which_descriptors", {std::to_string(shared), std::to_string(kept)});

	// THEN: a child has the other one, under the same number
	EXPECT_EQ(result.first, "10");
}

TEST_F(Process, ADirectoryCanBeInherited)
{
	write_file(path("file"), "x");
	const Fd directory{open(this->directory().c_str(), O_RDONLY | O_DIRECTORY)};

	// THEN: a child can open files in it and go there
	EXPECT_EQ(exit_code(status_of_child(spawn("opens_file_in", {std::to_string(directory)}))), 0);
}

TEST_F(Process, SpawnReportsWhatCannotBeStarted)
{
	pid_t pid = -1;
	std::string name = path("missing"), option = "--child", child = "exit_with", code = "0";
	char *argv[] {name.data(), option.data(), child.data(), code.data(), nullptr};
	EXPECT_EQ(posix_spawn(&pid, name.c_str(), nullptr, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawnp(&pid, "conformance-no-such-program", nullptr, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawnp(&pid, "", nullptr, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawn(&pid, directory().c_str(), nullptr, nullptr, argv, environ), EACCES);
	EXPECT_EQ(posix_spawn(&pid, path("").c_str(), nullptr, nullptr, argv, environ), EACCES); // with a slash

	// WHEN: the path goes on behind the name of a program
	for (const char *rest : {"/", "/more"}) {
		EXPECT_EQ(start(posix_spawn, conformance::program() + rest, FileActions(), "."), ENOTDIR) << rest;
	}

	// WHEN: a backslash stands where the slash in front of the name belongs
	name = path("file");
	write_file(name, "no program");
	name[name.rfind('/')] = '\\';
	argv[0] = name.data();
	EXPECT_EQ(posix_spawn(&pid, name.c_str(), nullptr, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawnp(&pid, name.c_str(), nullptr, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawnp(&pid, ".\\program", nullptr, nullptr, argv, environ), ENOENT);
}

TEST_F(Process, SpawnpSearchesThePath)
{
	const std::string &program = conformance::program();
	const size_t slash = program.rfind('/');
	const std::string own_directory = program.substr(0, slash);
	const char *const saved = getenv("PATH");
	const std::string old = saved ? saved : "";
	std::string name = program.substr(slash + 1), child = "--child", function = "exit_with", code = "9";
	char *argv[] {name.data(), child.data(), function.data(), code.data(), nullptr};

	// GIVEN: the directory of this program in PATH, from the root directory on and from the working directory on
	for (const std::string &directory : {own_directory, "./" + std::filesystem::relative(std::filesystem::u8path(own_directory)).generic_u8string()}) {
		SCOPED_TRACE(directory);
		EXPECT_EQ(setenv("PATH", directory.c_str(), 1), 0);

		// THEN: its name is enough
		pid_t pid = -1;
		EXPECT_EQ(posix_spawnp(&pid, name.c_str(), nullptr, nullptr, argv, environ), 0);
		EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);

		if (pid != -1) {
			EXPECT_EQ(exit_code(status_of_child(pid)), 9);
		}
	}
}

TEST_F(Process, TheProgramIsLookedForWhereTheChildIs)
{
	// GIVEN: the test in one directory and this program in another one
	const std::string &program = conformance::program(), &here = directory();
	const std::string there = program.substr(0, program.rfind('/')), name = program.substr(program.rfind('/') + 1);
	const std::string way = std::filesystem::relative(std::filesystem::u8path(there), std::filesystem::u8path(here)).generic_u8string();
	const std::string before = std::filesystem::current_path().generic_u8string();

	if (way.empty()) {
		GTEST_SKIP() << "no relative name leads to this program, which is on another drive";
	}

	ASSERT_EQ(chdir(here.c_str()), 0);
	ASSERT_EQ(mkdir("deeper", 0755), 0);

	// WHEN: the child stays here
	// THEN: a relative name counts from here
	EXPECT_EQ(start(posix_spawn, way + "/" + name, FileActions(), here), 0);
	EXPECT_EQ(start(posix_spawn, "./" + name, FileActions(), here), ENOENT);

	// WHEN: it goes to the directory of the program
	// THEN: the name counts from there
	EXPECT_EQ(start(posix_spawn, "./" + name, FileActions().chdir(there), there), 0);
	EXPECT_EQ(start(posix_spawn, name, FileActions().chdir("/").chdir(there), there), 0);
	EXPECT_EQ(start(posix_spawn, way + "/" + name, FileActions().chdir("deeper"), "deeper"), ENOENT);
#ifndef LACKS_SPAWNP_IN_DIRECTORY
	const char *const saved = getenv("PATH");
	const std::string old = saved ? saved : "";

	// THEN: that is so for the directories in PATH, too. An empty one is the working directory
	for (const char *value : {".", "", "/nowhere::"}) {
		SCOPED_TRACE(value);
		EXPECT_EQ(setenv("PATH", value, 1), 0);
		EXPECT_EQ(start(posix_spawnp, name, FileActions(), here), ENOENT);
		EXPECT_EQ(start(posix_spawnp, name, FileActions().chdir(there), there), 0);
	}

	EXPECT_EQ(setenv("PATH", way.c_str(), 1), 0);
	EXPECT_EQ(start(posix_spawnp, name, FileActions(), here), 0);
	EXPECT_EQ(start(posix_spawnp, name, FileActions().chdir("deeper"), "deeper"), ENOENT);
	EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);
#endif
	EXPECT_EQ(chdir(before.c_str()), 0);
}

TEST_F(Process, FchdirUsesTheDescriptorsOfTheChild)
{
	// GIVEN: two directories and a file that are open here, and a number that is not
	const std::string &program = conformance::program(), first = path("first"), second = path("second");
	ASSERT_EQ(mkdir(first.c_str(), 0755), 0);
	ASSERT_EQ(mkdir(second.c_str(), 0755), 0);
	const Fd one{open(first.c_str(), O_RDONLY | O_DIRECTORY)}, two{open(second.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC)};
	const Fd file{open(path("file").c_str(), O_RDWR | O_CREAT, 0644)};
	const int number = fcntl(file, F_DUPFD, 100);
	ASSERT_EQ(close(number), 0);
#ifndef LACKS_FCHDIR_IN_CHILD
	// WHEN: the child opens, duplicates, replaces or closes a descriptor
	// THEN: a later fchdir() sees that
	EXPECT_EQ(start(posix_spawn, program, FileActions().open(number, first).fchdir(number), first), 0);
	EXPECT_EQ(start(posix_spawn, program, FileActions().dup2(two, number).fchdir(number), second), 0);
	EXPECT_EQ(start(posix_spawn, program, FileActions().dup2(two, one).fchdir(one), second), 0);
	EXPECT_EQ(start(posix_spawn, program, FileActions().close(one).fchdir(one), first), EBADF);
#endif

	// THEN: an earlier one does not
	EXPECT_EQ(start(posix_spawn, program, FileActions().fchdir(one).close(one), first), 0);
	EXPECT_EQ(start(posix_spawn, program, FileActions().fchdir(one).dup2(two, one), first), 0);

	// THEN: a number that is not open and a file are errors
	EXPECT_EQ(start(posix_spawn, program, FileActions().fchdir(number), first), EBADF);
	EXPECT_EQ(start(posix_spawn, program, FileActions().fchdir(file), first), ENOTDIR);
}

TEST_F(Process, AttributesCanBeGiven)
{
	posix_spawnattr_t attributes;
	ASSERT_EQ(posix_spawnattr_init(&attributes), 0);
	short flags = -1;
	EXPECT_EQ(posix_spawnattr_getflags(&attributes, &flags), 0);
	EXPECT_EQ(flags, 0);
	std::string name = conformance::program(), child = "--child", function = "exit_with", code = "4";
	char *argv[] {name.data(), child.data(), function.data(), code.data(), nullptr};
	pid_t pid = -1;
	EXPECT_EQ(posix_spawn(&pid, name.c_str(), nullptr, &attributes, argv, environ), 0);
	EXPECT_EQ(exit_code(status_of_child(pid)), 4);
	EXPECT_EQ(posix_spawnattr_destroy(&attributes), 0);
}

TEST_F(Process, WaitFindsEachChildOnce)
{
	// GIVEN: a child that ends and one that does not
	PipedChild lasting("sleep_long");
	EXPECT_EQ(lasting.hear(), '!');
	const pid_t ending = spawn("exit_with", {"3"});

	// WHEN: any child is waited for
	int status = -1;
	EXPECT_EQ(wait(&status), ending);
	EXPECT_EQ(WEXITSTATUS(status), 3);

	// THEN: that one is gone, and the other one still runs
	EXPECT_ERRNO(waitpid(ending, &status, 0), ECHILD);
	EXPECT_EQ(waitpid(lasting.pid, &status, WNOHANG), 0);
	EXPECT_EQ(waitpid(-1, &status, WNOHANG), 0);

	// WHEN: it is ended by a signal
	EXPECT_EQ(kill(lasting.pid, 0), 0);
	EXPECT_EQ(kill(lasting.pid, SIGKILL), 0);
	status = lasting.finish();

	// THEN: the status says so, and nobody is left
	EXPECT_FALSE(WIFEXITED(status));
	EXPECT_TRUE(WIFSIGNALED(status));
	EXPECT_EQ(WTERMSIG(status), SIGKILL);
	EXPECT_ERRNO(wait(&status), ECHILD);
	EXPECT_ERRNO(waitpid(-1, &status, WNOHANG), ECHILD);
	EXPECT_ERRNO(waitpid(getpid(), &status, 0), ECHILD);
	EXPECT_ERRNO(waitpid(-1, &status, 0x7000), EINVAL);
}

TEST_F(Process, WaitidCanLeaveTheChildWaiting)
{
	const pid_t pid = spawn("exit_with", {"6"});
	siginfo_t info{};

	// WHEN: the status is only looked at
	EXPECT_EQ(waitid(P_PID, pid, &info, WEXITED | WNOWAIT), 0);
	EXPECT_EQ(info.si_pid, pid);
	EXPECT_EQ(info.si_signo, SIGCHLD);
	EXPECT_EQ(info.si_code, CLD_EXITED);
	EXPECT_EQ(info.si_status, 6);

	// THEN: the child can still be waited for, once
	EXPECT_EQ(waitid(P_ALL, 0, &info, WEXITED), 0);
	EXPECT_EQ(info.si_pid, pid);
	EXPECT_ERRNO(waitid(P_PID, pid, &info, WEXITED), ECHILD);
	EXPECT_ERRNO(waitid(P_PID, pid, &info, 0), {EINVAL, ECHILD});
}

TEST_F(Process, WaitBlocksUntilTheEnd)
{
	PipedChild child("echo");
	EXPECT_EQ(child.hear(), '!');
	const Stopwatch time;
	std::thread closer([&child] {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		child.to_child.reset();
	});
	int status = -1;
	EXPECT_EQ(waitpid(child.pid, &status, 0), child.pid);
	EXPECT_GE(time.ms(), 100);
	child.pid = -1;
	closer.join();
}

TEST_F(Process, ChildrenKnowTheirParent)
{
	int parent = 0, own = 0;
	const auto result = output_of(path("output"), "parent_id");
	EXPECT_EQ(sscanf(result.first.c_str(), "%d %d", &parent, &own), 2);
	EXPECT_EQ(parent, getpid());
	EXPECT_NE(own, getpid());
	EXPECT_GT(getpid(), 0);
	EXPECT_EQ(getpid(), getpid());
	EXPECT_GT(getppid(), 0);
}

TEST_F(Process, TheWayOfEndingDecidesWhatIsStillDone)
{
	// THEN: exit() runs the handlers and writes what is buffered, _exit() does neither
	EXPECT_EQ(output_of(path("output"), "ends_early", {"exit"}).first, "buffered atexit ");
	EXPECT_EQ(output_of(path("output"), "ends_early", {"exit in a thread"}).first, "buffered atexit ");
	EXPECT_EQ(output_of(path("output"), "ends_early", {"return"}).first, "buffered atexit ");
	EXPECT_EQ(output_of(path("output"), "ends_early", {"_exit"}).first, "");
	EXPECT_EQ(output_of(path("output"), "ends_early", {"_Exit"}).first, "");
#ifndef LACKS_QUICK_EXIT
	EXPECT_EQ(output_of(path("output"), "ends_early", {"quick_exit"}).first, "quick");
#endif

	for (const char *how : {"exit", "exit in a thread", "return", "_exit", "_Exit"}) {
		EXPECT_EQ(exit_code(output_of(path("output"), "ends_early", {how}).second), 3) << how;
	}

	// THEN: abort() counts as a signal
	const int status = output_of(path("output"), "ends_early", {"abort"}).second;
	EXPECT_TRUE(WIFSIGNALED(status));
	EXPECT_EQ(WTERMSIG(status), SIGABRT);
	const auto handled = output_of(path("output"), "aborts_with_handler");
	EXPECT_EQ(handled.first, "handler");
	EXPECT_TRUE(WIFSIGNALED(handled.second));
}

TEST_F(Process, EndsAtOnce)
{
	// WHEN: a program calls _exit() while something keeps another thread at its end
	// THEN: it does not wait for that thread
	for (const auto &how : std::vector<std::vector<std::string>> {{"_exit", "exit"}, {"_Exit", "exit"}, {"_exit", "destructor"}}) {
		EXPECT_EQ(exit_code(status_of_child(spawn("ends_before_another_thread", how))), 3) << how[0] << ", " << how[1];
	}
}

TEST_F(Process, WritesWhatIsPrintedAtTheVeryEnd)
{
	// THEN: exit() empties the buffers after all handlers, also when nothing has been printed before
	EXPECT_EQ(output_of(path("output"), "speaks_only_at_the_end").first, "last words");
}

TEST_F(Process, OutlivesItsFirstThread)
{
	// WHEN: the first thread of a program calls pthread_exit()
	const auto result = output_of(path("output"), "first_thread_leaves");

	// THEN: the program ends with the last thread, as if that had called exit(0)
	EXPECT_EQ(result.first, "still here, end");
	EXPECT_TRUE(WIFEXITED(result.second));
	EXPECT_EQ(WEXITSTATUS(result.second), 0);

	// THEN: that is so if it was the only one, too
	const auto alone = output_of(path("other"), "only_thread_leaves");
	EXPECT_EQ(alone.first, "end");
	EXPECT_EQ(exit_code(alone.second), 0);
}

TEST_F(Process, CanBeAskedToStop)
{
	PipedChild child("stops_on_request");
	EXPECT_EQ(child.hear(), '!');

	if (applies(conformance::limits::signals_to_others)) {
		EXPECT_ERRNO(kill(child.pid, SIGUSR1), EINVAL);
	}

	// WHEN: another process sends SIGTERM
	EXPECT_EQ(kill(child.pid, SIGTERM), 0);
	const char first = child.hear();
	const int status = child.finish();

	if (applies(conformance::limits::signals_to_others)) {
		// THEN: it ends without a chance to say goodbye
		EXPECT_EQ(first, 0);
		EXPECT_TRUE(WIFSIGNALED(status));
		EXPECT_EQ(WTERMSIG(status), SIGTERM);

	} else {
		// THEN: its handler decides
		EXPECT_EQ(first, 'b');
		EXPECT_TRUE(WIFEXITED(status));
		EXPECT_EQ(WEXITSTATUS(status), 5);
	}
}

TEST_F(Process, AnEndSendsASignalToTheParent)
{
	const conformance::Handler handler(SIGCHLD);
	const pid_t pid = spawn("exit_with", {"0"});

	if (applies(conformance::limits::signals_of_the_system)) {
		EXPECT_EQ(status_of_child(pid), 0);
		usleep(20000);
		EXPECT_EQ(conformance::Handler::calls, 0);
		return;
	}

	const Stopwatch time;

	while (conformance::Handler::calls == 0 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(conformance::Handler::calls, 1);
	EXPECT_EQ(status_of_child(pid), 0);
}

TEST_F(Process, TheShellRunsCommands)
{
	EXPECT_NE(system(nullptr), 0);
	int status = system("exit 3");
	EXPECT_TRUE(WIFEXITED(status));
	EXPECT_EQ(WEXITSTATUS(status), 3);
	EXPECT_EQ(exit_code(system("exit 0")), 0);

	// THEN: a command that nobody knows is an error of the shell
	const std::string to_file = " > \"" + path("output") + "\"";
	EXPECT_NE(exit_code(system(("conformance-no-such-program" + to_file + " 2>&1").c_str())), 0);

	// THEN: it can be read from and written to
	FILE *stream = popen("echo hello", "r");
	ASSERT_NE(stream, nullptr);
	char line[100] {};
	EXPECT_NE(fgets(line, sizeof(line), stream), nullptr);
	EXPECT_EQ(std::string(line, 5), "hello");
	EXPECT_EQ(pclose(stream), 0);
	stream = popen("exit 3", "r");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(exit_code(pclose(stream)), 3);
	stream = popen(("\"" + conformance::program() + "\" --child echo" + to_file).c_str(), "w");
	ASSERT_NE(stream, nullptr);
	EXPECT_GE(fputs("written", stream), 0);
	EXPECT_EQ(pclose(stream), 0);
	EXPECT_EQ(read_file(path("output")), "!written");
	EXPECT_NULL_ERRNO(popen("exit 0", "x"), EINVAL);

	// WHEN: somebody else has taken the status of the command
	// THEN: it is an error to ask for it
	stream = popen("exit 0", "r");
	ASSERT_NE(stream, nullptr);
	EXPECT_GT(waitpid(-1, &status, 0), 0);
	EXPECT_ERRNO(pclose(stream), ECHILD);
}

TEST_F(Process, TheSystemHasAName)
{
	utsname names{};
	EXPECT_NE(uname(&names), -1);

	for (const char *name : {names.sysname, names.nodename, names.release, names.version, names.machine}) {
		EXPECT_STRNE(name, "");
	}

	const std::string machine = names.machine;
	EXPECT_TRUE(machine == "x86_64" || machine == "aarch64" || machine == "arm64") << machine;
}
