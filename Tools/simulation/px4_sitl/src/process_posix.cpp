/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process_posix.cpp
 *
 * Linux, macOS and Android. px4 gets one end of a pair of sockets as its standard input: no name, no port, nobody else can connect.
 */

#include "process.hpp"

#include <cerrno>
#include <csignal>
#include <cstring>
#include <thread>

#include <fcntl.h>
#include <spawn.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#if defined(__APPLE__)
#include <crt_externs.h> // a shared library cannot use environ there
#define environ (*_NSGetEnviron())
#else
extern char **environ;
#endif

namespace px4_sitl
{

namespace
{

/** @return the same file or socket, but not for other children, and not in the place of a standard stream that this program has closed */
Socket keep(int file)
{
	if (file < 0) { return {}; } // errno has the reason

	Socket kept{fcntl(file, F_DUPFD_CLOEXEC, STDERR_FILENO + 1)};
	close(file);
	return kept;
}

int number_of(const Socket &file) { return static_cast<int>(file.handle()); }

} // namespace

Socket Process::start(const Command &command, Deadline, std::string &problem)
{
	int ends[2];
#if defined(SOCK_CLOEXEC)
	const int type = SOCK_STREAM | SOCK_CLOEXEC;
#else
	const int type = SOCK_STREAM; // macOS: a child that another thread starts in this moment inherits them
#endif

	Socket ours, for_px4;

	if (socketpair(AF_UNIX, type, 0, ends) == 0) {
		ours = keep(ends[0]);
		for_px4 = keep(ends[1]);
	}

	_output = keep(open(command.output.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0666));

	if (!ours.is_open() || !for_px4.is_open() || !_output.is_open()) {
		problem = std::string{"no connection or no log for px4: "} + std::strerror(errno);
		return {};
	}

	flock(number_of(_output), LOCK_EX | LOCK_NB); // px4 inherits the lock with the file, and has it until it ends. is_taken() asks for it

	posix_spawn_file_actions_t files;
	posix_spawn_file_actions_init(&files);
	posix_spawn_file_actions_adddup2(&files, number_of(for_px4), STDIN_FILENO);
	posix_spawn_file_actions_adddup2(&files, number_of(_output), STDOUT_FILENO);
	posix_spawn_file_actions_adddup2(&files, number_of(_output), STDERR_FILENO);

	// This program may block or ignore signals. And Ctrl-C in its terminal is for this program, whose end then ends px4
	posix_spawnattr_t attributes;
	posix_spawnattr_init(&attributes);
	short flags = POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETPGROUP;
	sigset_t signals;
	sigemptyset(&signals);
	posix_spawnattr_setsigmask(&attributes, &signals);
	sigfillset(&signals);
	sigdelset(&signals, SIGKILL); // Android gives up when it cannot set these two
	sigdelset(&signals, SIGSTOP);
	posix_spawnattr_setsigdefault(&attributes, &signals);

	// What this program has open is none of px4's business: it would keep ports and files of a program that has closed them
#if defined(POSIX_SPAWN_CLOEXEC_DEFAULT)
	flags |= POSIX_SPAWN_CLOEXEC_DEFAULT;
#elif defined(__GLIBC__) && (__GLIBC__ > 2 || __GLIBC_MINOR__ >= 34)
	posix_spawn_file_actions_addclosefrom_np(&files, STDERR_FILENO + 1);
#else // an older one, or musl. A number without a file is no mistake

	for (int file = STDERR_FILENO + 1; file < 1024; file++) { posix_spawn_file_actions_addclose(&files, file); }

#endif
	posix_spawnattr_setflags(&attributes, flags);

	std::vector<std::string> variables = command.variables;
	variables.push_back("PX4_SIM_FD=" + std::to_string(STDIN_FILENO));
	const int error = posix_spawn(&_id, command.program.c_str(), &files, &attributes, pointers_to(command.arguments).data(),
				      pointers_to(variables).data());
	posix_spawn_file_actions_destroy(&files);
	posix_spawnattr_destroy(&attributes);

	if (error != 0) {
		_id = -1;
		problem = "cannot start " + command.program.string() + ": " + std::strerror(error);
		return {};
	}

	_handle = _id;
	_status.running = true;
	return ours;
}

void Process::end_boot() const {}

ExitStatus Process::status()
{
	int status = 0;
	const pid_t ended = _status.running ? waitpid(static_cast<pid_t>(_handle), &status, WNOHANG) : 0;

	if (ended > 0) {
		_status = {false, WIFEXITED(status) ? WEXITSTATUS(status) : 0, WIFSIGNALED(status) ? WTERMSIG(status) : 0};
		flock(number_of(_output), LOCK_UN); // by hand, because a child that another thread starts has the file too, for a moment

	} else if (ended < 0) {
		// If this program has waited for all its children, or doesn't want to know about them, nobody can tell how px4 has ended.
		// In a process that fork() has made it is no child at all. In both cases the number is not for signals any more
		_status = {false, -1, 0};
	}

	return _status;
}

void Process::end(Deadline deadline)
{
	while (status().running && std::chrono::steady_clock::now() < deadline) { std::this_thread::sleep_for(std::chrono::milliseconds{1}); }

	if (_status.running) {
		kill(static_cast<pid_t>(_handle), SIGKILL);

		while (status().running) { std::this_thread::sleep_for(std::chrono::milliseconds{1}); }
	}
}

std::filesystem::path to_path(const std::string &text) { return text; }
std::string to_text(const std::filesystem::path &path) { return path.string(); }
std::filesystem::path to_program(const std::string &text) { return text; }

bool is_taken(const std::filesystem::path &output)
{
	const Socket file = keep(open(output.c_str(), O_WRONLY));
	const bool is_locked = file.is_open() && flock(number_of(file), LOCK_EX | LOCK_NB) != 0 && errno == EWOULDBLOCK;
	flock(number_of(file), LOCK_UN);
	return is_locked;
}

std::vector<std::string> own_variables()
{
	std::vector<std::string> variables;

	for (char **variable = environ; variable != nullptr && *variable != nullptr; variable++) { variables.emplace_back(*variable); }

	return variables;
}

std::vector<char *> pointers_to(const std::vector<std::string> &texts)
{
	std::vector<char *> pointers;
	pointers.reserve(texts.size() + 1);

	for (const std::string &text : texts) { pointers.push_back(const_cast<char *>(text.c_str())); }

	pointers.push_back(nullptr);
	return pointers;
}

} // namespace px4_sitl
