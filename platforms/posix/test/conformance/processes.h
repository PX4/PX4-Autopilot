/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file processes.h
 *
 * Other processes for tests. A child is this program started again with --child NAME, because Windows has no fork().
 */

#pragma once

#include "conformance.h"

#include <signal.h>
#include <fcntl.h>
#include <spawn.h>
#include <string.h>
#include <sys/wait.h>

extern char **environ;

namespace conformance
{

/** Starts a child that runs the function defined with CHILD(name). Returns its id, or -1 after an error. */
inline pid_t spawn(const char *name, const std::vector<std::string> &arguments = {},
		   const posix_spawn_file_actions_t *actions = nullptr, char *const *environment = environ)
{
	std::vector<std::string> all{program(), "--child", name};
	all.insert(all.end(), arguments.begin(), arguments.end());
	std::vector<char *> argv;
	argv.reserve(all.size() + 1);

	for (std::string &argument : all) {
		argv.push_back(argument.data());
	}

	argv.push_back(nullptr);
	pid_t pid = -1;
	const int error = posix_spawn(&pid, program().c_str(), actions, nullptr, argv.data(), environment);
	EXPECT_EQ(error, 0) << strerror(error);
	return error == 0 ? pid : -1;
}

/** Waits for the end of a child and returns its status, as waitpid() reports it. */
inline int status_of_child(pid_t pid)
{
	int status = -1;
	EXPECT_EQ(waitpid(pid, &status, 0), pid) << strerror(errno);
	return status;
}

/** The exit code in a status, or -1 if the process did not end by itself. */
inline int exit_code(int status)
{
	return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

/** A child whose input and output are pipes of the test. */
class PipedChild
{
public:
	explicit PipedChild(const char *name, const std::vector<std::string> &arguments = {})
	{
		Pipe input, output;

		for (int fd : {static_cast<int>(input.writer), static_cast<int>(output.reader)}) {
			EXPECT_EQ(fcntl(fd, F_SETFD, FD_CLOEXEC), 0);
		}

		posix_spawn_file_actions_t actions;
		EXPECT_EQ(posix_spawn_file_actions_init(&actions), 0);
		EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, input.reader, STDIN_FILENO), 0);
		EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, output.writer, STDOUT_FILENO), 0);
		EXPECT_EQ(posix_spawn_file_actions_addclose(&actions, input.reader), 0);
		EXPECT_EQ(posix_spawn_file_actions_addclose(&actions, output.writer), 0);
		pid = spawn(name, arguments, &actions);
		EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
		to_child = std::move(input.writer);
		from_child = std::move(output.reader);
	}

	~PipedChild() { finish(); }

	void say(char c) const { EXPECT_EQ(write(to_child, &c, 1), 1); }

	/** The next byte of the child, or 0 at the end of its output. */
	char hear() const
	{
		char c = 0;
		EXPECT_GE(read(from_child, &c, 1), 0);
		return c;
	}

	/** Closes the pipes, waits for the end and returns the status. */
	int finish()
	{
		to_child.reset();

		if (pid != -1) {
			_status = status_of_child(pid);
			pid = -1;
		}

		return _status;
	}

	/** Takes the error of a call that has waited for the child, and forgets the child if there is none. */
	int reaped_by(int error)
	{
		pid = error == 0 ? -1 : pid;
		return error;
	}

	pid_t pid;
	Fd to_child;
	Fd from_child;

private:
	int _status{-1};
};

} // namespace conformance
