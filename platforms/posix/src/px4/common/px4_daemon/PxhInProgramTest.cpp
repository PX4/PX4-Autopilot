/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file PxhInProgramTest.cpp
 *
 * The console of a ground station, for PX4 inside of another program
 */

#include "pxh.h"
#include "server.h"

#include <gtest/gtest.h>
#include <px4_platform_common/log.h>

#include <functional>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

extern std::function<void(apps_map_type &apps)> stub_init_app_map_callback;

static int say_much(int, char *[])
{
	for (int i = 0; i < 20000; i++) { PX4_INFO_RAW("a line of a long answer\n"); }

	return 0;
}

static int refuse(int, char *[]) { return 3; }

/** `uorb top` goes on until somebody presses a key, but for this argument */
static int uorb(int argc, char *argv[]) { return std::string(argv[argc - 1]) == "-1" ? 0 : 1; }

class PxhInProgram : public ::testing::Test
{
protected:
	void SetUp() override
	{
		stub_init_app_map_callback = [](apps_map_type & apps) { apps["say_much"] = say_much; apps["refuse"] = refuse; apps["uorb"] = uorb; };
		px4_daemon::Pxh::set_in_program();
		ASSERT_EQ(pipe(_to_shell), 0);
		ASSERT_EQ(pipe(_from_shell), 0);
		_shell = std::thread([this] { px4_daemon::Pxh{}.run_remote_pxh(_to_shell[0], _from_shell[1]); });
	}

	void TearDown() override
	{
		close(_to_shell[1]); // the ground station closes its console
		_shell.join();
		close(_from_shell[0]);
	}

	/** @return what the station sees until the prompt comes */
	std::string type(const std::string &line)
	{
		std::string answer;
		char buffer[4096];
		EXPECT_EQ(write(_to_shell[1], line.data(), line.size()), static_cast<ssize_t>(line.size()));

		while (answer.find("pxh> ") == std::string::npos) {
			const ssize_t size = read(_from_shell[0], buffer, sizeof(buffer));

			if (size <= 0) { break; }

			answer.append(buffer, size);
		}

		return answer;
	}

	/** The files behind the standard output of the process */
	static std::pair<ino_t, ino_t> output_of_program()
	{
		struct stat out {}, err {};
		fstat(STDOUT_FILENO, &out);
		fstat(STDERR_FILENO, &err);
		return {out.st_ino, err.st_ino};
	}

	px4_daemon::Server _server{99}; ///< not started, it keeps the stream of each thread
	const std::pair<ino_t, ino_t> _output{output_of_program()};
	int _to_shell[2] {-1, -1};
	int _from_shell[2] {-1, -1};
	std::thread _shell;
};

TEST_F(PxhInProgram, GivesTheAnswerToTheStationAlone)
{
	// GIVEN: a program whose PX4 has a console open
	// WHEN: the station types a command with an answer that no pipe can hold
	const std::string answer = type("say_much\n");

	// THEN: it gets the whole answer
	EXPECT_EQ(answer.size(), std::string("say_much\n").size() + 20000 * std::string("a line of a long answer\n").size() + 5);

	// THEN: the output of the program has stayed where it was
	EXPECT_EQ(output_of_program(), _output);
}

TEST_F(PxhInProgram, SaysWhenACommandFails)
{
	// GIVEN: an open console
	// WHEN: the station types a command that fails, one that does not exist, and nothing
	// THEN: it reads about the first two
	EXPECT_EQ(type("refuse\n"), "refuse\n\"refuse\" has failed, or is no command\npxh> ");
	EXPECT_EQ(type("fly_home\n"), "fly_home\n\"fly_home\" has failed, or is no command\npxh> ");
	EXPECT_EQ(type("\n"), "\npxh> ");
}

TEST_F(PxhInProgram, EndsCommandsThatWaitForAKey)
{
	// GIVEN: an open console
	// WHEN: the station types one that would go on for ever
	// THEN: it runs once
	EXPECT_EQ(type("uorb top\n"), "uorb top\npxh> ");
}
