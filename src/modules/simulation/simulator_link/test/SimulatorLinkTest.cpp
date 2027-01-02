/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file SimulatorLinkTest.cpp
 *
 * The commands of the module, as the startup script uses them. Each test has a process of its own, because PX4 ends with its program.
 */

#include "LinkTest.hpp"

#include <lib/parameters/param.h>

#include <chrono>
#include <thread>

#include <signal.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace simulator_link;
using ::testing::ExitedWithCode;

extern "C" int simulator_link_main(int argc, char *argv[]);

static int run(std::string command)
{
	char name[] = "simulator_link";
	char *arguments[] {name, command.data(), nullptr};
	return simulator_link_main(2, arguments);
}

/** Has started this px4 */
class Program
{
public:
	Program()
	{
		int pair[2];
		EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), 0);
		_connection = pair[0];
		setenv("PX4_SIM_FD", std::to_string(pair[1]).c_str(), 1);
		signal(SIGPIPE, SIG_IGN); // as px4 does
#ifdef _WIN32
		// Windows has no alarm(). A timeout must fail the tests that expect exit code 1 too.
		std::thread([]() { std::this_thread::sleep_for(std::chrono::seconds{60}); _exit(124); }).detach();
#else
		alarm(60); // ends a px4 that hangs, with a signal
#endif
	}

	void say(const Bytes &turn) { EXPECT_EQ(::send(_connection, turn.data(), turn.size(), 0), static_cast<ssize_t>(turn.size())); }

	/** @return never, because px4 ends */
	[[noreturn]] void leave()
	{
		::close(_connection);

		while (true) { pause(); }
	}

private:
	int _connection;
};

/** In the place of a destructor that waits for a thread which is stuck. A second exit() would go on with the next one */
static void let_exit_hang()
{
	for (int i = 0; i < 2; i++) {
		atexit([]() { while (true) { pause(); } });
	}
}

TEST(SimulatorLinkTest, StartsTheModulesAlsoAfterARefusal)
{
	// GIVEN: a program that counts its turns from 0, and not from 1
	// WHEN: PX4 has refused its first turn
	// THEN: the startup script goes on, or else the program would wait for the answer to the next one for ever
	EXPECT_EXIT({
		Program program;
		program.say(Turn{}.end(0));
		_exit(run("start"));
	}, ExitedWithCode(0), "");
}

TEST(SimulatorLinkTest, EndsPX4WithItsProgramInTheBoot)
{
	// GIVEN: a startup script that goes on behind `simulator_link start`
	// WHEN: the program goes away
	// THEN: PX4 ends at once, and does not destroy what the script still uses
	EXPECT_EXIT({
		let_exit_hang();
		Program program;
		program.say(Turn{}.end(1));
		EXPECT_EQ(run("start"), 0);
		program.leave();
	}, ExitedWithCode(0), "");
}

TEST(SimulatorLinkTest, EndsPX4EvenIfItIsStuck)
{
	// GIVEN: a PX4 in flight whose shutdown does not come to its end
	// WHEN: the program goes away
	// THEN: PX4 does not stay behind
	EXPECT_EXIT({
		let_exit_hang();
		Program program;
		program.say(Turn{}.end(1));
		EXPECT_EQ(run("start"), 0);
		EXPECT_EQ(run("boot_complete"), 0);
		program.leave();
	}, ExitedWithCode(1), "");
}

TEST(SimulatorLinkTest, EndsPX4IfTheProgramSpeaksAnotherProtocol)
{
	// GIVEN: a PX4 in its boot
	// WHEN: something else than a turn arrives
	// THEN: PX4 ends with an error
	EXPECT_EXIT({
		Program program;
		program.say(Bytes(100, 'x'));
		run("start");
	}, ExitedWithCode(1), "");
}

TEST(SimulatorLinkTest, EndsPX4WithoutAProgram)
{
	// GIVEN: a connection that is none
	// WHEN: the startup script looks for the program
	// THEN: PX4 ends with an error
	EXPECT_EXIT({
		Program program;
		setenv("PX4_SIM_FD", "none", 1);
		run("start");
	}, ExitedWithCode(1), "");
}

TEST(SimulatorLinkTest, LeavesAnOrdinaryPX4Alone)
{
	// GIVEN: a PX4 that no program steps
	unsetenv("PX4_SIM_FD");
	unsetenv("PX4_SIM_PORT");

	// WHEN: somebody types the command
	// THEN: it fails, and PX4 goes on
	EXPECT_EQ(run("start"), 1);
}

/** @return how many estimators PX4 starts for a program with this many IMUs, and 10 more if the vehicle's folder will keep that number */
static int estimators_for(int imus, int32_t wanted, bool is_users_choice)
{
	param_control_autosave(false);
	const param_t estimators = param_find("EKF2_MULTI_IMU");
	is_users_choice ? param_set_no_notification(estimators, &wanted) : param_set_default_value(estimators, &wanted);
	Program program;
	Turn turn;

	for (int i = 0; i < imus; i++) { turn.want(Access::WriteInstance, "sensor_accel").want(Access::WriteInstance, "sensor_gyro"); }

	program.say(turn.end(1));
	run("start");
	param_get(estimators, &wanted);
	return wanted + (param_value_is_default(estimators) ? 0 : 10);
}

TEST(SimulatorLinkTest, StartsAnEstimatorForEachImu)
{
	// GIVEN: a program with three IMUs, and an airframe that asks for one estimator
	// WHEN: PX4 boots
	// THEN: it has three of them
	EXPECT_EXIT(_exit(estimators_for(3, 1, false)), ExitedWithCode(3), "");
}

TEST(SimulatorLinkTest, StartsNoEstimatorWithoutAnImu)
{
	// GIVEN: a program with one IMU, and an airframe or a user who wants three estimators
	// WHEN: PX4 boots
	// THEN: it has one, and does not wait for the others. The next program with three IMUs gets three again
	EXPECT_EXIT(_exit(estimators_for(1, 3, false)), ExitedWithCode(1), "");
	EXPECT_EXIT(_exit(estimators_for(1, 3, true)), ExitedWithCode(1), "");
}
