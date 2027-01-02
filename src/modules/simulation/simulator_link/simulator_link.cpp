/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file simulator_link.cpp
 *
 * The program that has started px4 is its simulator: it steps PX4 and exchanges uORB topics with it, see link_protocol.hpp.
 */

#include "LinkSession.hpp"
#include "SocketPort.hpp"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <thread>
#include <unistd.h>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/parameters/param.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/shutdown.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>

extern "C" __EXPORT int simulator_link_main(int argc, char *argv[]);

/** End px4 at once. exit() would destroy objects that other threads still use, first of all the one that runs the startup script */
[[noreturn]] static void end(int code)
{
	fflush(stdout);
	_exit(code);
}

/** PX4's own shutdown, in which the logger writes its last samples and closes the file. It needs time that goes on */
static void shut_down()
{
	px4_shutdown_request();

	while (true) { // until it ends px4
		timespec next;
		abstime_to_ts(&next, hrt_absolute_time() + 1000);
		px4_clock_settime(CLOCK_MONOTONIC, &next);
		system_usleep(100);
	}
}

static int run(int, char *[])
{
	px4_lockstep_leave(); // this thread waits for the program, and takes part in a step only while it answers
	const int connection = SocketPort::connect();

	if (connection < 0) {
		end(1);
	}

	SocketPort port{connection};

	// PX4 never outlives the program, also if something in it is stuck, and a step or the shutdown does not end
	std::thread{[&port]()
	{
		while (port.is_open()) {
			system_usleep(100000);
		}

		system_usleep(3000000);
		_exit(1); // exit() and fflush() can wait for the thread that is stuck
	}}.detach();

	LinkSession session;
	bool open = port.send(session.greet());

	while (open) {
		const uint8_t *turn = nullptr;
		const size_t size = port.receive(turn);

		// The second turn waits for the end of the boot, which can also be the end of the program
		while (LinkSession::has_topics_of_program() && !LinkSession::is_booted() && port.is_open()) {
			system_usleep(500);
		}

		if (size == 0 || !port.is_open()) {
			break;
		}

		px4_lockstep_enter();
		const LinkSession::Bytes &answer = session.answer(turn, size);
		px4_lockstep_leave();
		open = port.send(answer);
	}

	if (port.is_broken()) {
		end(1);
	}

	PX4_INFO("the simulation program has closed the connection");

	if (LinkSession::is_booted()) {
		shut_down();
	}

	end(0);
}

/**
 * One estimator for each IMU. `ekf2 start` waits for more of them until time moves, and time waits for the startup script,
 * which waits for ekf2.
 */
static void set_number_of_estimators()
{
	const int32_t imus = math::min(orb_group_count(ORB_ID(sensor_accel)), orb_group_count(ORB_ID(sensor_gyro)));
	const param_t estimators = param_find("EKF2_MULTI_IMU");

	if (imus > 1) {
		const int32_t no_voting = 0;
		param_set_default_value(estimators, &imus);
		param_set_default_value(param_find("SENS_IMU_MODE"), &no_voting);
	}

	int32_t available = imus;

	if (imus == 0) { // the program brings none, so PX4's own simulator does
		param_get(param_find("SIH_IMU_COUNT"), &available);
	}

	int32_t wanted = 0;
	param_get(estimators, &wanted);

	if (available > 0 && wanted > available) {
		PX4_WARN("EKF2_MULTI_IMU limited %" PRId32 " -> %" PRId32 ", there are no more IMUs", wanted, available);
		param_set_default_value(estimators, &available); // not the user's value, which the vehicle's folder keeps for the next program
		param_reset_no_notification(estimators);
	}
}

/** @return false in an ordinary SITL, in which somebody has typed the command */
static bool is_stepped_by_program()
{
	const char *const descriptor = getenv("PX4_SIM_FD");
	const char *const port = getenv("PX4_SIM_PORT");
	return (descriptor != nullptr && *descriptor != '\0') || (port != nullptr && *port != '\0');
}

int simulator_link_main(int argc, char *argv[])
{
	if (argc == 2 && strcmp(argv[1], "start") == 0) {
		if (LinkSession::is_waiting()) {
			PX4_ERR("already running");
			return 1;
		}

		if (!is_stepped_by_program()) {
			PX4_ERR("no program steps this PX4");
			return 1;
		}

		// The library form needs no connection: the program calls LinkSession::answer() itself
		const char *const descriptor = getenv("PX4_SIM_FD");
		const bool is_inside = descriptor != nullptr && strcmp(descriptor, "inside") == 0;

		if (!is_inside && px4_task_spawn_cmd("simulator_link", SCHED_DEFAULT, SCHED_PRIORITY_MAX, PX4_STACK_ADJUSTED(8000), run, nullptr) < 0) {
			PX4_ERR("task start failed");
			return 1;
		}

		px4_lockstep_leave();
		LinkSession::set_waiting();

		while (!LinkSession::has_topics_of_program()) { // simulated time stands still
			system_usleep(500);
		}

		px4_lockstep_enter();
		set_number_of_estimators();
		return 0;
	}

	if (argc == 2 && strcmp(argv[1], "boot_complete") == 0) {
		LinkSession::set_booted();
		return 0;
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lets the program that has started px4 step it and exchange uORB topics with it.
Such a program is a simulator of its own, see [PX4 in Your Own Simulator](../simulation/custom_simulator.md).
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("simulator_link", "simulation");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Connect to the program and wait for its topics (startup script)");
	PRINT_MODULE_USAGE_COMMAND_DESCR("boot_complete", "Allow steps (startup script)");
	return 1;
}
