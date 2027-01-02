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


#include <gtest/gtest.h>

#include "Commander.hpp"

#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/action_request.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/mission_result.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <chrono>
#include <memory>
#include <thread>

using namespace std::chrono_literals;

// to run: make tests TESTFILTER=Commander

/** Completes the takeoff while commander handles a command. uORB calls this on commander's thread, so its next cycle always sees both */
class TakeoffCompletion : public uORB::SubscriptionCallback
{
public:
	TakeoffCompletion() : SubscriptionCallback(ORB_ID(vehicle_command_ack)) {}
	~TakeoffCompletion() override { unregisterCallback(); }

	void call(unsigned) override
	{
		if (return_switch_moves) {
			// As manual_control does it. Commander handles this right after the command
			action_request_s action_request{};
			action_request.timestamp = hrt_absolute_time();
			action_request.action = action_request_s::ACTION_SWITCH_MODE;
			action_request.source = action_request_s::SOURCE_RC_SWITCH;
			action_request.mode = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
			_action_request_pub.publish(action_request);
		}

		complete();
	}

	/** As navigator does it when the vehicle has reached the takeoff altitude */
	void complete()
	{
		mission_result_s mission_result{};
		mission_result.timestamp = hrt_absolute_time();
		mission_result.finished = true;
		_mission_result_pub.publish(mission_result);
	}

	bool return_switch_moves{false};

private:
	uORB::Publication<action_request_s> _action_request_pub{ORB_ID(action_request)};
	uORB::Publication<mission_result_s> _mission_result_pub{ORB_ID(mission_result)};
};

/** A commander that runs, and an armed vehicle that takes off */
class CommanderTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);
		_commander = std::make_unique<Commander>();
		_thread = std::thread{[this] { _commander->run(); }};

		// Hold and Return need a position, which commander trusts after a second, and Return needs a home position
		ASSERT_TRUE(waitFor([this] {
			const failsafe_flags_s &flags = _failsafe_flags_sub.get();
			return _failsafe_flags_sub.update() && !flags.local_position_invalid && !flags.global_position_invalid && !flags.home_position_invalid;
		}));

		send(vehicle_command_s::VEHICLE_CMD_NAV_TAKEOFF);
		ASSERT_TRUE(waitForNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF));

		// An internal command with this number arms without checks
		send(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f, 21196.f);
		ASSERT_TRUE(waitFor([this] { return _status_sub.get().arming_state == vehicle_status_s::ARMING_STATE_ARMED; }));
		_landed = false;
		ASSERT_TRUE(waitFor([this] { return _status_sub.get().takeoff_time != 0; }));
		ASSERT_EQ(_status_sub.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF);
	}

	void TearDown() override
	{
		_commander->request_stop();
		_thread.join();

		// The next commander gets the last command as well. That must not be the one that arms
		send(vehicle_command_s::VEHICLE_CMD_RUN_PREARM_CHECKS);
	}

	void send(uint32_t command, float param1 = NAN, float param2 = NAN)
	{
		vehicle_command_s vehicle_command{};
		vehicle_command.timestamp = hrt_absolute_time();
		vehicle_command.command = command;
		vehicle_command.param1 = param1;
		vehicle_command.param2 = param2;
		vehicle_command.param3 = vehicle_command.param4 = vehicle_command.param7 = NAN;
		vehicle_command.param5 = vehicle_command.param6 = static_cast<double>(NAN);
		vehicle_command.target_system = vehicle_command.source_system = 1;
		vehicle_command.target_component = vehicle_command.source_component = 1;
		_command_pub.publish(vehicle_command);
	}

	/** Publishes the estimates that the automatic modes need while it waits */
	template<typename Condition>
	bool waitFor(Condition condition)
	{
		const auto end = std::chrono::steady_clock::now() + 10s;

		do {
			publishEstimates();
			std::this_thread::sleep_for(5ms);
			_status_sub.update();

			if (condition()) { return true; }
		} while (std::chrono::steady_clock::now() < end);

		return false;
	}

	bool waitForNavState(uint8_t nav_state)
	{
		return waitFor([this, nav_state] { return _status_sub.get().nav_state == nav_state; });
	}

	TakeoffCompletion _takeoff;
	uORB::SubscriptionData<vehicle_status_s> _status_sub{ORB_ID(vehicle_status)};

private:
	void publishEstimates()
	{
		vehicle_angular_velocity_s angular_velocity{};
		angular_velocity.timestamp = angular_velocity.timestamp_sample = hrt_absolute_time();
		_angular_velocity_pub.publish(angular_velocity);

		vehicle_attitude_s attitude{};
		attitude.timestamp = attitude.timestamp_sample = hrt_absolute_time();
		attitude.q[0] = 1.f;
		_attitude_pub.publish(attitude);

		vehicle_local_position_s local_position{};
		local_position.timestamp = local_position.timestamp_sample = hrt_absolute_time();
		local_position.xy_valid = local_position.z_valid = true;
		local_position.v_xy_valid = local_position.v_z_valid = true;
		_local_position_pub.publish(local_position);

		vehicle_global_position_s global_position{};
		global_position.timestamp = global_position.timestamp_sample = hrt_absolute_time();
		global_position.lat = 47.397742;
		global_position.lon = 8.545594;
		global_position.lat_lon_valid = global_position.alt_valid = true;
		_global_position_pub.publish(global_position);

		vehicle_land_detected_s land_detected{};
		land_detected.timestamp = hrt_absolute_time();
		land_detected.landed = _landed;
		_land_detected_pub.publish(land_detected);
	}

	uORB::SubscriptionData<failsafe_flags_s> _failsafe_flags_sub{ORB_ID(failsafe_flags)};

	std::unique_ptr<Commander> _commander;
	std::thread _thread;
	bool _landed{true};

	uORB::Publication<vehicle_command_s> _command_pub{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_pub{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_local_position_s> _local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> _global_position_pub{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_land_detected_s> _land_detected_pub{ORB_ID(vehicle_land_detected)};
};

TEST_F(CommanderTest, HoldsWhenTheTakeoffIsComplete)
{
	// GIVEN: a vehicle that takes off
	// WHEN: it reaches the takeoff altitude
	_takeoff.complete();

	// THEN: it holds its position
	EXPECT_TRUE(waitForNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER));
}

TEST_F(CommanderTest, ReturnsWhenTheCommandComesAsTheTakeoffCompletes)
{
	// GIVEN: a vehicle that reaches the takeoff altitude while commander handles a command
	ASSERT_TRUE(_takeoff.registerCallback());

	// WHEN: that is the command to return
	send(vehicle_command_s::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);

	// THEN: it returns
	EXPECT_TRUE(waitForNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL));
}

TEST_F(CommanderTest, ReturnsWhenTheSwitchMovesAsTheTakeoffCompletes)
{
	// GIVEN: a vehicle that reaches the takeoff altitude while commander handles a command
	ASSERT_TRUE(_takeoff.registerCallback());

	// WHEN: the pilot moves the return switch in the same cycle
	_takeoff.return_switch_moves = true;
	send(vehicle_command_s::VEHICLE_CMD_RUN_PREARM_CHECKS);

	// THEN: it returns
	EXPECT_TRUE(waitForNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL));
}
