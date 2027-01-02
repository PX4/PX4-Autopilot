/****************************************************************************
 *
 *   Copyright (C) 2027 PX4 Development Team. All rights reserved.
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
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/register_ext_component_request.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

using namespace std::chrono_literals;

namespace
{
// The vehicle_status callback runs on commander's thread after it handles commands.
// Queue the inputs here so they all reach commander in the same cycle.
class CommandPair : public uORB::SubscriptionCallback
{
public:
	enum class Scenario { Hold, Switch, Reselect, Gimbal };

	explicit CommandPair(Scenario scenario) : SubscriptionCallback(ORB_ID(vehicle_status)), _scenario(scenario)
	{
		_user.advertise();
		_action.advertise();
		_executor.advertise();
	}

	~CommandPair() override { unregisterCallback(); }

	void send(uint8_t mode_id) { _mode = mode_id; }

	void call(unsigned) override
	{
		const uint8_t mode = _mode.exchange(0);

		if (mode == 0) {
			return;
		}

		vehicle_command_s command{};
		command.timestamp = hrt_absolute_time();
		command.source_component = 190;

		if (_scenario == Scenario::Gimbal) {
			command.command = vehicle_command_s::VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW;
			_user.publish(command);
			_user.publish(command);

		} else if (_scenario != Scenario::Switch) {
			command.command = vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE;
			command.param1 = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
			_user.publish(command);
		}

		if (_scenario == Scenario::Switch || _scenario == Scenario::Reselect) {
			action_request_s request{};
			request.action = action_request_s::ACTION_SWITCH_MODE;
			request.source = action_request_s::SOURCE_RC_SWITCH;
			request.timestamp = command.timestamp;
			request.mode = _scenario == Scenario::Switch ? vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER : mode;
			_action.publish(request);
		}

		command.command = vehicle_command_s::VEHICLE_CMD_DO_REPOSITION;
		command.param2 = 1.f;
		command.source_component = vehicle_command_s::COMPONENT_MODE_EXECUTOR_START + ModeExecutors::FIRST_EXECUTOR_ID;
		_executor.publish(command);
	}

private:
	const Scenario _scenario;
	std::atomic<uint8_t> _mode{0};
	uORB::Publication<vehicle_command_s> _user{ORB_ID(vehicle_command)};
	uORB::Publication<action_request_s> _action{ORB_ID(action_request)};
	uORB::Publication<vehicle_command_s> _executor{ORB_ID(vehicle_command_mode_executor)};
};
}

class ExecutorCommandTest : public ::testing::TestWithParam<CommandPair::Scenario>
{
protected:
	void TearDown() override
	{
		if (_thread.joinable()) {
			_commander->request_stop();
			_thread.join();
		}

		// The next commander also gets the last command and switch request on each topic.
		vehicle_command_s command{};
		command.command = vehicle_command_s::VEHICLE_CMD_RUN_PREARM_CHECKS;
		uORB::Publication<vehicle_command_s> {ORB_ID(vehicle_command)}.publish(command);
		action_request_s action{};
		action.action = action_request_s::ACTION_UNKILL;
		uORB::Publication<action_request_s> {ORB_ID(action_request)}.publish(action);
	}

	template<typename Condition>
	bool waitFor(Condition condition)
	{
		const auto deadline = std::chrono::steady_clock::now() + 3s;

		while (std::chrono::steady_clock::now() < deadline) {
			if (condition()) {
				return true;
			}

			std::this_thread::sleep_for(1ms);
		}

		return false;
	}

	std::unique_ptr<Commander> _commander;
	std::thread _thread;
};

TEST_P(ExecutorCommandTest, RepositionGoesToNavigatorOnlyWhileInCharge)
{
	// GIVEN: a registered executor that has taken control
	param_control_autosave(false);
	CommandPair pair(GetParam());
	uORB::Publication<register_ext_component_request_s> requests{ORB_ID(register_ext_component_request)};
	register_ext_component_request_s request{};
	request.timestamp = hrt_absolute_time();
	request.request_id = request.timestamp;
	snprintf(request.name, sizeof(request.name), "executor");
	request.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
	request.register_arming_check = true;
	request.register_mode = true;
	request.register_mode_executor = true;
	request.activate_mode_immediately = true;
	ASSERT_TRUE(requests.publish(request));
	uORB::Subscription replies{ORB_ID(register_ext_component_reply)};
	uORB::Subscription status{ORB_ID(vehicle_status)};
	uORB::Subscription commands{ORB_ID(vehicle_command)};
	uORB::Subscription acks{ORB_ID(vehicle_command_ack)};
	_commander = std::make_unique<Commander>();
	_thread = std::thread{[this] { _commander->run(); }};
	register_ext_component_reply_s reply{};
	ASSERT_TRUE(waitFor([&] { return replies.update(&reply) && reply.request_id == request.request_id; }));
	ASSERT_TRUE(reply.success);
	ASSERT_EQ(reply.mode_executor_id, ModeExecutors::FIRST_EXECUTOR_ID);
	vehicle_status_s state{};
	ASSERT_TRUE(waitFor([&] { return status.update(&state) && state.executor_in_charge == reply.mode_executor_id; }));
	vehicle_command_ack_s ack{};
	vehicle_command_s command{};

	while (acks.update(&ack)) {}

	while (commands.update(&command)) {}

	// WHEN: a pilot command, switch request or unrelated gimbal commands precede a reposition
	ASSERT_TRUE(pair.registerCallback());
	pair.send(reply.mode_id);
	ASSERT_TRUE(waitFor([&] {
		return acks.update(&ack) && ack.command == vehicle_command_s::VEHICLE_CMD_DO_REPOSITION;
	}));

	// THEN: the executor only keeps its authority through the gimbal commands
	const bool keep = GetParam() == CommandPair::Scenario::Gimbal;
	EXPECT_EQ(ack.result, keep ? vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED :
		  vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED);
	int forwarded = 0;

	while (commands.update(&command)) {
		forwarded += command.command == vehicle_command_s::VEHICLE_CMD_DO_REPOSITION;
	}

	EXPECT_EQ(forwarded, keep ? 1 : 0);

	// A later command must not come with a second reply to the reposition.
	vehicle_command_s next{};
	next.timestamp = hrt_absolute_time();
	next.command = vehicle_command_s::VEHICLE_CMD_RUN_PREARM_CHECKS;
	ASSERT_TRUE(uORB::Publication<vehicle_command_s> {ORB_ID(vehicle_command)}.publish(next));
	ASSERT_TRUE(waitFor([&] {
		if (!acks.update(&ack))
		{
			return false;
		}

		EXPECT_NE(ack.command, vehicle_command_s::VEHICLE_CMD_DO_REPOSITION);
		return ack.command == next.command;
	}));
}

INSTANTIATE_TEST_SUITE_P(Pilot, ExecutorCommandTest, testing::Values(CommandPair::Scenario::Hold,
			 CommandPair::Scenario::Switch, CommandPair::Scenario::Reselect, CommandPair::Scenario::Gimbal));

TEST(ExecutorResetTest, DisarmInvalidatesRequestsFromTheSameExecutor)
{
	// GIVEN: a mode and its executor
	param_control_autosave(false);
	uORB::Publication<register_ext_component_request_s> requests{ORB_ID(register_ext_component_request)};
	uORB::Subscription replies{ORB_ID(register_ext_component_reply)};
	register_ext_component_request_s request{};
	request.timestamp = hrt_absolute_time();
	request.request_id = request.timestamp;
	snprintf(request.name, sizeof(request.name), "executor");
	request.register_arming_check = true;
	request.register_mode = true;
	request.register_mode_executor = true;
	ASSERT_TRUE(requests.publish(request));

	// Subscribe to this request, not the last one from a preceding test.
	ExternalChecks checks;
	ModeManagement manager{checks};
	ModeManagement::UpdateRequest update{};
	manager.update(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, false, true,
		       vehicle_status_s::NAVIGATION_STATE_POSCTL, vehicle_status_s::NAVIGATION_STATE_POSCTL, hrt_absolute_time(), update);
	register_ext_component_reply_s reply{};

	while (replies.update(&reply) && reply.request_id != request.request_id) {}

	ASSERT_EQ(reply.request_id, request.request_id);
	ASSERT_TRUE(reply.success);
	manager.onUserIntendedNavStateChange(ModeChangeSource::User, reply.mode_id);
	EXPECT_TRUE(manager.takeExecutorReset());
	EXPECT_FALSE(manager.takeExecutorReset());

	// WHEN: the pilot disarms, and PX4 restores the same executor's mode
	EXPECT_EQ(manager.onDisarm(vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER), reply.mode_id);

	// THEN: the executor keeps control but loses its outstanding requests
	EXPECT_EQ(manager.modeExecutorInCharge(), reply.mode_executor_id);
	EXPECT_TRUE(manager.takeExecutorReset());
	EXPECT_FALSE(manager.takeExecutorReset());
}
