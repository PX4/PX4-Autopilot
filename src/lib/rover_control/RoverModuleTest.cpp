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
 * Functional test for RoverModule: which drive mode runs and which controllers of the cascade are enabled for the
 * navigation state and control mode, shared by the Ackermann, differential and mecanum rover modules.
 */

#include <gtest/gtest.h>

#include "RoverModule.hpp"

#include <atomic>
#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_angular_velocity.h>

using namespace time_literals;

namespace
{

// Stop the work queue manager at the end so the process exits instead of timing out
class RoverModuleTestEnvironment : public ::testing::Environment
{
public:
	void TearDown() override { px4::WorkQueueManagerStop(); }
};

const auto *global_env = ::testing::AddGlobalTestEnvironment(new RoverModuleTestEnvironment());

class StubController : public RoverControllerWorkItem
{
public:
	explicit StubController(const char *name) : RoverControllerWorkItem(name, ORB_ID(vehicle_angular_velocity), 10_ms) {}

	void reset() override { ++resets; }

	std::atomic<int> resets{0};

private:
	void runController(float) override {}
};

class StubActControl : public RoverActControlWorkItem
{
public:
	StubActControl() : RoverActControlWorkItem("test_rover_act_control", ORB_ID(vehicle_angular_velocity), 10_ms) {}

	void reset() override {}

	std::atomic<int> updates{0};
	std::atomic<int> stops{0};

private:
	void updateActControl(float) override { ++updates; }
	void stopVehicle() override { ++stops; }
};

class StubManualMode : public RoverManualModeInterface
{
public:
	void manual() override {}
	void manualParking() override {}
	void acro() override {}
	void stab() override { ++stab_runs; }
	void position() override { ++position_runs; }
	void reset() override { ++resets; }

	std::atomic<int> stab_runs{0};
	std::atomic<int> position_runs{0};
	std::atomic<int> resets{0};
};

class StubAutoMode : public RoverAutoModeInterface
{
public:
	void autoControl() override {}
	void guidedCourse() override {}
	void setCourseSpeed(float speed) override { course_speed = speed; }
	void reset() override { ++resets; }

	std::atomic<float> course_speed{NAN};
	std::atomic<int> resets{0};
};

class StubOffboardMode : public RoverOffboardModeInterface
{
public:
	void offboardControl() override {}
};

int noCommand(int, char **) { return 0; }
int noUsage(const char *) { return 0; }

class TestRoverModule : public RoverModule
{
public:
	static Descriptor desc;

	TestRoverModule() : RoverModule("test_rover_module", desc, {pos, speed, att, rate, act}, {manual, auto_mode, offboard}) {}

	StubController pos{"test_rover_pos_control"};
	StubController speed{"test_rover_speed_control"};
	StubController att{"test_rover_att_control"};
	StubController rate{"test_rover_rate_control"};
	StubActControl act;
	StubManualMode manual;
	StubAutoMode auto_mode;
	StubOffboardMode offboard;
};

ModuleBase::Descriptor TestRoverModule::desc{noCommand, noCommand, noUsage};

class RoverModuleTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		static bool wq_manager_started = false;

		if (!wq_manager_started) {
			// The gtest harness starts no platform threads, the hrt callout worker must exist before the work queues run
			hrt_init();
			hrt_work_queue_init();
			ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
			wq_manager_started = true;
		}

		const hrt_abstime wq_wait_start = hrt_absolute_time();

		while (px4::WorkQueueFindOrCreate(px4::wq_configurations::nav_and_controllers) == nullptr) {
			ASSERT_LT(hrt_elapsed_time(&wq_wait_start), 10_s) << "work queue manager did not start";
			px4_usleep(10_ms);
		}

		// Keep the module alive for the whole process: a work queue is destroyed when its last item detaches,
		// which would race the next test's construction against the dying queue
		static TestRoverModule *module = []() {
			TestRoverModule *new_module = new TestRoverModule();
			EXPECT_TRUE(new_module->init());
			return new_module;
		}();
		_module = module;
	}

protected:
	// Drive in Stabilized: the rate and attitude controllers run, the position and speed controllers do not
	void publishState(bool armed, uint8_t nav_state)
	{
		vehicle_status_s vehicle_status{};
		vehicle_status.timestamp = hrt_absolute_time();
		vehicle_status.nav_state = nav_state;
		_vehicle_status_pub.publish(vehicle_status);

		vehicle_control_mode_s vehicle_control_mode{};
		vehicle_control_mode.timestamp = hrt_absolute_time();
		vehicle_control_mode.flag_armed = armed;
		vehicle_control_mode.flag_control_rates_enabled = true;
		vehicle_control_mode.flag_control_attitude_enabled = true;
		vehicle_control_mode.flag_control_allocation_enabled = true;
		_vehicle_control_mode_pub.publish(vehicle_control_mode);

		settle();
	}

	void publishTrigger()
	{
		vehicle_angular_velocity_s angular_velocity{};
		angular_velocity.timestamp = hrt_absolute_time();
		_trigger_pub.publish(angular_velocity);
		settle();
	}

	// Let the module run a few of its 50 Hz cycles
	static void settle() { px4_usleep(100_ms); }

	TestRoverModule *_module{nullptr};
	uORB::Publication<vehicle_status_s> _vehicle_status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_control_mode_s> _vehicle_control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_angular_velocity_s> _trigger_pub{ORB_ID(vehicle_angular_velocity)};
};

} // namespace

TEST_F(RoverModuleTest, armedStabilizedRunsTheModeAndItsControllers)
{
	// GIVEN: an armed rover
	// WHEN: it drives in Stabilized
	publishState(true, vehicle_status_s::NAVIGATION_STATE_STAB);
	const int stab_runs = _module->manual.stab_runs;
	const int act_updates = _module->act.updates;
	settle();
	publishTrigger();

	// THEN: the Stabilized mode runs, and only the controllers its control mode flags ask for are enabled
	EXPECT_GT(_module->manual.stab_runs, stab_runs);
	EXPECT_EQ(_module->manual.position_runs, 0);
	EXPECT_FALSE(_module->pos.enabled());
	EXPECT_FALSE(_module->speed.enabled());
	EXPECT_TRUE(_module->att.enabled());
	EXPECT_TRUE(_module->rate.enabled());
	EXPECT_TRUE(_module->act.enabled());
	EXPECT_GT(_module->act.updates, act_updates);
}

TEST_F(RoverModuleTest, disarmedRoverOnlyStops)
{
	// GIVEN: a rover in Stabilized
	publishState(true, vehicle_status_s::NAVIGATION_STATE_STAB);

	// WHEN: it is disarmed
	publishState(false, vehicle_status_s::NAVIGATION_STATE_STAB);
	const int stab_runs = _module->manual.stab_runs;
	const int act_updates = _module->act.updates;
	const int act_stops = _module->act.stops;
	publishTrigger();

	// THEN: no mode runs, and only the actuator controller is enabled, to publish the stop outputs
	EXPECT_EQ(_module->manual.stab_runs, stab_runs);
	EXPECT_FALSE(_module->att.enabled());
	EXPECT_FALSE(_module->rate.enabled());
	EXPECT_TRUE(_module->act.enabled());
	EXPECT_EQ(_module->act.updates, act_updates);
	EXPECT_GT(_module->act.stops, act_stops);
}

TEST_F(RoverModuleTest, unsupportedNavigationStateStops)
{
	// GIVEN: an armed rover
	// WHEN: the navigation state is one no rover mode supports
	publishState(true, vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF);
	const int act_updates = _module->act.updates;
	const int act_stops = _module->act.stops;
	publishTrigger();

	// THEN: the rover stops instead of following old setpoints
	EXPECT_FALSE(_module->rate.enabled());
	EXPECT_EQ(_module->act.updates, act_updates);
	EXPECT_GT(_module->act.stops, act_stops);
}

TEST_F(RoverModuleTest, modeChangeResetsTheModes)
{
	// GIVEN: an armed rover in Stabilized
	publishState(true, vehicle_status_s::NAVIGATION_STATE_STAB);
	const int manual_resets = _module->manual.resets;
	const int auto_resets = _module->auto_mode.resets;

	// WHEN: it switches to Position
	publishState(true, vehicle_status_s::NAVIGATION_STATE_POSCTL);

	// THEN: the modes start fresh and Position runs
	EXPECT_GT(_module->manual.resets, manual_resets);
	EXPECT_GT(_module->auto_mode.resets, auto_resets);
	EXPECT_GT(_module->manual.position_runs, 0);
}

TEST_F(RoverModuleTest, changeSpeedCommandSetsTheGuidedCourseSpeed)
{
	// GIVEN: an armed rover in Guided Course
	publishState(true, vehicle_status_s::NAVIGATION_STATE_GUIDED_COURSE);

	// WHEN: a DO_CHANGE_SPEED command arrives
	constexpr float kCourseSpeed = 3.f; // [m/s]
	vehicle_command_s vehicle_command{};
	vehicle_command.timestamp = hrt_absolute_time();
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_CHANGE_SPEED;
	vehicle_command.param2 = kCourseSpeed;
	_vehicle_command_pub.publish(vehicle_command);
	settle();

	// THEN: Guided Course drives at the commanded speed
	EXPECT_FLOAT_EQ(_module->auto_mode.course_speed, kCourseSpeed);
}
