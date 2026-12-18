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
 * Functional test for RoverSticks: MAN_DEADZONE reaches every stick and RO_STICK_MAP assigns them to the rover motion.
 */

#include <gtest/gtest.h>

#include "RoverSticks.hpp"

#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/manual_control_setpoint.h>

namespace
{
constexpr float kDeadzone = 0.1f;
constexpr int32_t kStickMapMode2 = 2;
constexpr int32_t kStickMapMode3 = 3;

// Makes the parameter update callable, which the modules trigger through their parent
class TestSticks : public RoverSticks
{
public:
	TestSticks() : RoverSticks(nullptr) {}
	using ModuleParams::updateParams;
};

class RoverSticksTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// Disable autosaving parameters to avoid a busy loop in param_set()
		param_control_autosave(false);
		param_set(param_find("MAN_DEADZONE"), &kDeadzone);
		setStickMap(kStickMapMode2);
	}

protected:
	void setStickMap(int32_t stick_map)
	{
		param_set(param_find("RO_STICK_MAP"), &stick_map);
		_sticks.updateParams();
	}

	void publishSticks(float roll, float pitch, float yaw, float throttle)
	{
		manual_control_setpoint_s manual_control_setpoint{};
		manual_control_setpoint.timestamp = hrt_absolute_time();
		manual_control_setpoint.valid = true;
		manual_control_setpoint.roll = roll;
		manual_control_setpoint.pitch = pitch;
		manual_control_setpoint.yaw = yaw;
		manual_control_setpoint.throttle = throttle;
		_manual_control_setpoint_pub.publish(manual_control_setpoint);
		_sticks.checkAndUpdateStickInputs();
	}

	TestSticks _sticks;

private:
	uORB::Publication<manual_control_setpoint_s> _manual_control_setpoint_pub{ORB_ID(manual_control_setpoint)};
};
} // namespace

TEST_F(RoverSticksTest, sticksInsideDeadzoneReadZero)
{
	// GIVEN: every stick slightly off center, inside MAN_DEADZONE
	publishSticks(0.05f, -0.05f, 0.05f, -0.05f);

	// WHEN: the sticks are assigned to the rover motion
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();

	// THEN: no stick commands any motion, so the manual modes hold the heading
	EXPECT_FLOAT_EQ(sticks.forward, 0.f);
	EXPECT_FLOAT_EQ(sticks.lateral, 0.f);
	EXPECT_FLOAT_EQ(sticks.yaw, 0.f);
	EXPECT_FLOAT_EQ(_sticks.getTankLeft(), 0.f);
	EXPECT_FLOAT_EQ(_sticks.getTankRight(), 0.f);
}

TEST_F(RoverSticksTest, sticksOutsideDeadzoneRescaled)
{
	// GIVEN: every stick at 0.55, halfway between the deadzone edge and full deflection
	publishSticks(0.55f, 0.55f, -0.55f, -0.55f);

	// WHEN: the sticks are assigned to the rover motion
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();

	// THEN: the deadzone is cut out and the rest of the stick range rescaled to [-1, 1], with mode 2 assigning
	// pitch to forward, roll to lateral and yaw to yaw
	EXPECT_NEAR(sticks.forward, 0.5f, 1e-5f);
	EXPECT_NEAR(sticks.lateral, 0.5f, 1e-5f);
	EXPECT_NEAR(sticks.yaw, -0.5f, 1e-5f);
	EXPECT_NEAR(_sticks.getTankLeft(), -0.5f, 1e-5f);
	EXPECT_NEAR(_sticks.getTankRight(), 0.5f, 1e-5f);
}

TEST_F(RoverSticksTest, invalidInputReadsZero)
{
	// GIVEN: sticks fully deflected
	publishSticks(1.f, 1.f, 1.f, 1.f);

	// WHEN: the manual control input becomes invalid
	manual_control_setpoint_s manual_control_setpoint{};
	manual_control_setpoint.timestamp = hrt_absolute_time();
	manual_control_setpoint.valid = false;
	manual_control_setpoint.pitch = 1.f;
	uORB::Publication<manual_control_setpoint_s> manual_control_setpoint_pub{ORB_ID(manual_control_setpoint)};
	manual_control_setpoint_pub.publish(manual_control_setpoint);
	_sticks.checkAndUpdateStickInputs();

	// THEN: the rover gets no motion command
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();
	EXPECT_FLOAT_EQ(sticks.forward, 0.f);
	EXPECT_FLOAT_EQ(sticks.yaw, 0.f);
}

TEST_F(RoverSticksTest, stickMapParameterSelectsMapping)
{
	// GIVEN: RO_STICK_MAP set to mode 3 and the left vertical (throttle) and right horizontal (roll) sticks deflected
	setStickMap(kStickMapMode3);
	publishSticks(0.55f, 0.f, 0.f, 0.55f);

	// WHEN: the sticks are assigned to the rover motion
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();

	// THEN: mode 3 drives forward with the left vertical stick and turns with the right horizontal stick
	EXPECT_NEAR(sticks.forward, 0.5f, 1e-5f);
	EXPECT_FLOAT_EQ(sticks.lateral, 0.f);
	EXPECT_NEAR(sticks.yaw, 0.5f, 1e-5f);
}
