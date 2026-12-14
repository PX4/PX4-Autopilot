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
 * Functional test for RoverStickYaw: the heading is held only once the filtered yaw rate command has decayed to zero.
 */

#include <gtest/gtest.h>

#include "RoverStickYaw.hpp"

#include <lib/parameters/param.h>

namespace
{
constexpr float kYawRateLimit = 90.f; // [deg/s]
constexpr float kTimeConstant = 0.08f; // [s]
constexpr float kReleaseYaw = 1.f; // [rad]
constexpr float kStoppedYaw = 1.5f; // [rad]
constexpr int kMaxSteps = 100000;
// The test loop runs faster than the minimum time step of RoverStickYaw, so every call advances it by this much
constexpr float kTestDt = 0.001f; // [s]
// Below 1 % of the release rate the exponential decay takes about 4.6 time constants
constexpr float kMaxLockTimeConstants = 6.f;

// Makes the parameter update callable, which the modules trigger through their parent
class TestStickYaw : public RoverStickYaw
{
public:
	TestStickYaw() : RoverStickYaw(nullptr) {}
	using RoverStickYaw::updateParams;
};

class RoverStickYawTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// Disable autosaving parameters to avoid a busy loop in param_set()
		param_control_autosave(false);
		const float no_expo = 0.f;
		param_set(param_find("RO_YAW_RATE_LIM"), &kYawRateLimit);
		param_set(param_find("RO_YAW_EXPO"), &no_expo);
		param_set(param_find("RO_YAW_SUPEXPO"), &no_expo);
		setTimeConstant(kTimeConstant);
	}

protected:
	void setTimeConstant(float time_constant)
	{
		param_set(param_find("RO_YAW_STICK_TAU"), &time_constant);
		_stick_yaw.updateParams();
		_stick_yaw.reset();
	}

	// Turns at full stick until the filtered command has settled
	void turnAtFullStick()
	{
		for (int i = 0; i < 1000; i++) {
			_stick_yaw.generateYawSetpoint(_yaw_rate_setpoint, _yaw_setpoint, 1.f, kReleaseYaw);
		}
	}

	TestStickYaw _stick_yaw;
	float _yaw_rate_setpoint{0.f};
	float _yaw_setpoint{NAN};
};
} // namespace

TEST_F(RoverStickYawTest, turningCommandsTheYawRate)
{
	// GIVEN: a rover holding no heading
	// WHEN: the yaw stick is held at full deflection
	turnAtFullStick();

	// THEN: the rover turns at the yaw rate limit without holding a heading
	EXPECT_NEAR(_yaw_rate_setpoint, math::radians(kYawRateLimit), 1e-3f);
	EXPECT_FALSE(PX4_ISFINITE(_yaw_setpoint));
}

TEST_F(RoverStickYawTest, releaseHoldsHeadingOnceTurnStopped)
{
	// GIVEN: a rover turning at full stick
	turnAtFullStick();

	// WHEN: the yaw stick is released
	_stick_yaw.generateYawSetpoint(_yaw_rate_setpoint, _yaw_setpoint, 0.f, kReleaseYaw);

	// THEN: the turn slows down first instead of holding the heading at the release
	EXPECT_GT(_yaw_rate_setpoint, 0.f);
	EXPECT_FALSE(PX4_ISFINITE(_yaw_setpoint));

	// WHEN: the command has decayed while the rover turned on to its stopping heading
	int steps = 0;

	while (!PX4_ISFINITE(_yaw_setpoint) && steps++ < kMaxSteps) {
		_stick_yaw.generateYawSetpoint(_yaw_rate_setpoint, _yaw_setpoint, 0.f, kStoppedYaw);
	}

	// THEN: the heading where the rover stopped is held
	EXPECT_FLOAT_EQ(_yaw_setpoint, kStoppedYaw);
	EXPECT_LE(fabsf(_yaw_rate_setpoint), FLT_EPSILON);
}

TEST_F(RoverStickYawTest, headingHeldSoonAfterTurnStopped)
{
	// GIVEN: a rover turning at full stick
	turnAtFullStick();

	// WHEN: the yaw stick is released and the turn decays
	int steps = 0;

	while (!PX4_ISFINITE(_yaw_setpoint) && steps++ < kMaxSteps) {
		_stick_yaw.generateYawSetpoint(_yaw_rate_setpoint, _yaw_setpoint, 0.f, kStoppedYaw);
	}

	// THEN: the heading is held once the turn has effectively stopped, not only when the filter output reaches zero
	EXPECT_TRUE(PX4_ISFINITE(_yaw_setpoint));
	EXPECT_LE(steps * kTestDt, kMaxLockTimeConstants * kTimeConstant);
}

TEST_F(RoverStickYawTest, zeroTimeConstantHoldsHeadingAtRelease)
{
	// GIVEN: the stick filter disabled and a rover turning at full stick
	setTimeConstant(0.f);
	turnAtFullStick();

	// WHEN: the yaw stick is released
	_stick_yaw.generateYawSetpoint(_yaw_rate_setpoint, _yaw_setpoint, 0.f, kReleaseYaw);

	// THEN: the heading at the release is held right away
	EXPECT_FLOAT_EQ(_yaw_rate_setpoint, 0.f);
	EXPECT_FLOAT_EQ(_yaw_setpoint, kReleaseYaw);
}
