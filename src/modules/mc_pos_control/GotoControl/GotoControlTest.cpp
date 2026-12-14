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

#include "GotoControl.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/goto_setpoint.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_constraints.h>
#include <uORB/topics/vehicle_local_position.h>

using namespace matrix;

class GotoControlTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		_goto_control.setParamMpcAccHor(3.f);
		_goto_control.setParamMpcAccDownMax(3.f);
		_goto_control.setParamMpcAccUpMax(4.f);
		_goto_control.setParamMpcJerkAuto(4.f);
		_goto_control.setParamMpcXyCruise(5.f);
		_goto_control.setParamMpcXyErrMax(2.f);
		_goto_control.setParamMpcXyVelMax(12.f);
		_goto_control.setParamMpcYawrautoMax(45.f);
		_goto_control.setParamMpcYawrautoAcc(20.f);
		_goto_control.setParamMpcZVAutoDn(1.5f);
		_goto_control.setParamMpcZVAutoUp(3.f);
	}

	void publishGotoSetpoint(const Vector3f &position, float heading = NAN)
	{
		goto_setpoint_s goto_setpoint{};
		position.copyTo(goto_setpoint.position);
		goto_setpoint.flag_control_heading = PX4_ISFINITE(heading);
		goto_setpoint.heading = heading;
		goto_setpoint.timestamp = hrt_absolute_time();
		_goto_setpoint_pub.publish(goto_setpoint);
	}

	// Runs one controller cycle and returns the trajectory setpoint it published
	trajectory_setpoint_s step(const Vector3f &position, float heading, float weathervane_yawrate = NAN,
				   const Vector3f &velocity = Vector3f())
	{
		EXPECT_TRUE(_goto_control.checkForSetpoint(hrt_absolute_time(), true));
		_goto_control.update(_dt, position, velocity, Vector3f(), heading, _local_position, weathervane_yawrate);

		trajectory_setpoint_s trajectory_setpoint{};
		EXPECT_TRUE(_trajectory_setpoint_sub.update(&trajectory_setpoint));
		return trajectory_setpoint;
	}

	GotoControl _goto_control;
	vehicle_local_position_s _local_position{};
	const float _dt{0.02f};

	uORB::Publication<goto_setpoint_s> _goto_setpoint_pub{ORB_ID(goto_setpoint)};
	uORB::Subscription _trajectory_setpoint_sub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription _vehicle_constraints_sub{ORB_ID(vehicle_constraints)};
};

TEST_F(GotoControlTest, PositionResetMovesSetpointWithVehicle)
{
	const Vector3f position(0.f, 0.f, -10.f);
	publishGotoSetpoint(position);

	for (int i = 0; i < 10; i++) {
		step(position, 0.f);
	}

	// EKF xy and z reset: the estimate jumps, the vehicle does not move
	const Vector3f position_after_reset(5.f, -3.f, -12.f);
	_local_position.xy_reset_counter++;
	_local_position.z_reset_counter++;
	const trajectory_setpoint_s setpoint = step(position_after_reset, 0.f);

	// The setpoint follows the new estimate instead of keeping the pre-reset coordinates
	EXPECT_NEAR(setpoint.position[0], position_after_reset(0), 0.1f);
	EXPECT_NEAR(setpoint.position[1], position_after_reset(1), 0.1f);
	EXPECT_NEAR(setpoint.position[2], position_after_reset(2), 0.1f);
}

TEST_F(GotoControlTest, VelocityResetMovesSetpointWithVehicle)
{
	const Vector3f position(0.f, 0.f, -10.f);
	publishGotoSetpoint(position);

	for (int i = 0; i < 10; i++) {
		step(position, 0.f);
	}

	// EKF vxy and vz reset: the velocity estimate jumps
	const Vector3f velocity_after_reset(2.f, -1.f, 0.5f);
	_local_position.vxy_reset_counter++;
	_local_position.vz_reset_counter++;
	const trajectory_setpoint_s setpoint = step(position, 0.f, NAN, velocity_after_reset);

	// The velocity setpoint starts from the new estimate, then decelerates smoothly
	EXPECT_NEAR(setpoint.velocity[0], velocity_after_reset(0), 0.2f);
	EXPECT_NEAR(setpoint.velocity[1], velocity_after_reset(1), 0.2f);
	EXPECT_NEAR(setpoint.velocity[2], velocity_after_reset(2), 0.2f);
}

TEST_F(GotoControlTest, HeadingResetShiftsHeadingSmoother)
{
	const Vector3f position(0.f, 0.f, -10.f);
	publishGotoSetpoint(position, 0.f);

	for (int i = 0; i < 10; i++) {
		step(position, 0.f);
	}

	_local_position.heading_reset_counter++;
	_local_position.delta_heading = 0.5f;
	const trajectory_setpoint_s setpoint = step(position, 0.5f);

	// The heading setpoint starts at the shifted heading, then turns back smoothly
	EXPECT_NEAR(setpoint.yaw, 0.5f, 0.02f);
}

TEST_F(GotoControlTest, WeathervaneWithoutHeading)
{
	const Vector3f position(0.f, 0.f, -10.f);
	publishGotoSetpoint(position);

	const trajectory_setpoint_s setpoint = step(position, 0.f, 0.2f);
	EXPECT_FALSE(PX4_ISFINITE(setpoint.yaw));
	EXPECT_FLOAT_EQ(setpoint.yawspeed, 0.2f);

	// Without weathervane the heading is left to the position controller
	const trajectory_setpoint_s setpoint_no_wv = step(position, 0.f);
	EXPECT_FALSE(PX4_ISFINITE(setpoint_no_wv.yaw));
	EXPECT_FALSE(PX4_ISFINITE(setpoint_no_wv.yawspeed));
}

TEST_F(GotoControlTest, WantsTakeoffWhenClimbing)
{
	const Vector3f position_on_ground(0.f, 0.f, 0.f);

	publishGotoSetpoint(position_on_ground);
	step(position_on_ground, 0.f);
	vehicle_constraints_s constraints{};
	ASSERT_TRUE(_vehicle_constraints_sub.update(&constraints));
	EXPECT_FALSE(constraints.want_takeoff);

	publishGotoSetpoint(Vector3f(0.f, 0.f, -10.f));
	step(position_on_ground, 0.f);
	ASSERT_TRUE(_vehicle_constraints_sub.update(&constraints));
	EXPECT_TRUE(constraints.want_takeoff);
}
