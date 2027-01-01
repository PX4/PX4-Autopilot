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
 * @file test_output_angles.cpp
 *
 * Output angle of a world-locked yaw axis where the vehicle's yaw or the setpoint
 * wraps at +-180 deg, and at the end of the axis' range.
 */

#include <gtest/gtest.h>

#include <drivers/drv_hrt.h>
#include <matrix/math.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_attitude.h>

#include "output.h"

using namespace gimbal;

namespace
{
constexpr float TOLERANCE_DEG = 0.01f;

class TestOutput : public OutputBase
{
public:
	explicit TestOutput(const Parameters &parameters) : OutputBase(parameters) {}

	void update(const ControlData &control_data, bool new_setpoints, uint8_t &gimbal_device_id) override
	{
		const hrt_abstime now = hrt_absolute_time();

		if (new_setpoints) {
			_set_angle_setpoints(control_data);
		}

		_calculate_angle_output(now);
		_last_update = now;
	}

	void print_status() const override {}

	float yawOutputDeg() const { return math::degrees(_angle_outputs[2]); }
};
}

class OutputAnglesTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		_parameters.mnt_do_stab = MntDoStabilize::YAW_LOCK;
		_parameters.mnt_rc_in_mode = 1;
		_parameters.mnt_range_roll = 360.f;
		_parameters.mnt_min_pitch = -90.f;
		_parameters.mnt_max_pitch = 90.f;
		_parameters.mnt_range_yaw = 720.f;
		_parameters.mnt_tau = 0.f;
	}

	void vehicleYaw(float yaw_deg)
	{
		vehicle_attitude_s attitude{};
		attitude.timestamp = hrt_absolute_time();
		matrix::Quatf(matrix::Eulerf(0.f, 0.f, math::radians(yaw_deg))).copyTo(attitude.q);
		_attitude_pub.publish(attitude);
	}

	static ControlData worldYaw(float yaw_deg)
	{
		ControlData control_data{};
		control_data.type = ControlData::Type::Angle;
		matrix::Quatf(matrix::Eulerf(0.f, 0.f, math::radians(yaw_deg))).copyTo(control_data.type_data.angle.q);

		for (int i = 0; i < 3; ++i) {
			control_data.type_data.angle.angular_velocity[i] = NAN;
			control_data.type_data.angle.frames[i] = ControlData::TypeData::TypeAngle::Frame::AngleBodyFrame;
		}

		control_data.type_data.angle.frames[2] = ControlData::TypeData::TypeAngle::Frame::AngleAbsoluteFrame;
		return control_data;
	}

	static ControlData yawRate(float yaw_rate_deg_s)
	{
		ControlData control_data{};
		control_data.type = ControlData::Type::Angle;

		for (int i = 0; i < 4; ++i) {
			control_data.type_data.angle.q[i] = NAN;
		}

		for (int i = 0; i < 3; ++i) {
			control_data.type_data.angle.angular_velocity[i] = 0.f;
			control_data.type_data.angle.frames[i] = ControlData::TypeData::TypeAngle::Frame::AngularRate;
		}

		control_data.type_data.angle.angular_velocity[2] = math::radians(yaw_rate_deg_s);

		return control_data;
	}

	static ControlData holdWithRates() { return yawRate(0.f); }

	static void update(TestOutput &output, const ControlData &control_data)
	{
		uint8_t gimbal_device_id = 0;
		output.set_stabilize(false, false, true);
		output.update(control_data, true, gimbal_device_id);
	}

	Parameters _parameters{};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude)};
};

TEST_F(OutputAnglesTest, WorldLockedYawIsSetpointMinusVehicleYaw)
{
	TestOutput output(_parameters);

	vehicleYaw(30.f);
	update(output, worldYaw(50.f));
	EXPECT_NEAR(output.yawOutputDeg(), 20.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, VehicleYawWrapDoesNotTurnTheGimbal)
{
	TestOutput output(_parameters);

	vehicleYaw(178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);

	vehicleYaw(-178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -8.f, TOLERANCE_DEG);

	vehicleYaw(178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, SetpointYawWrapDoesNotTurnTheGimbal)
{
	TestOutput output(_parameters);

	vehicleYaw(170.f);
	update(output, worldYaw(178.f));
	EXPECT_NEAR(output.yawOutputDeg(), 8.f, TOLERANCE_DEG);

	update(output, worldYaw(-178.f));
	EXPECT_NEAR(output.yawOutputDeg(), 12.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, VehicleYawWrapDoesNotTurnTheGimbalWithDefaultRange)
{
	_parameters.mnt_range_yaw = 360.f;
	TestOutput output(_parameters);

	vehicleYaw(178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);

	vehicleYaw(-178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -8.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, VehicleYawWrapDoesNotTurnTheGimbalHeldByRates)
{
	TestOutput output(_parameters);

	vehicleYaw(178.f);
	update(output, worldYaw(174.f));
	update(output, holdWithRates());
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);

	vehicleYaw(-178.f);
	update(output, holdWithRates());
	EXPECT_NEAR(output.yawOutputDeg(), -8.f, TOLERANCE_DEG);

	vehicleYaw(178.f);
	update(output, holdWithRates());
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, GoesPastHalfATurnWhereTheRangeAllows)
{
	TestOutput output(_parameters);

	vehicleYaw(0.f);
	update(output, worldYaw(0.f));
	update(output, holdWithRates());

	for (int turned_deg = 25; turned_deg <= 350; turned_deg += 25) {
		vehicleYaw(math::degrees(matrix::wrap_pi(math::radians(static_cast<float>(-turned_deg)))));
		update(output, holdWithRates());
		EXPECT_NEAR(output.yawOutputDeg(), static_cast<float>(turned_deg), TOLERANCE_DEG);
	}
}

TEST_F(OutputAnglesTest, TurnsBackAWholeTurnWellPastTheRangeEnd)
{
	TestOutput output(_parameters);

	for (int turned_deg = 0; turned_deg <= 350; turned_deg += 25) {
		vehicleYaw(math::degrees(matrix::wrap_pi(math::radians(static_cast<float>(-turned_deg)))));
		update(output, worldYaw(0.f));
	}

	EXPECT_NEAR(output.yawOutputDeg(), 350.f, TOLERANCE_DEG);

	vehicleYaw(-5.f); // 365 deg turned
	update(output, worldYaw(0.f));
	EXPECT_NEAR(output.yawOutputDeg(), 360.f, TOLERANCE_DEG);

	vehicleYaw(-20.f); // 380 deg turned
	update(output, worldYaw(0.f));
	EXPECT_NEAR(output.yawOutputDeg(), 20.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, TurnsBackThroughTheFrontWithDefaultRange)
{
	_parameters.mnt_range_yaw = 360.f;
	TestOutput output(_parameters);

	vehicleYaw(160.f);
	update(output, worldYaw(0.f));
	EXPECT_NEAR(output.yawOutputDeg(), -160.f, TOLERANCE_DEG);

	vehicleYaw(-160.f);
	update(output, worldYaw(0.f));
	EXPECT_NEAR(output.yawOutputDeg(), 160.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, HoldsTheRangeEndWhileJustPastIt)
{
	_parameters.mnt_range_yaw = 360.f;
	TestOutput output(_parameters);

	vehicleYaw(-79.f);
	update(output, worldYaw(100.f));
	EXPECT_NEAR(output.yawOutputDeg(), 179.f, TOLERANCE_DEG);

	for (const float vehicle_yaw_deg : {-80.5f, -79.5f, -81.f, -79.f, -82.f}) {
		vehicleYaw(vehicle_yaw_deg);
		update(output, worldYaw(100.f));
		EXPECT_NEAR(output.yawOutputDeg(), math::min(100.f - vehicle_yaw_deg, 180.f), TOLERANCE_DEG);
	}
}

TEST_F(OutputAnglesTest, RateSteeringStopsAtTheRangeEnd)
{
	_parameters.mnt_range_yaw = 360.f;
	TestOutput output(_parameters);

	vehicleYaw(0.f);
	update(output, worldYaw(179.99f));

	for (int i = 0; i < 20; ++i) {
		vehicleYaw(i % 2 == 0 ? 0.01f : -0.01f);
		update(output, yawRate(20.f));
	}

	EXPECT_NEAR(output.yawOutputDeg(), 180.f, TOLERANCE_DEG);
}

TEST_F(OutputAnglesTest, AngleInputModeKeepsYawWithinHalfATurn)
{
	_parameters.mnt_rc_in_mode = 0;
	TestOutput output(_parameters);

	vehicleYaw(178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -4.f, TOLERANCE_DEG);

	vehicleYaw(-178.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -8.f, TOLERANCE_DEG);

	vehicleYaw(-10.f);
	update(output, worldYaw(174.f));
	EXPECT_NEAR(output.yawOutputDeg(), -176.f, TOLERANCE_DEG);
}
