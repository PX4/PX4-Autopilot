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

#include "FixedwingRateControl.hpp"

#include <hrt_work.h>
#include <memory>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>

using matrix::Vector3f;

class FixedwingRateControlTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		hrt_init();
		hrt_work_queue_init();
		ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
		_controller = std::make_unique<FixedwingRateControl>(true);
	}

	static void TearDownTestSuite()
	{
		_controller.reset();
		px4::WorkQueueManagerStop();
	}

	void SetUp() override
	{
		ASSERT_TRUE(_motors.advertise());
		ASSERT_TRUE(_surfaces.advertise());
		ASSERT_EQ(_motors.get_instance(), 0);
		ASSERT_EQ(_surfaces.get_instance(), 1);

		_controller->_vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
		_controller->_vehicle_status.is_vtol = true;
		_controller->_vehicle_status.is_vtol_tailsitter = true;
		_controller->_vcontrol_mode.flag_control_rates_enabled = true;
		_controller->_landed = false;
		_controller->_param_vt_fw_difthr_en = 0;
		_controller->_rate_control.resetIntegral();
	}

	using DifferentialThrust = FixedwingRateControl::VTOLFixedWingDifferentialThrustEnabledBit;

	void enableDifferentialThrust(DifferentialThrust axis)
	{
		_controller->_param_vt_fw_difthr_en = static_cast<int32_t>(axis);
	}

	void useStandardVtol() { _controller->_vehicle_status.is_vtol_tailsitter = false; }

	// Apply the same error on all three fixed-wing axes with zero measured rates.
	// The residuals are in the allocator's body frame.
	rate_ctrl_status_s runCycle(float error, const Vector3f &surfaces, const Vector3f &motors = {})
	{
		control_allocator_status_s status{};
		motors.copyTo(status.unallocated_torque);
		status.torque_setpoint_achieved = matrix::isEqual(motors, Vector3f{});
		EXPECT_TRUE(_motors.publish(status));
		surfaces.copyTo(status.unallocated_torque);
		status.torque_setpoint_achieved = matrix::isEqual(surfaces, Vector3f{});
		EXPECT_TRUE(_surfaces.publish(status));

		_controller->_rates_sp.roll = error;
		_controller->_rates_sp.pitch = error;
		_controller->_rates_sp.yaw = _controller->_vehicle_status.is_vtol_tailsitter ? -error : error;

		vehicle_angular_velocity_s gyro{};
		gyro.timestamp_sample = _controller->_last_run + 10_ms;
		EXPECT_TRUE(_gyro.publish(gyro));

		// Drive one step synchronously, without registering the gyro callback.
		_controller->Run();
		_controller->ScheduleClear();
		rate_ctrl_status_s result{};
		_controller->_rate_control.getRateControlStatus(result);
		return result;
	}

private:
	inline static std::unique_ptr<FixedwingRateControl> _controller;
	uORB::PublicationMulti<control_allocator_status_s> _motors{ORB_ID(control_allocator_status)};
	uORB::PublicationMulti<control_allocator_status_s> _surfaces{ORB_ID(control_allocator_status)};
	uORB::Publication<vehicle_angular_velocity_s> _gyro{ORB_ID(vehicle_angular_velocity)};
};

TEST_F(FixedwingRateControlTest, TailsitterBodyXLimitsYawOnly)
{
	const auto result = runCycle(0.5f, Vector3f(0.1f, 0.f, 0.f));
	EXPECT_GT(result.rollspeed_integ, 0.f);
	EXPECT_GT(result.pitchspeed_integ, 0.f);
	EXPECT_EQ(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterBodyYLimitsPitchOnly)
{
	const auto result = runCycle(0.5f, Vector3f(0.f, 0.1f, 0.f));
	EXPECT_GT(result.rollspeed_integ, 0.f);
	EXPECT_EQ(result.pitchspeed_integ, 0.f);
	EXPECT_GT(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterNegativeBodyZLimitsPositiveRoll)
{
	const auto result = runCycle(0.5f, Vector3f(0.f, 0.f, -0.1f));
	EXPECT_EQ(result.rollspeed_integ, 0.f);
	EXPECT_GT(result.pitchspeed_integ, 0.f);
	EXPECT_GT(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterPositiveBodyZLimitsNegativeRoll)
{
	const auto result = runCycle(-0.5f, Vector3f(0.f, 0.f, 0.1f));
	EXPECT_EQ(result.rollspeed_integ, 0.f);
	EXPECT_LT(result.pitchspeed_integ, 0.f);
	EXPECT_LT(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterYawUsesMotorFeedbackAndRollUsesSurfaces)
{
	enableDifferentialThrust(DifferentialThrust::YAW_BIT);
	const auto result = runCycle(0.5f, Vector3f(0.1f, 0.f, -0.1f), Vector3f(0.f, 0.1f, 0.f));
	EXPECT_EQ(result.rollspeed_integ, 0.f);
	EXPECT_GT(result.pitchspeed_integ, 0.f);
	EXPECT_GT(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterMotorYawAndSurfacePitchCanLimitTogether)
{
	enableDifferentialThrust(DifferentialThrust::YAW_BIT);
	const auto result = runCycle(-0.5f, Vector3f(0.f, -0.1f, 0.f), Vector3f(-0.1f, 0.f, 0.f));
	EXPECT_LT(result.rollspeed_integ, 0.f);
	EXPECT_EQ(result.pitchspeed_integ, 0.f);
	EXPECT_EQ(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, TailsitterRollUsesMotorFeedbackAndYawUsesSurfaces)
{
	enableDifferentialThrust(DifferentialThrust::ROLL_BIT);
	const auto result = runCycle(0.5f, {}, Vector3f(0.1f, 0.f, -0.1f));
	EXPECT_EQ(result.rollspeed_integ, 0.f);
	EXPECT_GT(result.pitchspeed_integ, 0.f);
	EXPECT_GT(result.yawspeed_integ, 0.f);
}

TEST_F(FixedwingRateControlTest, StandardVtolBodyXLimitsRollOnly)
{
	useStandardVtol();
	const auto result = runCycle(0.5f, Vector3f(0.1f, 0.f, 0.f));
	EXPECT_EQ(result.rollspeed_integ, 0.f);
	EXPECT_GT(result.pitchspeed_integ, 0.f);
	EXPECT_GT(result.yawspeed_integ, 0.f);
}
