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

#include <cmath>

#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_local_position.h>

#include "FlightTaskManualAltitudeSmoothVel.hpp"

class TestableManualAltitudeSmoothVel : public FlightTaskManualAltitudeSmoothVel
{
public:
	bool terrainHoldActive() const { return _terrain_hold; }
	bool zSetpointFromTerrain() const { return _z_setpoint_from_terrain; }
	void setDeltaTime(float dt) { _deltatime = dt; }
	void reloadParams() { updateParams(); }
};

class FlightTaskManualAltitudeSmoothVelTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);
		param_reset_all();
		int32_t alt_mode = 2; // Terrain hold
		ASSERT_EQ(param_set(param_find("MPC_ALT_MODE"), &alt_mode), 0);
		_task.reloadParams();
	}

	void publishLocalPosition(float z, float dist_bottom, bool dist_bottom_valid = true, uint8_t z_reset_counter = 2)
	{
		vehicle_local_position_s lpos{};
		lpos.timestamp = hrt_absolute_time();
		lpos.xy_valid = true;
		lpos.z_valid = true;
		lpos.v_xy_valid = true;
		lpos.v_z_valid = true;
		lpos.z = z;
		lpos.z_reset_counter = z_reset_counter;
		lpos.dist_bottom = dist_bottom;
		lpos.dist_bottom_valid = dist_bottom_valid;
		lpos.hagl_min = 0.2f;
		lpos.hagl_max_z = 50.f;
		_local_pos_pub.publish(lpos);
	}

	void publishSticks(float pitch, float roll, float yaw, float throttle)
	{
		manual_control_setpoint_s sp{};
		sp.timestamp = hrt_absolute_time();
		sp.timestamp_sample = sp.timestamp;
		sp.valid = true;
		sp.data_source = manual_control_setpoint_s::SOURCE_RC;
		sp.pitch = pitch;
		sp.roll = roll;
		sp.yaw = yaw;
		sp.throttle = throttle;
		_manual_control_pub.publish(sp);
	}

	void stepTask(float dt = 0.02f)
	{
		ASSERT_TRUE(_task.updateInitialize());
		_task.setDeltaTime(dt);
		ASSERT_TRUE(_task.update());
	}

	void enterTerrainHoldWithAltitudeError(float target_alt, float current_alt)
	{
		publishLocalPosition(-target_alt, target_alt, true);
		publishSticks(0.f, 0.f, 0.f, 0.f);

		trajectory_setpoint_s last_sp{};
		last_sp.position[0] = 0.f;
		last_sp.position[1] = 0.f;
		last_sp.position[2] = -target_alt;
		last_sp.velocity[0] = 0.f;
		last_sp.velocity[1] = 0.f;
		last_sp.velocity[2] = 0.f;
		last_sp.acceleration[0] = 0.f;
		last_sp.acceleration[1] = 0.f;
		last_sp.acceleration[2] = 0.f;
		ASSERT_TRUE(_task.updateInitialize());
		ASSERT_TRUE(_task.activate(last_sp));

		// Tick 1: stationary with centered sticks -> enters terrain hold locked at target_alt
		stepTask();
		ASSERT_TRUE(_task.terrainHoldActive());
		ASSERT_TRUE(_task.zSetpointFromTerrain());
		ASSERT_NEAR(_task.getTrajectorySetpoint().position[2], -target_alt, 1e-4f);

		// Tick 2: vehicle sits below target_alt (creating a height error while still in terrain hold)
		publishLocalPosition(-current_alt, current_alt, true);
		publishSticks(0.f, 0.f, 0.f, 0.f);
		stepTask();
		ASSERT_TRUE(_task.terrainHoldActive());
		ASSERT_TRUE(_task.zSetpointFromTerrain());
		ASSERT_NEAR(_task.getTrajectorySetpoint().position[2], -target_alt, 1e-4f);
	}

	TestableManualAltitudeSmoothVel _task;
	uORB::Publication<vehicle_local_position_s> _local_pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<manual_control_setpoint_s> _manual_control_pub{ORB_ID(manual_control_setpoint)};
};

TEST_F(FlightTaskManualAltitudeSmoothVelTest, PreservesHeightErrorWhenLeavingTerrainHold)
{
	// Reproduces #30507: both below-target (9.18 cm) and above-target (15 cm) altitude errors
	// while in terrain hold (MPC_ALT_MODE=2) must be preserved when horizontal stick exits terrain hold.
	const struct {
		float target_alt;
		float current_alt;
	} cases[] = {
		{2.0f, 1.9082f},
		{5.0f, 5.15f},
	};

	for (const auto &c : cases) {
		enterTerrainHoldWithAltitudeError(c.target_alt, c.current_alt);

		// Resume horizontal stick input while throttle remains centered -> leaves terrain hold.
		publishLocalPosition(-c.current_alt, c.current_alt, true);
		publishSticks(0.5f, 0.f, 0.f, 0.f);
		stepTask();

		EXPECT_FALSE(_task.terrainHoldActive());
		EXPECT_FALSE(_task.zSetpointFromTerrain());
		// Altitude setpoint must stay at -target_alt, not jump to -current_alt.
		EXPECT_NEAR(_task.getTrajectorySetpoint().position[2], -c.target_alt, 1e-4f);
	}
}

TEST_F(FlightTaskManualAltitudeSmoothVelTest, UnlocksAltitudeWhenThrottleEndsTerrainHold)
{
	const float target_alt = 2.0f;
	const float current_alt = 1.9082f;
	enterTerrainHoldWithAltitudeError(target_alt, current_alt);

	// Pilot commands climb with throttle stick -> leaves terrain hold into velocity control.
	publishLocalPosition(-current_alt, current_alt, true);
	publishSticks(0.f, 0.f, 0.f, 0.5f);
	stepTask();

	EXPECT_FALSE(_task.zSetpointFromTerrain());
	EXPECT_TRUE(std::isnan(_task.getTrajectorySetpoint().position[2]));
}

TEST_F(FlightTaskManualAltitudeSmoothVelTest, UsesCurrentPositionWhenRangefinderLostLeavingTerrainHold)
{
	const float target_alt = 2.0f;
	const float current_alt = 1.9082f;
	enterTerrainHoldWithAltitudeError(target_alt, current_alt);

	// Rangefinder becomes invalid while throttle is centered -> parent falls back to current Z.
	publishLocalPosition(-current_alt, NAN, false);
	publishSticks(0.f, 0.f, 0.f, 0.f);
	stepTask();

	EXPECT_FALSE(_task.terrainHoldActive());
	EXPECT_FALSE(_task.zSetpointFromTerrain());
	EXPECT_NEAR(_task.getTrajectorySetpoint().position[2], -current_alt, 1e-4f);
}

TEST_F(FlightTaskManualAltitudeSmoothVelTest, PreservesHeightErrorAfterEkfZResetDuringTerrainHold)
{
	const float target_alt = 2.0f;
	const float current_alt = 1.9082f;
	enterTerrainHoldWithAltitudeError(target_alt, current_alt);

	// EKF Z reset occurs while in terrain hold (z_reset_counter increments 2 -> 3).
	publishLocalPosition(-current_alt, current_alt, true, 3);
	publishSticks(0.f, 0.f, 0.f, 0.f);
	stepTask();
	ASSERT_TRUE(_task.terrainHoldActive());
	ASSERT_TRUE(_task.zSetpointFromTerrain());
	ASSERT_NEAR(_task.getTrajectorySetpoint().position[2], -target_alt, 1e-4f);

	// Leaving terrain hold via horizontal stick must still preserve the height error.
	publishLocalPosition(-current_alt, current_alt, true, 3);
	publishSticks(0.5f, 0.f, 0.f, 0.f);
	stepTask();

	EXPECT_FALSE(_task.terrainHoldActive());
	EXPECT_FALSE(_task.zSetpointFromTerrain());
	EXPECT_NEAR(_task.getTrajectorySetpoint().position[2], -target_alt, 1e-4f);
}

TEST_F(FlightTaskManualAltitudeSmoothVelTest, UsesCurrentPositionWhenRangefinderLostInTerrainFollowingMode)
{
	int32_t alt_mode = 1; // Continuous terrain following
	ASSERT_EQ(param_set(param_find("MPC_ALT_MODE"), &alt_mode), 0);
	_task.reloadParams();

	const float target_alt = 2.0f;
	const float current_alt = 1.9082f;
	publishLocalPosition(-target_alt, target_alt, true);
	publishSticks(0.f, 0.f, 0.f, 0.f);

	trajectory_setpoint_s last_sp{};
	last_sp.position[2] = -target_alt;
	ASSERT_TRUE(_task.updateInitialize());
	ASSERT_TRUE(_task.activate(last_sp));

	// Lock terrain following at target_alt, then create a height error.
	stepTask();
	ASSERT_TRUE(_task.zSetpointFromTerrain());
	publishLocalPosition(-current_alt, current_alt, true);
	publishSticks(0.f, 0.f, 0.f, 0.f);
	stepTask();
	ASSERT_TRUE(_task.zSetpointFromTerrain());
	ASSERT_NEAR(_task.getTrajectorySetpoint().position[2], -target_alt, 1e-4f);

	// Rangefinder drops out -> must fall back to current altitude, matching MPC_ALT_MODE=2.
	publishLocalPosition(-current_alt, NAN, false);
	publishSticks(0.f, 0.f, 0.f, 0.f);
	stepTask();

	EXPECT_FALSE(_task.zSetpointFromTerrain());
	EXPECT_NEAR(_task.getTrajectorySetpoint().position[2], -current_alt, 1e-4f);
}
