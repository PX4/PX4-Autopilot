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
 * @file test_vtol_quadchute.cpp
 *
 * A quad-chute commanded by the user only switches to multicopter and keeps pusher assist. A detected one is a
 * fixed-wing failure, which triggers the quad-chute failsafe action, blocks arming and stops pusher assist.
 */

#include <gtest/gtest.h>

#include <lib/parameters/param.h>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>

#include "standard.h"
#include "vtol_att_control_main.h"

using namespace matrix;
using namespace time_literals;

TEST(VtolQuadchuteTest, CommandedQuadchuteIsNoFixedWingFailure)
{
	VtolAttitudeControl vtol_att_control;
	vtol_att_control.quadchute(QuadchuteReason::ExternalCommand);
	EXPECT_TRUE(vtol_att_control.is_quadchute_active()); // forces multicopter flight
	EXPECT_FALSE(vtol_att_control.is_fixed_wing_system_failure());
}

TEST(VtolQuadchuteTest, DetectedQuadchuteIsFixedWingFailure)
{
	VtolAttitudeControl vtol_att_control;
	vtol_att_control.quadchute(QuadchuteReason::TransitionTimeout);
	EXPECT_TRUE(vtol_att_control.is_quadchute_active());
	EXPECT_TRUE(vtol_att_control.is_fixed_wing_system_failure());
}

TEST(VtolQuadchuteTest, DetectedQuadchuteReplacesCommandedOne)
{
	VtolAttitudeControl vtol_att_control;
	vtol_att_control.quadchute(QuadchuteReason::ExternalCommand);
	vtol_att_control.quadchute(QuadchuteReason::TransitionTimeout);
	EXPECT_TRUE(vtol_att_control.is_fixed_wing_system_failure());
}

class VtolQuadchutePusherTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);

		const int32_t fwd_thrust_en = 4; // pusher assist enabled constantly
		param_set(param_find("VT_FWD_THRUST_EN"), &fwd_thrust_en);
	}

	void TearDown() override
	{
		param_reset(param_find("VT_FWD_THRUST_EN"));
		param_control_autosave(true);
	}

	// Hover with a nose-down pitch setpoint, which pusher assist replaces with pusher thrust
	void setHover(VtolAttitudeControl &attc, float pitch_degrees = -30.f)
	{
		attc.get_control_mode()->flag_control_climb_rate_enabled = true;
		Quatf().copyTo(attc.get_att()->q);
		Quatf(Eulerf(0.f, math::radians(pitch_degrees), 0.f)).copyTo(attc.get_mc_virtual_att_sp()->q_d);
	}

	// Pusher command of one Run() cycle, update_mc_state() only runs on a new attitude setpoint
	float runCycle(VtolAttitudeControl &attc, Standard &standard, bool new_attitude_setpoint)
	{
		standard.update_vtol_state();

		if (new_attitude_setpoint) {
			standard.update_mc_state();
		}

		standard.fill_actuator_outputs();
		return attc.get_thrust_setpoint_0()->xyz[0];
	}
};

TEST_F(VtolQuadchutePusherTest, CommandedQuadchuteKeepsPusherAssist)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc);
	attc.quadchute(QuadchuteReason::ExternalCommand);

	const float pusher = runCycle(attc, standard, true);
	EXPECT_GT(pusher, 0.1f);

	// no stop and start between attitude setpoints
	EXPECT_FLOAT_EQ(runCycle(attc, standard, false), pusher);
}

TEST_F(VtolQuadchutePusherTest, DetectedQuadchuteStopsPusherAssist)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc);
	attc.quadchute(QuadchuteReason::ExternalCommand);
	EXPECT_GT(runCycle(attc, standard, true), 0.1f);

	// a detected quad-chute stops the pusher at once and keeps pusher assist off (NAN stops the pusher)
	attc.quadchute(QuadchuteReason::TransitionTimeout);
	EXPECT_FALSE(PX4_ISFINITE(runCycle(attc, standard, false)));
	EXPECT_FALSE(PX4_ISFINITE(runCycle(attc, standard, true)));
}

// Pusher failures detected in multicopter mode block front transitions until VT_EF_TIME is set to 0 or reboot.
class VtolPusherFailureTest : public VtolQuadchutePusherTest
{
protected:
	void SetUp() override
	{
		VtolQuadchutePusherTest::SetUp();

		const float ef_time = 0.1f;
		param_set(param_find("VT_EF_TIME"), &ef_time);
	}

	void TearDown() override
	{
		param_reset(param_find("VT_EF_TIME"));
		VtolQuadchutePusherTest::TearDown();
	}

	// Level hover, by default with a pitch setpoint of -45 deg, which pusher assist replaces with thrust above
	// VT_EF_THROT
	void setHover(VtolAttitudeControl &attc, float forward_velocity, float forward_velocity_setpoint = 5.f,
		      float pitch_degrees = -45.f)
	{
		VtolQuadchutePusherTest::setHover(attc, pitch_degrees);
		attc.get_local_pos()->v_xy_valid = true;
		attc.get_local_pos()->vx = forward_velocity;
		attc.get_local_pos_sp()->vx = forward_velocity_setpoint;
	}

	void commandTransition(VtolAttitudeControl &attc, uint8_t vtol_state, bool from_external)
	{
		vehicle_command_s command{};
		command.timestamp = hrt_absolute_time();
		command.command = vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION;
		command.param1 = vtol_state;
		command.from_external = from_external;
		uORB::Publication<vehicle_command_s> command_pub{ORB_ID(vehicle_command)};
		ASSERT_TRUE(command_pub.publish(command));
		attc.vehicle_cmd_poll();
	}

	void commandFrontTransition(VtolAttitudeControl &attc)
	{
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW, false);
	}

	void setNavState(VtolAttitudeControl &attc, uint8_t nav_state)
	{
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.nav_state = nav_state;
		uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
		ASSERT_TRUE(status_pub.publish(status));
		attc.vehicle_status_poll();
	}

	void startFrontTransition(VtolAttitudeControl &attc)
	{
		setNavState(attc, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		commandFrontTransition(attc);
		attc._vtol_type->update_vtol_state();
		ASSERT_EQ(attc._vtol_type->get_mode(), mode::TRANSITION_TO_FW);
	}

	// Fly multicopter mode until the quad-chute or the timeout, returns the flight time
	hrt_abstime fly(VtolAttitudeControl &attc, Standard &standard, hrt_abstime timeout)
	{
		const hrt_abstime start = hrt_absolute_time();

		while (!attc.is_fixed_wing_system_failure() && hrt_elapsed_time(&start) < timeout) {
			runCycle(attc, standard, true);
			px4_usleep(10_ms);
		}

		return hrt_elapsed_time(&start);
	}
};

TEST_F(VtolPusherFailureTest, NoForwardMotionIsPusherFailure)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, 0.f);

	const hrt_abstime flight_time = fly(attc, standard, 2_s);
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
	EXPECT_GE(flight_time, 100_ms); // not before VT_EF_TIME

	// a front transition command clears the reason, the next update detects the latched pusher failure again
	commandFrontTransition(attc);
	ASSERT_TRUE(attc.is_fixed_wing_requested());
	ASSERT_FALSE(attc.is_quadchute_active());
	EXPECT_FALSE(PX4_ISFINITE(runCycle(attc, standard, false)));
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
	EXPECT_EQ(standard.get_mode(), mode::ROTARY_WING);
}

TEST_F(VtolPusherFailureTest, DisablingDetectionAllowsFrontTransitions)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, 0.f);

	fly(attc, standard, 2_s);
	ASSERT_TRUE(attc.is_fixed_wing_system_failure());

	// VT_EF_TIME set to 0 in flight, then a front transition command clears the quad-chute for good
	const float ef_time = 0.f;
	param_set(param_find("VT_EF_TIME"), &ef_time);
	static_cast<VtolType &>(standard).parameters_update();
	commandFrontTransition(attc);
	ASSERT_TRUE(attc.is_fixed_wing_requested());
	ASSERT_FALSE(attc.is_quadchute_active());
	standard.update_vtol_state();
	EXPECT_FALSE(attc.is_fixed_wing_system_failure());
	EXPECT_EQ(standard.get_mode(), mode::TRANSITION_TO_FW);
}

TEST_F(VtolPusherFailureTest, PusherFailureReplacesCommandedQuadchute)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, 0.f);
	attc.quadchute(QuadchuteReason::ExternalCommand);
	ASSERT_FALSE(attc.is_fixed_wing_system_failure());
	EXPECT_GT(runCycle(attc, standard, true), 0.1f);

	fly(attc, standard, 2_s);
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
	EXPECT_FALSE(PX4_ISFINITE(runCycle(attc, standard, false)));
	EXPECT_FALSE(PX4_ISFINITE(runCycle(attc, standard, true)));
}

TEST_F(VtolPusherFailureTest, ForwardVelocityCloseToSetpointIsNoPusherFailure)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, 2.f); // 3 m/s below the setpoint, VT_EF_VEL_ERR is 3.5 m/s

	fly(attc, standard, 300_ms);
	EXPECT_FALSE(attc.is_fixed_wing_system_failure());
}

TEST_F(VtolPusherFailureTest, MovingBackwardWhenHoldingPositionIsPusherFailure)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, -4.f, 0.f);

	fly(attc, standard, 2_s);
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
}

TEST_F(VtolPusherFailureTest, PusherAssistBelowThresholdIsNoPusherFailure)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setHover(attc, 0.f, 5.f, -30.f); // pusher assist 0.35, VT_EF_THROT is 0.4

	fly(attc, standard, 300_ms);
	EXPECT_FALSE(attc.is_fixed_wing_system_failure());
}

TEST_F(VtolPusherFailureTest, OnlyRouteReturnAllowsFrontTransitions)
{
	VtolAttitudeControl attc;
	setNavState(attc, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	const param_t rtl_type = param_find("RTL_TYPE");
	const int32_t route = 7;

	for (const bool from_external : {false, true}) {
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC, false);
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW, from_external);
		EXPECT_FALSE(attc.is_fixed_wing_requested());

		ASSERT_EQ(param_set(rtl_type, &route), PX4_OK);
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW, from_external);
		EXPECT_EQ(attc.is_fixed_wing_requested(), CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0);
		param_reset(rtl_type);
	}
}

TEST_F(VtolPusherFailureTest, MissionReturnDeniesExternalFrontTransitions)
{
	VtolAttitudeControl attc;
	commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC, false);
	setNavState(attc, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN);

	commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW, true);
	EXPECT_FALSE(attc.is_fixed_wing_requested());

	commandFrontTransition(attc);
	EXPECT_TRUE(attc.is_fixed_wing_requested());
}

// Both route followers decide whether to keep the transition. A conventional Return always cancels it.
TEST_F(VtolPusherFailureTest, FrontTransitionOnReturnEntry)
{
	VtolAttitudeControl attc;
	startFrontTransition(attc);
	setNavState(attc, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN);
	EXPECT_TRUE(attc.is_fixed_wing_requested());

	const param_t rtl_type = param_find("RTL_TYPE");
	const int32_t route = 7;
	ASSERT_EQ(param_set(rtl_type, &route), PX4_OK);
	setNavState(attc, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	EXPECT_TRUE(attc.is_fixed_wing_requested());
#else
	EXPECT_FALSE(attc.is_fixed_wing_requested());
#endif

	param_reset(rtl_type);
	VtolAttitudeControl conventional;
	startFrontTransition(conventional);
	setNavState(conventional, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	EXPECT_FALSE(conventional.is_fixed_wing_requested());
}

// The quad-chute altitude loss check follows jumps of the altitude (AMSL) the vehicle doesn't fly.
class VtolUncommandedDescentTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);

		const float alt_loss = 20.f;
		param_set(param_find("VT_QC_ALT_LOSS"), &alt_loss);
	}

	void TearDown() override
	{
		param_reset(param_find("VT_QC_ALT_LOSS"));
		param_control_autosave(true);
	}

	// Fixed-wing flight in an altitude controlled mode, 80 m above the origin and 30 m below the TECS reference
	void setFixedWingFlight(VtolAttitudeControl &attc, float ref_alt)
	{
		attc.get_control_mode()->flag_armed = true;
		attc.get_control_mode()->flag_control_altitude_enabled = true;
		Quatf().copyTo(attc.get_att()->q);
		attc.get_local_pos()->z_valid = true;
		attc.get_local_pos()->z_global = true;
		attc.get_local_pos()->z = -80.f;
		attc.get_local_pos()->ref_alt = ref_alt;
		attc.get_tecs_status()->altitude_reference = ref_alt + 110.f;
	}

	void runCycle(VtolAttitudeControl &attc, Standard &standard)
	{
		attc.get_tecs_status()->timestamp = hrt_absolute_time();
		standard.handleEkfResets();
		standard.update_fw_state();
	}
};

TEST_F(VtolUncommandedDescentTest, AltitudeLossIsDetected)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setFixedWingFlight(attc, 0.f);
	runCycle(attc, standard);
	ASSERT_FALSE(attc.is_quadchute_active());

	attc.get_local_pos()->z += 25.f;
	runCycle(attc, standard);
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
}

TEST_F(VtolUncommandedDescentTest, FirstOriginAltitudeIsNoAltitudeLoss)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setFixedWingFlight(attc, 0.f);
	runCycle(attc, standard);
	ASSERT_FALSE(attc.is_quadchute_active());

	// z doesn't move and TECS didn't publish its new reference yet
	attc.get_local_pos()->ref_alt = -400.f;
	runCycle(attc, standard);
	EXPECT_FALSE(attc.is_quadchute_active());

	// an altitude loss is still measured from the altitude before the origin moved
	attc.get_local_pos()->z += 25.f;
	runCycle(attc, standard);
	EXPECT_TRUE(attc.is_fixed_wing_system_failure());
}

TEST_F(VtolUncommandedDescentTest, MovedOriginIsNoAltitudeLoss)
{
	VtolAttitudeControl attc;
	Standard standard(&attc);
	setFixedWingFlight(attc, 500.f);
	runCycle(attc, standard);
	ASSERT_FALSE(attc.is_quadchute_active());

	// z moves by the same amount and is reported as a reset, so the altitude stays
	attc.get_local_pos()->ref_alt -= 100.f;
	attc.get_local_pos()->z -= 100.f;
	attc.get_local_pos()->delta_z = -100.f;
	attc.get_local_pos()->z_reset_counter++;
	runCycle(attc, standard);
	EXPECT_FALSE(attc.is_quadchute_active());
}
