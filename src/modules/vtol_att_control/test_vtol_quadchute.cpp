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
#include "tailsitter.h"
#include "tiltrotor.h"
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

	void commandFrontTransition(VtolAttitudeControl &attc)
	{
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
	}

	void setAirspeed(VtolAttitudeControl &attc, float airspeed) { attc._calibrated_airspeed = airspeed; }

	void commandTransition(VtolAttitudeControl &attc, uint8_t target, bool immediate = false)
	{
		vehicle_command_s command{};
		command.timestamp = hrt_absolute_time();
		command.command = vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION;
		command.param1 = target;
		command.param2 = immediate;
		uORB::Publication<vehicle_command_s> command_pub{ORB_ID(vehicle_command)};
		ASSERT_TRUE(command_pub.publish(command));
		attc.vehicle_cmd_poll();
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

// Exercise the shared state machine from a partially completed transition.
template<typename T>
class VtolAbortTestPeer : public T
{
public:
	explicit VtolAbortTestPeer(VtolAttitudeControl *attc) : T(attc) {}
	void setMode(mode value) { this->_common_vtol_mode = value; }
	void setMcWeight(float value) { this->_mc_roll_weight = value; }
	float mcWeight() const { return this->_mc_roll_weight; }
	void ageTransition() { this->_transition_start_timestamp = hrt_absolute_time() - 100_ms; }
};

TEST_F(VtolPusherFailureTest, StoppedFrontTransitionUsesBackTransitionOnlyWithKnownSpeed)
{
	struct Case {
		float ground_speed;
		bool ground_valid;
		float airspeed;
		bool immediate;
		bool back_transition;
	};

	const float cruise = 5.f;
	param_set(param_find("MPC_XY_CRUISE"), &cruise);

	const Case cases[] = {
		{10.f, true, NAN, false, true},
		{5.f, true, NAN, false, true},
		{4.f, true, 10.f, false, false}, // valid ground speed takes precedence
		{NAN, true, 10.f, false, false}, // invalid speed must not enter a timed back transition
		{0.f, false, 10.f, false, true},
		{0.f, false, NAN, false, false},
		{10.f, true, NAN, true, false},
	};

	for (const auto &test : cases) {
		SCOPED_TRACE(::testing::Message() << test.ground_speed << ", " << test.ground_valid
			     << ", " << test.airspeed << ", " << test.immediate);
		VtolAttitudeControl attc;
		VtolAbortTestPeer<Standard> standard(&attc);
		setHover(attc, test.ground_speed);
		attc.get_control_mode()->flag_armed = true; // a disarmed vehicle ends a back transition at once
		attc.get_local_pos()->v_xy_valid = test.ground_valid;
		setAirspeed(attc, test.airspeed);
		standard.setMode(mode::TRANSITION_TO_FW);
		standard.setMcWeight(0.2f);
		commandTransition(attc, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC, test.immediate);
		standard.update_vtol_state();
		EXPECT_EQ(standard.get_mode(), test.back_transition ? mode::TRANSITION_TO_MC : mode::ROTARY_WING);
		EXPECT_FLOAT_EQ(standard.mcWeight(), 1.f);
		standard.fill_actuator_outputs();
		EXPECT_FALSE(attc.is_fixed_wing_system_failure());

		if (test.back_transition) {
			EXPECT_FLOAT_EQ(attc.get_thrust_setpoint_0()->xyz[0], 0.f);
			// It lasts until the speed is below the cruise speed.
			standard.update_vtol_state();
			EXPECT_EQ(standard.get_mode(), mode::TRANSITION_TO_MC);
			attc.get_local_pos()->v_xy_valid = true;
			attc.get_local_pos()->vx = 4.f;
			standard.update_vtol_state();
			EXPECT_EQ(standard.get_mode(), mode::ROTARY_WING);
		}
	}

	param_reset(param_find("MPC_XY_CRUISE"));
}

TEST_F(VtolPusherFailureTest, AbortedFrontTransitionHasFullControlButNextRegularBackTransitionRamps)
{
	const float ramp = 1.f;
	param_set(param_find("VT_B_TRANS_RAMP"), &ramp);
	VtolAttitudeControl attc;
	VtolAbortTestPeer<Standard> standard(&attc);
	setHover(attc, 20.f);
	standard.setMode(mode::TRANSITION_TO_FW);
	standard.update_vtol_state();
	ASSERT_EQ(standard.get_mode(), mode::TRANSITION_TO_MC);

	const auto update_controls = [&]() {
		attc.get_mc_virtual_att_sp()->timestamp = hrt_absolute_time();
		attc.get_fw_virtual_att_sp()->timestamp = hrt_absolute_time();
		Quatf().copyTo(attc.get_fw_virtual_att_sp()->q_d);
		standard.ageTransition();
		standard.update_transition_state();
	};

	update_controls();
	EXPECT_FLOAT_EQ(standard.mcWeight(), 1.f);

	standard.setMode(mode::FIXED_WING);
	standard.update_vtol_state();
	ASSERT_EQ(standard.get_mode(), mode::TRANSITION_TO_MC);
	update_controls();
	EXPECT_GT(standard.mcWeight(), 0.f);
	EXPECT_LT(standard.mcWeight(), 0.5f);
	param_reset(param_find("VT_B_TRANS_RAMP"));
}

TEST_F(VtolPusherFailureTest, QuadchuteDuringFrontTransitionStillSwitchesStraightToMulticopter)
{
	for (auto reason : {QuadchuteReason::ExternalCommand, QuadchuteReason::TransitionTimeout}) {
		VtolAttitudeControl attc;
		VtolAbortTestPeer<Standard> standard(&attc);
		setHover(attc, 20.f);
		standard.setMode(mode::TRANSITION_TO_FW);
		attc.quadchute(reason);
		standard.update_vtol_state();
		EXPECT_EQ(standard.get_mode(), mode::ROTARY_WING);
	}
}

TEST_F(VtolPusherFailureTest, OtherVtolTypesStillAbortStraightToMulticopter)
{
	VtolAttitudeControl attc;
	setHover(attc, 20.f);
	VtolAbortTestPeer<Tiltrotor> tiltrotor(&attc);
	VtolAbortTestPeer<Tailsitter> tailsitter(&attc);

	for (auto *vtol : {static_cast<VtolType *>(&tiltrotor), static_cast<VtolType *>(&tailsitter)}) {
		if (vtol == &tiltrotor) {
			tiltrotor.setMode(mode::TRANSITION_TO_FW);

		} else {
			tailsitter.setMode(mode::TRANSITION_TO_FW);
		}

		vtol->update_vtol_state();
		EXPECT_EQ(vtol->get_mode(), mode::ROTARY_WING);
	}
}
