/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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

#include "failsafe.h"
#include "failsafe_action_modes.h"
#include <uORB/topics/battery_status.h>
#if CONFIG_NAVIGATOR_ADSB
#include <uORB/topics/detect_and_avoid.h>
#include <uORB/topics/detect_and_avoid_most_urgent.h>
#endif // CONFIG_NAVIGATOR_ADSB
#include <uORB/topics/vehicle_status.h>
#include "../ModeUtil/mode_requirements.hpp"
#include <lib/modes/ui.hpp>

// to run: make tests TESTFILTER=failsafe_test

using namespace time_literals;

class FailsafeTester : public Failsafe
{
public:
	FailsafeTester(ModuleParams *parent) : Failsafe(parent) {}

protected:

	void checkStateAndMode(const hrt_abstime &time_us, const State &state,
			       const failsafe_flags_s &status_flags) override
	{
		CHECK_FAILSAFE(status_flags, manual_control_signal_lost, ActionOptions(Action::RTL).clearOn(ClearCondition::OnModeChangeOrDisarm));
		CHECK_FAILSAFE(status_flags, gcs_connection_lost, Action::Descend);

		if (state.user_intended_mode == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION) {
			CHECK_FAILSAFE(status_flags, mission_failure, Action::Descend);
		}

		CHECK_FAILSAFE(status_flags, wind_limit_exceeded, ActionOptions(Action::RTL).allowUserTakeover(UserTakeoverAllowed::Never));
		CHECK_FAILSAFE(status_flags, battery_low_remaining_time, ActionOptions(Action::RTL).causedBy(Cause::RemainingFlightTimeLow));
		CHECK_FAILSAFE(status_flags, offboard_control_signal_lost, ActionOptions(Action::Hold));

		CHECK_FAILSAFE(status_flags, navigator_failure, ActionOptions(Action::Warn));
		CHECK_FAILSAFE(status_flags, fd_imbalanced_prop,
			       ActionOptions(Action::None).allowUserTakeover(UserTakeoverAllowed::AlwaysModeSwitchOnly));

		_last_state_test = checkFailsafe(_caller_id_test, _last_state_test, status_flags.fd_motor_failure
						 && status_flags.fd_critical_failure, ActionOptions(Action::Terminate).cannotBeDeferred());
	}

	Action checkModeFallback(const failsafe_flags_s &status_flags, uint8_t user_intended_mode) const override
	{
		return Action::None;
	}

private:
	const int _caller_id_test{genCallerId()};
	bool _last_state_test{false};
};

class FailsafeTest : public ::testing::Test

{
public:

	void SetUp() override
	{
		param_control_autosave(false);
		param_t param = param_handle(px4::params::COM_FAIL_ACT_T);

		float hold_delay = 5.f;
		param_set(param, &hold_delay);
	}

};

// Counts calls to FailsafeBase::notifyUser(), which is what emits the user-facing failsafe events.
static void countNotification(void *arg)
{
	++(*static_cast<int *>(arg));
}


TEST_F(FailsafeTest, General)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;
	bool stick_override_request = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);

	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// manual control lost -> Hold, then Return
	time += 10_ms;
	failsafe_flags.manual_control_signal_lost = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	time += 6_s;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// DL link lost -> Descend
	time += 10_ms;
	failsafe_flags.gcs_connection_lost = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Descend);

	// DL link regained -> Return (manual control still lost)
	time += 10_ms;
	failsafe_flags.gcs_connection_lost = false;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Manual control lost cleared -> keep Return
	time += 10_ms;
	failsafe_flags.manual_control_signal_lost = false;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Mode change -> clear failsafe
	time += 10_ms;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_ALTCTL;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
}

// WHY: a Return that cannot run, without a rally point or without Home, must not land wherever the vehicle is.
// WHAT: a failsafe with the Return action holds whenever Return cannot run, and lands only when Hold cannot run either.
TEST_F(FailsafeTest, ReturnWithoutDestinationHoldsInsteadOfLanding)
{
	FailsafeTester failsafe(nullptr);
	failsafe_flags_s flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, flags);
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	failsafe.update(5_s, state, false, false, flags);

	// GIVEN: the rally point check blocked Return for lack of a destination, WHEN: manual control is lost
	flags.mode_req_other |= 1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	flags.manual_control_signal_lost = true;
	failsafe.update(6_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// THEN: it keeps holding after the failsafe delay instead of landing
	failsafe.update(12_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// WHEN: Hold cannot run either, THEN: it lands as before
	flags.global_position_invalid = true;
	failsafe.update(13_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Land);

	// WHEN: Return is blocked by a missing Home instead, THEN: it holds as well
	flags.global_position_invalid = false;
	flags.mode_req_other = 0;
	flags.home_position_invalid = true;
	failsafe.update(14_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// WHEN: Return is available again, THEN: it returns
	flags.home_position_invalid = false;
	failsafe.update(15_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
}

// WHY: a Return the pilot selected can be interrupted by a failsafe and lose its rally point meanwhile.
// WHAT: Return selected again after the failsafe becomes a Hold, and runs again once a rally point is back.
TEST_F(FailsafeTest, InterruptedReturnWithoutDestinationResumesAsHold)
{
	int32_t wind_act = 2; // Hold
	param_set(param_handle(px4::params::COM_WIND_MAX_ACT), &wind_act);

	// The real class: FailsafeTester stubs checkModeFallback, which is what re-selects Return here
	Failsafe failsafe(nullptr);
	failsafe_flags_s flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, flags);
	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	failsafe.update(5_s, state, false, false, flags);
	state.armed = true;
	failsafe.update(5_s + 10_ms, state, false, false, flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// GIVEN: a wind failsafe holds the Return, and the rally point check blocks Return meanwhile
	flags.wind_limit_exceeded = true;
	failsafe.update(6_s, state, false, false, flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	flags.mode_req_other |= 1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	failsafe.update(7_s, state, false, false, flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// WHEN: the wind drops and the pilot selects Return again, THEN: the vehicle holds instead of returning
	flags.wind_limit_exceeded = false;
	failsafe.update(8_s, state, true, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	failsafe.update(14_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// WHEN: a rally point is back, THEN: Return runs
	flags.mode_req_other = 0;
	failsafe.update(15_s, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
}

TEST_F(FailsafeTest, Takeover)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	bool stick_override_request = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);

	// Mission failure -> no failsafe
	time += 10_ms;
	failsafe_flags.mission_failure = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Change to mission -> Hold, then Descend
	time += 10_ms;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	// Try stick movement during hold -> must be denied
	time += 3_s;
	stick_override_request = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	stick_override_request = false;
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	// Now Descend
	time += 3_s;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Descend);

	// Move sticks -> user takeover active
	time += 10_ms;
	stick_override_request = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);
	ASSERT_TRUE(failsafe.userTakeoverActive());
	stick_override_request = false;

	// Now the failsafe must clear as we switched mode
	time += 10_ms;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_FALSE(failsafe.userTakeoverActive());
}

TEST_F(FailsafeTest, TakeoverDenied)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	bool stick_override_request = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);

	// Wind limit exceeded -> Return w/o delay and denying takeover
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
	// Try takeover (mode switch + stick movements)
	time += 10_ms;
	stick_override_request = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_STAB;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	stick_override_request = false;
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Test termination
	failsafe_flags.fd_motor_failure = true;
	failsafe_flags.fd_critical_failure = true;
	time += 10_ms;
	stick_override_request = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	stick_override_request = false;
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);

	// Termination is final
	failsafe_flags.wind_limit_exceeded = false;
	failsafe_flags.fd_motor_failure = false;
	failsafe_flags.fd_critical_failure = false;
	state.armed = false;
	time += 10_ms;
	stick_override_request = true;
	updated_user_intented_mode = failsafe.update(time, state, false, stick_override_request, failsafe_flags);
	stick_override_request = false;
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
}

TEST_F(FailsafeTest, CanTakeoverDegradedFailsafe)
{
	FailsafeTester failsafe(nullptr);

	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_MANUAL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(state.vehicle_type, failsafe_flags); // Load mode requirements to degrade without valid position estimate
	bool user_intended_mode_updated = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);

	// Battery time low -> Hold for the delay
	time += 10_ms;
	failsafe_flags.battery_low_remaining_time = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// Delay over -> Return
	time += 5_s;
	failsafe_flags.battery_low_remaining_time = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Global position gets invalid -> Land
	time += 10_ms;
	failsafe_flags.global_position_invalid = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Land);

	// User wants takeover -> Altitude mode + Warning
	time += 10_ms;
	user_intended_mode_updated = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_ALTCTL;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);
	ASSERT_TRUE(failsafe.userTakeoverActive());
}

TEST_F(FailsafeTest, NoDelayForWarn)
{
	// Ensure there is no Hold/delay when the current action is Warn
	FailsafeTester failsafe(nullptr);

	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_MANUAL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	failsafe_flags_s failsafe_flags{};
	bool user_intended_mode_updated = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);

	// Navigator failure -> Warn
	time += 10_ms;
	failsafe_flags.navigator_failure = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);

	// Imbalanced props -> Warn (no delay)
	time += 5_s;
	failsafe_flags.fd_imbalanced_prop = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);
}

TEST_F(FailsafeTest, NoneActionDoesNotRestrictUserTakeover)
{
	FailsafeTester failsafe(nullptr);

	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_MANUAL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	failsafe_flags_s failsafe_flags{};
	bool user_intended_mode_updated = false;

	// Add an active Action::None entry with a restrictive takeover setting.
	failsafe_flags.fd_imbalanced_prop = true;
	uint8_t updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Battery time low -> Hold for the delay
	time += 10_ms;
	failsafe_flags.battery_low_remaining_time = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// Delay over -> Return
	time += 5_s;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// User wants takeover via sticks. The active Action::None must not downgrade this to mode-switch-only.
	time += 10_ms;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, true, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, vehicle_status_s::NAVIGATION_STATE_POSCTL);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);
	ASSERT_TRUE(failsafe.userTakeoverActive());
}

TEST_F(FailsafeTest, NoImmediateTakeoverWhenFailsafeOnModeSwitch)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	bool user_intended_mode_updated = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);

	// Switch to offboard but no offboard signal -> No immediate user takeover flagged but rather Hold
	time += 10_ms;
	user_intended_mode_updated = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	failsafe_flags.offboard_control_signal_lost = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	ASSERT_FALSE(failsafe.userTakeoverActive());
}

TEST_F(FailsafeTest, OrbitAfterFailsafeExplicitCommandAllowed)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;
	bool user_intended_mode_updated = false;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);

	// Wind limit exceeded -> Return
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	time += 5_s;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Failsafe resolved AND operator commands Orbit -> enter Orbit (not Loiter)
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = false;
	user_intended_mode_updated = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_ORBIT;
	updated_user_intented_mode = failsafe.update(time, state, user_intended_mode_updated, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_EQ(updated_user_intented_mode, vehicle_status_s::NAVIGATION_STATE_ORBIT);
}

TEST_F(FailsafeTest, OrbitAutoresumeAfterFailsafeDowngradedToLoiter)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_ORBIT;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;

	failsafe.update(time, state, false, false, failsafe_flags);

	// Wind limit exceeded -> eventually Return; Orbit is downgraded to Loiter at failsafe entry.
	// Simulate Commander feeding the returned mode back as user_intended_mode each cycle.
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	state.user_intended_mode = failsafe.update(time, state, false, false, failsafe_flags);
	time += 5_s;
	state.user_intended_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
	ASSERT_EQ(state.user_intended_mode, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);

	// Failsafe resolved, no new mode commanded -> stays Loiter
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = false;
	uint8_t updated_user_intended_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_EQ(updated_user_intended_mode, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
}

TEST_F(FailsafeTest, Defer)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);

	const int defer_timeout_s = 10;
	failsafe.deferFailsafes(true, defer_timeout_s);
	ASSERT_TRUE(failsafe.getDeferFailsafes());
	ASSERT_FALSE(failsafe.failsafeDeferred());
	// GCS connection lost -> deferred
	time += 10_ms;
	failsafe_flags.gcs_connection_lost = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.getDeferFailsafes());
	ASSERT_TRUE(failsafe.failsafeDeferred());

	// Wait a bit, still deferred
	time += 5_s;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_STAB;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.getDeferFailsafes());
	ASSERT_TRUE(failsafe.failsafeDeferred());

	// Wait a bit, don't defer anymore -> failsafe triggered (hold)
	time += 1_s;
	failsafe.deferFailsafes(false, 0);
	ASSERT_FALSE(failsafe.getDeferFailsafes());
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	ASSERT_FALSE(failsafe.getDeferFailsafes());
	ASSERT_FALSE(failsafe.failsafeDeferred());

	// Cannot enable while in failsafe
	ASSERT_FALSE(failsafe.deferFailsafes(true, 0));

	// Still in hold
	time += 4_s;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// Now changed to descend
	time += 4_s;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Descend);

	// Clear failsafe
	failsafe_flags.gcs_connection_lost = false;
	time += 10_ms;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);


	// Defer and trigger timeout
	failsafe.deferFailsafes(true, defer_timeout_s);
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.failsafeDeferred());
	time += 1_s * defer_timeout_s + 10_ms;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
	ASSERT_FALSE(failsafe.failsafeDeferred());
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = false;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Defer and clear failsafe -> no action
	failsafe.deferFailsafes(true, defer_timeout_s);
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.failsafeDeferred());
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = false;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_FALSE(failsafe.failsafeDeferred());
	failsafe.deferFailsafes(false, defer_timeout_s);
	time += 10_ms;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Defer and trigger non-deferrable failsafe
	failsafe.deferFailsafes(true, defer_timeout_s);
	time += 10_ms;
	failsafe_flags.wind_limit_exceeded = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.failsafeDeferred());
	time += 10_ms;
	failsafe_flags.fd_motor_failure = true;
	failsafe_flags.fd_critical_failure = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
	ASSERT_FALSE(failsafe.failsafeDeferred());
}

TEST_F(FailsafeTest, DeferAndClear)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 3847124342;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);

	failsafe.deferFailsafes(true, -1);
	ASSERT_TRUE(failsafe.getDeferFailsafes());
	ASSERT_FALSE(failsafe.failsafeDeferred());
	// Manual control lost -> deferred
	time += 10_ms;
	failsafe_flags.manual_control_signal_lost = true;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_TRUE(failsafe.failsafeDeferred());

	// Clear flag (the failsafe action only clears on mode switch, but we still expect it to clear as it's being deferred)
	failsafe_flags.manual_control_signal_lost = false;
	time += 5_s;
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_FALSE(failsafe.failsafeDeferred());

	// Wait a bit, don't defer anymore -> no failsafe triggered
	time += 1_s;
	failsafe.deferFailsafes(false, 0);
	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_FALSE(failsafe.getDeferFailsafes());
	ASSERT_FALSE(failsafe.failsafeDeferred());
}

TEST_F(FailsafeTest, SkipFailsafe)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Manual control lost while in Return -> stay in Return and only warn
	failsafe_flags.manual_control_signal_lost = true;

	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Warn);
}

TEST_F(FailsafeTest, UserTermination)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_TERMINATION;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	// User intended termination -> failsafe termination
	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(updated_user_intented_mode, state.user_intended_mode);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);

	// Links lost during termination -> stay in termination
	failsafe_flags.gcs_connection_lost = true;
	failsafe_flags.manual_control_signal_lost = true;

	updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(updated_user_intented_mode, state.user_intended_mode);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
}

TEST_F(FailsafeTest, FallbackAltitudeRequiresManualControl)
{
	int nav_rcl_act = 2;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
	failsafe_flags.manual_control_signal_lost = true;

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	// If arming was allowed without manual control, RC loss is ignored until manual control returns.
	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Losing position in PosCtl would normally fall back to AltCtl, but AltCtl needs manual control.
	failsafe_flags.local_position_invalid_relaxed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
}

TEST_F(FailsafeTest, FallbackAltitudeUsesNavRclActParam)
{
	int nav_rcl_act = 5;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
	failsafe_flags.manual_control_signal_lost = true;

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	// If arming was allowed without manual control, RC loss is ignored until manual control returns.
	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Losing position in PosCtl triggers the manual-control fallback, which should use NAV_RCL_ACT.
	failsafe_flags.local_position_invalid_relaxed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
}

// Offboard loss without manual control falls back to a manual mode, and the fallback is replaced by the NAV_RCL_ACT
// action. "Hold mode (no failsafe)" maps to no action, which left the vehicle in Offboard flying its last setpoint.
TEST_F(FailsafeTest, OffboardLossWithoutManualControlHoldsForHoldNoFailsafe)
{
	int nav_rcl_act = 7;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
	failsafe_flags.manual_control_signal_lost = true;

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	// Armed in Offboard without manual control, the companion computer is the only control source.
	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// The companion computer stops. Position mode cannot be flown without manual control, so Hold it is.
	failsafe_flags.offboard_control_signal_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
}

// The same with a NAV_RCL_ACT value outside the list, which maps to no action as well.
TEST_F(FailsafeTest, OffboardLossWithoutManualControlHoldsForUnlistedNavRclAct)
{
	int nav_rcl_act = 0;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
	failsafe_flags.manual_control_signal_lost = true;

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	failsafe_flags.offboard_control_signal_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
}

// With manual control available the Offboard loss fallback is untouched and goes to Position mode.
TEST_F(FailsafeTest, OffboardLossWithManualControlFallsBackToPosition)
{
	int nav_rcl_act = 7;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	failsafe_flags.offboard_control_signal_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::FallbackPosCtrl);
}

TEST_F(FailsafeTest, TrafficAvoidanceUnhealthyUsesTrafficAvoidActParam)
{
	// Each param value is exercised on its own fresh Failsafe instance, to avoid
	// action hysteresis/clear-conditions from one value leaking into the next.
	auto selectedActionFor = [](traffic_avoidance::FailsafeMode mode) {
		int32_t com_traff_avoid = static_cast<int32_t>(mode);
		param_set(param_handle(px4::params::COM_TRAFF_AVOID), &com_traff_avoid);

		// Disable the generic user-takeover hold delay (set to 5s in SetUp()) so a newly
		// triggered Return/Land is selected immediately instead of Hold-then-Return/Land.
		float com_fail_act_t = 0.f;
		param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);

		Failsafe failsafe(nullptr);

		failsafe_flags_s failsafe_flags{};
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
		failsafe_flags.traffic_avoidance_unhealthy = true;

		FailsafeBase::State state{};
		state.armed = true;
		state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

		failsafe.update(5_s, state, false, false, failsafe_flags);
		return failsafe.selectedAction();
	};

	EXPECT_EQ(selectedActionFor(traffic_avoidance::FailsafeMode::Disabled), FailsafeBase::Action::None);
	EXPECT_EQ(selectedActionFor(traffic_avoidance::FailsafeMode::Warning), FailsafeBase::Action::Warn);
	EXPECT_EQ(selectedActionFor(traffic_avoidance::FailsafeMode::Error), FailsafeBase::Action::Warn); // same as Warning in-flight
	EXPECT_EQ(selectedActionFor(traffic_avoidance::FailsafeMode::Return), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(traffic_avoidance::FailsafeMode::Land), FailsafeBase::Action::Land);
}

TEST_F(FailsafeTest, FallbackStabilizedRequiresManualControl)
{
	int nav_rcl_act = 2;
	param_set(param_handle(px4::params::NAV_RCL_ACT), &nav_rcl_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
	failsafe_flags.manual_control_signal_lost = true;

	FailsafeBase::State state{};
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_ALTCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	// If arming was allowed without manual control, RC loss is ignored until manual control returns.
	failsafe.update(time, state, false, false, failsafe_flags);

	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Losing altitude in AltCtl would normally fall back to Stabilized, but Stabilized needs manual control.
	failsafe_flags.local_altitude_invalid = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	// checkModeFallback returns Return from NAV_RCL_ACT. The framework then cascades Return -> Land -> Descend
	// because local altitude loss blocks both AUTO_RTL and AUTO_LAND.
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Descend);
}

TEST_F(FailsafeTest, NoNotificationWhileDisarmed)
{
	// Reproduces a bench case where losing the position estimate in PosCtl while disarmed emitted
	// "Failsafe warning:". checkModeFallback() registers a condition, but getSelectedAction() returns
	// None while disarmed, so there is no failsafe to report.
	Failsafe failsafe(nullptr);

	int notifications = 0;
	failsafe.setOnNotifyUserCallback(&countNotification, &notifications);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);

	FailsafeBase::State state{};
	state.armed = false;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);
	const int notifications_before = notifications;

	// Position estimate lost while sitting on the bench
	failsafe_flags.local_position_invalid = true;
	failsafe_flags.local_position_invalid_relaxed = true;
	failsafe_flags.local_velocity_invalid = true;
	failsafe_flags.global_position_invalid = true;
	failsafe_flags.global_position_invalid_relaxed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);

	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	EXPECT_EQ(notifications, notifications_before);

	// Arming with the same flags must report it, otherwise the check above passes trivially
	state.armed = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);

	EXPECT_NE(failsafe.selectedAction(), FailsafeBase::Action::None);
	EXPECT_GT(notifications, notifications_before);
}

TEST_F(FailsafeTest, NoNotificationAfterTermination)
{
	// Termination is latched and irreversible, so conditions failing afterwards cannot be acted upon
	// and must not produce a burst of warnings.
	FailsafeTester failsafe(nullptr);

	int notifications = 0;
	failsafe.setOnNotifyUserCallback(&countNotification, &notifications);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_TERMINATION;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
	const int notifications_before = notifications;

	// Links dropping out during termination
	failsafe_flags.gcs_connection_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
	EXPECT_EQ(notifications, notifications_before);

	failsafe_flags.manual_control_signal_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Terminate);
	EXPECT_EQ(notifications, notifications_before);
}

TEST_F(FailsafeTest, NotifiesAboutSubsumedCondition)
{
	// A new condition less severe than the active action still has to be reported once.
	FailsafeTester failsafe(nullptr);

	int notifications = 0;
	failsafe.setOnNotifyUserCallback(&countNotification, &notifications);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);

	// Offboard signal lost -> Hold (not delayed)
	failsafe_flags.offboard_control_signal_lost = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	const int notifications_before = notifications;

	// Warn is subsumed by the active Hold, so the action does not escalate, but the user is informed
	failsafe_flags.navigator_failure = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	EXPECT_EQ(notifications, notifications_before + 1);
}

TEST_F(FailsafeTest, NoNotificationForDisabledFailsafe)
{
	// A condition configured with Action::None is disabled and must stay silent.
	FailsafeTester failsafe(nullptr);

	int notifications = 0;
	failsafe.setOnNotifyUserCallback(&countNotification, &notifications);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);
	const int notifications_before = notifications;

	failsafe_flags.fd_imbalanced_prop = true;
	time += 10_ms;
	failsafe.update(time, state, false, false, failsafe_flags);

	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	EXPECT_EQ(notifications, notifications_before);
}

TEST_F(FailsafeTest, RoverUnsupportedDescendToDisarm)
{
	FailsafeTester failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROVER;
	hrt_abstime time = 3847124342;
	bool stick_override_request = false;

	// 1. Simulate a Rover by marking Descend as unsupported
	failsafe_flags.mode_not_supported |= (1u << vehicle_status_s::NAVIGATION_STATE_DESCEND);

	// 2. Trigger a failure that normally cascades to Hold, then Descend
	failsafe_flags.mission_failure = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;

	time += 10_ms;
	failsafe.update(time, state, false, stick_override_request, failsafe_flags);

	// 3. Advance time past the Hold delay (3+ seconds) to trigger the Descend fallback
	time += 6_s;
	failsafe.update(time, state, false, stick_override_request, failsafe_flags);

	// 4. Verify that because Descend is unsupported, the action safely diverted to Disarm
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Disarm);
}

TEST_F(FailsafeTest, FixedWingCannotRunFollowTargetOrOrbit)
{
	// Follow Target and Orbit only exist as multicopter flight tasks, and both clear
	// flag_control_auto_enabled.
	failsafe_flags_s fw_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_FIXED_WING, fw_flags);
	EXPECT_TRUE(fw_flags.mode_not_supported & (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET));
	EXPECT_TRUE(fw_flags.mode_not_supported & (1u << vehicle_status_s::NAVIGATION_STATE_ORBIT));

	// Both stay available for multicopters, including a VTOL in hover
	failsafe_flags_s mc_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, mc_flags);
	EXPECT_FALSE(mc_flags.mode_not_supported & (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET));
	EXPECT_FALSE(mc_flags.mode_not_supported & (1u << vehicle_status_s::NAVIGATION_STATE_ORBIT));

	// A vehicle that ends up in Follow Target as a fixed-wing gets taken out of it
	Failsafe failsafe(nullptr);

	FailsafeBase::State state{};
	state.armed = true;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, fw_flags);

	// Advance past the COM_FAIL_ACT_T hold delay set in SetUp()
	time += 6_s;
	const uint8_t updated_user_intended_mode = failsafe.update(time, state, false, false, fw_flags);

	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
	// The user intention stays on Follow Target, but the mode actually flown is RTL
	EXPECT_EQ(FailsafeBase::modeFromAction(failsafe.selectedAction(), updated_user_intended_mode),
		  vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
}

TEST_F(FailsafeTest, RoverSupportsOnlyTheModesTheRoverModulesHandle)
{
	// GIVEN: the modes the rover modules generate setpoints for (generateSetpoints() of rover_ackermann,
	// rover_differential and rover_mecanum), plus Termination, which commander handles itself.
	// External modes are handled outside getModeRequirements().
	const uint32_t rover_modes = (1u << vehicle_status_s::NAVIGATION_STATE_MANUAL)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_MANUAL_PARKING)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_ACRO)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_STAB)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_POSCTL)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_AUTO_LAND)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_GUIDED_COURSE)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_OFFBOARD)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_TERMINATION);

	// WHEN: the mode requirements are set up for a rover
	failsafe_flags_s rover_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROVER, rover_flags);

	// THEN: exactly these modes are offered, every other one is marked as not supported
	EXPECT_EQ(mode_util::getValidNavStates(rover_flags.mode_not_supported), rover_modes);
}

TEST_F(FailsafeTest, FixedWingMissionTakeoffWithoutPosition)
{
	// A fixed-wing takeoff can be flown without a position estimate, in Takeoff mode as well as
	// during the takeoff item of a mission. Only once the takeoff is done does the mission need a position.
	failsafe_flags_s fw_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_FIXED_WING, fw_flags);
	fw_flags.local_position_invalid = true;
	fw_flags.local_position_invalid_relaxed = true;
	fw_flags.global_position_invalid = true;
	fw_flags.global_position_invalid_relaxed = true;

	Failsafe failsafe(nullptr);

	FailsafeBase::State state{};
	state.armed = true;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	state.fw_mission_takeoff = true;
	hrt_abstime time = 5_s;

	// Advance past the COM_FAIL_ACT_T hold delay set in SetUp()
	failsafe.update(time, state, false, false, fw_flags);
	time += 6_s;
	failsafe.update(time, state, false, false, fw_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// Takeoff item done: the mission cannot continue without a position
	state.fw_mission_takeoff = false;
	failsafe.update(time, state, false, false, fw_flags);
	time += 6_s;
	failsafe.update(time, state, false, false, fw_flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Descend);
}

TEST_F(FailsafeTest, GnssLostUsesGnssLossActParam)
{
	// Each param value is exercised on its own fresh Failsafe instance, to avoid
	// action hysteresis/clear-conditions from one value leaking into the next.
	auto selectedActionFor = [](int32_t com_gnssloss_act) {
		param_set(param_handle(px4::params::COM_GNSSLOSS_ACT), &com_gnssloss_act);

		// Disable the generic user-takeover hold delay (set to 5s in SetUp()) so a newly
		// triggered RTL/Land is selected immediately instead of Hold-then-RTL/Land.
		float com_fail_act_t = 0.f;
		param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);

		Failsafe failsafe(nullptr);

		failsafe_flags_s failsafe_flags{};
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);
		failsafe_flags.gnss_lost = true;

		FailsafeBase::State state{};
		state.armed = true;
		state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

		failsafe.update(5_s, state, false, false, failsafe_flags);
		return failsafe.selectedAction();
	};

	EXPECT_EQ(selectedActionFor(0), FailsafeBase::Action::Warn); // Warning
	EXPECT_EQ(selectedActionFor(1), FailsafeBase::Action::RTL); // Return
	EXPECT_EQ(selectedActionFor(2), FailsafeBase::Action::Land); // Land
	EXPECT_EQ(selectedActionFor(3), FailsafeBase::Action::Terminate); // Terminate
	// "Warning, block arming" only differs from Warning on the ground, in flight both just warn
	EXPECT_EQ(selectedActionFor(4), FailsafeBase::Action::Warn); // Warning, block arming
}

TEST_F(FailsafeTest, BatteryFailsafeUsesLowBatActParam)
{
	// Each param value is exercised on its own fresh Failsafe instance, to avoid
	// action hysteresis/clear-conditions from one value leaking into the next.
	auto selectedActionFor = [](int32_t com_low_bat_act, uint8_t battery_warning, bool remaining_flight_time_low) {
		param_set(param_handle(px4::params::COM_LOW_BAT_ACT), &com_low_bat_act);

		// Disable the generic user-takeover hold delay (set to 5s in SetUp()) so a newly
		// triggered RTL/Land is selected immediately instead of Hold-then-RTL/Land.
		float com_fail_act_t = 0.f;
		param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);

		Failsafe failsafe(nullptr);

		failsafe_flags_s failsafe_flags{};
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);

		FailsafeBase::State state{};
		state.armed = true;
		state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

		// Arm without battery warning, a battery warning that is already present at arming only warns
		failsafe.update(5_s, state, false, false, failsafe_flags);

		failsafe_flags.battery_warning = battery_warning;
		failsafe_flags.battery_low_remaining_time = remaining_flight_time_low;
		failsafe.update(5_s + 10_ms, state, false, false, failsafe_flags);
		return failsafe.selectedAction();
	};

	static constexpr uint8_t kNone = battery_status_s::WARNING_NONE;
	static constexpr uint8_t kCritical = battery_status_s::WARNING_CRITICAL;
	static constexpr uint8_t kEmergency = battery_status_s::WARNING_EMERGENCY;

	// Remaining flight time low: only the distance-aware return options return, all others warn
	EXPECT_EQ(selectedActionFor(0, kNone, true), FailsafeBase::Action::Warn); // Warning
	EXPECT_EQ(selectedActionFor(2, kNone, true), FailsafeBase::Action::Warn); // Land mode
	// Distance-aware return, Critical level return, Emergency level land
	EXPECT_EQ(selectedActionFor(3, kNone, true), FailsafeBase::Action::RTL);
	// Distance-aware return, Critical level return, Emergency level terminate
	EXPECT_EQ(selectedActionFor(4, kNone, true), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(5, kNone, true), FailsafeBase::Action::Warn); // Critical level return, Emergency level land
	EXPECT_EQ(selectedActionFor(6, kNone, true), FailsafeBase::Action::Warn); // Critical level return, Emergency level terminate

	// Battery levels: the options without distance-aware return act like the ones with it
	EXPECT_EQ(selectedActionFor(3, kCritical, false), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(5, kCritical, false), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(4, kCritical, false), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(6, kCritical, false), FailsafeBase::Action::RTL);
	EXPECT_EQ(selectedActionFor(3, kEmergency, false), FailsafeBase::Action::Land);
	EXPECT_EQ(selectedActionFor(5, kEmergency, false), FailsafeBase::Action::Land);
	EXPECT_EQ(selectedActionFor(4, kEmergency, false), FailsafeBase::Action::Terminate);
	EXPECT_EQ(selectedActionFor(6, kEmergency, false), FailsafeBase::Action::Terminate);
}

TEST_F(FailsafeTest, GnssLostRecoversDuringHoldDelay)
{
	int32_t com_gnssloss_act = 1; // Return
	param_set(param_handle(px4::params::COM_GNSSLOSS_ACT), &com_gnssloss_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);

	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// GNSS lost -> Hold
	time += 10_ms;
	failsafe_flags.gnss_lost = true;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);

	// Recovers during the Hold delay -> back to the mission
	time += 300_ms;
	failsafe_flags.gnss_lost = false;
	uint8_t updated_user_intented_mode = failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	ASSERT_EQ(updated_user_intented_mode, state.user_intended_mode);

	// Lost for longer than the Hold delay -> RTL
	time += 20_s;
	failsafe_flags.gnss_lost = true;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	time += 6_s;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Recovering now does not abort the RTL
	time += 10_ms;
	failsafe_flags.gnss_lost = false;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
}

TEST_F(FailsafeTest, GnssRecoveryDoesNotAbortRtlWhenAnotherFailsafeStartsADelay)
{
	int32_t com_gnssloss_act = 1; // Return
	param_set(param_handle(px4::params::COM_GNSSLOSS_ACT), &com_gnssloss_act);

	Failsafe failsafe(nullptr);

	failsafe_flags_s failsafe_flags{};
	mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, failsafe_flags);

	FailsafeBase::State state{};
	state.armed = true;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	hrt_abstime time = 5_s;

	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);

	// GNSS lost for longer than the Hold delay -> RTL
	time += 10_ms;
	failsafe_flags.gnss_lost = true;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::Hold);
	time += 6_s;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Let the start delay refill, so that a new failsafe starts a delay again
	time += 8_s;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);

	// Another failsafe starts a delay on the same update as GNSS recovers: the RTL continues
	time += 10_ms;
	failsafe_flags.navigator_failure = true;
	failsafe_flags.gnss_lost = false;
	failsafe.update(time, state, false, false, failsafe_flags);
	ASSERT_EQ(failsafe.selectedAction(), FailsafeBase::Action::RTL);
}

using Action = FailsafeBase::Action;

// Values of GF_ACTION and GF_CONT_ACTION.
static constexpr int32_t kNone = 0;
static constexpr int32_t kWarning = 1;
static constexpr int32_t kHold = 2;
static constexpr int32_t kReturn = 3;
static constexpr int32_t kTerminate = 4;
static constexpr int32_t kLand = 5;

// The emergency and the contingency geofence are two failsafes: the more severe action wins.
class GeofenceFailsafeTest : public FailsafeTest
{
public:
	void SetUp() override
	{
		FailsafeTest::SetUp();

		// No Hold delay, so that Return and Land are selected immediately.
		const float com_fail_act_t = 0.f;
		param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);
		reset();
	}

	void TearDown() override
	{
		param_reset(param_handle(px4::params::GF_CONT_ACTION));
		param_reset(param_handle(px4::params::GF_ACTION));
	}

	// An armed multicopter in a mission, inside both fences.
	void reset()
	{
		_flags = {};
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, _flags);
		_state = {};
		_state.armed = true;
		_state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
		_state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	}

	// Params are read when the Failsafe is constructed.
	void setActions(int32_t gf_cont_action, int32_t gf_action)
	{
		param_set(param_handle(px4::params::GF_CONT_ACTION), &gf_cont_action);
		param_set(param_handle(px4::params::GF_ACTION), &gf_action);
	}

	Action update(Failsafe &failsafe, bool mode_switch = false, bool stick_movement = false)
	{
		_time += 10_ms;
		failsafe.update(_time, _state, mode_switch, stick_movement, _flags);
		return failsafe.selectedAction();
	}

	failsafe_flags_s _flags{};
	FailsafeBase::State _state{};
	hrt_abstime _time{5_s};
};

// Names each case of a parameterized test after its row.
template <typename Case>
static const char *caseName(const ::testing::TestParamInfo<Case> &info)
{
	return info.param.name;
}

// One geofence with an action parameter, and the action the failsafe selects when it is breached.
struct GeofenceActionCase {
	const char *name;
	bool contingency;
	int32_t parameter;
	Action action;
};

// Every value of GF_ACTION and GF_CONT_ACTION, and 6, which is not a valid value.
class GeofenceParameterTest : public GeofenceFailsafeTest, public ::testing::WithParamInterface<GeofenceActionCase> {};

TEST_P(GeofenceParameterTest, MapsTheActionParameter)
{
	const GeofenceActionCase &c = GetParam();
	setActions(c.contingency ? c.parameter : kNone, c.contingency ? kNone : c.parameter);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	_flags.gf_cont_breach = c.contingency;
	_flags.gf_emer_breach = !c.contingency;
	EXPECT_EQ(update(failsafe), c.action);
}

INSTANTIATE_TEST_SUITE_P(Parameters, GeofenceParameterTest, ::testing::Values(
				 GeofenceActionCase{"EmergencyNone", false, kNone, Action::None},
				 GeofenceActionCase{"EmergencyWarning", false, kWarning, Action::Warn},
				 GeofenceActionCase{"EmergencyHold", false, kHold, Action::Hold},
				 GeofenceActionCase{"EmergencyReturn", false, kReturn, Action::RTL},
				 GeofenceActionCase{"EmergencyTerminate", false, kTerminate, Action::Terminate},
				 GeofenceActionCase{"EmergencyLand", false, kLand, Action::Land},
				 GeofenceActionCase{"EmergencyUnknown", false, 6, Action::Warn},
				 GeofenceActionCase{"ContingencyNone", true, kNone, Action::None},
				 GeofenceActionCase{"ContingencyWarning", true, kWarning, Action::Warn},
				 GeofenceActionCase{"ContingencyHold", true, kHold, Action::Hold},
				 GeofenceActionCase{"ContingencyReturn", true, kReturn, Action::RTL},
				 // Terminate is reserved for the emergency geofence.
				 GeofenceActionCase{"ContingencyTerminate", true, kTerminate, Action::Warn},
				 GeofenceActionCase{"ContingencyLand", true, kLand, Action::Land},
				 GeofenceActionCase{"ContingencyUnknown", true, 6, Action::Warn}),
			 caseName<GeofenceActionCase>);

// The actions a pilot can take over from: Hold, Return and Land.
class GeofenceActionTest : public GeofenceFailsafeTest, public ::testing::WithParamInterface<GeofenceActionCase> {};

TEST_P(GeofenceActionTest, TakeoverClearsOnReentryAndANewBreachActsAgain)
{
	const GeofenceActionCase &c = GetParam();
	setActions(c.contingency ? c.parameter : kNone, c.contingency ? kNone : c.parameter);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	bool &breached = c.contingency ? _flags.gf_cont_breach : _flags.gf_emer_breach;
	breached = true;
	ASSERT_EQ(update(failsafe), c.action);

	// Without a Hold delay, stick movement does not take over.
	EXPECT_EQ(update(failsafe, false, true), c.action);
	EXPECT_FALSE(failsafe.userTakeoverActive());

	// Clearing the breach alone must not cancel an established action.
	breached = false;
	EXPECT_EQ(update(failsafe), c.action);
	EXPECT_EQ(update(failsafe), c.action);
	breached = true;
	ASSERT_EQ(update(failsafe), c.action);

	// A GoTo requests Hold, even when the failsafe is already holding.
	_state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
	EXPECT_EQ(update(failsafe, true), Action::Warn);
	EXPECT_TRUE(failsafe.userTakeoverActive());
	EXPECT_EQ(update(failsafe), Action::Warn); // still outside

	breached = false;
	update(failsafe);
	EXPECT_EQ(update(failsafe), Action::None);
	EXPECT_FALSE(failsafe.userTakeoverActive());
	breached = true;
	EXPECT_EQ(update(failsafe), c.action);
	EXPECT_FALSE(failsafe.userTakeoverActive());
}

TEST_P(GeofenceActionTest, CannotBeDeferred)
{
	const GeofenceActionCase &c = GetParam();
	setActions(c.contingency ? c.parameter : kNone, c.contingency ? kNone : c.parameter);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	ASSERT_TRUE(failsafe.deferFailsafes(true, -1));
	_flags.gf_cont_breach = c.contingency;
	_flags.gf_emer_breach = !c.contingency;
	EXPECT_EQ(update(failsafe), c.action);
}

INSTANTIATE_TEST_SUITE_P(Actions, GeofenceActionTest, ::testing::Values(
				 GeofenceActionCase{"EmergencyHold", false, kHold, Action::Hold},
				 GeofenceActionCase{"EmergencyReturn", false, kReturn, Action::RTL},
				 GeofenceActionCase{"EmergencyLand", false, kLand, Action::Land},
				 GeofenceActionCase{"ContingencyHold", true, kHold, Action::Hold},
				 GeofenceActionCase{"ContingencyReturn", true, kReturn, Action::RTL},
				 GeofenceActionCase{"ContingencyLand", true, kLand, Action::Land}),
			 caseName<GeofenceActionCase>);

// The action of each geofence alone, and the action once both are breached.
struct GeofenceActionPairCase {
	const char *name;
	int32_t gf_cont_action;
	Action cont_action;
	int32_t gf_action;
	Action action;
	Action both;
};

class GeofenceActionPairTest : public GeofenceFailsafeTest,
	public ::testing::WithParamInterface<GeofenceActionPairCase> {};

TEST_P(GeofenceActionPairTest, MoreSevereActionWinsContingencyBreachFirst)
{
	const GeofenceActionPairCase &c = GetParam();
	setActions(c.gf_cont_action, c.gf_action);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	_flags.gf_cont_breach = true;
	EXPECT_EQ(update(failsafe), c.cont_action);
	_flags.gf_emer_breach = true;
	EXPECT_EQ(update(failsafe), c.both);
	EXPECT_EQ(update(failsafe), c.both);
}

TEST_P(GeofenceActionPairTest, MoreSevereActionWinsEmergencyBreachFirst)
{
	const GeofenceActionPairCase &c = GetParam();
	setActions(c.gf_cont_action, c.gf_action);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	_flags.gf_emer_breach = true;
	EXPECT_EQ(update(failsafe), c.action);
	_flags.gf_cont_breach = true;
	EXPECT_EQ(update(failsafe), c.both);
	EXPECT_EQ(update(failsafe), c.both);
}

TEST_P(GeofenceActionPairTest, MoreSevereActionWinsBothBreachesTogether)
{
	const GeofenceActionPairCase &c = GetParam();
	setActions(c.gf_cont_action, c.gf_action);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	_flags.gf_cont_breach = true;
	_flags.gf_emer_breach = true;
	EXPECT_EQ(update(failsafe), c.both);
	EXPECT_EQ(update(failsafe), c.both);
}

INSTANTIATE_TEST_SUITE_P(ActionPairs, GeofenceActionPairTest, ::testing::Values(
				 GeofenceActionPairCase{"ContingencyHoldEmergencyLand",
						 kHold, Action::Hold, kLand, Action::Land, Action::Land},
				 GeofenceActionPairCase{"ContingencyReturnEmergencyTerminate",
						 kReturn, Action::RTL, kTerminate, Action::Terminate, Action::Terminate},
				 // A Land in progress is not downgraded.
				 GeofenceActionPairCase{"ContingencyLandEmergencyHold",
						 kLand, Action::Land, kHold, Action::Hold, Action::Land},
				 // An emergency Warning keeps the Hold.
				 GeofenceActionPairCase{"ContingencyHoldEmergencyWarning",
						 kHold, Action::Hold, kWarning, Action::Warn, Action::Hold},
				 GeofenceActionPairCase{"ContingencyHoldEmergencyNone",
						 kHold, Action::Hold, kNone, Action::None, Action::Hold}),
			 caseName<GeofenceActionPairCase>);

// An emergency geofence action, and whether a takeover after the contingency geofence Hold survives its breach.
struct ContGeofenceTakeoverCase {
	const char *name;
	int32_t gf_action;
	Action action;
	bool takeover;
};

class ContGeofenceTakeoverTest : public GeofenceFailsafeTest,
	public ::testing::WithParamInterface<ContGeofenceTakeoverCase> {};

// Taking over after the contingency geofence action must not disable the emergency geofence action.
TEST_P(ContGeofenceTakeoverTest, EmergencyBreachStillActs)
{
	const ContGeofenceTakeoverCase &c = GetParam();
	setActions(kHold, c.gf_action);
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);

	_flags.gf_cont_breach = true;
	ASSERT_EQ(update(failsafe), Action::Hold);

	// Mode switch -> user takeover
	_state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	ASSERT_EQ(update(failsafe, true), Action::Warn);
	ASSERT_TRUE(failsafe.userTakeoverActive());

	// The pilot flies on and breaches the emergency geofence
	_flags.gf_emer_breach = true;
	EXPECT_EQ(update(failsafe), c.action);
	EXPECT_EQ(failsafe.userTakeoverActive(), c.takeover);
}

INSTANTIATE_TEST_SUITE_P(EmergencyActions, ContGeofenceTakeoverTest, ::testing::Values(
				 ContGeofenceTakeoverCase{"EmergencyLand", kLand, Action::Land, false},
				 // Also for the same action as the contingency geofence.
				 ContGeofenceTakeoverCase{"EmergencyHold", kHold, Action::Hold, false},
				 ContGeofenceTakeoverCase{"EmergencyWarning", kWarning, Action::Warn, true}),
			 caseName<ContGeofenceTakeoverCase>);

#if CONFIG_NAVIGATOR_ADSB
static constexpr uint8_t kNoConflict = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
static constexpr uint8_t kLowConflict = detect_and_avoid_s::DAA_CONFLICT_LVL_LOW;
static constexpr uint8_t kMediumConflict = detect_and_avoid_s::DAA_CONFLICT_LVL_MEDIUM;
static constexpr uint8_t kHighConflict = detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH;
static constexpr uint8_t kCriticalConflict = detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL;

// An armed multicopter in a mission, where DAA requests actions for traffic conflicts. COM_FAIL_ACT_T is 5 s.
class TrafficConflictFailsafeTest : public FailsafeTest
{
public:
	void SetUp() override
	{
		FailsafeTest::SetUp();
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, _flags);
		_state.armed = true;
		_state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
		_state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	}

	void TearDown() override
	{
		param_reset(param_handle(px4::params::GF_ACTION));
		param_reset(param_handle(px4::params::COM_TRAFF_AVOID));
		param_reset(param_handle(px4::params::COM_POS_LOW_ACT));
		param_reset(param_handle(px4::params::COM_GNSSLOSS_ACT));
		param_reset(param_handle(px4::params::COM_LOW_BAT_ACT));
	}

	void request(uint8_t level, uint8_t action)
	{
		_state.traffic_conflict_level = level;
		_state.traffic_conflict_action = action;
	}

	// Params are read when the Failsafe is constructed: no Hold delay, and the geofence action.
	void setGeofenceActionWithoutDelay(int32_t gf_action)
	{
		const float com_fail_act_t = 0.f;
		param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);
		param_set(param_handle(px4::params::GF_ACTION), &gf_action);
	}

	Action update(Failsafe &failsafe, bool mode_switch = false)
	{
		_time += 10_ms;
		failsafe.update(_time, _state, mode_switch, false, _flags);
		return failsafe.selectedAction();
	}

	failsafe_flags_s _flags{};
	FailsafeBase::State _state{};
	hrt_abstime _time{5_s};
};

// WHY: DAA used to switch the mode itself, at once, and the pilot could switch away.
// WHAT: the requested action starts without the COM_FAIL_ACT_T Hold, and a mode switch takes over.
TEST_F(TrafficConflictFailsafeTest, ActsAtOnceAndThePilotCanTakeOver)
{
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::RTL);

	EXPECT_EQ(update(failsafe, true), Action::Warn);
	EXPECT_TRUE(failsafe.userTakeoverActive());
}

// WHAT: moving the sticks also takes over a traffic conflict action, with or without COM_FAIL_ACT_T.
TEST_F(TrafficConflictFailsafeTest, ThePilotCanTakeOverWithTheSticks)
{
	// without the Hold delay, other failsafe actions only allow a mode switch
	const float com_fail_act_t = 0.f;
	param_set(param_handle(px4::params::COM_FAIL_ACT_T), &com_fail_act_t);
	Failsafe failsafe(nullptr);
	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_LAND);
	ASSERT_EQ(update(failsafe), Action::Land);

	_time += 10_ms;
	failsafe.update(_time, _state, false, true, _flags);
	EXPECT_EQ(failsafe.selectedAction(), Action::Warn);
	EXPECT_TRUE(failsafe.userTakeoverActive());
}

// WHY: during the Hold delay of a battery Land the mode was Hold, so a DAA Return replaced the Land.
// WHAT: a traffic Return does not cut the Hold delay of a more severe battery Land, which starts on time.
TEST_F(TrafficConflictFailsafeTest, ALessSevereRequestKeepsTheHoldDelayOfAnotherFailsafe)
{
	const int32_t low_bat_land = 2;
	param_set(param_handle(px4::params::COM_LOW_BAT_ACT), &low_bat_land);
	Failsafe failsafe(nullptr);
	int notifications = 0;
	failsafe.setOnNotifyUserCallback(&countNotification, &notifications);
	ASSERT_EQ(update(failsafe), Action::None);
	_flags.battery_warning = battery_status_s::WARNING_CRITICAL;
	ASSERT_EQ(update(failsafe), Action::Hold); // the battery Land waits COM_FAIL_ACT_T (5 s)
	ASSERT_EQ(notifications, 1);

	_time += 1_s;
	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::Hold);
	EXPECT_EQ(notifications, 2); // the Return request counts: it is announced, then waits behind the Land

	_time += 3800_ms; // 4.82 s after the battery warning
	EXPECT_EQ(update(failsafe), Action::Hold);

	_time += 200_ms;
	EXPECT_EQ(update(failsafe), Action::Land);
}

// WHY: DAA's mode switch acted at once, also while another failsafe held for COM_FAIL_ACT_T before its action.
// WHAT: a traffic Land starts during the Hold delay of a geofence Return.
TEST_F(TrafficConflictFailsafeTest, DoesNotWaitForTheHoldDelayOfAnotherFailsafe)
{
	const int32_t gf_return = 3;
	param_set(param_handle(px4::params::GF_ACTION), &gf_return);
	Failsafe failsafe(nullptr);
	_flags.gf_emer_breach = true;
	ASSERT_EQ(update(failsafe), Action::Hold); // the geofence Return waits COM_FAIL_ACT_T (5 s)

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_LAND);
	EXPECT_EQ(update(failsafe), Action::Land);
}

// WHAT: a traffic Return starts during the Hold delay of a geofence Return, the same action, in whatever order the
// failsafe stores the two actions.
TEST_F(TrafficConflictFailsafeTest, DoesNotWaitForTheHoldDelayOfTheSameAction)
{
	const int32_t gf_return = 3;
	param_set(param_handle(px4::params::GF_ACTION), &gf_return);
	const int32_t traffic_avoid_disabled = 0;
	param_set(param_handle(px4::params::COM_TRAFF_AVOID), &traffic_avoid_disabled);

	for (bool slot_held : {false, true}) {
		SCOPED_TRACE(slot_held ? "traffic conflict stored after the geofence" : "traffic conflict stored before the geofence");
		Failsafe failsafe(nullptr);
		_flags = {};
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, _flags);
		request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);

		// A condition without action (COM_TRAFF_AVOID disabled) holds a slot while the geofence takes the next one,
		// then frees it for the traffic conflict.
		_flags.traffic_avoidance_unhealthy = slot_held;
		ASSERT_EQ(update(failsafe), Action::None);
		_flags.gf_emer_breach = true;
		ASSERT_EQ(update(failsafe), Action::Hold);
		_flags.traffic_avoidance_unhealthy = false;
		ASSERT_EQ(update(failsafe), Action::Hold);

		request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
		EXPECT_EQ(update(failsafe), Action::RTL);
	}
}

// WHAT: a request that ended at touchdown does not act again after disarming and arming.
TEST_F(TrafficConflictFailsafeTest, AnEndedRequestDoesNotActAfterRearming)
{
	Failsafe failsafe(nullptr);
	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_LAND);
	ASSERT_EQ(update(failsafe), Action::Land);

	// DAA ends the request at touchdown, the conflict level holds
	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	ASSERT_EQ(update(failsafe), Action::Land);

	_state.armed = false;
	update(failsafe);
	_state.armed = true;
	EXPECT_EQ(update(failsafe), Action::None);
}

// WHY: DAA acted again at every higher conflict level, also after the pilot took over.
// WHAT: the takeover holds while the level holds, a higher level acts again, even with the same action.
TEST_F(TrafficConflictFailsafeTest, AHigherLevelActsAgainAfterATakeover)
{
	Failsafe failsafe(nullptr);
	request(kMediumConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	ASSERT_EQ(update(failsafe), Action::RTL);
	ASSERT_EQ(update(failsafe, true), Action::Warn);

	EXPECT_EQ(update(failsafe), Action::Warn);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::RTL);
}

// WHY: DAA compared its action with the current mode, so it skipped a Return while any landing ran.
// WHAT: the more severe action wins: a geofence Land keeps landing when DAA requests Return.
TEST_F(TrafficConflictFailsafeTest, ATrafficReturnDoesNotStopAGeofenceLanding)
{
	setGeofenceActionWithoutDelay(5); // Land
	Failsafe failsafe(nullptr);
	_flags.gf_emer_breach = true;
	ASSERT_EQ(update(failsafe), Action::Land);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::Land);
}

// A DAA Return is pending while low position accuracy causes a Land in Mission.
TEST_F(TrafficConflictFailsafeTest, PendingReturnExpiresWhenTrafficClearsBeforePositionRecovers)
{
	const int32_t pos_low_land = 5;
	param_set(param_handle(px4::params::COM_POS_LOW_ACT), &pos_low_land);
	Failsafe failsafe(nullptr);
	_flags.position_accuracy_low = true;
	ASSERT_EQ(update(failsafe), Action::Land);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	ASSERT_EQ(update(failsafe), Action::Land);
	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	ASSERT_EQ(update(failsafe), Action::Land);

	_flags.position_accuracy_low = false;
	EXPECT_EQ(update(failsafe), Action::None);
}

TEST_F(TrafficConflictFailsafeTest, PendingReturnStartsWhenPositionRecoversAndStaysAfterTrafficClears)
{
	const int32_t pos_low_land = 5;
	param_set(param_handle(px4::params::COM_POS_LOW_ACT), &pos_low_land);
	Failsafe failsafe(nullptr);
	_flags.position_accuracy_low = true;
	ASSERT_EQ(update(failsafe), Action::Land);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	ASSERT_EQ(update(failsafe), Action::Land);
	_flags.position_accuracy_low = false;
	ASSERT_EQ(update(failsafe), Action::RTL);

	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	EXPECT_EQ(update(failsafe), Action::RTL);
	EXPECT_EQ(update(failsafe, true), Action::None);
}

TEST_F(TrafficConflictFailsafeTest, PendingHoldExpiresDuringTheDelayOfAGnssLossLand)
{
	const int32_t gnss_loss_land = 2;
	param_set(param_handle(px4::params::COM_GNSSLOSS_ACT), &gnss_loss_land);
	Failsafe failsafe(nullptr);
	_flags.gnss_lost = true;
	ASSERT_EQ(update(failsafe), Action::Hold); // COM_FAIL_ACT_T delay before Land

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_HOLD);
	ASSERT_EQ(update(failsafe), Action::Hold);
	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	ASSERT_EQ(update(failsafe), Action::Hold);

	_flags.gnss_lost = false; // GNSS recovered during the delay
	EXPECT_EQ(update(failsafe), Action::None);
}

TEST_F(TrafficConflictFailsafeTest, EqualTrafficReturnStaysAfterBothConditionsClear)
{
	const int32_t pos_low_return = 3;
	param_set(param_handle(px4::params::COM_POS_LOW_ACT), &pos_low_return);
	Failsafe failsafe(nullptr);
	_flags.position_accuracy_low = true;
	ASSERT_EQ(update(failsafe), Action::RTL);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	ASSERT_EQ(update(failsafe), Action::RTL);
	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	ASSERT_EQ(update(failsafe), Action::RTL);

	_flags.position_accuracy_low = false;
	EXPECT_EQ(update(failsafe), Action::RTL);
}

// WHAT: the more severe action wins: a traffic Land replaces a geofence Hold.
TEST_F(TrafficConflictFailsafeTest, ATrafficLandingReplacesAGeofenceHold)
{
	setGeofenceActionWithoutDelay(2); // Hold
	Failsafe failsafe(nullptr);
	_flags.gf_emer_breach = true;
	ASSERT_EQ(update(failsafe), Action::Hold);

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_LAND);
	EXPECT_EQ(update(failsafe), Action::Land);
}

// WHY: the mode command DAA sent was rejected when Return could not run, and DAA did not try again at that level.
// WHAT: a traffic Return without a home position lands instead.
TEST_F(TrafficConflictFailsafeTest, AReturnThatCannotRunLands)
{
	Failsafe failsafe(nullptr);
	_flags.home_position_invalid = true;

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::Land);

	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	EXPECT_EQ(update(failsafe), Action::Land);
	_flags.home_position_invalid = false;
	EXPECT_EQ(update(failsafe), Action::RTL);
}

// WHY: the mode DAA switched to stayed after the conflict ended, until the pilot switched mode.
// WHAT: the action stays when the conflict drops to a lower level or ends, until a mode switch.
TEST_F(TrafficConflictFailsafeTest, TheActionStaysUntilAModeSwitch)
{
	Failsafe failsafe(nullptr);
	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_LAND);
	ASSERT_EQ(update(failsafe), Action::Land);

	request(kLowConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	EXPECT_EQ(update(failsafe), Action::Land);

	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	EXPECT_EQ(update(failsafe), Action::Land);

	EXPECT_EQ(update(failsafe, true), Action::None);
}

// WHY: DAA switched the mode like the pilot does, which deferring failsafes does not hold back.
// WHAT: a traffic conflict action starts while failsafes are deferred.
TEST_F(TrafficConflictFailsafeTest, IsNotDeferred)
{
	Failsafe failsafe(nullptr);
	ASSERT_EQ(update(failsafe), Action::None);
	ASSERT_TRUE(failsafe.deferFailsafes(true, 0));

	request(kHighConflict, detect_and_avoid_most_urgent_s::ACTION_RETURN);
	EXPECT_EQ(update(failsafe), Action::RTL);
}

// WHAT: a traffic Terminate cannot be taken over and stays after the conflict ends.
TEST_F(TrafficConflictFailsafeTest, TerminateStays)
{
	Failsafe failsafe(nullptr);
	request(kCriticalConflict, detect_and_avoid_most_urgent_s::ACTION_TERMINATE);
	ASSERT_EQ(update(failsafe), Action::Terminate);

	request(kNoConflict, detect_and_avoid_most_urgent_s::ACTION_NONE);
	EXPECT_EQ(update(failsafe, true), Action::Terminate);
}

#endif // CONFIG_NAVIGATOR_ADSB
