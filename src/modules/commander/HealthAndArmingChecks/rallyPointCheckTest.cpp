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

#include "checks/rallyPointCheck.hpp"
#include "../ModeUtil/mode_requirements.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/health_report.h>
#include <uORB/topics/rtl_status.h>

// to run: make tests TESTFILTER=rallyPointCheck

/* EVENT
 * @skip-file
 */

class RallyPointChecksTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset(param_find("COM_ARM_RTL_REQ"));
		setParam("RTL_TYPE", kRtlTypeRallyPointOnly);
	}

	static void setParam(const char *name, int32_t value)
	{
		param_set(param_find(name), &value);
	}

	// Publish the rally point Return selected, run the check and keep its results for the assertions.
	void runCheck(uint8_t safe_point_index, uint8_t nav_state = vehicle_status_s::NAVIGATION_STATE_MANUAL,
		      uint8_t user_intention = vehicle_status_s::NAVIGATION_STATE_MANUAL)
	{
		rtl_status_s rtl_status{};
		rtl_status.timestamp = hrt_absolute_time();
		rtl_status.safe_point_index = safe_point_index;
		_rtl_status_pub.publish(rtl_status);
		runCheckWithoutStatus(nav_state, user_intention);
	}

	void runCheckWithoutStatus(uint8_t nav_state = vehicle_status_s::NAVIGATION_STATE_MANUAL,
				   uint8_t user_intention = vehicle_status_s::NAVIGATION_STATE_MANUAL)
	{
		vehicle_status_s status{};
		status.arming_state = _armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
		status.nav_state = nav_state;
		status.nav_state_user_intention = user_intention;
		status.nav_state_display = _nav_state_display;
		Context context{status};
		_check.updateParams();
		Report reporter{_failsafe_flags, 0};

		if (_return_replaced) {
			reporter.setReplacedByExternalMode(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		}

		// What Report::prepare() does before the checks run
		mode_util::getModeRequirements(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, _failsafe_flags);
		_check.checkAndReport(context, reporter);
		_can_arm = reporter.armingCheckResults().can_arm;
		_can_run = reporter.armingCheckResults().can_run;
		reporter.getHealthReport(_report);
	}

	bool armingError() const
	{
		return _report.arming_check_error_flags & (uint64_t)health_component_t::system;
	}

	bool armingWarning() const
	{
		return _report.arming_check_warning_flags & (uint64_t)health_component_t::system;
	}

	bool returnCanRun() const { return (static_cast<uint32_t>(_can_run) & kReturnMode) != 0; }
	bool returnBlockedForFailsafes() const { return (_failsafe_flags.mode_req_other & kReturnMode) != 0; }
	bool returnNeedsHome() const { return (_failsafe_flags.mode_req_home_position & kReturnMode) != 0; }

	static constexpr int32_t kRtlTypeRallyPointOnly = 5;
	static constexpr uint8_t kNoRallyPoint = UINT8_MAX; // safe_point_index when Return found none
	static constexpr uint32_t kReturnMode = 1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;

	bool _armed{false};
	bool _return_replaced{false}; // an external mode replaces Return
	uint8_t _nav_state_display{vehicle_status_s::NAVIGATION_STATE_MANUAL};
	failsafe_flags_s _failsafe_flags{};
	health_report_s _report{};
	NavModes _can_arm{NavModes::None};
	NavModes _can_run{NavModes::None};
	RallyPointChecks _check;
	uORB::Publication<rtl_status_s> _rtl_status_pub{ORB_ID(rtl_status)};
};

// rtl_status stays advertised for the rest of the process, so this case runs before any that publishes it.
TEST_F(RallyPointChecksTest, WaitsForReturnToReport)
{
	runCheckWithoutStatus();
	EXPECT_EQ(_can_arm, NavModes::All);
	EXPECT_FALSE(armingError());
	EXPECT_FALSE(armingWarning());
	EXPECT_TRUE(returnCanRun());
}

TEST_F(RallyPointChecksTest, MissingRallyPointDeniesArmingByDefault)
{
	runCheck(kNoRallyPoint);
	EXPECT_EQ(_can_arm, NavModes::None);
	EXPECT_TRUE(armingError());
	EXPECT_FALSE(armingWarning());
}

TEST_F(RallyPointChecksTest, MissingRallyPointOnlyWarnsWhenConfigured)
{
	setParam("COM_ARM_RTL_REQ", 0);
	runCheck(kNoRallyPoint);
	// Arming is only denied in Return itself, which names the reason when Return is selected
	EXPECT_EQ(static_cast<uint32_t>(_can_arm), static_cast<uint32_t>(NavModes::All) & ~kReturnMode);
	EXPECT_FALSE(armingError());
	EXPECT_TRUE(armingWarning());
}

// WHY: in flight Return is refused whatever COM_ARM_RTL_REQ says, so the pilot must see it as an error.
// WHAT: with the warn-only configuration the report is an error once armed, and the arming set is unchanged.
TEST_F(RallyPointChecksTest, MissingRallyPointIsAnErrorInFlightWhenOnlyWarning)
{
	setParam("COM_ARM_RTL_REQ", 0);
	_armed = true;
	runCheck(kNoRallyPoint);
	EXPECT_TRUE(armingError());
	EXPECT_FALSE(armingWarning());
	EXPECT_EQ(static_cast<uint32_t>(_can_arm), static_cast<uint32_t>(NavModes::All) & ~kReturnMode);
}

// WHY: without a rally point this return type has nowhere to go, whatever the arming configuration.
// WHAT: Return cannot be selected, and the failsafe framework sees Return blocked by an other requirement.
TEST_F(RallyPointChecksTest, MissingRallyPointBlocksReturnInEveryConfiguration)
{
	for (int32_t deny_arming : {1, 0}) {
		setParam("COM_ARM_RTL_REQ", deny_arming);
		runCheck(kNoRallyPoint);
		EXPECT_FALSE(returnCanRun()) << "COM_ARM_RTL_REQ " << deny_arming;
		EXPECT_TRUE(returnBlockedForFailsafes()) << "COM_ARM_RTL_REQ " << deny_arming;
	}
}

// WHY: a Return already running holds where it is on its own; blocking it would end that hold.
// WHAT: Return stays runnable while it is the active mode, and the report remains.
TEST_F(RallyPointChecksTest, ActiveReturnKeepsRunningWithoutRallyPoint)
{
	runCheck(kNoRallyPoint, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	EXPECT_TRUE(returnCanRun());
	EXPECT_FALSE(returnBlockedForFailsafes());
	EXPECT_TRUE(armingError());
}

// WHY: Mission Return has the nav_state of Return. A switch from it to Return would only hold without a rally point.
// WHAT: Return is blocked during Mission Return, as during any other mode.
TEST_F(RallyPointChecksTest, MissionReturnIsNotAnActiveReturn)
{
	_nav_state_display = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN;
	runCheck(kNoRallyPoint, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL,
		 vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN);
	EXPECT_FALSE(returnCanRun());
	EXPECT_TRUE(returnBlockedForFailsafes());
}

// WHY: a Return interrupted by a failsafe must not resume without a rally point; blocked, it resumes as Hold.
// WHAT: Return is blocked while it is only the pilot's intention.
TEST_F(RallyPointChecksTest, InterruptedReturnIsBlockedWithoutRallyPoint)
{
	runCheck(kNoRallyPoint, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	EXPECT_FALSE(returnCanRun());
	EXPECT_TRUE(returnBlockedForFailsafes());
}

TEST_F(RallyPointChecksTest, ARallyPointAllowsArming)
{
	runCheck(0);
	EXPECT_EQ(_can_arm, NavModes::All);
	EXPECT_FALSE(armingError());
	EXPECT_FALSE(armingWarning());
	EXPECT_TRUE(returnCanRun());
	EXPECT_FALSE(returnBlockedForFailsafes());
}

// WHY: this return type never flies to Home, so Home must not decide whether Return is available.
// WHAT: the Home requirement of Return is dropped with or without a rally point.
TEST_F(RallyPointChecksTest, RallyPointReturnDoesNotRequireHome)
{
	runCheck(0);
	EXPECT_FALSE(returnNeedsHome());
	runCheck(kNoRallyPoint);
	EXPECT_FALSE(returnNeedsHome());
}

// WHY: an external mode that replaces Return sets the requirements of Return itself and does not use rally points.
// WHAT: with Return replaced, a missing rally point is not reported and the requirements of Return are left alone.
TEST_F(RallyPointChecksTest, ReplacedReturnIsLeftToTheExternalMode)
{
	_return_replaced = true;
	runCheck(kNoRallyPoint);
	EXPECT_EQ(_can_arm, NavModes::All);
	EXPECT_FALSE(armingError());
	EXPECT_FALSE(armingWarning());
	EXPECT_TRUE(returnCanRun());
	EXPECT_FALSE(returnBlockedForFailsafes());
	EXPECT_TRUE(returnNeedsHome());
}

TEST_F(RallyPointChecksTest, OnlyActiveForTheRallyPointReturnType)
{
	setParam("RTL_TYPE", 0);
	runCheck(kNoRallyPoint);
	EXPECT_EQ(_can_arm, NavModes::All);
	EXPECT_FALSE(armingError());
	EXPECT_FALSE(armingWarning());
	EXPECT_TRUE(returnCanRun());
	EXPECT_FALSE(returnBlockedForFailsafes());
	EXPECT_TRUE(returnNeedsHome());
}
