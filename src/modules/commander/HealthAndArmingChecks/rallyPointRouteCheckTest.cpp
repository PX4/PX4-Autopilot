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
 *    the distribution.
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

#include "checks/modeCheck.hpp"
#include "checks/rallyPointCheck.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/health_report.h>
#include <uORB/topics/rtl_status.h>

// to run: make tests TESTFILTER=rallyPointRouteCheck

/* EVENT
 * @skip-file
 */

using namespace time_literals;

namespace
{

enum class RouteStatus : uint8_t { Fresh, Stale, NoRoute };

struct RouteCheckCase {
	const char *test_name;
	uint8_t vehicle_type;
	bool is_vtol;
	RouteStatus route_status;
	uint8_t nav_state;
	uint8_t user_intention;
	int32_t arm_rtl_req; ///< COM_ARM_RTL_REQ
	bool route_reported; ///< "No mission route for Return"
	bool arming_denied; ///< arming fails in every mode
	bool return_denied; ///< no switch to Return, a failsafe falls back
	bool unavailable_warning; ///< "RTL_TYPE 7 unavailable": a warning only
	bool armed{true};
	bool return_replaced{false}; ///< an external mode replaces Return
};

} // namespace

class RallyPointRouteCheckTest : public ::testing::TestWithParam<RouteCheckCase>
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		const int32_t rtl_type = 7;
		param_set(param_find("RTL_TYPE"), &rtl_type);
	}

	void TearDown() override
	{
		param_reset(param_find("COM_ARM_RTL_REQ"));
	}

	void runCheck(const RouteCheckCase &c)
	{
		param_set(param_find("COM_ARM_RTL_REQ"), &c.arm_rtl_req);
		_check.updateParams();

		rtl_status_s rtl_status{};
		rtl_status.timestamp = (c.route_status == RouteStatus::Stale) ? hrt_absolute_time() - 6_s : hrt_absolute_time();
		rtl_status.rtl_type = (c.route_status == RouteStatus::NoRoute) ? rtl_status_s::RTL_STATUS_TYPE_NONE
				      : rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT;
		_rtl_status_pub.publish(rtl_status);

		vehicle_status_s status{};
		status.arming_state = c.armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
		status.vehicle_type = c.vehicle_type;
		status.is_vtol = c.is_vtol;
		status.nav_state = c.nav_state;
		status.nav_state_user_intention = c.user_intention;
		Context context{status};
		Report reporter{_failsafe_flags, 0};

		if (c.return_replaced) {
			reporter.setReplacedByExternalMode(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		}

		_check.checkAndReport(context, reporter);
		ModeChecks mode_checks;
		mode_checks.checkAndReport(context, reporter);
		_return_can_arm = (reporter.armingCheckResults().can_arm & kReturn) != NavModes::None;
		_position_can_arm = (reporter.armingCheckResults().can_arm & kPositionMode) != NavModes::None;
		_return_can_run = (reporter.armingCheckResults().can_run & kReturn) != NavModes::None;
		health_report_s report{};
		reporter.getHealthReport(report);
		_warning = (report.arming_check_warning_flags & (uint64_t)health_component_t::system) != 0;
		_error = (report.arming_check_error_flags & (uint64_t)health_component_t::system) != 0;
	}

	static constexpr NavModes kReturn = static_cast<NavModes>(1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	static constexpr NavModes kPositionMode = static_cast<NavModes>(1u << vehicle_status_s::NAVIGATION_STATE_POSCTL);

	failsafe_flags_s _failsafe_flags{};
	bool _return_can_arm{false};
	bool _position_can_arm{false};
	bool _return_can_run{false};
	bool _warning{false};
	bool _error{false};
	RallyPointChecks _check;
	uORB::Publication<rtl_status_s> _rtl_status_pub{ORB_ID(rtl_status)};
};

// WHY: with RTL_TYPE 7 a Return without a route holds. A switch to Return then is denied and a failsafe holds instead,
// while a Return that already runs keeps holding. Arming without a route is denied unless COM_ARM_RTL_REQ is 0, as
// with RTL_TYPE 5 without a rally point; once armed, a missing route is an error either way. On unsupported
// configurations the same parameter gates arming while direct Return stays available in flight.
// An external mode that replaces Return has its own requirements, so nothing is checked then.
// WHAT: the check for each vehicle and route status, in and out of Return, armed and disarmed, with COM_ARM_RTL_REQ 1 and 0,
// and with Return replaced by an external mode.
TEST_P(RallyPointRouteCheckTest, ReturnNeedsARouteWithType7)
{
	const RouteCheckCase &c = GetParam();

	runCheck(c);

	// An error where arming is denied or a missing route is reported while armed, else a warning.
	const bool error = c.arming_denied || (c.route_reported && c.armed);
	EXPECT_EQ(_error, error);
	EXPECT_EQ(_warning, (c.route_reported && !error) || c.unavailable_warning);
	EXPECT_EQ(_return_can_arm, !c.route_reported && !c.arming_denied);
	EXPECT_EQ(_position_can_arm, !c.arming_denied);
	EXPECT_EQ(_return_can_run, !c.return_denied);
	EXPECT_EQ((_failsafe_flags.mode_req_other & static_cast<uint32_t>(kReturn)) != 0, c.return_denied);
}

static constexpr uint8_t kMulticopter = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
static constexpr uint8_t kPosition = vehicle_status_s::NAVIGATION_STATE_POSCTL;
static constexpr uint8_t kReturnMode = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;

static const RouteCheckCase kRouteCheckCases[] = {
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	RouteCheckCase{"WithRoute", kMulticopter, false, RouteStatus::Fresh, kPosition, kPosition, 1, false, false, false, false},
	RouteCheckCase{"WithoutRoute", kMulticopter, false, RouteStatus::NoRoute, kPosition, kPosition, 1, true, true, true, false},
	RouteCheckCase{"WithoutRouteWarnOnly", kMulticopter, false, RouteStatus::NoRoute, kPosition, kPosition, 0, true, false, true, false},
	RouteCheckCase{"DisarmedWithoutRouteWarnOnly", kMulticopter, false, RouteStatus::NoRoute, kPosition, kPosition, 0, true, false, true, false, false},
	RouteCheckCase{"WithOldRouteStatus", kMulticopter, false, RouteStatus::Stale, kPosition, kPosition, 1, true, true, true, false},
	RouteCheckCase{"WithOldRouteStatusWarnOnly", kMulticopter, false, RouteStatus::Stale, kPosition, kPosition, 0, true, false, true, false},
	RouteCheckCase{"InReturn", kMulticopter, false, RouteStatus::NoRoute, kReturnMode, kReturnMode, 1, false, false, false, false},
	RouteCheckCase{"InFailsafeReturn", kMulticopter, false, RouteStatus::NoRoute, kReturnMode, kPosition, 1, false, false, false, false},
	RouteCheckCase{"DisarmedInReturn", kMulticopter, false, RouteStatus::NoRoute, kReturnMode, kReturnMode, 1, true, true, true, false, false},
	RouteCheckCase{"FailsafeDuringASelectedReturn", kMulticopter, false, RouteStatus::NoRoute, vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, kReturnMode, 1, true, true, true, false},
	RouteCheckCase{"FailsafeDuringASelectedReturnWarnOnly", kMulticopter, false, RouteStatus::NoRoute, vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, kReturnMode, 0, true, false, true, false},
	RouteCheckCase{"FixedWing", vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, RouteStatus::NoRoute, kPosition, kPosition, 1, false, false, false, true},
	RouteCheckCase{"VtolInHover", kMulticopter, true, RouteStatus::NoRoute, kPosition, kPosition, 1, false, false, false, true},
	RouteCheckCase{"VtolDisarmed", kMulticopter, true, RouteStatus::Fresh, kPosition, kPosition, 1, false, true, false, false, false},
	RouteCheckCase{"VtolDisarmedWarnOnly", kMulticopter, true, RouteStatus::Fresh, kPosition, kPosition, 0, false, false, false, true, false},
	RouteCheckCase{"ReplacedByExternalMode", kMulticopter, false, RouteStatus::NoRoute, kPosition, kPosition, 1, false, false, false, false, true, true},
	RouteCheckCase{"VtolDisarmedReplacedByExternalMode", kMulticopter, true, RouteStatus::Fresh, kPosition, kPosition, 1, false, false, false, false, false, true},
#else
	// Without the mission route cache, type 7 is not available on any vehicle.
	RouteCheckCase{"WithoutRouteCache", kMulticopter, false, RouteStatus::Fresh, kPosition, kPosition, 1, false, false, false, true},
	RouteCheckCase{"WithoutRouteCacheDisarmed", kMulticopter, false, RouteStatus::Fresh, kPosition, kPosition, 1, false, true, false, false, false},
	RouteCheckCase{"WithoutRouteCacheDisarmedWarnOnly", kMulticopter, false, RouteStatus::Fresh, kPosition, kPosition, 0, false, false, false, true, false},
	RouteCheckCase{"WithoutRouteCacheReplacedByExternalMode", kMulticopter, false, RouteStatus::Fresh, kPosition, kPosition, 1, false, false, false, false, false, true},
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
};

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RallyPointRouteCheckTest,
	::testing::ValuesIn(kRouteCheckCases),
	[](const ::testing::TestParamInfo<RouteCheckCase> &param_info)
{
	return std::string(param_info.param.test_name);
});
