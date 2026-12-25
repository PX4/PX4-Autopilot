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

#include "rallyPointCheck.hpp"

RallyPointChecks::RallyPointChecks()
	: _param_rtl_type_handle(param_find("RTL_TYPE"))
{
}

void RallyPointChecks::checkAndReport(const Context &context, Report &reporter)
{
	int32_t rtl_type = 0;

	if (param_get(_param_rtl_type_handle, &rtl_type) != 0) {
		return;
	}

	// A Return replaced by an external mode has that mode's requirements and destination
	if (reporter.replacedByExternalMode(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL)) {
		return;
	}

	// RTL_TYPE 7, the Return along the mission route
	if (rtl_type == 7) {
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		const vehicle_status_s &status = context.status();

		if ((status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) && !status.is_vtol) {
			checkRouteReturn(context, reporter);
			return;
		}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

		const bool warn_only = context.isArmed() || !_param_com_arm_rtl_req.get();

		/* EVENT
		 * @description
		 * Route-following Return requires a multicopter and firmware with the mission route cache.
		 * Choose another <param>RTL_TYPE</param> or set <param>COM_ARM_RTL_REQ</param> to 0 to allow arming.
		 * If activated, Return uses the destinations and flight path of <param>RTL_TYPE</param> 0.
		 */
		reporter.armingCheckFailure(warn_only ? NavModes::None : NavModes::All, health_component_t::system,
					    events::ID("check_rtl_type_7_unavailable"),
					    warn_only ? events::Log::Warning : events::Log::Error, "RTL_TYPE 7 unavailable");

		if (reporter.mavlink_log_pub()) {
			if (warn_only) {
				mavlink_log_warning(reporter.mavlink_log_pub(), "RTL_TYPE 7 unavailable\t");

			} else {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: RTL_TYPE 7 unavailable\t");
			}
		}

		return;
	}

	// RTL_TYPE 5, the Return to rally points only
	if (rtl_type == 5) {
		const NavModes return_mode = static_cast<NavModes>(1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);

		// This return type never flies to Home
		reporter.failsafeFlags().mode_req_home_position &= ~static_cast<uint32_t>(return_mode);

		if (!_rtl_status_sub.advertised()) {
			return;
		}

		rtl_status_s rtl_status;

		if (_rtl_status_sub.copy(&rtl_status) && rtl_status.safe_point_index != UINT8_MAX) {
			return;
		}

		const bool deny_arming = _param_com_arm_rtl_req.get();
		// In flight Return is refused whatever the parameter says, so report an error
		const bool report_error = deny_arming || context.isArmed();

		/* EVENT
		 * @description
		 * Return mode is not available without a rally point: a switch to Return is denied, and a failsafe
		 * with the Return action switches to Hold instead.
		 * Upload at least one rally point, or change <param>RTL_TYPE</param>.
		 *
		 * <profile name="dev">
		 * This check is active when RTL_TYPE is set to 5 (rally points only).
		 * <param>COM_ARM_RTL_REQ</param> sets whether it denies arming or only warns; in flight it is an error either way.
		 * </profile>
		 */
		reporter.armingCheckFailure(NavModesMessageFail{NavModes::All, deny_arming ? NavModes::All : return_mode},
					    health_component_t::system, events::ID("check_rally_point_missing"),
					    report_error ? events::Log::Error : events::Log::Warning, "No rally point configured");

		if (reporter.mavlink_log_pub()) {
			if (report_error) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: No rally point configured\t");

			} else {
				mavlink_log_warning(reporter.mavlink_log_pub(), "No rally point configured\t");
			}
		}

		// A Return already running holds where it is on its own; blocking it would end that hold.
		// Mission Return has the same nav_state, but does not hold without a rally point.
		if (context.status().nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL
		    && context.status().nav_state_display != vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN) {
			return;
		}

		// Deny a switch to Return, and let a failsafe with the Return action Hold instead
		reporter.clearCanRunBits(return_mode);
		reporter.failsafeFlags().mode_req_other |= static_cast<uint32_t>(return_mode);
	}
}
