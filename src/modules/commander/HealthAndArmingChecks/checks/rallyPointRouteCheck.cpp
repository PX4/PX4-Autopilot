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

// RTL_TYPE 7 on a multicopter. Built only with the mission route cache, so its event stays out of the metadata of
// boards without it.

#include "rallyPointCheck.hpp"

using namespace time_literals;

void RallyPointChecks::checkRouteReturn(const Context &context, Report &reporter)
{
	// An active Return holds by itself without a route. Navigator reports the hold if its retry 2 s later
	// fails too. Disarmed, no Navigator mode is active, so the check also applies with Return selected.
	if (context.isArmed() && context.status().nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL) {
		return;
	}

	// Navigator publishes the route status every 2 s, also during Return. Older than 5 s, it counts as no route.
	static constexpr hrt_abstime kRouteStatusTimeout{5_s};
	rtl_status_s rtl_status;

	if (_rtl_status_sub.copy(&rtl_status) && (hrt_elapsed_time(&rtl_status.timestamp) < kRouteStatusTimeout)
	    && (rtl_status.rtl_type == rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT)) {
		return;
	}

	const NavModes return_mode = static_cast<NavModes>(1u << vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	const bool deny_arming = _param_com_arm_rtl_req.get();
	// COM_ARM_RTL_REQ only decides arming: once armed, a missing route is an error either way.
	const bool warn_only = !deny_arming && !context.isArmed();

	// Reported in every mode, as ground stations show only the checks of the selected mode. Arming fails in every
	// mode, or only in Return with COM_ARM_RTL_REQ 0.
	/* EVENT
	 * @description
	 * Return cannot follow the mission route from here, the vehicle has no position or Home yet, or the mission,
	 * rally points or fence are still loading.
	 * A switch to Return is denied, and a failsafe that would return lands instead.
	 * Upload a mission the vehicle can join, with a rally point, landing or Home it can reach along it,
	 * or change <param>RTL_TYPE</param>.
	 *
	 * <profile name="dev">
	 * This check is active when RTL_TYPE is set to 7 (mission route) on a multicopter.
	 * <param>COM_ARM_RTL_REQ</param> sets whether it denies arming or only warns; in flight it is an error either way.
	 * </profile>
	 */
	reporter.armingCheckFailure(NavModesMessageFail{NavModes::All, deny_arming ? NavModes::All : return_mode},
				    health_component_t::system, events::ID("check_rtl_route_unavailable"),
				    warn_only ? events::Log::Warning : events::Log::Error, "No mission route for Return");

	if (reporter.mavlink_log_pub()) {
		if (warn_only) {
			mavlink_log_warning(reporter.mavlink_log_pub(), "No mission route for Return\t");

		} else {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: No mission route for Return\t");
		}
	}

	// Return is the user's mode, but a failsafe flies another mode, e.g. a geofence Hold. Only report: blocking
	// Return would make Commander's mode fallback land the vehicle instead of holding.
	if (context.isArmed() && context.status().nav_state_user_intention == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL) {
		return;
	}

	// ModeChecks and the failsafe both use this requirement to rule out Return.
	reporter.failsafeFlags().mode_req_other |= static_cast<uint32_t>(return_mode);
}
