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
 * @file rtl_route.cpp
 *
 * RTL_TYPE 7, the Return along the mission route. Built only with the mission route cache, so its events stay out
 * of the metadata of boards without it.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "rtl.h"
#include "mission_route_land_approaches.h"
#include "navigator.h"
#include "rtl_mission_safe_point_follow.h"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/events.h>
#include <systemlib/mavlink_log.h>

void RTL::selectRoute(ReturnSelection &selection)
{
	// The follower plans and flies the route. This destination is used only if the follower cannot be allocated:
	// RtlDirect then holds at the current position.
	selection.executor = RtlType::RTL_MISSION_SAFE_POINT_FOLLOW;
	selection.destination.lat = _global_pos_sub.get().lat;
	selection.destination.lon = _global_pos_sub.get().lon;
	selection.destination.alt = _global_pos_sub.get().alt;
	selection.destination_type = DestinationType::DESTINATION_TYPE_CURRENT_POSITION;
}

bool RtlMissionSafePointFollow::updateRoute(const mission_s &mission)
{
	// Mission Return ignores rally uploads for planning, but setMissionIndex() republishes the whole mission.
	if (isMissionReturn() && matchesMissionSource(mission)) {
		_mission.safe_points_id = mission.safe_points_id;
		_mission.safepoint_dataman_id = mission.safepoint_dataman_id;
	}

	// Nothing to plan on the ground. Return stays idle after landing, also if the vehicle is then lifted by hand.
	// A fixed-wing on its final descent lands: a new route would start with a circle near the ground.
	if (_navigator->get_land_detected()->landed || isIdle() || isCommittedToLand()) {
		return false;
	}

	// Plan again when the mission, rally points, fence or Home position changed. A multicopter does so even in its final
	// descent. Without a route, also retry every 2 s.
	const bool had_route = plan().valid();
	const bool retry_due = !had_route && hrt_elapsed_time(&_route_retry_start) > 2_s;
	// A transition requested by the previous mode can first appear after activation. Recheck the first maneuver.
	const bool late_transition = !_planned_in_front_transition && _navigator->get_vstatus()->in_transition_to_fw
				     && _mission_item.nav_cmd != NAV_CMD_DO_VTOL_TRANSITION;

	if (isPlanUpToDate(mission) && !retry_due && !late_transition) {
		return false;
	}

	planRoute(mission);

	if (plan().valid()) {
		// Stop the old route or hold. The next run starts the new route.
		run(false);

		if (_route_hold_reported) {
			_route_hold_reported = false;
			mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: mission route found\t");
			events::send(events::ID("rtl_route_found"), events::Log::Info, "Return: mission route found");
		}

	} else if (had_route || late_transition) {
		// Stop the old route. The next run starts a hold where the vehicle can stop.
		run(false);
		_route_retry_start = hrt_absolute_time();

	} else if (retry_due) {
		// Keep holding: a restart would move the hold point.
		// A plan that fails before the retry is due, e.g. on the first part of an upload, changes nothing.
		_route_retry_start = hrt_absolute_time();

		if (!_route_hold_reported) {
			// A short wait for an upload is normal. Warn only if the first timed retry fails.
			_route_hold_reported = true;
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Return: no mission route, holding\t");
			events::send(events::ID("rtl_route_unavailable"), {events::Log::Critical, events::LogInternal::Warning},
				     "Return: no mission route, holding");
			// A FailureReason number: the names would cost flash for one console line.
			PX4_WARN("Return route unavailable: planner failure %d (1: inputs not ready)",
				 static_cast<int>(planFailure()));
		}
	}

	return plan().valid() || had_route || retry_due;
}

void RTL::publishRouteStatus()
{
	const mission_route::RtlRoutePlan &plan = _route_follower->plan();

	const uint8_t rtl_type = plan.valid() ? rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT
				 : rtl_status_s::RTL_STATUS_TYPE_NONE;
	const uint8_t safe_point_index = (plan.goal_type == mission_route::GoalType::kSafePoint)
					 ? static_cast<uint8_t>(plan.safe_point_index) : RTL_STATUS_NO_SAFE_POINT;

	const bool has_vtol_approach = mission_route::anySafePointHasVtolLandApproach(_navigator->get_mission_route_cache(),
				       homeAltitudeForRelativeItems());

	publishStatus(rtl_type, safe_point_index, has_vtol_approach);
}
