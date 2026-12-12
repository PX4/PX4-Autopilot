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
#include "navigator.h"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/events.h>
#include <systemlib/mavlink_log.h>

void RTL::selectRoute(ReturnSelection &selection)
{
	// The follower plans and flies the route. This destination is flown only if the follower cannot be allocated:
	// RtlDirect then holds at the current position, as RTL_TYPE 5 does without a rally point.
	selection.executor = RtlType::RTL_MISSION_SAFE_POINT_FOLLOW;
	selection.destination.lat = _global_pos_sub.get().lat;
	selection.destination.lon = _global_pos_sub.get().lon;
	selection.destination.alt = _global_pos_sub.get().alt;
	selection.destination_type = DestinationType::DESTINATION_TYPE_CURRENT_POSITION;
}

void RTL::updateRoute()
{
	if (_rtl_type != RtlType::RTL_MISSION_SAFE_POINT_FOLLOW) {
		return;
	}

	RtlMissionSafePointFollow &follower = *_route_follower;
	const mission_s &mission = _mission_sub.get();
	const bool had_route = _route_state == RouteState::kReady;
	// Idle on the ground, Return stays there, also if the land detector then reports a takeoff. Example: a vehicle
	// lifted by hand.
	const bool on_ground = _navigator->get_land_detected()->landed || follower.isIdle();
	const hrt_abstime now = hrt_absolute_time();

	// Replan in flight, including during the final descent. Hold while an upload is still loading.
	const bool replan = had_route && !on_ground && !follower.plannedOn(mission);

	// Without a route Return plans every 2 s, and in the cycle an upload is loaded.
	// Example: new rally points stop the vehicle only for the few cycles they take to load.
	const bool retry = !had_route && !on_ground && now > _route_retry_at;
	bool load_finished = false;

	if (!had_route && !on_ground && !retry) {
		if (!follower.uploadLoaded(mission)) {
			// An upload can also start during a hold after a completed, unsuccessful plan.
			_route_state = RouteState::kLoading;

		} else {
			load_finished = _route_state == RouteState::kLoading;
		}
	}

	if (!replan && !retry && !load_finished) {
		// The status every 2 s also during Return, so the arming check finds it fresh right after Return ends.
		if (now - _route_status_time > RTL_REPLAN_INTERVAL) {
			publishRouteStatus();
		}

		return;
	}

	_route_state = follower.planRoute(mission);
	const bool ready = _route_state == RouteState::kReady;

	// Start again on the new route, or hold where the vehicle is. A failed plan without a route keeps the hold.
	if (replan || ready) {
		// runExecutors() activates the follower on the new plan later in this cycle.
		follower.run(false);
	}

	// An upload is usually loaded and checked before the retry, so only a hold that the retry does not end is reported.
	// Example: after a mission upload during Return the vehicle slows down without a message, then flies the new route.
	if (ready) {
		if (_route_hold_reported) {
			_route_hold_reported = false;
			mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: mission route found\t");
			events::send(events::ID("rtl_route_found"), events::Log::Info, "Return: mission route found");
		}

	} else if (retry && !_route_hold_reported) {
		_route_hold_reported = true;
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Return: no mission route, holding\t");
		events::send(events::ID("rtl_route_unavailable"), {events::Log::Critical, events::LogInternal::Warning},
			     "Return: no mission route, holding");
		// A FailureReason number: the names would cost flash for one console line.
		PX4_WARN("Return route unavailable: planner failure %d (0: inputs not ready)",
			 static_cast<int>(follower.planFailure()));
	}

	// A failed attempt on upload completion keeps the original hold deadline and sends no new status.
	if (!ready && (replan || retry)) {
		_route_retry_at = hrt_absolute_time() + RTL_REPLAN_INTERVAL;
	}

	if (replan || retry || ready) {
		publishRouteStatus();
	}
}

void RTL::publishRouteStatus()
{
	const mission_route::RtlRoutePlan &plan = _route_follower->plan();

	// Without a route there is no Return type: Return holds.
	const uint8_t rtl_type = _route_state == RouteState::kReady ? rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT
				 : rtl_status_s::RTL_STATUS_TYPE_NONE;
	const uint8_t safe_point_index = (plan.goal_type == mission_route::GoalType::kSafePoint)
					 ? static_cast<uint8_t>(plan.safe_point_index) : RTL_STATUS_NO_SAFE_POINT;

	_route_status_time = publishStatus(rtl_type, safe_point_index, /*has_vtol_approach=*/false,
					   _route_follower->plannedMissionTimestamp());
}
