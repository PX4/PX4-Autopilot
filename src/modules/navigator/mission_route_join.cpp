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
 * @file mission_route_join.cpp
 *
 * Mission's route join on activation, and the U-turn before the branch-in point, also for Return. Built only with the
 * mission cache, so its events stay out of the metadata of boards without it.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission.h"
#include "mission_route_geofence.h"
#include "mission_route_planner.h"
#include "navigator.h"

#include <px4_platform_common/events.h>
#include <px4_platform_common/log.h>
#include <systemlib/mavlink_log.h>

bool Mission::routeJoinEnabled() const
{
	// A VTOL reports one of these types too: ROTARY_WING in hover and in both transitions.
	const vehicle_status_s &status = _vehicle_status_sub.get();
	return (_param_mis_route_join.get() != 0)
	       && (status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		   || status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
}

void Mission::activateMissionWithRouteJoin()
{
	// Retry every 2 s and as soon as the mission check, cache and fence are ready.
	const bool inputs_ready = _mission_check_state == MissionCheckState::Complete
				  && _navigator->get_mission_route_cache().missionItemsReady(_mission)
				  && _navigator->get_geofence().isReadyForPathChecks();
	const bool load_finished = inputs_ready && !_route_join_inputs_ready;
	_route_join_inputs_ready = inputs_ready;
	const bool timed_retry = waitingForRoute() && hrt_elapsed_time(&_last_route_join_attempt) >= 2_s;

	if (shouldJoinRoute()) {
		if (waitingForRoute() && !load_finished && !timed_retry) {
			return; // keep holding until the next attempt
		}

		mission_route::MissionResumePlan plan{};
		const mission_route::FailureReason failure = inputs_ready ? planRouteJoin(plan)
				: mission_route::FailureReason::kInputsNotReady;
		// The altitude of a terrain-relative item is unknown, so a mission with one never has a route. Do not hold for it:
		// fly to the current item, as without the join.
		const bool never_has_route = failure == mission_route::FailureReason::kPositionItemInvalid;

		if (failure != mission_route::FailureReason::kNone && !never_has_route) {
			_last_route_join_attempt = hrt_absolute_time();

			// Start the hold once and keep its stopping point on failed retries.
			if (!waitingForRoute()) {
				_navigator->reset_triplets();
				holdForRoute();
				_work_item_type = WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE;
				// Report the current item, which a restart may have reset to 0. MAVLink republishes the mission with the
				// last reported item on each fence or rally point upload, which would otherwise undo the restart.
				set_mission_result();
				_route_join_hold_reported = false;

			} else if (timed_retry && !_route_join_hold_reported) {
				// Report only a hold that outlasts the first timed retry.
				_route_join_hold_reported = true;
				mavlink_log_warning(_navigator->get_mavlink_log_pub(), "Route rejoin unavailable, holding\t");
				events::send(events::ID("mission_route_rejoin_unavailable"), events::Log::Warning,
					     "Route rejoin unavailable, holding");
			}

			return;
		}

		// A VTOL in forward flight, also after the front transition of the join, lands as a fixed-wing without NAV_FORCE_VT.
		const vehicle_status_s &status = _vehicle_status_sub.get();
		const bool in_forward_flight = isFixedWing() || status.in_transition_to_fw
					       || plan.vtol_transition_action == mission_route::VtolTransitionAction::kFrontTransition;
		const bool lands_as_fixed_wing = in_forward_flight && !(status.is_vtol && _navigator->get_nav_force_vt_param());

		// Before its takeoff waypoint, a VTOL does not join the landing. Example: Mission starts in the climb above the pad, and
		// the takeoff waypoint is 300 m away. The nearest leg is the last one, to the landing on the pad.
		int32_t next_position_index{-1};
		findNextPositionIndex(_mission.current_seq, next_position_index, traversalType());
		const mission_item_s *next_position_item = _navigator->get_mission_route_cache().missionItem(next_position_index);
		const bool takeoff_is_next = next_position_item && next_position_item->nav_cmd == NAV_CMD_VTOL_TAKEOFF;

		// A fixed-wing needs its whole landing sequence to line up and descend, so it does not join a leg of it.
		// Example: sent beside the final approach on the way to item 2, it flies on to item 2.
		const bool joins_landing_sequence = (lands_as_fixed_wing || takeoff_is_next) && hasMissionLandStart()
						    && plan.first_mission_item_index >= _mission.land_start_index;

		if (!never_has_route && !joins_landing_sequence) {
			applyRouteJoin(plan);
		}
	}

	if (waitingForRoute()) {
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	}

	MissionBase::on_activation();
}

bool Mission::shouldJoinRoute() const
{
	const bool rejected = _mission_check_state == MissionCheckState::Complete && !isMissionValid();

	// End the wait immediately when the mission finishes, is cleared or fails its checks. Normal Mission
	// completion lets Commander switch to Hold instead of triggering a failsafe such as Return.
	if (!_is_current_planned_mission_item_valid || rejected) {
		return false;
	}

	// Leave ground starts and the takeoff ramp to handleTakeoff(). On a moving deck the land detector
	// can report flying immediately after arming. A fixed-wing may still be climbing out in Takeoff mode:
	// fw_climbout_completed(-INFINITY) is true unless a takeoff is being flown.
	const bool takeoff_completed = isFixedWing() ? _navigator->fw_climbout_completed(-INFINITY)
				       : _navigator->mc_takeoff_completed();

	if (!waitingForRoute() && (_land_detected_sub.get().landed || !takeoff_completed)) {
		return false;
	}

	// MIS_ROUTE_JOIN may have been turned off during the hold.
	return routeJoinEnabled();
}

mission_route::FailureReason Mission::planRouteJoin(mission_route::MissionResumePlan &plan) const
{
	mission_route::MissionResumeRequest request{};
	fillRouteRequest(request);
	request.mission_index = _mission.current_seq;
	request.active_jump_anchor = _active_jump_anchor;

	const mission_route::GeofencePathChecker path_checker{_navigator->get_geofence()};
	MissionRoutePlanner planner{_navigator->get_mission_route_cache(), &path_checker};
	const mission_route::FailureReason failure_reason = planner.planMissionResumeJoin(request, plan);

	if (failure_reason != mission_route::FailureReason::kNone) {
		// A FailureReason number: the names would cost flash for one console line.
		PX4_DEBUG("Mission route rejoin unavailable: planner failure %d", static_cast<int>(failure_reason));
	}

	return failure_reason;
}

void Mission::applyRouteJoin(const mission_route::MissionResumePlan &plan)
{
	_active_jump_anchor = plan.active_jump_anchor;
	setMissionIndex(plan.first_mission_item_index);
	// The join replaces the resume at the paused item, also the survey rewind of MissionBase::on_activation().
	_inactivation_index = -1;

	// The selected landing is within the acceptance radius: land directly instead of flying a join waypoint.
	if (plan.use_current_altitude) {
		return;
	}

	_route_join_position = plan.join_position;
	_route_join_transition = plan.vtol_transition_action;
	_route_u_turn = plan.u_turn;

	PX4_DEBUG("Mission route join: target=%d", static_cast<int>(plan.first_mission_item_index));

	mavlink_log_info(_navigator->get_mavlink_log_pub(), "Rejoining mission route\t");
	events::send(events::ID("mission_route_rejoin"), events::Log::Info, "Rejoining mission route");
}

bool MissionBase::handleUTurn(WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items)
{
	using mission_route::UTurnType;
	using mission_route::VtolTransitionAction;

	if (_route_u_turn.type == UTurnType::kNone) {
		return false;
	}

	const mission_route::Position &position = _route_u_turn.position;
	const vehicle_global_position_s &vehicle = *_navigator->get_global_position();

	// The branch-in point comes next: the vehicle leaves the circle towards it, or turns towards it in hover.
	setWaypointMissionItem(next_mission_items[0u], _route_join_position);
	num_found_items = 1u;

	switch (_work_item_type) {
	default:
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_U_TURN;
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "U-turn before joining the route\t");
		events::send(events::ID("mission_route_u_turn"), events::Log::Info, "U-turn before joining the route");

		if (_route_u_turn.type == UTurnType::kCircle) {
			_mission_item = {}; // it is the route item, whose exit from its own loiter must not count here
			setLoiterHoldMissionItem(_mission_item, {position.lat, position.lon, position.alt, NAN}, 0.f, _route_u_turn.radius_m);
			_mission_item.force_heading = true;
			_mission_item.u_turn = true;

		} else {
			// Brake straight ahead. Without a next item, so that a front transition does not turn first.
			setWaypointMissionItem(_mission_item, position);
			mission_item_to_position_setpoint(_mission_item, &_navigator->get_position_setpoint_triplet()->current);
			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
			num_found_items = 0u;
		}

		return true;

	case WorkItemType::WORK_ITEM_TYPE_U_TURN:
		if (_route_u_turn.type == UTurnType::kHover) {
			// In hover: stop right here and climb if the branch-in point is higher.
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;
			setWaypointMissionItem(_mission_item, position);
			_navigator->preproject_stop_point(_mission_item.lat, _mission_item.lon);
			_mission_item.acceptance_radius = kStopRadiusM;
			num_found_items = 0u;
			return true;
		}

		break;

	case WorkItemType::WORK_ITEM_TYPE_CLIMB:
	case WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING:

		// Speed up on the way to the branch-in point. If it is right here, the vehicle instead speeds up along the route.
		if (_route_join_transition == VtolTransitionAction::kFrontTransition
		    && get_distance_to_next_waypoint(vehicle.lat, vehicle.lon, _route_join_position.lat, _route_join_position.lon)
		    > _navigator->get_acceptance_radius()) {
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION;
			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
			return true;
		}

		break;

	case WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION:
		// Any altitude will do at the branch-in point, as after a planned transition. Example: the vehicle flew past the point and
		// climbed 20 m meanwhile. It flies on along the route, and does not turn back to descend.
		_route_join_position.alt = vehicle.alt;
		_route_join_transition = VtolTransitionAction::kNone;
		break;
	}

	// The turn is over.
	_route_u_turn = {};
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	return false;
}
