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
 * @file rtl_mission_safe_point_follow.cpp
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "rtl_mission_safe_point_follow.h"

#include "mission_item_utils.h"
#include "mission_route_cache.h"
#include "mission_route_geofence.h"
#include "mission_route_land_approaches.h"
#include "mission_route_planner.h"
#include "mission_route_projection.h"
#include "navigator.h"

#include <mathlib/mathlib.h>
#include <px4_platform_common/events.h>
#include <systemlib/mavlink_log.h>

RtlMissionSafePointFollow::RtlMissionSafePointFollow(Navigator *navigator) :
	// The items come from the route cache, so no Dataman window.
	RtlBase(navigator, 0)
{
}

void RtlMissionSafePointFollow::planRoute(const mission_s &mission)
{
	const home_position_s &home_position = *_navigator->get_home_position();
	_mission = mission;
	_planned_home_lat_lon = matrix::Vector2d{home_position.lat, home_position.lon};

	// Drop the old plan first: an upload that is still loading must not keep the route of the mission it replaced.
	_plan = {};
	_plan_failure = mission_route::FailureReason::kInputsNotReady;

	// Mission accepted this mission with its fence, and the fence, items and rally points are loaded.
	const MissionRouteCache &route_cache = _navigator->get_mission_route_cache();
	const bool inputs_ready = isMissionValid() && (_navigator->get_mission_result()->geofence_id == mission.geofence_id)
				  && _navigator->get_geofence().isReadyForPathChecks()
				  && route_cache.missionItemsReady(mission) && route_cache.safePointsReady()
				  && (route_cache.safePointsId() == mission.safe_points_id);

	if (!inputs_ready) {
		return;
	}

	const vehicle_global_position_s &global_position = *_navigator->get_global_position();
	const vehicle_local_position_s &local_position = *_navigator->get_local_position();

	mission_route::RtlRouteRequest request{};
	request.vehicle_position = {global_position.lat, global_position.lon, global_position.alt};
	request.mission_index = math::max(mission.current_seq, int32_t{0});
	request.is_fixed_wing = isFixedWing();
	request.is_vtol = _navigator->get_vstatus()->is_vtol;
	request.in_transition_to_fw = _navigator->get_vstatus()->in_transition_to_fw;
	request.projection_search_distance_m = request.is_fixed_wing ? _param_mis_fw_seg_dist.get()
					       : _param_mis_mc_seg_dist.get();
	request.fw_u_turn_penalty_m = _param_mis_fw_uturn_pen.get();
	request.safe_point_projection_search_distance_m = _param_rtl_rp_seg_dist.get();
	request.safe_point_arrival_height_m = _param_rtl_descend_alt.get();
	request.acceptance_radius_m = _navigator->get_acceptance_radius();
	// In forward flight, the vehicle waits on a circle around a rally point or Home. In hover, it waits above it.
	const float circle_radius_m = _param_rtl_loiter_rad.get();
	request.direct_goal_acceptance_radius_m = (request.is_fixed_wing ? circle_radius_m : 0.f) + request.acceptance_radius_m;
	request.lands_as_fixed_wing = request.is_vtol ? !_navigator->get_nav_force_vt_param() : request.is_fixed_wing;
	// The start of Return stops a front transition, so the route needs a new one.
	request.in_transition_to_fw = request.in_transition_to_fw && isActive();
	request.altitude_acceptance_radius_m = _navigator->get_altitude_acceptance_radius();
	request.home_altitude_amsl = home_position.valid_alt ? home_position.alt : NAN;

	if (local_position.v_xy_valid) {
		request.velocity_ne_m_s = {local_position.vx, local_position.vy};
	}

	if (home_position.valid_hpos) {
		request.home_lat = home_position.lat;
		request.home_lon = home_position.lon;
	}

	// A VTOL that hovers now can arrive in forward flight, for example at the check before takeoff, but not after a quad-chute.
	const bool can_arrive_in_forward_flight = request.is_fixed_wing
			|| (request.is_vtol && !_navigator->front_transition_inhibited());
	request.require_vtol_approach = request.is_vtol && can_arrive_in_forward_flight && (_param_rtl_appr_force.get() == 1);

	// A rally point or Home that the vehicle cannot reach or wait above inside the fence is not used.
	const mission_route::GeofencePathChecker path_checker{_navigator->get_geofence(), can_arrive_in_forward_flight ? circle_radius_m : 0.f};
	const MissionRoutePlanner planner{route_cache, &path_checker};
	_plan_failure = planner.planRtlRoute(request, _plan);

	_wind_sub.update();
	_landing_approach = selectLandingApproach(request);
}

loiter_point_s RtlMissionSafePointFollow::selectLandingApproach(const mission_route::RtlRouteRequest &request) const
{
	if (!request.is_vtol) {
		return {};
	}

	// The one that heads into the wind, as in the direct Return. Home and the mission landing have none.
	loiter_point_s approach = mission_route::chooseBestLandingApproach(mission_route::getVtolLandApproachesAtSafePointIndex(
					  _navigator->get_mission_route_cache(), _plan.safe_point_index, request.home_altitude_amsl), _wind_sub.get());

	if (!approach.isValid()) {
		return {};
	}

	if (!PX4_ISFINITE(approach.loiter_radius_m) || fabsf(approach.loiter_radius_m) < FLT_EPSILON) {
		approach.loiter_radius_m = _param_rtl_loiter_rad.get();
	}

	approach.height_m = math::min(approach.height_m, _plan.finalApproachPosition().alt); // it arrives level and only descends

	// The geofence must allow the leg to the approach, its circle, and the leg from there to the rally point.
	const mission_route::Position &leg_start = _plan.skipsRoute() ? request.vehicle_position : _plan.branch_off_position;
	const mission_route::Position approach_position{approach.lat, approach.lon, approach.height_m};
	const mission_route::GeofencePathChecker circle_checker{_navigator->get_geofence(), fabsf(approach.loiter_radius_m)};
	const mission_route::GeofencePathChecker leg_checker{_navigator->get_geofence()};
	bool approach_clear = false;
	bool goal_clear = false;

	if (circle_checker.checkGoalLeg(leg_start, approach_position, approach_clear) && approach_clear
	    && leg_checker.checkGoalLeg(approach_position, _plan.goal_position, goal_clear) && goal_clear) {
		return approach;
	}

	return {};
}

bool RtlMissionSafePointFollow::matchesMissionSource(const mission_s &mission) const
{
	// The same mission uploaded again has the same checksum but moves to the other Dataman slot.
	return mission.mission_id == _mission.mission_id && mission.mission_dataman_id == _mission.mission_dataman_id;
}

bool RtlMissionSafePointFollow::isPlanUpToDate(const mission_s &mission) const
{
	if (_plan_failure == mission_route::FailureReason::kInputsNotReady) {
		return false;
	}

	// Home altitude is not compared: commander corrects it after takeoff, and a replan would then stop the vehicle
	// to climb the difference on a relative-altitude mission.
	const home_position_s &home = *_navigator->get_home_position();
	const bool same_home = matrix::isEqual(matrix::Vector2d{home.lat, home.lon}, _planned_home_lat_lon, DBL_EPSILON);

	return matchesMissionSource(mission) && mission.safe_points_id == _mission.safe_points_id
	       && mission.geofence_id == _mission.geofence_id && same_home;
}

void RtlMissionSafePointFollow::on_activation()
{
	// Not MissionBase::on_activation(): Return does not restart the mission or replay its speed, camera or gimbal
	// items. Example: after a survey at 2 m/s, Return flies at MPC_XY_CRUISE.
	_navigator->reset_triplets();
	_navigator->reset_cruising_speed();

	_land_detected_sub.update();
	_global_pos_sub.update();
	const bool landed = _land_detected_sub.get().landed;

	if (landed) {
		// Started on the ground: Return is complete at once, as with the other Return types.
		completeReturnOnGround(false);
		return;
	}

	if (!_plan.valid()) {
		// No route: hold, without ending Return or the mission, until RTL finds one.
		holdForRoute();
		return;
	}

	if (_plan.returns_to_approach) {
		mavlink_log_warning(_navigator->get_mavlink_log_pub(), "Flying back to approach waypoint before landing\t");
		events::send(events::ID("rtl_route_back_to_approach"), events::Log::Warning,
			     "Flying back to approach waypoint before landing");
	}

	setMissionIndex(_plan.first_mission_item_index);
	_is_current_planned_mission_item_valid = true;

	if (!_plan.skipsRoute()) {
		_route_join_position = _plan.join_position;
		_route_join_transition = _plan.vtol_transition_action;
	}

	_waited_at_goal = false;
	update_mission();
	checkClimbRequired(_mission.current_seq);
	set_mission_items();
}

void RtlMissionSafePointFollow::on_active()
{
	RtlBase::on_active();

	// Mission fails if the vehicle cannot turn for a front transition, for example in strong wind, and waits if the operator stops the
	// transition. Return waits for neither: it goes on in hover, as after the transition.
	static constexpr hrt_abstime kTransitionStartTime = 1_s; // more than the command needs to take effect
	const vehicle_status_s &status = *_navigator->get_vstatus();
	const bool cannot_turn = _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING && yawTimedOut();
	const bool transition_stopped = _work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION
					&& status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && !status.in_transition_mode
					&& _time_item_started != 0 && hrt_elapsed_time(&_time_item_started) > kTransitionStartTime;

	if (cannot_turn || transition_stopped) {
		events::send(events::ID("rtl_front_transition_not_completed"), events::Log::Warning,
			     "Front transition not completed, continuing in multicopter mode");
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION;
		set_mission_items();
	}
}

void RtlMissionSafePointFollow::completeReturnOnGround(bool mark_mission_finished)
{
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	setEndOfMissionItems(mark_mission_finished);
	_navigator->mode_completed(getNavigatorStateId());
}

bool RtlMissionSafePointFollow::isOnFixedWingMissionLanding()
{
	return isFixedWing() && (_plan.goal_type == mission_route::GoalType::kMissionLand) && MissionBase::isLanding();
}

bool RtlMissionSafePointFollow::fliesUploadedMission()
{
	mission_s uploaded{};
	return _mission_sub.copy(&uploaded) && matchesMissionSource(uploaded);
}

bool RtlMissionSafePointFollow::shouldRewindMissionOnLandingAbort()
{
	// A rally point or Home is not part of the mission, and an upload brings its own index.
	return _plan.goal_type == mission_route::GoalType::kMissionLand && fliesUploadedMission();
}

bool RtlMissionSafePointFollow::isDescending() const
{
	return (_mission_type == MissionType::MISSION_TYPE_MISSION) && mission_route::isLandingCmd(_mission_item.nav_cmd);
}

void RtlMissionSafePointFollow::onMissionItemReached()
{
	if (!_land_detected_sub.get().landed) {
		// Airborne: finish the reached item. A LAND item counts as reached on Navigator's landed sample: if this
		// sample, read later, says airborne, keep landing.
		if (!isDescending()) {
			finishReachedItem(_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		}

	} else {
		// Touchdown completes Return at any goal, without advancing the mission. Only the landing of the flown mission
		// marks it finished: a mission uploaded at touchdown was not flown.
		const bool reached_mission_landing = _plan.goal_type == mission_route::GoalType::kMissionLand && isDescending()
						     && fliesUploadedMission();

		if (reached_mission_landing) {
			set_mission_item_reached();
			reportMissionFinishedLanded();
		}

		completeReturnOnGround(reached_mission_landing);
	}
}

bool RtlMissionSafePointFollow::isLanding()
{
	if (_mission_type != MissionType::MISSION_TYPE_MISSION) {
		return false;
	}

	switch (_work_item_type) {
	case WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND:
	case WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION:
	case WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND:
	case WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER:
	case WorkItemType::WORK_ITEM_TYPE_LAND_DELAY:
		return true;

	default:
		return isDescending() || isOnFixedWingMissionLanding();
	}
}

bool RtlMissionSafePointFollow::loadMissionItemFromCache(int32_t index, mission_item_s &mission_item)
{
	return _navigator->get_mission_route_cache().loadMissionItem(_mission, index, mission_item);
}

bool RtlMissionSafePointFollow::isGoal(int32_t index, const mission_item_s &mission_item) const
{
	if (_plan.skipsRoute()) {
		return true;
	}

	switch (_plan.goal_type) {
	case mission_route::GoalType::kSafePoint:
	case mission_route::GoalType::kHome:
		return index == _plan.branch_off_mission_item_index;

	case mission_route::GoalType::kMissionLand:
		return mission_route::isLandingCmd(mission_item.nav_cmd);

	default:
		return false;
	}
}

bool RtlMissionSafePointFollow::findAdjacentRouteIndex(int32_t from_index, int32_t &adjacent_index)
{
	// findPreviousPositionIndex() starts one before from_index, findNextPositionIndex() at its start index.
	return _plan.direction_reversed
	       ? findPreviousPositionIndex(from_index, adjacent_index, MissionTraversalType::IgnoreDoJump)
	       : findNextPositionIndex(from_index + 1, adjacent_index, MissionTraversalType::IgnoreDoJump);
}

void RtlMissionSafePointFollow::prepareRouteLookahead(int32_t index, mission_item_s &item) const
{
	if (!isGoal(index, item)) {
		makeRtlPositionItem(item);

	} else if (_plan.branchesOff()) {
		setWaypointMissionItem(item, _plan.branch_off_position);

	} else if (!isFixedWing()) {
		setWaypointMissionItem(item, {_plan.goal_position.lat, _plan.goal_position.lon, get_absolute_altitude_for_item(_mission_item)});
	}
}

bool RtlMissionSafePointFollow::setNextMissionItem()
{
	int32_t next_index{-1};

	if (!findAdjacentRouteIndex(_mission.current_seq, next_index)) {
		return false;
	}

	_route_join_transition = transitionAfterWaypoint(_mission.current_seq, _mission_item, isFixedWing());

	if (_route_join_transition != mission_route::VtolTransitionAction::kNone) {
		// The steps of a join change the flight mode at the waypoint just reached: turn, transition, fly on.
		// That waypoint takes the place of the branch-in point, so JOIN_ROUTE counts as flown.
		_route_join_position = {_mission_item.lat, _mission_item.lon, get_absolute_altitude_for_item(_mission_item)};
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE;
	}

	setMissionIndex(next_index);
	return true;
}

mission_route::VtolTransitionAction RtlMissionSafePointFollow::transitionAfterWaypoint(int32_t index,
		const mission_item_s &waypoint, bool in_forward_flight)
{
	const MissionRouteCache &route_cache = _navigator->get_mission_route_cache();
	const uint8_t next_leg_state = mission_route::vtolStateAfterWaypoint(route_cache, index, _plan.direction_reversed);
	const mission_route::VtolTransitionAction transition = mission_route::vtolTransitionActionForState(next_leg_state,
			in_forward_flight);
	int32_t next_index{-1};

	if (transition == mission_route::VtolTransitionAction::kFrontTransition
	    && (!findAdjacentRouteIndex(index, next_index)
		|| !mission_route::enoughForwardFlightToGoal(route_cache, _plan, {waypoint.lat, waypoint.lon, NAN}, next_index))) {
		return mission_route::VtolTransitionAction::kNone;
	}

	return transition;
}

void RtlMissionSafePointFollow::setActiveMissionItems()
{
	WorkItemType new_work_item_type{WorkItemType::WORK_ITEM_TYPE_DEFAULT};
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	const position_setpoint_s current_setpoint_copy = pos_sp_triplet->current;

	// The route item after the loaded one.
	mission_item_s next_mission_items[1] {};
	int32_t next_index{-1};
	const bool has_next_item = findAdjacentRouteIndex(_mission.current_seq, next_index)
				   && loadMissionItemFromCache(next_index, next_mission_items[0u]);
	size_t num_found_items = has_next_item ? 1u : 0u;

	// Save the join state before handleJoinRoute() clears it. If the first waypoint is at the branch-in point,
	// keep the start of the join as the previous setpoint so Navigator can tell when the aircraft passes the waypoint.
	const bool was_joining_route = joiningRoute();
	handleJoinRoute(new_work_item_type, next_mission_items, num_found_items);

	if (_route_join_position.valid()) {
		if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE) {
			// Joined on the leg where Return leaves the route, it flies on toward the branch-off point.
			prepareRouteLookahead(_mission.current_seq, next_mission_items[0u]);
			handleInitialClimb(new_work_item_type, next_mission_items, num_found_items);

		} else {
			// Before a front transition it turns along the route, also where it leaves the route soon after.
			handleVtolTransition(new_work_item_type, next_mission_items, num_found_items);
			num_found_items = 0u; // with a next setpoint, it would fly through the point while it turns
		}

	} else if (isGoal(_mission.current_seq, _mission_item)) {
		num_found_items = 0u; // it does not fly on along the route
		handleGoal(new_work_item_type, next_mission_items, num_found_items);

	} else {
		// A route item is flown through, without its hold time, toward the next one. A VTOL slows down before a change to hover.
		makeRtlPositionItem(_mission_item);
		_mission_item.vtol_back_transition = transitionAfterWaypoint(_mission.current_seq, _mission_item, isFixedWing())
						     == mission_route::VtolTransitionAction::kBackTransition;

		if (has_next_item) {
			prepareRouteLookahead(next_index, next_mission_items[0u]);
		}
	}

	mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);

	if (num_found_items > 0u) {
		mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->next);

	} else {
		_navigator->reset_position_setpoint(pos_sp_triplet->next);
	}

	updatePreviousSetpointIfChanged(current_setpoint_copy, was_joining_route);

	if (isFixedWing() && isDescending() && _plan.branchesOff()) {
		// At Home or a rally point, the aircraft lands on the loiter circle.
		// A valid previous setpoint would make the controller select a straight landing approach.
		_navigator->reset_position_setpoint(pos_sp_triplet->previous);

	} else if ((isOnFixedWingMissionLanding() && _mission_item.nav_cmd == NAV_CMD_WAYPOINT)
		   || _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION) {
		// Allow the aircraft to pass an approach waypoint above or below its target altitude.
		// Otherwise, it could start circling to reach that altitude and lose alignment with the landing approach.
		// After a back transition, do not climb back to the approach altitude.
		pos_sp_triplet->current.alt_acceptance_radius = FLT_MAX;
	}

	activateWorkItem(new_work_item_type);
}

void RtlMissionSafePointFollow::handleInitialClimb(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
		size_t &num_found_items)
{
	// Keep the next waypoint as lookahead while climbing in place to the start of its leg.
	if (!PX4_ISFINITE(_mission_init_climb_altitude_amsl)) {
		return;
	}

	new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;
	num_found_items = 1u;
	next_mission_items[0u] = _mission_item;

	const vehicle_global_position_s &position = *_navigator->get_global_position();
	setLoiterToAltMissionItem(_mission_item, {position.lat, position.lon, _mission_init_climb_altitude_amsl, NAN},
				  _navigator->get_default_loiter_rad());
	_mission_init_climb_altitude_amsl = NAN;
}

void RtlMissionSafePointFollow::handleGoal(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
		size_t &num_found_items)
{
	if (!_plan.branchesOff()) {
		// The mission already provides the landing item.
		handleLanding(new_work_item_type, next_mission_items, num_found_items);
		return;
	}

	// Home and rally points have no landing item in the mission. Set the goal before checking the distance to it.
	setGoalLandItem(_mission_item);

	const mission_route::Position approach = _plan.finalApproachPosition();
	const bool starting = _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	const bool fixed_wing = isFixedWing();
	_waited_at_goal |= _work_item_type == WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
	const PositionYawSetpoint wait_position = waitPosition(fixed_wing, _navigator->get_global_position()->alt);
	const float circle_radius_m = _landing_approach.isValid() ? _landing_approach.loiter_radius_m : _param_rtl_loiter_rad.get();
	const bool on_circle = _waited_at_goal || _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER
			       || (_plan.shortcut == mission_route::RouteShortcut::kDirect && !_landing_approach.isValid());

	// A fixed-wing uses the wait to descend on the circle, even with RTL_LAND_DELAY set to zero.
	const float land_delay = _param_rtl_land_delay.get();
	const bool delay_requested = fabsf(land_delay) > FLT_EPSILON;
	const bool wait_at_goal = fixed_wing || (delay_requested && !_land_detected_sub.get().landed && !do_need_move_to_item());

	// Each call prepares one step. The next call sees that step in _work_item_type.
	if (starting && !_plan.skipsRoute()) {
		// Fly to the point where we leave the route, then towards the goal.
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF;
		setWaypointMissionItem(_mission_item, _plan.branch_off_position);
		setWaypointMissionItem(next_mission_items[0u], approach);
		num_found_items = 1u;

	} else if (starting && _plan.shortcut == mission_route::RouteShortcut::kClimbThenDirect) {
		// Climb in place before flying directly to the point above the goal.
		setWaypointMissionItem(_mission_item, approach);
		_mission_init_climb_altitude_amsl = approach.alt;
		handleInitialClimb(new_work_item_type, next_mission_items, num_found_items);

	} else if (fixed_wing && !on_circle) {
		// Fly level to the circle.
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER;
		setLoiterHoldMissionItem(_mission_item, {wait_position.lat, wait_position.lon, approach.alt, NAN}, 0.f,
					 circle_radius_m);

	} else if (!_waited_at_goal && wait_at_goal) {
		if (fixed_wing && land_delay > -FLT_EPSILON) {
			// Show the landing to FW_LND_EARLYCFG only if the wait ends automatically.
			num_found_items = 1u;
			next_mission_items[0u] = _mission_item;
		}

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
		setLoiterHoldMissionItem(_mission_item, wait_position, land_delay, circle_radius_m);
		_mission_item.force_heading = fixed_wing; // leave a landing approach towards the goal

	} else {
		handleLanding(new_work_item_type, next_mission_items, num_found_items);

		if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND && _plan.usesFinalLegShortcut() && !_waited_at_goal) {
			// Keep the planned approach altitude even when we skip the branch-off point.
			_mission_item.altitude = approach.alt;
		}
	}
}

void RtlMissionSafePointFollow::setGoalLandItem(mission_item_s &mission_item) const
{
	mission_item = {};
	setLandMissionItem(mission_item, {_plan.goal_position.lat, _plan.goal_position.lon, _plan.goal_position.alt, NAN});
	mission_item.land_precision = _param_rtl_pld_md.get();
	mission_item.loiter_radius = _param_rtl_loiter_rad.get(); // a fixed-wing descends on a circle around the goal

	if (_navigator->get_vstatus()->is_vtol) {
		mission_item.nav_cmd = NAV_CMD_VTOL_LAND; // lands vertically also with NAV_FORCE_VT 0, as in the direct Return
	}
}

PositionYawSetpoint RtlMissionSafePointFollow::waitPosition(bool forward_flight, float vehicle_altitude) const
{
	if (forward_flight && _landing_approach.isValid()) {
		return {_landing_approach.lat, _landing_approach.lon, _landing_approach.height_m, NAN};
	}

	const float descend_altitude = _plan.goal_position.alt + _param_rtl_descend_alt.get();
	const float altitude = forward_flight ? descend_altitude : math::min(descend_altitude, vehicle_altitude);
	return {_plan.goal_position.lat, _plan.goal_position.lon, altitude, NAN};
}

rtl_time_estimate_s RtlMissionSafePointFollow::calc_rtl_time_estimate()
{
	_rtl_time_estimator.update();
	_rtl_time_estimator.setVehicleType(_navigator->get_vstatus()->vehicle_type);
	_rtl_time_estimator.reset();

	// Without a route, or once stopped or landed, there is nothing left to fly.
	if (_plan.valid() && !(isActive() && (_mission_type == MissionType::MISSION_TYPE_NONE))) {
		addRemainingLegsToTimeEstimate();
	}

	return _rtl_time_estimator.getEstimate();
}

void RtlMissionSafePointFollow::addRemainingLegsToTimeEstimate()
{
	const vehicle_global_position_s &position = *_navigator->get_global_position();
	double lat = position.lat;
	double lon = position.lon;
	float alt = position.alt;

	// A leg from the end of the last one, at the cruise speed and the climb or descent rate. Wind counts for a fixed-wing.
	const auto add_leg = [&](double to_lat, double to_lon, float to_alt) {
		matrix::Vector2f direction{};
		get_vector_to_next_waypoint(lat, lon, to_lat, to_lon, &direction(0), &direction(1));
		_rtl_time_estimator.addDistance(get_distance_to_next_waypoint(lat, lon, to_lat, to_lon), direction, to_alt - alt);
		lat = to_lat;
		lon = to_lon;
		alt = to_alt;
	};

	// A VTOL flies each leg in its planned flight mode, and lands in hover.
	const bool is_vtol = _navigator->get_vstatus()->is_vtol;
	bool forward_flight = isFixedWing();
	const auto change_flight_mode = [&](mission_route::VtolTransitionAction transition) {
		if (transition != mission_route::VtolTransitionAction::kNone) {
			forward_flight = transition == mission_route::VtolTransitionAction::kFrontTransition
					 && !_navigator->front_transition_inhibited();
			_rtl_time_estimator.setVehicleType(forward_flight ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING
							   : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
		}
	};

	// Before Return starts, the plan is flown from its first item.
	const bool active = isActive();
	const WorkItemType step = active ? _work_item_type : WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	const bool landing = active && mission_route::isLandingCmd(_mission_item.nav_cmd);
	const bool waiting = step == WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
	const bool approaching = step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND
				 || step == WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND;
	const bool goal_steps = landing || waiting || approaching || step == WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF
				|| step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER
				|| step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION;
	const float final_leg_alt = _plan.finalApproachPosition().alt;
	int32_t index = active ? _mission.current_seq : _plan.first_mission_item_index;
	mission_item_s item{};

	if (landing) {
		// Use the active landing command even if an upload has replaced the cache since the last RTL update.
		item = _mission_item;

	} else if (!loadMissionItemFromCache(index, item)) {
		_rtl_time_estimator.reset();
		return;
	}

	if (!goal_steps) {
		const mission_route::Position &join = active ? _route_join_position : _plan.join_position;

		// The climb in place below the branch-in point, then the leg to it.
		if (active ? _route_join_position.valid() : !_plan.skipsRoute()) {
			const float climb_m = join.alt - alt;
			const bool climb_in_place = active ? step == WorkItemType::WORK_ITEM_TYPE_CLIMB
						    : mission_route::requiresInitialClimb(climb_m, _navigator->get_altitude_acceptance_radius());

			if (climb_in_place && climb_m > 0.f) {
				_rtl_time_estimator.addVertDistance(climb_m);
				alt = join.alt;
			}

			add_leg(join.lat, join.lon, join.alt);
			change_flight_mode(active ? _route_join_transition : _plan.vtol_transition_action);

		} else if (_plan.shortcut == mission_route::RouteShortcut::kClimbThenDirect && final_leg_alt > alt) {
			_rtl_time_estimator.addVertDistance(final_leg_alt - alt);
			alt = final_leg_alt;
		}

		for (int steps = 0; !isGoal(index, item); ++steps) {
			if (item.nav_cmd == NAV_CMD_LOITER_TO_ALT) {
				// Approach at the entry altitude before changing altitude in the loiter.
				add_leg(item.lat, item.lon, alt);
			}

			add_leg(item.lat, item.lon, get_absolute_altitude_for_item(item));
			change_flight_mode(transitionAfterWaypoint(index, item, forward_flight));

			if ((steps >= _mission.count) || !findAdjacentRouteIndex(index, index) || !loadMissionItemFromCache(index, item)) {
				_rtl_time_estimator.reset();
				return;
			}
		}
	}

	if (_plan.goal_type == mission_route::GoalType::kMissionLand) {
		// Left to fly: the move above the landing, then the descent. item is the LAND item, at ground altitude.
		// During the move, _mission_item is the waypoint above it, which the vehicle may still be climbing to.
		// A fixed-wing descends on the way, in one leg.
		if (is_vtol || !forward_flight) {
			add_leg(item.lat, item.lon, approaching ? get_absolute_altitude_for_item(_mission_item) : alt);
		}

		if (is_vtol) {
			change_flight_mode(mission_route::VtolTransitionAction::kBackTransition);
		}

		add_leg(item.lat, item.lon, math::min(get_absolute_altitude_for_item(item), alt));
		return;
	}

	// The legs to a rally point or Home.
	const mission_route::Position &goal = _plan.goal_position;
	const bool to_branch_off = !_plan.skipsRoute()
				   && ((step == WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF) || !goal_steps);

	if (to_branch_off) {
		add_leg(_plan.branch_off_position.lat, _plan.branch_off_position.lon, _plan.branch_off_position.alt);
	}

	float arrival_alt = alt;

	if (step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND || step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER) {
		arrival_alt = get_absolute_altitude_for_item(_mission_item);

	} else if (!goal_steps && _plan.usesFinalLegShortcut()) {
		arrival_alt = final_leg_alt;
	}

	const bool waits = !landing && !(active && _waited_at_goal);

	if (waits) {
		const PositionYawSetpoint wait_position = waitPosition(forward_flight, arrival_alt);
		const float land_delay = _param_rtl_land_delay.get();
		float wait_s = land_delay;

		if (waiting && (_time_wp_reached != 0)) {
			wait_s = math::max(land_delay - hrt_elapsed_time(&_time_wp_reached) * 1e-6f, 0.f);
		}

		add_leg(wait_position.lat, wait_position.lon, arrival_alt);
		add_leg(wait_position.lat, wait_position.lon, wait_position.alt);
		_rtl_time_estimator.addWait(wait_s);

		// A negative delay holds above the goal: the estimate ends there.
		if (land_delay < -FLT_EPSILON) {
			return;
		}

		add_leg(goal.lat, goal.lon, alt); // from a landing approach

	} else {
		add_leg(goal.lat, goal.lon, arrival_alt);
	}

	if (is_vtol) {
		change_flight_mode(mission_route::VtolTransitionAction::kBackTransition);
	}

	// The landing only descends: a vehicle below the goal adds no climb.
	add_leg(goal.lat, goal.lon, math::min(goal.alt, alt));
}
