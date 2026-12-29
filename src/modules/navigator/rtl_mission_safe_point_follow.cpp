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

RtlMissionSafePointFollow::RtlMissionSafePointFollow(Navigator *navigator, uint8_t nav_state) :
	// The items come from the route cache, so no Dataman window.
	RtlBase(navigator, 0, nav_state)
{
}

void RtlMissionSafePointFollow::planRoute(const mission_s &mission)
{
	if (!isActive()) {
		_route_retry_start = hrt_absolute_time();
		_route_hold_reported = false;
	}

	const home_position_s &home_position = *_navigator->get_home_position();
	_planned_in_front_transition = _navigator->get_vstatus()->in_transition_to_fw;
	_mission = mission;
	_planned_home_lat_lon = matrix::Vector2d{home_position.lat, home_position.lon};

	// Drop the old plan first: an upload that is still loading must not keep the route of the mission it replaced.
	_plan = {};
	_plan_failure = mission_route::FailureReason::kInputsNotReady;

	// Mission Return never uses rally points, even during an upload of new ones.
	const MissionRouteCache &route_cache = _navigator->get_mission_route_cache();
	const bool rally_points_ready = isMissionReturn()
					|| (route_cache.safePointsReady() && route_cache.safePointsId() == mission.safe_points_id);
	const bool inputs_ready = isMissionValid() && (_navigator->get_mission_result()->geofence_id == mission.geofence_id)
				  && _navigator->get_geofence().isReadyForPathChecks()
				  && route_cache.missionItemsReady(mission) && rally_points_ready;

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
	request.in_transition_to_fw = _planned_in_front_transition;
	request.projection_search_distance_m = request.is_fixed_wing ? _param_mis_fw_seg_dist.get()
					       : _param_mis_mc_seg_dist.get();
	request.fw_u_turn_penalty_m = _param_mis_fw_uturn_pen.get();
	request.loiter_radius_m = _navigator->get_default_loiter_rad();
	request.fw_roll_limit_rad = _navigator->get_fw_roll_limit();
	request.u_turn_in_hover = _param_mis_uturn_type.get() == 1;
	request.safe_point_projection_search_distance_m = _param_rtl_rp_seg_dist.get();
	request.safe_point_arrival_height_m = _param_rtl_descend_alt.get();
	request.acceptance_radius_m = _navigator->get_acceptance_radius();
	// In forward flight, the vehicle waits on a circle around a rally point or Home. In hover, it waits above it.
	const float circle_radius_m = _param_rtl_loiter_rad.get();
	request.direct_goal_acceptance_radius_m = (request.is_fixed_wing ? circle_radius_m : 0.f) + request.acceptance_radius_m;
	request.lands_as_fixed_wing = request.is_vtol ? !_navigator->get_nav_force_vt_param() : request.is_fixed_wing;
	request.altitude_acceptance_radius_m = _navigator->get_altitude_acceptance_radius();
	request.home_altitude_amsl = home_position.valid_alt ? home_position.alt : NAN;

	if (local_position.v_xy_valid) {
		request.velocity_ne_m_s = {local_position.vx, local_position.vy};

		const float speed_squared = request.velocity_ne_m_s.norm_squared();
		const float deceleration = _navigator->get_vtol_back_trans_deceleration();
		request.braking_distance_m = deceleration > FLT_EPSILON ? speed_squared / (2.f * deceleration) : 0.f;
	}

	// On a circle, or on its first lap, which is wide at high speed: 264 m from the centre at 29 m/s with a radius of 150 m.
	static constexpr float kFirstLapFactor = 2.f;
	const position_setpoint_s &setpoint = _navigator->get_position_setpoint_triplet()->current;
	const float near_circle_m = kFirstLapFactor * setpoint.loiter_radius;

	if (request.is_fixed_wing && setpoint.valid && setpoint.type == position_setpoint_s::SETPOINT_TYPE_LOITER
	    && setpoint.loiter_pattern == position_setpoint_s::LOITER_TYPE_ORBIT
	    && get_distance_to_next_waypoint(setpoint.lat, setpoint.lon, global_position.lat, global_position.lon) < near_circle_m) {
		const float radius_m = setpoint.loiter_direction_counter_clockwise ? -setpoint.loiter_radius : setpoint.loiter_radius;
		request.current_circle = {mission_route::UTurnType::kCircle, {setpoint.lat, setpoint.lon, global_position.alt}, radius_m};
	}

	_wind_sub.update();

	if (_wind_sub.get().timestamp != 0) {
		request.wind_ne_m_s = {_wind_sub.get().windspeed_north, _wind_sub.get().windspeed_east};
	}

	if (isMissionReturn()) {
		using Goals = mission_route::RtlRouteRequest::Goals;
		request.goals = _navigator->missionReturnConsidersLanding() ? Goals::kHomeOrMissionLanding : Goals::kHome;
		request.fw_u_turn_penalty_m = 0.f; // compare flight distances, still plan the turn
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

	_landing_approach = selectLandingApproach(request);
}

loiter_point_s RtlMissionSafePointFollow::selectLandingApproach(const mission_route::RtlRouteRequest &request) const
{
	if (!request.is_vtol || _plan.goal_type != mission_route::GoalType::kSafePoint) {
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

	return matchesMissionSource(mission) && (isMissionReturn() || mission.safe_points_id == _mission.safe_points_id)
	       && mission.geofence_id == _mission.geofence_id && same_home;
}

void RtlMissionSafePointFollow::on_inactivation()
{
	// A new upload or MISSION_SET_CURRENT can change the published mission during final descent.
	if (isCommittedToLand() && _plan.goal_type == mission_route::GoalType::kMissionLand
	    && _mission_item.nav_cmd == NAV_CMD_LAND) {
		_navigator->returnLanding() = {_mission, _mission_item};
	}

	RtlBase::on_inactivation();
}

void RtlMissionSafePointFollow::on_activation()
{
	// Keep the approach and the mission it belongs to. Rejoining would turn back near the ground.
	const auto &landing = _navigator->returnLanding();
	const auto &current = _navigator->get_position_setpoint_triplet()->current;

	if (landing.item.nav_cmd == NAV_CMD_LAND && _plan.goal_type == mission_route::GoalType::kMissionLand
	    && current.valid && current.type == position_setpoint_s::SETPOINT_TYPE_LAND
	    && matrix::isEqual(matrix::Vector2d{current.lat, current.lon},
			       matrix::Vector2d{_plan.goal_position.lat, _plan.goal_position.lon}, DBL_EPSILON)) {
		if (matchesMissionSource(landing.mission)) {
			_mission.current_seq = landing.mission.current_seq;

		} else {
			// Never mark a replacement upload finished, even at the same landing site.
			_mission = landing.mission;
		}

		_mission_item = landing.item;
		_mission_type = MissionType::MISSION_TYPE_MISSION;
		_land_detected_sub.update();

		if (_land_detected_sub.get().landed) {
			onMissionItemReached();
		}

		return;
	}

	// Not MissionBase::on_activation(): Return does not restart the mission or replay its speed, camera or gimbal
	// items. Example: after a survey at 2 m/s, Return flies at MPC_XY_CRUISE.
	_navigator->reset_triplets();
	_navigator->reset_cruising_speed();

	// With no plan, brake to a stop. A U-turn in hover already has its own braking step.
	if (_navigator->get_vstatus()->in_transition_to_fw && (!_plan.valid() || _plan.start_in_hover)
	    && !_navigator->get_land_detected()->landed) {
		holdForRoute();
		set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
		activateWorkItem(WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);
		_transition_retries = 0;
		return;
	}

	startRoute();
}

void RtlMissionSafePointFollow::startRoute()
{
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	_vehicle_status_sub.update();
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
		_route_u_turn = _plan.u_turn;
	}

	_waited_at_goal = false;
	update_mission();
	checkClimbRequired(_mission.current_seq);
	set_mission_items();
}

void RtlMissionSafePointFollow::on_active()
{
	if (waitingForRoute()) {
		if (is_mission_item_reached_or_completed()) {
			startRoute();
		}

	} else {
		RtlBase::on_active();
	}

	if (_mission_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION
	    && int(_mission_item.params[0]) == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC) {
		checkBackTransition();
		return;
	}

	// Continue in hover if the vehicle cannot turn or the operator stops the front transition.
	static constexpr hrt_abstime kTransitionStartTime = 1_s; // more than the command needs to take effect
	const vehicle_status_s &status = *_navigator->get_vstatus();
	const bool cannot_turn = _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING && yawTimedOut();
	const bool transition_stopped = _work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION
					&& status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && !status.in_transition_mode
					&& _time_item_started != 0 && hrt_elapsed_time(&_time_item_started) > kTransitionStartTime;

	if (cannot_turn || transition_stopped) {
		events::send(events::ID("rtl_front_transition_not_completed"), events::Log::Warning,
			     "Front transition not completed, continuing in multicopter mode");
		_route_join_transition = mission_route::VtolTransitionAction::kNone;
		set_mission_items();
	}
}

void RtlMissionSafePointFollow::checkBackTransition()
{
	// A command can be lost on the vehicle_command queue. Once the back transition starts, wait for it.
	const vehicle_status_s &status = *_navigator->get_vstatus();
	static constexpr hrt_abstime kRetryInterval = 1_s;
	static constexpr uint8_t kMaxRetries = 2;

	if (_time_item_started == 0 || (status.in_transition_mode && !status.in_transition_to_fw)
	    || _transition_retries > kMaxRetries || hrt_elapsed_time(&_time_item_started) < kRetryInterval * (_transition_retries + 1)) {
		return;
	}

	if (_transition_retries++ < kMaxRetries) {
		issue_command(_mission_item);

	} else {
		events::send(events::ID("rtl_back_transition_failed"), events::Log::Critical,
			     "Return: waiting for transition to multicopter mode");
	}
}

void RtlMissionSafePointFollow::completeReturnOnGround(bool mark_mission_finished)
{
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	setEndOfMissionItems(mark_mission_finished);
	_navigator->mode_completed(getNavigatorStateId());
}

bool RtlMissionSafePointFollow::inForwardFlight() const
{
	return isFixedWing() || _navigator->get_vstatus()->in_transition_to_fw;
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

bool RtlMissionSafePointFollow::isLandingStep(WorkItemType step)
{
	return step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND
	       || step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION
	       || step == WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND
	       || step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER
	       || step == WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
}

bool RtlMissionSafePointFollow::isLanding()
{
	return _mission_type == MissionType::MISSION_TYPE_MISSION
	       && (isLandingStep(_work_item_type) || isDescending() || isOnFixedWingMissionLanding());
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

	if (_plan.branchesOff()) {
		return index == _plan.branch_off_mission_item_index;
	}

	return _plan.goal_type == mission_route::GoalType::kMissionLand && mission_route::isLandingCmd(mission_item.nav_cmd);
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

	} else if (!inForwardFlight()) {
		setWaypointMissionItem(item, {_plan.goal_position.lat, _plan.goal_position.lon, get_absolute_altitude_for_item(_mission_item)});
	}
}

bool RtlMissionSafePointFollow::setNextMissionItem()
{
	int32_t next_index{-1};

	if (!findAdjacentRouteIndex(_mission.current_seq, next_index)) {
		return false;
	}

	_route_join_transition = transitionAfterWaypoint(_mission.current_seq, inForwardFlight());

	if (_route_join_transition != mission_route::VtolTransitionAction::kNone) {
		// Turn and transition at the waypoint just reached.
		_route_join_position = {_mission_item.lat, _mission_item.lon, get_absolute_altitude_for_item(_mission_item)};
	}

	setMissionIndex(next_index);
	return true;
}

mission_route::VtolTransitionAction RtlMissionSafePointFollow::transitionAfterWaypoint(int32_t index,
		bool in_forward_flight) const
{
	if (!_navigator->get_vstatus()->is_vtol) {
		return mission_route::VtolTransitionAction::kNone;
	}

	const auto &cache = _navigator->get_mission_route_cache();
	const uint8_t next_mode = mission_route::vtolStateAfterWaypoint(cache, index, _plan.direction_reversed);
	return mission_route::vtolTransitionActionForState(next_mode, in_forward_flight);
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

	// Only the first leg starts at a branch-in point. Later transitions start at a waypoint we already reached.
	const bool at_route_waypoint = _mission.current_seq != _plan.first_mission_item_index;
	handleJoinRoute(new_work_item_type, next_mission_items, num_found_items, at_route_waypoint);

	if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE) {
		prepareRouteLookahead(_mission.current_seq, next_mission_items[0u]);
		handleInitialClimb(new_work_item_type, next_mission_items, num_found_items);

	} else if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION) {
		handleVtolTransition(new_work_item_type, next_mission_items, num_found_items);
		num_found_items = 0u; // Hold position while turning for a front transition.

	} else if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
		// handleJoinRoute() has already set the mission item for a U-turn or a climb.
		if (isGoal(_mission.current_seq, _mission_item)) {
			num_found_items = 0u; // it does not fly on along the route
			handleGoal(new_work_item_type, next_mission_items, num_found_items);

		} else {
			// Fly through route waypoints without waiting. Slow down before a back transition.
			makeRtlPositionItem(_mission_item);
			const auto transition = transitionAfterWaypoint(_mission.current_seq, inForwardFlight());
			_mission_item.vtol_back_transition = transition == mission_route::VtolTransitionAction::kBackTransition;

			if (has_next_item) {
				prepareRouteLookahead(next_index, next_mission_items[0u]);
			}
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

	_transition_retries = 0;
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
	const bool fixed_wing = inForwardFlight();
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
	_rtl_time_estimator.reset();

	// Without a route, or once stopped or landed, there is nothing left to fly.
	if (_plan.valid() && !(missionItemsActive() && (_mission_type == MissionType::MISSION_TYPE_NONE))) {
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

	// Use the planned flight mode for each leg.
	const bool is_vtol = _navigator->get_vstatus()->is_vtol;
	const bool active = missionItemsActive();
	bool forward_flight = inForwardFlight() && (active || !_plan.start_in_hover);
	_rtl_time_estimator.setVehicleType(forward_flight ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING
					   : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	const auto change_flight_mode = [&](mission_route::VtolTransitionAction transition) {
		if (transition != mission_route::VtolTransitionAction::kNone) {
			forward_flight = transition == mission_route::VtolTransitionAction::kFrontTransition
					 && !_navigator->front_transition_inhibited();
			_rtl_time_estimator.setVehicleType(forward_flight ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING
							   : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
		}
	};

	// Before Return starts, the plan is flown from its first item.
	const WorkItemType step = active ? _work_item_type : WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	const bool landing = active && mission_route::isLandingCmd(_mission_item.nav_cmd);
	const bool goal_steps = landing || isLandingStep(step) || step == WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF;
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

		// The climb in place below the branch-in point, then the leg to it. The time of a U-turn is not included.
		if (active ? _route_join_position.valid() : !_plan.skipsRoute()) {
			const float climb_m = join.alt - alt;
			const bool climb_in_place = active ? step == WorkItemType::WORK_ITEM_TYPE_CLIMB
						    : mission_route::requiresInitialClimb(climb_m, _navigator->get_altitude_acceptance_radius());
			const mission_route::VtolTransitionAction transition = active ? _route_join_transition
					: _plan.vtol_transition_action;

			// After a U-turn in hover the vehicle flies on in hover, unless a front transition is planned after the turn.
			if ((active ? _route_u_turn : _plan.u_turn).type == mission_route::UTurnType::kHover
			    && transition != mission_route::VtolTransitionAction::kFrontTransition) {
				change_flight_mode(mission_route::VtolTransitionAction::kBackTransition);
			}

			if (climb_in_place && climb_m > 0.f) {
				_rtl_time_estimator.addVertDistance(climb_m);
				alt = join.alt;
			}

			add_leg(join.lat, join.lon, join.alt);
			change_flight_mode(transition);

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
			change_flight_mode(transitionAfterWaypoint(index, forward_flight));

			if ((steps >= _mission.count) || !findAdjacentRouteIndex(index, index) || !loadMissionItemFromCache(index, item)) {
				_rtl_time_estimator.reset();
				return;
			}
		}
	}

	if (_plan.goal_type == mission_route::GoalType::kMissionLand) {
		// A runway landing descends along the final leg. A vertical landing first flies above the site.
		const bool vtol_landing = is_vtol && (item.nav_cmd == NAV_CMD_VTOL_LAND || _navigator->get_nav_force_vt_param());

		if (!forward_flight || vtol_landing) {
			const bool approaching = step == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND
						 || step == WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND;
			add_leg(item.lat, item.lon, approaching ? get_absolute_altitude_for_item(_mission_item) : alt);
		}

		if (forward_flight && vtol_landing) {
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

		if (step == WorkItemType::WORK_ITEM_TYPE_LAND_DELAY && _time_wp_reached != 0) {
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
