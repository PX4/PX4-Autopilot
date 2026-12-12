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
#include "mission_route_planner.h"
#include "navigator.h"

#include <mathlib/mathlib.h>

RtlMissionSafePointFollow::RtlMissionSafePointFollow(Navigator *navigator) :
	// The items come from the route cache, so no Dataman window.
	RtlBase(navigator, 0)
{
}

RtlMissionSafePointFollow::PlanState RtlMissionSafePointFollow::planRoute(const mission_s &mission)
{
	const home_position_s &home_position = *_navigator->get_home_position();
	_mission = mission;
	// Progress and uploads can change the mission topic before the next evaluation.
	_planned_mission_timestamp = mission.timestamp;
	_planned_home_lat_lon = matrix::Vector2d{home_position.lat, home_position.lon};

	// Drop the old plan before the early return: without a plan Return holds.
	// Example: an upload that is still loading must not keep the route of the mission it replaced.
	_plan = {};
	_plan_failure = mission_route::FailureReason::kNone;

	// A loaded but rejected mission has a verdict. Only an outstanding upload needs an immediate attempt on completion.
	if (!uploadLoaded(mission)) {
		return PlanState::kLoading;
	}

	if (!isMissionValid()) {
		return PlanState::kFailed;
	}

	const vehicle_global_position_s &global_position = *_navigator->get_global_position();

	mission_route::RtlRouteRequest request{};
	request.vehicle_position = {global_position.lat, global_position.lon, global_position.alt};
	request.mission_index = math::max(mission.current_seq, int32_t{0});
	request.projection_search_distance_m = _param_mis_mc_seg_dist.get();
	request.safe_point_projection_search_distance_m = _param_rtl_rp_seg_dist.get();
	request.safe_point_arrival_height_m = _param_rtl_descend_alt.get();
	request.acceptance_radius_m = _navigator->get_acceptance_radius();
	request.direct_goal_acceptance_radius_m = _navigator->get_default_acceptance_radius();
	request.altitude_acceptance_radius_m = _navigator->get_altitude_acceptance_radius();
	request.home_altitude_amsl = home_position.valid_alt ? home_position.alt : NAN;

	if (home_position.valid_hpos) {
		request.home_lat = home_position.lat;
		request.home_lon = home_position.lon;
	}

	// A rally point or Home that the vehicle cannot reach or wait above inside the fence is not used.
	const mission_route::GeofencePathChecker path_checker{_navigator->get_geofence()};
	const MissionRoutePlanner planner{_navigator->get_mission_route_cache(), &path_checker};
	_plan_failure = planner.planRtlRoute(request, _plan);
	return _plan.valid() ? PlanState::kReady : PlanState::kFailed;
}

bool RtlMissionSafePointFollow::matchesMissionSource(const mission_s &mission) const
{
	// The same mission uploaded again has the same checksum but moves to the other Dataman slot.
	return mission.mission_id == _mission.mission_id && mission.mission_dataman_id == _mission.mission_dataman_id;
}

bool RtlMissionSafePointFollow::plannedOn(const mission_s &mission) const
{
	// A new Home position outdates the plan, a corrected Home altitude does not. Example: commander corrects it after
	// takeoff, and a replan would stop the vehicle to climb the difference on a relative-altitude mission.
	const home_position_s &home = *_navigator->get_home_position();
	const bool same_home = matrix::isEqual(matrix::Vector2d{home.lat, home.lon}, _planned_home_lat_lon, DBL_EPSILON);

	return matchesMissionSource(mission) && mission.safe_points_id == _mission.safe_points_id
	       && mission.geofence_id == _mission.geofence_id && same_home;
}

bool RtlMissionSafePointFollow::uploadLoaded(const mission_s &mission) const
{
	const mission_result_s &mission_result = *_navigator->get_mission_result();
	const MissionRouteCache &route_cache = _navigator->get_mission_route_cache();

	// Mission's verdict is not part of it: a rejected mission is loaded too, its plan fails at once and Return holds.
	// Not loaded, for example: new rally points that the route cache has not read yet.
	return (mission_result.mission_id == mission.mission_id) && (mission_result.geofence_id == mission.geofence_id)
	       && _navigator->get_geofence().isReadyForPathChecks()
	       && route_cache.missionItemsReady(mission) && route_cache.safePointsReady()
	       && (route_cache.safePointsId() == mission.safe_points_id);
}

void RtlMissionSafePointFollow::on_activation()
{
	// Not MissionBase::on_activation(): Return never restarts the mission and replays none of its speed, camera or
	// gimbal items. Example: after a survey at 2 m/s it returns at MPC_XY_CRUISE, from its first setpoint on.
	_navigator->reset_triplets();
	_navigator->reset_cruising_speed();

	// Activation runs without the on_inactive() or on_active() of its cycle, which read the land detector and the
	// position. Example: the cycle after a landed report, a vehicle in the air would still count as landed and get
	// idle thrust.
	_land_detected_sub.update();
	_global_pos_sub.update();
	const bool landed = _land_detected_sub.get().landed;

	if (landed) {
		// Idle on the ground: Return is done at once, as the other Return types report it.
		completeLandedReturn(false);
		return;
	}

	if (!_plan.valid()) {
		// Hold where the vehicle stops until RTL finds a route, then go on. Not the end of the mission or of Return.
		// RTL reports the hold if its next plan fails too.
		holdForRoute();
		return;
	}

	setMissionIndex(_plan.first_mission_item_index);
	_is_current_planned_mission_item_valid = true;

	if (!_plan.skipsRoute()) {
		_route_join_position = _plan.join_position;
	}

	update_mission();
	set_mission_items();
}

void RtlMissionSafePointFollow::completeLandedReturn(bool mark_mission_finished)
{
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	setEndOfMissionItems(mark_mission_finished);
	_navigator->mode_completed(getNavigatorStateId());
}

bool RtlMissionSafePointFollow::isDescending() const
{
	return (_mission_type == MissionType::MISSION_TYPE_MISSION) && mission_route::isLandingCmd(_mission_item.nav_cmd);
}

void RtlMissionSafePointFollow::onMissionItemReached()
{
	if (!_land_detected_sub.get().landed) {
		// LAND counts as reached on Navigator's landed sample. The sample read here can be newer: if it is
		// airborne again, the landing goes on.
		if (!isDescending()) {
			finishReachedItem(_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		}

		return;
	}

	// LAND is reached on touchdown. Complete Return without advancing the mission cursor or resetting its jumps.
	// A mission uploaded at touchdown has not been flown and is not reported as finished, also when it is the
	// same mission in the other Dataman slot.
	mission_s uploaded{};
	const bool reached_mission_landing = _plan.goal_type == mission_route::GoalType::kMissionLand && isDescending()
					     && _mission_sub.copy(&uploaded) && matchesMissionSource(uploaded);

	if (reached_mission_landing) {
		set_mission_item_reached();
		reportMissionFinishedLanded();
	}

	completeLandedReturn(reached_mission_landing);
}

bool RtlMissionSafePointFollow::isLanding()
{
	if (_mission_type != MissionType::MISSION_TYPE_MISSION) {
		return false;
	}

	// The landing item itself, also during a precision landing, or a step before it.
	switch (_work_item_type) {
	case WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND:
	case WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND:
	case WorkItemType::WORK_ITEM_TYPE_LAND_DELAY:
		return true;

	default:
		return mission_route::isLandingCmd(_mission_item.nav_cmd);
	}
}

bool RtlMissionSafePointFollow::loadMissionItemFromCache(int32_t index, mission_item_s &mission_item)
{
	return _navigator->get_mission_route_cache().loadMissionItem(_mission, index, mission_item);
}

RtlMissionSafePointFollow::RouteCursor RtlMissionSafePointFollow::firstCursor() const
{
	const int32_t index = _plan.first_mission_item_index;

	if (_plan.skipsRoute()) {
		return {index, _plan.shortcut == mission_route::RouteShortcut::kClimbThenDirect ? Leg::kClimb : Leg::kApproach};
	}

	const float height = _plan.join_position.alt - _navigator->get_global_position()->alt;
	const bool climb = mission_route::requiresInitialClimb(height, _navigator->get_altitude_acceptance_radius());
	return {index, climb ? Leg::kClimb : Leg::kJoin};
}

RtlMissionSafePointFollow::RouteCursor RtlMissionSafePointFollow::workItemCursor() const
{
	const int32_t index = _mission.current_seq;

	switch (_work_item_type) {
	case WorkItemType::WORK_ITEM_TYPE_CLIMB: return {index, Leg::kClimb};

	case WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE: return {index, Leg::kJoin};

	case WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF: return {index, Leg::kBranchOff};

	case WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND:
	case WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND: return {index, Leg::kApproach};

	case WorkItemType::WORK_ITEM_TYPE_LAND_DELAY: return {index, Leg::kWait};

	default: return {index, Leg::kRoute};
	}
}

RtlMissionSafePointFollow::Leg RtlMissionSafePointFollow::nextLeg(const RouteCursor &cursor, const mission_item_s &item) const
{
	switch (cursor.leg) {
	case Leg::kClimb:
		return _plan.skipsRoute() ? Leg::kApproach : Leg::kJoin;

	case Leg::kJoin:
	case Leg::kRoute:

		// The join and branch-off can be on the same leg, with no uploaded item flown between them.
		if (_plan.branchesOff()) {
			return cursor.index == _plan.branch_off_mission_item_index ? Leg::kBranchOff : Leg::kRoute;
		}

		return mission_route::isLandingCmd(item.nav_cmd) ? Leg::kApproach : Leg::kRoute;

	case Leg::kBranchOff:
		return Leg::kApproach;

	case Leg::kApproach:
		return waitsAtGoal() ? Leg::kWait : Leg::kDescent;

	case Leg::kWait:
	case Leg::kDescent:
		return Leg::kDescent;
	}

	return Leg::kDescent;
}

mission_route::Position RtlMissionSafePointFollow::legTarget(Leg leg, const mission_item_s &item, float entry_alt) const
{
	const mission_route::Position &goal = _plan.goal_position;

	switch (leg) {
	case Leg::kClimb: {
			const vehicle_global_position_s &position = *_navigator->get_global_position();
			return {position.lat, position.lon, _plan.skipsRoute() ? _plan.finalApproachPosition().alt : _plan.join_position.alt};
		}

	case Leg::kJoin:
		return _plan.join_position;

	case Leg::kRoute:
		return {item.lat, item.lon, get_absolute_altitude_for_item(item)};

	case Leg::kBranchOff:
		return _plan.branch_off_position;

	case Leg::kApproach:
		return {goal.lat, goal.lon, _plan.usesFinalLegShortcut() ? _plan.finalApproachPosition().alt : entry_alt};

	case Leg::kWait:
		return {goal.lat, goal.lon, waitAltitude(entry_alt)};

	case Leg::kDescent:
		if (_plan.branchesOff()) {
			return {goal.lat, goal.lon, math::min(goal.alt, entry_alt)};
		}

		return {item.lat, item.lon, math::min(get_absolute_altitude_for_item(item), entry_alt)};
	}

	return {};
}

bool RtlMissionSafePointFollow::advanceCursor(RouteCursor &cursor, mission_item_s &item)
{
	if (cursor.leg == Leg::kRoute
	    && (!findAdjacentRouteIndex(cursor.index, cursor.index) || !loadMissionItemFromCache(cursor.index, item))) {
		return false;
	}

	cursor.leg = nextLeg(cursor, item);
	return true;
}

bool RtlMissionSafePointFollow::findAdjacentRouteIndex(int32_t from_index, int32_t &adjacent_index)
{
	// findPreviousPositionIndex() starts one before from_index, findNextPositionIndex() at its start index.
	return _plan.direction_reversed
	       ? findPreviousPositionIndex(from_index, adjacent_index, MissionTraversalType::IgnoreDoJump)
	       : findNextPositionIndex(from_index + 1, adjacent_index, MissionTraversalType::IgnoreDoJump);
}

bool RtlMissionSafePointFollow::setNextMissionItem()
{
	int32_t next_index{-1};

	if (!findAdjacentRouteIndex(_mission.current_seq, next_index)) {
		return false;
	}

	setMissionIndex(next_index);
	return true;
}

void RtlMissionSafePointFollow::setActiveMissionItems()
{
	WorkItemType new_work_item_type{WorkItemType::WORK_ITEM_TYPE_DEFAULT};
	mission_item_s next_mission_items[1] {};
	size_t num_found_items{0u};
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	const position_setpoint_s current_setpoint_copy = pos_sp_triplet->current;

	// MissionBase has already advanced the index for a reached route item and reloaded the uploaded item.
	// A virtual leg keeps its index, including a join that ends directly at the landing approach.
	const bool starting = _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
			      && (_route_join_position.valid() || _plan.skipsRoute());
	RouteCursor cursor = starting ? firstCursor() : workItemCursor();

	if (!starting) {
		cursor.leg = nextLeg(cursor, _mission_item);

		if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE) {
			resetJoinRouteState();
		}
	}

	if (cursor.leg == Leg::kApproach || cursor.leg == Leg::kWait || cursor.leg == Leg::kDescent) {
		handleGoal(cursor.leg, new_work_item_type, next_mission_items, num_found_items);

	} else {
		const mission_route::Position target = legTarget(cursor.leg, _mission_item, NAN);
		mission_item_s &next = next_mission_items[0];

		if (cursor.leg == Leg::kJoin) {
			// The join replaces the item that the lookahead needs to resolve.
			next = _mission_item;
		}

		if (cursor.leg == Leg::kClimb) {
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;
			_mission_item = {};
			setLoiterToAltMissionItem(_mission_item, {target.lat, target.lon, target.alt, NAN},
						  _navigator->get_default_loiter_rad());

		} else if (cursor.leg == Leg::kRoute) {
			makeRtlPositionItem(_mission_item);

		} else {
			new_work_item_type = cursor.leg == Leg::kJoin ? WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE
					     : WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF;
			setWaypointMissionItem(_mission_item, target);
		}

		if (advanceCursor(cursor, next)) {
			if (cursor.leg == Leg::kRoute) {
				makeRtlPositionItem(next);

			} else {
				setWaypointMissionItem(next, legTarget(cursor.leg, next, target.alt));
			}

			num_found_items = 1u;
		}
	}

	mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);

	if (num_found_items > 0u) {
		mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->next);

	} else {
		_navigator->reset_position_setpoint(pos_sp_triplet->next);
	}

	updatePreviousSetpointIfChanged(current_setpoint_copy);

	activateWorkItem(new_work_item_type);
}

bool RtlMissionSafePointFollow::waitsAtGoal() const
{
	return _plan.branchesOff() && fabsf(_param_rtl_land_delay.get()) > FLT_EPSILON;
}

void RtlMissionSafePointFollow::handleGoal(Leg leg, WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
		size_t &num_found_items)
{
	if (_plan.branchesOff()) {
		setGoalLandItem(_mission_item);

		// An approach inside the acceptance radius can start the wait immediately.
		const bool wait = (leg == Leg::kWait || (leg == Leg::kApproach && waitsAtGoal()))
				  && !do_need_move_to_item() && !_land_detected_sub.get().landed;

		if (wait) {
			const float wait_alt = waitAltitude(_navigator->get_global_position()->alt);

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
			setLoiterHoldMissionItem(_mission_item, {_plan.goal_position.lat, _plan.goal_position.lon, wait_alt, NAN},
						 _param_rtl_land_delay.get(), _navigator->get_default_loiter_rad());
			return;
		}
	}

	handleLanding(new_work_item_type, next_mission_items, num_found_items);

	if (new_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND && _plan.usesFinalLegShortcut()) {
		// Approach the planned leg altitude while flying towards the goal, as on a branch-in.
		_mission_item.altitude = _plan.finalApproachPosition().alt;
	}
}

void RtlMissionSafePointFollow::setGoalLandItem(mission_item_s &mission_item) const
{
	mission_item = {};
	setLandMissionItem(mission_item, {_plan.goal_position.lat, _plan.goal_position.lon, _plan.goal_position.alt, NAN});
	mission_item.land_precision = _param_rtl_pld_md.get();
}

float RtlMissionSafePointFollow::waitAltitude(float arrival_altitude) const
{
	return math::min(_plan.goal_position.alt + _param_rtl_descend_alt.get(), arrival_altitude);
}

rtl_time_estimate_s RtlMissionSafePointFollow::calc_rtl_time_estimate()
{
	_rtl_time_estimator.update();
	_rtl_time_estimator.reset();

	// Without a route, or once stopped or landed, there is nothing left to fly.
	if (_plan.valid() && !(isActive() && (_mission_type == MissionType::MISSION_TYPE_NONE))) {
		addRemainingLegsToTimeEstimate();
	}

	return _rtl_time_estimator.getEstimate();
}

void RtlMissionSafePointFollow::addRemainingLegsToTimeEstimate()
{
	const bool active = isActive();
	RouteCursor cursor = active ? workItemCursor() : firstCursor();
	mission_item_s item{};

	if (active && isDescending()) {
		// Keep the actual landing command even if an upload has replaced the cache since the last RTL update.
		cursor.leg = Leg::kDescent;
		item = _mission_item;

	} else if (!loadMissionItemFromCache(cursor.index, item)) {
		return;
	}

	const vehicle_global_position_s &position = *_navigator->get_global_position();
	mission_route::Position from{position.lat, position.lon, position.alt};

	const auto add_leg = [&](const mission_route::Position & to) {
		_rtl_time_estimator.addDistance(get_distance_to_next_waypoint(from.lat, from.lon, to.lat, to.lon), {}, to.alt - from.alt);
		from = to;
	};

	// At most one visit per mission item plus climb, join, branch-off, approach, wait and descent.
	static constexpr int32_t kMaxVirtualLegs = 6;

	for (int32_t step = 0; step < _mission.count + kMaxVirtualLegs; ++step) {
		const bool current = active && step == 0;
		mission_route::Position target = legTarget(cursor.leg, item, from.alt);

		if (cursor.leg == Leg::kClimb) {
			if (target.alt > from.alt) {
				_rtl_time_estimator.addVertDistance(target.alt - from.alt);
				from.alt = target.alt;
			}

		} else {
			// The preceding waypoint can be accepted before the vehicle reaches the commanded approach altitude.
			if (current && cursor.leg == Leg::kApproach) {
				target.alt = get_absolute_altitude_for_item(_mission_item);
			}

			// Approach a loiter at the entry altitude. A vehicle already waiting or landing may have moved off site.
			if ((cursor.leg == Leg::kRoute && item.nav_cmd == NAV_CMD_LOITER_TO_ALT)
			    || (current && (cursor.leg == Leg::kWait || cursor.leg == Leg::kDescent))) {
				add_leg({target.lat, target.lon, from.alt});
			}

			add_leg(target);
		}

		if (cursor.leg == Leg::kDescent) {
			return;
		}

		if (cursor.leg == Leg::kWait) {
			const float delay = _param_rtl_land_delay.get();
			const float wait_s = current && _time_wp_reached != 0
					     ? math::max(delay - hrt_elapsed_time(&_time_wp_reached) * 1e-6f, 0.f) : delay;
			_rtl_time_estimator.addWait(wait_s);

			if (delay < 0.f) {
				return;
			}
		}

		if (!advanceCursor(cursor, item)) {
			break;
		}
	}

	// A failed read or a missing goal invalidates the whole estimate, including any legs already counted.
	_rtl_time_estimator.reset();
}
