/****************************************************************************
 *
 *   Copyright (c) 2013-2020 PX4 Development Team. All rights reserved.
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
 * @file rtl.cpp
 *
 * Helper class to access Return
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Julian Kent <julian@auterion.com>
 */

#include "rtl.h"
#include "navigator.h"
#include "mission_block.h"
#include "mission_route_cache.h"
#include "mission_route_land_approaches.h"
#include "mission_route_types.h"

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
#include "rtl_mission_safe_point_follow.h"
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

#include <drivers/drv_hrt.h>
#include <px4_platform_common/events.h>

using namespace time_literals;
using namespace math;

static constexpr float MIN_DIST_THRESHOLD = 2.f;

// Named constants for RTL_TYPE parameter values (must match value tags in rtl_params.yaml).
static constexpr int RTL_TYPE_CLOSEST_HOME_OR_SAFE_POINT = 0;
static constexpr int RTL_TYPE_MISSION_LAND_OR_SAFE_POINT = 1;
static constexpr int RTL_TYPE_MISSION_FAST = 2;
static constexpr int RTL_TYPE_DIRECT_WITH_MISSION_LAND = 3;
static constexpr int RTL_TYPE_MISSION_FAST_OR_REVERSE = 4;
static constexpr int RTL_TYPE_SAFE_POINT_DIRECT = 5;
static constexpr int RTL_TYPE_HOME_OR_SAFE_POINT_DIRECT = 6;
static constexpr int RTL_TYPE_ROUTE_SAFE_POINT = 7;


RTL::RTL(Navigator *navigator) :
	NavigatorMode(navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL),
	ModuleParams(navigator),
	_rtl_direct(navigator)
{
	_rtl_direct.initialize();
}

void RTL::on_inactive()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();
	const bool mission_updated = _mission_sub.update();
	_home_pos_sub.update();
	_wind_sub.update();

	// Navigator's status of this cycle: the one read above can already contain the next mode.
	switch (_navigator->get_vstatus()->nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
		_flown_mission_index = _mission_sub.get().current_seq;
		_flown_mission_id = _mission_sub.get().mission_id;
		break;

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_DESCEND:
		// A pause, or a short loss of the position: the vehicle is still at the same place on the mission.
		break;

	default:
		_flown_mission_index = -1;
		break;
	}

	parameters_update();

	if (_rtl_mission_type_handle) {
		_rtl_mission_type_handle->run(false);
	}

	_rtl_direct.run(false);

	// Limit inactive calculation to 0.5Hz. While disarmed, also run after each mission topic update, e.g. an upload,
	// so the RTL_TYPE 7 arming check does not keep the previous mission's route for up to 2 s.
	const bool disarmed = _vehicle_status_sub.get().arming_state != vehicle_status_s::ARMING_STATE_ARMED;
	hrt_abstime now{hrt_absolute_time()};
	const bool evaluation_due = now > _destination_check_time + RTL_REPLAN_INTERVAL;

	if (evaluation_due) {
		_destination_check_time = now;
	}

	if (evaluation_due || (mission_updated && disarmed)) {
		const ReturnSelection selection = selectReturn();
		applyReturn(selection);
		publishRemainingTimeEstimate(selection.fallback_safe_time_estimate);
	}

}

void RTL::on_inactivation()
{
	// Stop the executors in the exit cycle, not in the next on_inactive().
	// Modes after RTL in Navigator's mode array, such as precision landing, start after this.
	if (_rtl_mission_type_handle) {
		_rtl_mission_type_handle->run(false);
	}

	_rtl_direct.run(false);

	_flown_mission_index = -1;

	if (_mission_return && _rtl_mission_type_handle) {
		// After a pause it goes on to the same waypoint. On the way back, the item ahead is the one after it.
		_mission_sub.update();
		_flown_mission_index = _mission_sub.get().current_seq;
		_flown_mission_id = _mission_sub.get().mission_id;

		if (_rtl_type == RtlType::RTL_MISSION_FAST_REVERSE) {
			++_flown_mission_index;
		}
	}
}

void RTL::publishRemainingTimeEstimate(float fallback_safe_time_estimate)
{
	const bool global_position_recently_updated = _global_pos_sub.get().timestamp > 0
			&& hrt_elapsed_time(&_global_pos_sub.get().timestamp) < 10_s;

	rtl_time_estimate_s estimated_time{};
	estimated_time.valid = false;

	// Every type but 5 returns to Home or to a mission landing relative to it
	const bool return_needs_home = _param_rtl_type.get() != RTL_TYPE_SAFE_POINT_DIRECT;

	if ((_navigator->home_global_position_valid() || !return_needs_home) && global_position_recently_updated) {
		if (_rtl_type == RtlType::RTL_DIRECT) {
			estimated_time = _rtl_direct.calc_rtl_time_estimate();

		} else if (_rtl_mission_type_handle) {
			estimated_time = _rtl_mission_type_handle->calc_rtl_time_estimate();
		}
	}

	// RTL_TYPE 6 while inactive: the lower estimate of Home and its rally point, for the distance-aware return failsafe
	estimated_time.min_safe_time_estimate = estimated_time.safe_time_estimate;

	if (estimated_time.valid && PX4_ISFINITE(fallback_safe_time_estimate)) {
		estimated_time.min_safe_time_estimate = min(estimated_time.safe_time_estimate, fallback_safe_time_estimate);
	}

	estimated_time.timestamp = hrt_absolute_time();
	_rtl_time_estimate_pub.publish(estimated_time);
}

void RTL::on_activation()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();
	_mission_sub.update();
	_home_pos_sub.update();
	_wind_sub.update();

	// Activation skips the mode's inactive update,
	// refresh its mission before destination selection.
	if (_rtl_mission_type_handle) {
		_rtl_mission_type_handle->refreshMission();
	}

	_mission_return = _navigator->isMissionReturn();
	_init_failure_reported = RtlType::NONE;
	setRtlTypeAndDestination();

	if (_mission_return && _rtl_mission_type_handle) {
		_rtl_mission_type_handle->setMissionIndexPriorRtl(_flown_mission_index, _flown_mission_id);
	}

	switch (_init_failure_reported) {
	case RtlType::NONE:
		if (_mission_return) {
			reportMissionReturnGoal();
		}

		break;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	case RtlType::RTL_MISSION_SAFE_POINT_FOLLOW:
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Return: out of memory for mission route, holding\t");
		events::send(events::ID("rtl_route_executor_failed"), {events::Log::Critical, events::LogInternal::Error},
			     "Return: out of memory for mission route, holding");
		break;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	default:
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Return: cannot follow the mission; flying directly\t");
		events::send(events::ID("rtl_mission_executor_failed"), {events::Log::Critical, events::LogInternal::Error},
			     "Return: cannot follow the mission; flying directly");
		break;
	}

	runExecutors();

	_navigator->activate_set_gimbal_neutral_timer(hrt_absolute_time());
}

void RTL::on_active()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();
	_mission_sub.update();
	_home_pos_sub.update();
	_wind_sub.update();

	if (_mission_return != _navigator->isMissionReturn()) {
		// Return and Mission Return replaced each other: start again, as they may go to different places.
		on_inactivation();
		on_activation();
		return;
	}

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_rtl_type == RtlType::RTL_MISSION_SAFE_POINT_FOLLOW) {
		// Before the executors run: the follower must not advance on a mission that an upload replaced.
		updateRoute();
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	runExecutors();

	// Keep publishing remaining time estimates every 2 seconds
	hrt_abstime now{hrt_absolute_time()};

	if (now > _destination_check_time + RTL_REPLAN_INTERVAL) {
		_destination_check_time = now;
		publishRemainingTimeEstimate(NAN);
	}
}

bool RTL::isLanding()
{
	if (_rtl_type == RtlType::RTL_DIRECT) {
		return _rtl_direct.isLanding();
	}

	return _rtl_mission_type_handle && _rtl_mission_type_handle->isLanding();
}

void RTL::runExecutors()
{
	if (_rtl_type == RtlType::RTL_DIRECT) {
		_rtl_direct.run(true);

		if (_rtl_mission_type_handle) {
			_rtl_mission_type_handle->run(false);
		}

	} else {
		if (_rtl_mission_type_handle) {
			_rtl_mission_type_handle->run(true);
		}

		_rtl_direct.run(false);
	}
}

void RTL::setRtlTypeAndDestination()
{
	applyReturn(selectReturn());
}

RTL::ReturnSelection RTL::selectReturn()
{
	const int32_t rtl_type = _param_rtl_type.get();

	// Start at Home, the fallback of every type but 5, which keeps only its yaw.
	ReturnSelection selection{};
	selection.destination = homeDestination();

	if (_navigator->isMissionReturn()) {
		selectMissionReturn(selection);
		return selection;
	}

	switch (rtl_type) {
	case RTL_TYPE_MISSION_FAST:
	case RTL_TYPE_MISSION_FAST_OR_REVERSE:
		selectMissionPath(rtl_type, selection);
		break;

	case RTL_TYPE_SAFE_POINT_DIRECT:
		selectSafePoint(selection);
		break;

	case RTL_TYPE_HOME_OR_SAFE_POINT_DIRECT:
		selectHomeIfReachable(selection);
		break;

	case RTL_TYPE_ROUTE_SAFE_POINT:
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

		if (canFollowRoute()) {
			selectRoute(selection);
			break;
		}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
		// Without route following, use the default RTL_TYPE 0, as the docs and the "RTL_TYPE 7 unavailable" check say.
		selectClosest(RTL_TYPE_CLOSEST_HOME_OR_SAFE_POINT, selection);
		break;

	default:
		// 0, 1 and 3, and any other value
		selectClosest(rtl_type, selection);
		break;
	}

	return selection;
}

void RTL::selectMissionReturn(ReturnSelection &selection)
{
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (canFollowRoute()) {
		selectRoute(selection);
		return;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	// Never direct to Home: without a usable mission the executor holds, and Commander starts a Return.
	const bool to_mission_landing = _navigator->missionReturnConsidersLanding() && hasMissionLandStart() && reverseIsFurther();
	selection.executor = to_mission_landing ? RtlType::RTL_MISSION_FAST : RtlType::RTL_MISSION_FAST_REVERSE;
}

void RTL::reportMissionReturnGoal()
{
	if (_navigator->get_land_detected()->landed) {
		return;
	}

	bool to_mission_landing = _rtl_type == RtlType::RTL_MISSION_FAST;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_rtl_type == RtlType::RTL_MISSION_SAFE_POINT_FOLLOW) {
		if (!_route_follower->plan().valid()) {
			// Reported once a route is found.
			return;
		}

		to_mission_landing = _route_follower->plan().goal_type == mission_route::GoalType::kMissionLand;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	if (to_mission_landing) {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission Return: flying to the mission landing\t");
		events::send(events::ID("rtl_mission_return_to_landing"), events::Log::Info,
			     "Mission Return: flying to the mission landing");

	} else {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission Return: flying to Home\t");
		events::send(events::ID("rtl_mission_return_to_home"), events::Log::Info, "Mission Return: flying to Home");
	}
}

float RTL::homeAltitudeForRelativeItems() const
{
	return _home_pos_sub.get().valid_alt ? _home_pos_sub.get().alt : NAN;
}

PositionYawSetpoint RTL::homeDestination() const
{
	PositionYawSetpoint destination;
	destination.lat = _home_pos_sub.get().lat;
	destination.lon = _home_pos_sub.get().lon;
	destination.alt = _home_pos_sub.get().alt;
	destination.yaw = _home_pos_sub.get().yaw;
	return destination;
}

void RTL::selectMissionPath(int32_t rtl_type, ReturnSelection &selection) const
{
	// Without a valid mission, go direct to Home.
	const bool follow_to_landing = hasMissionLandStart()
				       && ((rtl_type == RTL_TYPE_MISSION_FAST) || reverseIsFurther());

	if (follow_to_landing) {
		selection.executor = RtlType::RTL_MISSION_FAST;

	} else if (hasValidMission()) {
		selection.executor = RtlType::RTL_MISSION_FAST_REVERSE;
	}
}

void RTL::selectHomeIfReachable(ReturnSelection &selection)
{
	const PositionYawSetpoint home = selection.destination;

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
	selection.home_has_land_approach = mission_route::hasVtolLandApproachesNearLocation(
			_navigator->get_mission_route_cache(), home, homeAltitudeForRelativeItems());
#endif

	const rtl_time_estimate_s time_to_home = estimateDirectReturn(home);

	const float worst_battery_time_s = worstBatteryTimeRemaining();

	const bool home_within_reach = time_to_home.valid
				       && PX4_ISFINITE(worst_battery_time_s)
				       && (time_to_home.safe_time_estimate < worst_battery_time_s);

	// A rally point replaces Home only if it is closer
	const float home_dist = get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon,
				home.lat, home.lon);
	uint8_t rally_point_index{RTL_STATUS_NO_SAFE_POINT};
	bool rally_point_has_land_approach{false};
	const PositionYawSetpoint rally_point = findClosestSafePoint(home_dist, /*skip_near_home=*/false,
						rally_point_index, rally_point_has_land_approach);
	const bool has_rally_point = rally_point_index != RTL_STATUS_NO_SAFE_POINT;

	if (!home_within_reach) {
		// Home is out of reach or not estimated
		selection.rally_point_has_land_approach = rally_point_has_land_approach;

		if (has_rally_point) {
			selection.destination = rally_point;
			selection.destination_type = DestinationType::DESTINATION_TYPE_SAFE_POINT;
			selection.safe_point_index = rally_point_index;
		}

		// If no rally points are closer (or none are defined), fall back to home (already set as the destination)

	} else if (has_rally_point) {
		// The planner holds Home's path until the rally point is selected.
		const rtl_time_estimate_s fallback = estimateDirectReturn(rally_point, /*follow_avoidance_path=*/false);

		if (fallback.valid && fallback.safe_time_estimate < time_to_home.safe_time_estimate) {
			selection.fallback_safe_time_estimate = fallback.safe_time_estimate;
		}
	}
}

loiter_point_s RTL::landingLoiter(const PositionYawSetpoint &destination) const
{
	loiter_point_s landing_loiter{};

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
	landing_loiter = selectLandingApproach(destination);
#endif

	if (!landing_loiter.isValid()) {
		landing_loiter.lat = destination.lat;
		landing_loiter.lon = destination.lon;
		landing_loiter.height_m = NAN;
	}

	return landing_loiter;
}

rtl_time_estimate_s RTL::estimateDirectReturn(const PositionYawSetpoint &destination, bool follow_avoidance_path)
{
	RtlDirect::Target target{destination, landingLoiter(destination), computeReturnAltitude(destination)};
	target.follow_avoidance_path = follow_avoidance_path;
	return _rtl_direct.estimateReturnTo(target);
}

void RTL::applyReturn(const ReturnSelection &selection)
{
	RtlType new_rtl_type = selection.executor;
	const PositionYawSetpoint &destination = selection.destination;

	const float rtl_alt = computeReturnAltitude(destination);

	const bool new_type_is_mission_based = new_rtl_type != RtlType::RTL_DIRECT;
	const bool should_init_mission_type = new_type_is_mission_based && (_rtl_type != new_rtl_type);

	if (should_init_mission_type && !initRtlMissionType(new_rtl_type)) {
		// Retried at every evaluation, every 2 s while inactive:
		// log a failing type once until an init succeeds or Return activates.
		if (_init_failure_reported != new_rtl_type) {
			PX4_ERR("RTL executor init failed");
			_init_failure_reported = new_rtl_type;
		}

		// Without an executor, return directly to the destination of the selected type.
		new_rtl_type = RtlType::RTL_DIRECT;

	} else if (should_init_mission_type) {
		_init_failure_reported = RtlType::NONE;
	}

	if (new_type_is_mission_based && _rtl_mission_type_handle) {
		// A new or kept executor takes the latest altitude at every evaluation until Return starts it.
		_rtl_mission_type_handle->setRtlAlt(rtl_alt);
	}

	// Only RtlDirect flies it
	loiter_point_s landing_loiter{};

	if (new_rtl_type == RtlType::RTL_DIRECT) {
		landing_loiter = landingLoiter(destination);
	}

	_rtl_direct.setRtlAlt(rtl_alt);
	_rtl_direct.setRtlPosition(destination, landing_loiter,
				   selection.destination_type == DestinationType::DESTINATION_TYPE_CURRENT_POSITION);

	_rtl_type = new_rtl_type;

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	// Update destination of geofence avoidance planner. Depending on the
	// Return type it is the position of the loiter or mission landing.

	GeofenceAvoidancePlanner &planner = _navigator->get_geofence_avoidance_planner();
	matrix::Vector2d planner_destination{(double)NAN, (double)NAN};

	if (new_rtl_type == RtlType::RTL_DIRECT) {
		planner_destination = matrix::Vector2d{landing_loiter.lat, landing_loiter.lon};

	} else if (new_rtl_type == RtlType::RTL_DIRECT_MISSION_LAND && _rtl_mission_type_handle) {
		planner_destination = _rtl_mission_type_handle->getRtlPlannerDestination();
	}

	if (planner_destination.isAllFinite()) {
		planner.updateDestination(planner_destination);
	}

	const vehicle_global_position_s &gpos = _global_pos_sub.get();

	const bool gpos_recent = gpos.timestamp > 0 && hrt_elapsed_time(&gpos.timestamp) < 10_s;

	if (gpos_recent) {
		planner.updateStartAndFillPath(matrix::Vector2d(_global_pos_sub.get().lat, _global_pos_sub.get().lon));
	}

#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_rtl_type == RtlType::RTL_MISSION_SAFE_POINT_FOLLOW) {
		// Inactive evaluations supply the arming check and time estimate. Plan again on entry from the current position.
		_route_follower->planRoute(_mission_sub.get());
		publishRouteStatus();

		// If Return starts without a route, it retries 2 s later and reports the hold if that fails.
		_route_retry_start = hrt_absolute_time();
		_route_hold_reported = false;
		return;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	publishStatus(static_cast<uint8_t>(_rtl_type), selection.safe_point_index,
		      selection.home_has_land_approach || selection.rally_point_has_land_approach);
}

void RTL::publishStatus(uint8_t rtl_type, uint8_t safe_point_index, bool has_vtol_approach)
{
	if (_navigator->isMissionReturn()) {
		// The checks that read rtl_status ask what a Return with the current RTL_TYPE would do.
		return;
	}

	const MissionRouteCache &mission_route_cache = _navigator->get_mission_route_cache();

	rtl_status_s rtl_status{};
	rtl_status.safe_points_id = mission_route_cache.safePointsId();
	rtl_status.is_evaluation_pending = !mission_route_cache.safePointsReady()
					   || mission_route_cache.missionLandItemUpdatePending();
	rtl_status.has_vtol_approach = has_vtol_approach;
	rtl_status.rtl_type = rtl_type;
	rtl_status.safe_point_index = safe_point_index;
	rtl_status.timestamp = hrt_absolute_time();
	_rtl_status_pub.publish(rtl_status);
}

// Keep out of selectHomeIfReachable(): inlined, the battery_status_s copy would stay
// on its stack while it selects the destination.
float RTL::worstBatteryTimeRemaining()
{
	// Take the worst (smallest) remaining time across all connected batteries, matching the
	// battery_low_remaining_time failsafe check in BatteryChecks::rtlEstimateCheck()
	float worst_battery_time_s{NAN};

	for (auto &battery_sub : _battery_status_subs) {
		battery_status_s battery;

		if (!battery_sub.copy(&battery)) {
			continue;
		}

		if (battery.connected
		    && PX4_ISFINITE(battery.time_remaining_s)
		    && (!PX4_ISFINITE(worst_battery_time_s) || (battery.time_remaining_s < worst_battery_time_s))) {
			worst_battery_time_s = battery.time_remaining_s;
		}
	}

	return worst_battery_time_s;
}

PositionYawSetpoint RTL::findClosestSafePoint(float min_dist, bool skip_near_home, uint8_t &safe_point_index,
		bool &has_land_approach) const
{
#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
	const bool vtol_in_fw_mode = _vehicle_status_sub.get().is_vtol
				     && (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
#endif
	const MissionRouteCache &mission_route_cache = _navigator->get_mission_route_cache();

	PositionYawSetpoint closest_safe_point{static_cast<double>(NAN), static_cast<double>(NAN), NAN, NAN};
	has_land_approach = false;

	if (!mission_route_cache.safePointsReady()) {
		return closest_safe_point;
	}

	for (int current_seq = 0; current_seq < mission_route_cache.safePointCount(); ++current_seq) {
		mission_item_s mission_safe_point;

		if (!mission_route_cache.loadSafePointItem(current_seq, mission_safe_point)) {
			PX4_ERR("dm_read failed");
			continue;
		}

		// Only look at rally points
		if (mission_safe_point.nav_cmd != NAV_CMD_RALLY_POINT) {
			continue;
		}

		mission_route::Position candidate_position{};

		if (!mission_route::extractSafePointPosition(mission_safe_point, homeAltitudeForRelativeItems(), candidate_position)) {
			continue;
		}

		const PositionYawSetpoint candidate_setpoint{
			candidate_position.lat,
			candidate_position.lon,
			candidate_position.alt,
			NAN
		};

		// Ignore safepoints which are too close to the homepoint (only if home is an option to return to)
		const bool far_from_home = get_distance_to_next_waypoint(_home_pos_sub.get().lat, _home_pos_sub.get().lon,
					   candidate_setpoint.lat, candidate_setpoint.lon) > mission_route::kLandApproachAssociationDistanceM;

		if (far_from_home || !skip_near_home) {
			const float dist{get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon,
					 candidate_setpoint.lat, candidate_setpoint.lon)};

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
			const bool current_safe_point_has_approaches {
				mission_route::hasVtolLandApproachesAtSafePointIndex(mission_route_cache, current_seq,
						homeAltitudeForRelativeItems())
			};

			has_land_approach |= current_safe_point_has_approaches;
			const bool approach_requirement_satisfied = !vtol_in_fw_mode || (_param_rtl_appr_force.get() == 0)
					|| current_safe_point_has_approaches;
#else
			constexpr bool approach_requirement_satisfied = true;
#endif

			if (((dist + MIN_DIST_THRESHOLD) < min_dist) && approach_requirement_satisfied) {
				min_dist = dist;
				closest_safe_point = candidate_setpoint;
				safe_point_index = static_cast<uint8_t>(current_seq);
			}
		}
	}

	return closest_safe_point;
}

void RTL::selectClosest(int32_t rtl_type, ReturnSelection &selection)
{
	const bool vtol_in_rw_mode = _vehicle_status_sub.get().is_vtol
				     && (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);

	const MissionRouteCache &mission_route_cache = _navigator->get_mission_route_cache();
	float min_dist = FLT_MAX;

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
	const bool vtol_in_fw_mode = _vehicle_status_sub.get().is_vtol
				     && (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	selection.home_has_land_approach = mission_route::hasVtolLandApproachesNearLocation(mission_route_cache,
					   selection.destination,
					   homeAltitudeForRelativeItems());
#endif

	const bool prioritize_safe_points_over_home = ((rtl_type == RTL_TYPE_MISSION_LAND_OR_SAFE_POINT) && !vtol_in_rw_mode);
#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
	const bool required_approach_missing_for_home = (vtol_in_fw_mode && (_param_rtl_appr_force.get() == 1)
			&& !selection.home_has_land_approach);
#else
	constexpr bool required_approach_missing_for_home = false;
#endif

	// Set minimum distance to maximum value when RTL_TYPE is set to 1 and we are not in RW mode or we force approach landing for vtol in fw and it is not defined for home.
	const bool deprioritize_home = prioritize_safe_points_over_home || required_approach_missing_for_home;

	if (!deprioritize_home) {
		// distance to home position
		min_dist = get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon, selection.destination.lat,
				selection.destination.lon);
	}

	// Mission landing
	if (((rtl_type == RTL_TYPE_MISSION_LAND_OR_SAFE_POINT) || (rtl_type == RTL_TYPE_DIRECT_WITH_MISSION_LAND)
	     || (fabsf(FLT_MAX - min_dist) < FLT_EPSILON)) && hasMissionLandStart()) {
		mission_item_s land_mission_item;
		int32_t land_index = -1;
		const bool success = mission_route_cache.getMissionLandItem(land_index, land_mission_item);

		if (!success) {
			const mission_s &mission = _mission_sub.get();
			const bool same_reported_source = _mission_land_failure_reported
							  && _mission_land_failure_mission_id == mission.mission_id
							  && _mission_land_failure_count == mission.count
							  && _mission_land_failure_index == mission.land_index
							  && _mission_land_failure_dataman_id == mission.mission_dataman_id;

			if (!same_reported_source) {
				_mission_land_failure_reported = false;
			}

			// A cache miss is expected while Navigator is asynchronously loading the item.
			if ((!mission_route_cache.missionLandItemUpdatePending()
			     || mission_route_cache.missionLandItemAttemptFailed()) && !_mission_land_failure_reported) {
				mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Mission land item could not be read.\t");
				events::send(events::ID("rtl_failed_to_read_land_item"), events::Log::Error,
					     "Mission land item could not be read");
				_mission_land_failure_mission_id = mission.mission_id;
				_mission_land_failure_count = mission.count;
				_mission_land_failure_index = mission.land_index;
				_mission_land_failure_dataman_id = mission.mission_dataman_id;
				_mission_land_failure_reported = true;
			}

		} else {
			_mission_land_failure_reported = false;
			const float dist{get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon, land_mission_item.lat, land_mission_item.lon)};

			if ((dist + MIN_DIST_THRESHOLD) < min_dist) {
				if (rtl_type != RTL_TYPE_CLOSEST_HOME_OR_SAFE_POINT) {
					min_dist = dist;

				} else {
					// Mission landing is not allowed, but home has no approaches. Still use mission landing.
					min_dist = FLT_MAX;
				}

				setLandPosAsDestination(selection.destination, land_mission_item);
				selection.destination_type = DestinationType::DESTINATION_TYPE_MISSION_LAND;
				selection.executor = RtlType::RTL_DIRECT_MISSION_LAND;
			}
		}
	}

	// Safe/rally points
	PositionYawSetpoint safe_point = findClosestSafePoint(min_dist, /*skip_near_home=*/true,
					 selection.safe_point_index, selection.rally_point_has_land_approach);

	if (selection.safe_point_index != RTL_STATUS_NO_SAFE_POINT) {
		selection.destination = safe_point;
		selection.destination_type = DestinationType::DESTINATION_TYPE_SAFE_POINT;
		selection.executor = RtlType::RTL_DIRECT;
	}
}

void RTL::selectSafePoint(ReturnSelection &selection) const
{
	const PositionYawSetpoint safe_point = findClosestSafePoint(FLT_MAX, /*skip_near_home=*/false,
					       selection.safe_point_index, selection.rally_point_has_land_approach);

	if (selection.safe_point_index != RTL_STATUS_NO_SAFE_POINT) {
		selection.destination = safe_point;
		selection.destination_type = DestinationType::DESTINATION_TYPE_SAFE_POINT;

	} else {
		// if no rally point is found fallback to current position, which keeps Home's yaw
		selection.destination.alt = _global_pos_sub.get().alt;
		selection.destination.lat = _global_pos_sub.get().lat;
		selection.destination.lon = _global_pos_sub.get().lon;
		selection.destination_type = DestinationType::DESTINATION_TYPE_CURRENT_POSITION;
	}
}

void RTL::setLandPosAsDestination(PositionYawSetpoint &rtl_position, mission_item_s &land_mission_item) const
{
	rtl_position.alt = MissionBlock::get_absolute_altitude_for_item(land_mission_item, _home_pos_sub.get().alt);
	rtl_position.lat = land_mission_item.lat;
	rtl_position.lon = land_mission_item.lon;
}

float RTL::computeReturnAltitude(const PositionYawSetpoint &rtl_position) const
{
	if (_param_rtl_cone_ang.get() > 0 && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
		// horizontal distance to destination
		const float destination_dist =
			get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon, rtl_position.lat, rtl_position.lon);

		// minium rtl altitude to use when outside of horizontal acceptance radius of target position.
		// We choose the minimum height to be two times the distance from the land position in order to
		// avoid the vehicle touching the ground while still moving horizontally.
		const float return_altitude_min_outside_acceptance_rad_amsl = rtl_position.alt + 2.0f * _param_nav_acc_rad.get();

		const float max_return_altitude = rtl_position.alt + _param_rtl_return_alt.get();

		float return_altitude_amsl = max_return_altitude;

		if (destination_dist <= _param_nav_acc_rad.get()) {
			return_altitude_amsl = rtl_position.alt + 2.0f * destination_dist;

		} else {
			if (destination_dist <= _param_rtl_min_dist.get()) {

				// constrain cone half angle to meaningful values. All other cases are already handled above.
				const float cone_half_angle_rad = radians(constrain((float)_param_rtl_cone_ang.get(), 1.0f, 89.0f));

				// minimum altitude we need in order to be within the user defined cone
				const float cone_intersection_altitude_amsl = destination_dist / tanf(cone_half_angle_rad) + rtl_position.alt;

				return_altitude_amsl = min(cone_intersection_altitude_amsl, return_altitude_amsl);
			}

			return_altitude_amsl = max(return_altitude_amsl, return_altitude_min_outside_acceptance_rad_amsl);
		}

		return constrain(return_altitude_amsl, _global_pos_sub.get().alt, max_return_altitude);

	} else {
		// standard behaviour: return altitude above rtl destination
		return max(_global_pos_sub.get().alt, rtl_position.alt + _param_rtl_return_alt.get());
	}
}

bool RTL::initRtlMissionType(RtlType new_rtl_type)
{
	if (_rtl_mission_type_handle) {
		delete _rtl_mission_type_handle;
		_rtl_mission_type_handle = nullptr;
	}

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	_route_follower = nullptr;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	mission_s new_mission = _mission_sub.get();

	switch (new_rtl_type) {
	case RtlType::RTL_DIRECT_MISSION_LAND:
		_rtl_mission_type_handle = new RtlDirectMissionLand(_navigator, new_mission);
		break;

	case RtlType::RTL_MISSION_FAST:
		_rtl_mission_type_handle = new RtlMissionFast(_navigator, new_mission);
		break;

	case RtlType::RTL_MISSION_FAST_REVERSE:
		_rtl_mission_type_handle = new RtlMissionFastReverse(_navigator, new_mission);
		break;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	case RtlType::RTL_MISSION_SAFE_POINT_FOLLOW:
		// Unlike the other executors, it gets its mission in planRoute().
		_route_follower = new RtlMissionSafePointFollow(_navigator);
		_rtl_mission_type_handle = _route_follower;
		break;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	default:
		break;
	}

	if (_rtl_mission_type_handle) {
		_rtl_mission_type_handle->initialize();
	}

	return _rtl_mission_type_handle != nullptr;
}

void RTL::parameters_update()
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		// If any parameter updated, call updateParams() to check if
		// this class attributes need updating (and do so).
		updateParams();

		if (!isActive()) {
			setRtlTypeAndDestination();
		}
	}
}

bool RTL::hasMissionLandStart() const
{
	return _mission_sub.get().land_start_index >= 0 && _mission_sub.get().land_index >= 0
	       && hasValidMission();
}

bool RTL::hasValidMission() const
{
	// Home is not compared: Mission rechecks with the Home set at arming, and in flight a Home update keeps the verdict.
	const mission_result_s &mission_result = *_navigator->get_mission_result();
	return mission_result.valid
	       && mission_result.mission_id == _mission_sub.get().mission_id
	       && mission_result.geofence_id == _mission_sub.get().geofence_id;
}

bool RTL::reverseIsFurther() const
{
	return (_mission_sub.get().land_start_index - _mission_sub.get().current_seq) < _mission_sub.get().current_seq;
}

loiter_point_s RTL::selectLandingApproach(const PositionYawSetpoint &destination) const
{
	// Only a VTOL currently flying as fixed wing needs a wind-selected approach loiter.
	if (!_vehicle_status_sub.get().is_vtol
	    || (_vehicle_status_sub.get().vehicle_type != vehicle_status_s::VEHICLE_TYPE_FIXED_WING)) {
		return {};
	}

	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesNearLocation(_navigator->get_mission_route_cache(), destination,
				homeAltitudeForRelativeItems());
	return mission_route::chooseBestLandingApproach(vtol_land_approaches, _wind_sub.get());
}
