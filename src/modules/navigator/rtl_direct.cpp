/****************************************************************************
 *
 *   Copyright (c) 2013-2024 PX4 Development Team. All rights reserved.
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
 * @file rtl_direct.cpp
 *
 * Helper class to access Return
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Julian Kent <julian@auterion.com>
 */

#include <float.h>

#include "rtl_direct.h"
#include "mission_item_utils.h"
#include "navigator.h"
#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
#include "rtl_geofence_avoidance_helper.h"
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
#include <px4_platform_common/events.h>

#include <lib/geo/geo.h>

using namespace math;

RtlDirect::RtlDirect(Navigator *navigator) :
	MissionBlock(navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL),
	ModuleParams(navigator)
{
	_land_approach.lat = static_cast<double>(NAN);
	_land_approach.lon = static_cast<double>(NAN);
	_land_approach.height_m = NAN;
}

void RtlDirect::on_inactivation()
{
	if (_navigator->get_precland()->is_activated()) {
		_navigator->get_precland()->on_inactivation();
	}

	_rtl_state = RTLState::IDLE;
}

void RtlDirect::on_activation()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();

	parameters_update();

	_rtl_state = getActivationState(_rtl_alt);

	// save the setpoint the previous mode left before resetting the triplet, so the climb can
	// continue an already-established loiter (used in set_rtl_item(), CLIMBING state)
	_setpoint_on_activation = _navigator->get_position_setpoint_triplet()->current;
	_navigator->reset_triplets();

	// reset cruising speed and throttle to default for Return
	_navigator->reset_cruising_speed();
	_navigator->set_cruising_throttle();

	set_rtl_item();

	// Relative altitude first, so it is what ground stations read out first
	mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: start return at %d m above destination (%d m AMSL)\t",
			 (int)ceilf(_rtl_alt - _destination.alt), (int)ceilf(_rtl_alt));
	events::send<int32_t, int32_t>(events::ID("rtl_return_at_above_dest"), events::Log::Info,
				       "Return: start return at {1m_v} above destination ({2m_v} AMSL)",
				       (int32_t)ceilf(_rtl_alt - _destination.alt), (int32_t)ceilf(_rtl_alt));

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	if (geofenceAvoidanceActive()) {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: avoiding geofence\t");
		events::send(events::ID("rtl_avoiding_geofence"), events::Log::Info, "Return: avoiding geofence");

	} else if (_navigator->get_geofence_avoidance_planner().needsStraightLineFallback()) {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Return: no geofence avoidance path; flying directly\t");
		events::send(events::ID("rtl_avoidance_runtime_fallback"), {events::Log::Critical, events::LogInternal::Error},
			     "Return: no geofence avoidance path; flying directly");
	}

#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
}

void RtlDirect::on_active()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();
	_land_detected_sub.update();

	parameters_update();

	if (_rtl_state == RTLState::IDLE
	    && !_land_detected_sub.get().landed
	    && _vehicle_status_sub.get().arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		_rtl_state = getActivationState(_rtl_alt);
		set_rtl_item();
	}

	if (_rtl_state != RTLState::IDLE && is_mission_item_reached_or_completed()) {
		_updateRtlState();
		set_rtl_item();
	}

	if (_rtl_state != RTLState::IDLE && _rtl_state != RTLState::LAND) {
		//check for terrain collision and update altitude if needed
		// note: it may trigger multiple times during a Return, as every time the altitude set is reset
		updateAltToAvoidTerrainCollisionAndRepublishTriplet(_mission_item);
	}

	if (_rtl_state == RTLState::LAND && _mission_item.land_precision > 0) {
		// Need to update the position and type on the current setpoint triplet.
		_navigator->get_precland()->on_active();

	} else if (_navigator->get_precland()->is_activated()) {
		_navigator->get_precland()->on_inactivation();
	}

	if (_rtl_state == RTLState::IDLE) {
		_navigator->mode_completed(getNavigatorStateId());
	}
}

void RtlDirect::on_inactive()
{
	_global_pos_sub.update();
	_vehicle_status_sub.update();
}

void RtlDirect::setRtlPosition(const PositionYawSetpoint &rtl_position, const loiter_point_s &loiter_pos,
			       bool destination_is_current_position)
{
	parameters_update();

	// Only allow to set a new approach if the mode is not activated yet.
	if (!isActive()) {
		_destination = rtl_position;
		_destination_is_current_position = destination_is_current_position;
		_force_heading = false;

		_land_approach = sanitizeLandApproach(loiter_pos, _destination);

		const float dist_to_destination{get_distance_to_next_waypoint(_land_approach.lat, _land_approach.lon, _destination.lat, _destination.lon)};

		if (dist_to_destination > _navigator->get_acceptance_radius()) {
			_force_heading = true;
		}
	}
}

bool RtlDirect::geofenceAvoidanceActive() const
{
#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
	return _navigator->get_geofence_avoidance_planner().hasMore();
#else
	return false;
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
}

void RtlDirect::_updateRtlState()
{
	// RTL_LAND_DELAY > 0 -> wait seconds, < 0 wait indefinitely
	const bool wait_at_rtl_descend_alt = fabsf(landDelay(_destination_is_current_position)) > FLT_EPSILON;
	const bool is_multicopter = (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);

	RTLState new_state{RTLState::IDLE};

	switch (_rtl_state) {
	case RTLState::CLIMBING:
	case RTLState::AVOID_GEOFENCE:
		new_state = geofenceAvoidanceActive() ? RTLState::AVOID_GEOFENCE : RTLState::MOVE_TO_LOITER;
		break;

	case RTLState::MOVE_TO_LOITER:
		if (!is_multicopter || wait_at_rtl_descend_alt) {
			new_state = RTLState::LOITER_DOWN;

		} else {
			new_state = RTLState::LAND;
		}

		break;

	case RTLState::LOITER_DOWN:
		new_state = RTLState::LOITER_HOLD;
		break;

	case RTLState::LOITER_HOLD:
		if (_vehicle_status_sub.get().is_vtol
		    && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
			new_state = RTLState::MOVE_TO_LAND;

		} else {
			new_state = RTLState::MOVE_TO_LAND_HOVER;
		}

		break;

	case RTLState::MOVE_TO_LAND:
		new_state = RTLState::TRANSITION_TO_MC;
		break;

	case RTLState::TRANSITION_TO_MC:
		new_state = RTLState::MOVE_TO_LAND_HOVER;
		break;

	case RTLState::MOVE_TO_LAND_HOVER:
		new_state = RTLState::LAND;
		break;

	case RTLState::LAND:
		new_state = RTLState::IDLE;
		break;

	case RTLState::IDLE: // Fallthrough
	default:
		new_state = RTLState::IDLE;
		break;
	}

	_rtl_state = new_state;
}

void RtlDirect::set_rtl_item()
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	const float destination_dist = get_distance_to_next_waypoint(_destination.lat, _destination.lon,
				       _global_pos_sub.get().lat, _global_pos_sub.get().lon);
	const float loiter_altitude = math::min(_land_approach.height_m, _rtl_alt);

	const bool is_close_to_destination = destination_dist < _param_rtl_min_dist.get();

	// On the land approach loiter force_heading is the fixed-wing exit course, a multicopter would wait for the heading
	const bool force_exit_course = _force_heading
				       && _vehicle_status_sub.get().vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

	// The item is reused for every state and the setters keep force_heading
	_mission_item.force_heading = false;

	float altitude_acceptance_radius = static_cast<float>(NAN);

	switch (_rtl_state) {
	case RTLState::CLIMBING: {
			// By default climb on a loiter centered at the current position.
			double loiter_center_lat = _global_pos_sub.get().lat;
			double loiter_center_lon = _global_pos_sub.get().lon;
			float loiter_radius = _navigator->get_default_loiter_rad();

			// If the vehicle was already established on a loiter when Return was engaged (e.g. from Hold),
			// keep that loiter's center and radius while climbing instead of re-centering the circle on
			// the current position.
			if (_navigator->is_established_on_loiter(_setpoint_on_activation)) {
				loiter_center_lat = _setpoint_on_activation.lat;
				loiter_center_lon = _setpoint_on_activation.lon;
				// loiter_radius sign encodes direction (negative == counter-clockwise).
				loiter_radius = _setpoint_on_activation.loiter_direction_counter_clockwise ?
						-_setpoint_on_activation.loiter_radius : _setpoint_on_activation.loiter_radius;
			}

			PositionYawSetpoint pos_yaw_sp {
				.lat = loiter_center_lat,
				.lon = loiter_center_lon,
				.alt = _rtl_alt,
				.yaw = _param_wv_en.get() ? NAN : _navigator->get_local_position()->heading,
			};
			setLoiterToAltMissionItem(_mission_item, pos_yaw_sp, loiter_radius);

			break;
		}

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	case RTLState::AVOID_GEOFENCE: {

			GeofenceAvoidancePlanner &planner = _navigator->get_geofence_avoidance_planner();
			matrix::Vector2d point = planner.getCurrentWaypoint();
			const matrix::Vector2d next_point = planner.getNextWaypoint();
			const bool is_first_waypoint = 0 == planner.getPathCursor();
			planner.advanceWaypoint();

			if (!point.isAllFinite()) {
				// Should never happen -- AVOID_GEOFENCE is only entered while hasMore() is true.
				// Fall back to RTLing in a straight line
				point(0) = _land_approach.lat;
				point(1) = _land_approach.lon;
			}

			float yaw = NAN;

			if (!_param_wv_en.get() && point.isAllFinite()) {
				yaw = get_bearing_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon,
								   point(0), point(1));
			}

			PositionYawSetpoint pos_yaw_sp {
				.lat = point(0),
				.lon = point(1),
				.alt = _rtl_alt,
				.yaw = yaw,
			};

			setMoveToPositionMissionItem(_mission_item, pos_yaw_sp);

			// Line following only between points on the path, not when flying to the first point
			if (is_first_waypoint) {
				_navigator->reset_position_setpoint(pos_sp_triplet->previous);

			} else {
				pos_sp_triplet->previous = pos_sp_triplet->current;
			}

			pos_sp_triplet->next.valid = true;
			set_setpoint_altitude_amsl(pos_sp_triplet->next, _rtl_alt);
			pos_sp_triplet->next.type = position_setpoint_s::SETPOINT_TYPE_POSITION;

			if (next_point.isAllFinite()) {
				pos_sp_triplet->next.lat = next_point(0);
				pos_sp_triplet->next.lon = next_point(1);

			} else {
				// Last avoidance waypoint -- land approach is next.
				pos_sp_triplet->next.lat = _land_approach.lat;
				pos_sp_triplet->next.lon = _land_approach.lon;
			}

			break;
		}

#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	case RTLState::MOVE_TO_LOITER: {

			// Shift waypoint to enable line following with respect to last waypoint
			pos_sp_triplet->previous = pos_sp_triplet->current;

			PositionYawSetpoint pos_yaw_sp {
				.lat = _land_approach.lat,
				.lon = _land_approach.lon,
				.alt = _rtl_alt,
			};

			// For FW flight:set to LOITER_TIME (with 0s loiter time), such that the loiter (orbit) status
			// can be displayed on groundstation and the WP is accepted once within loiter radius
			if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
				pos_yaw_sp.yaw = NAN;
				setLoiterHoldMissionItem(_mission_item, pos_yaw_sp, 0.f, _land_approach.loiter_radius_m);

			} else {
				// already set final yaw if close to destination and weather vane is disabled
				pos_yaw_sp.yaw = (is_close_to_destination && !_param_wv_en.get()) ? _destination.yaw : NAN;
				setMoveToPositionMissionItem(_mission_item, pos_yaw_sp);
			}

			break;
		}

	case RTLState::LOITER_DOWN: {
			PositionYawSetpoint pos_yaw_sp{
				.lat = _land_approach.lat,
				.lon = _land_approach.lon,
				.alt = loiter_altitude,
				.yaw = !_param_wv_en.get() ? _destination.yaw : NAN, // set final yaw if weather vane is disabled
			};

			setLoiterToAltMissionItem(_mission_item, pos_yaw_sp, _land_approach.loiter_radius_m);

			pos_sp_triplet->next.valid = true;
			pos_sp_triplet->next.lat = _destination.lat;
			pos_sp_triplet->next.lon = _destination.lon;
			pos_sp_triplet->next.type = position_setpoint_s::SETPOINT_TYPE_LAND;

			if (force_exit_course) {
				_mission_item.force_heading = true;
			}

			// Disable previous setpoint to prevent drift.
			pos_sp_triplet->previous.valid = false;

			break;
		}

	case RTLState::LOITER_HOLD: {
			PositionYawSetpoint pos_yaw_sp {
				.lat = _land_approach.lat,
				.lon = _land_approach.lon,
				.alt = loiter_altitude,
				.yaw = !_param_wv_en.get() ? _destination.yaw : NAN, // set final yaw if weather vane is disabled
			};

			setLoiterHoldMissionItem(_mission_item, pos_yaw_sp, landDelay(_destination_is_current_position),
						 _land_approach.loiter_radius_m);

			if (landDelay(_destination_is_current_position) < -FLT_EPSILON) {
				mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: completed, loitering\t");
				events::send(events::ID("rtl_completed_loiter"), events::Log::Info, "Return: completed, loitering");

			} else {
				/* Set the altitude tracking to best effort but not strictly enforce it */
				altitude_acceptance_radius = FLT_MAX;

				if (force_exit_course) {
					_mission_item.force_heading = true;
				}
			}

			break;
		}

	case RTLState::MOVE_TO_LAND: {

			PositionYawSetpoint pos_yaw_sp{_destination};
			pos_yaw_sp.alt = loiter_altitude;
			pos_yaw_sp.yaw = NAN;

			setMoveToPositionMissionItem(_mission_item, pos_yaw_sp);

			// Prepare for transition
			_mission_item.vtol_back_transition = true;

			// set previous item location to loiter location such that vehicle tracks line between loiter
			// location and land location after exiting the loiter circle
			pos_sp_triplet->previous.lat = _land_approach.lat;
			pos_sp_triplet->previous.lon = _land_approach.lon;
			set_setpoint_altitude_amsl(pos_sp_triplet->previous, get_absolute_altitude_for_item(_mission_item));
			pos_sp_triplet->previous.valid = true;

			break;
		}

	case RTLState::TRANSITION_TO_MC: {
			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);

			break;
		}

	case RTLState::MOVE_TO_LAND_HOVER: {
			PositionYawSetpoint pos_yaw_sp{_destination};
			pos_yaw_sp.alt = loiter_altitude;
			pos_yaw_sp.yaw = !_param_wv_en.get() ? _destination.yaw : NAN; // set final yaw if weather vane is disabled

			altitude_acceptance_radius = FLT_MAX;
			setMoveToPositionMissionItem(_mission_item, pos_yaw_sp);
			_navigator->reset_position_setpoint(pos_sp_triplet->previous);

			break;
		}

	case RTLState::LAND: {
			PositionYawSetpoint pos_yaw_sp{_destination};
			pos_yaw_sp.yaw = !_param_wv_en.get() ? _destination.yaw : NAN; // set final yaw if weather vane is disabled
			setLandMissionItem(_mission_item, pos_yaw_sp);

			_mission_item.land_precision = _param_rtl_pld_md.get();

			if (_mission_item.land_precision > 0) {
				// Landing at the current position, the destination altitude is the altitude Return started
				// at, not the ground. Leave the ground altitude unknown.
				startPrecLand(_destination_is_current_position ? NAN : _destination.alt);
			}

			mavlink_log_info(_navigator->get_mavlink_log_pub(), "Return: land at destination\t");
			events::send(events::ID("rtl_land_at_destination"), events::Log::Info, "Return: land at destination");
			break;
		}

	case RTLState::IDLE: {
			set_idle_item(&_mission_item);
			break;
		}

	default:
		break;
	}

	reset_mission_item_reached();

	// Execute command if set. This is required for commands like VTOL transition.
	if (!mission_item_contains_position(_mission_item)) {
		issue_command(_mission_item);

	} else {
		// Convert mission item to current position setpoint and make it valid.
		if (mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current)) {
			pos_sp_triplet->current.alt_acceptance_radius = altitude_acceptance_radius;
			_navigator->set_position_setpoint_triplet_updated();
		}
	}

	publish_rtl_direct_navigator_mission_item(); // for logging
}

RtlDirect::RTLState RtlDirect::getActivationState(const float return_alt)
{
	_land_detected_sub.update();

	RTLState activation_state;

	if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
		// Skip to LAND state if we are a rover
		activation_state = RTLState::LAND;

	} else if (_land_detected_sub.get().landed) {
		// For safety reasons don't go into Return if landed.
		activation_state = RTLState::IDLE;

	} else if (_global_pos_sub.get().alt < return_alt) {
		activation_state = RTLState::CLIMBING;

	} else if (geofenceAvoidanceActive()) {
		activation_state = RTLState::AVOID_GEOFENCE;

	} else {
		activation_state = RTLState::MOVE_TO_LOITER;
	}

	return activation_state;
}

rtl_time_estimate_s RtlDirect::calc_rtl_time_estimate()
{
	_global_pos_sub.update();
	const Target configured{_destination, _land_approach, _rtl_alt, _destination_is_current_position};
	return estimateReturnFromState(configured, isActive() ? _rtl_state : getActivationState(_rtl_alt));
}

rtl_time_estimate_s RtlDirect::estimateReturnTo(const Target &target)
{
	parameters_update();
	_global_pos_sub.update();
	return estimateReturnFromState(target, getActivationState(target.return_alt));
}

rtl_time_estimate_s RtlDirect::estimateReturnFromState(const Target &target, const RTLState start_state_for_estimate)
{
	_rtl_time_estimator.update();
	_rtl_time_estimator.setVehicleType(_vehicle_status_sub.get().vehicle_type);
	_rtl_time_estimator.reset();

	const PositionYawSetpoint &destination = target.destination;

	// Calculate return time estimate only when there is a valid destination
	// TODO: Also check if vehicle position is valid
	if (PX4_ISFINITE(destination.lat) && PX4_ISFINITE(destination.lon) && PX4_ISFINITE(destination.alt)) {

		loiter_point_s land_approach = sanitizeLandApproach(target.approach, destination);

		const float loiter_altitude = min(land_approach.height_m, target.return_alt);

		// If geofence avoidance, this is set to the last waypoint.
		// Otherwise, we move directly from vehicle position to loiter.
		matrix::Vector2d pos_before_loiter{_global_pos_sub.get().lat, _global_pos_sub.get().lon};

		// Sum up time estimate for various segments of the landing procedure
		switch (start_state_for_estimate) {
		case RTLState::CLIMBING: {
				// Climb segment is only relevant if the drone is below return altitude
				if (_global_pos_sub.get().alt < target.return_alt) {
					_rtl_time_estimator.addVertDistance(target.return_alt - _global_pos_sub.get().alt);
				}
			}


		// FALLTHROUGH
		case RTLState::AVOID_GEOFENCE: {
#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

				if (target.follow_avoidance_path) {
					pos_before_loiter = add_geofence_avoidance_path_distance(_rtl_time_estimator,
							    _navigator->get_geofence_avoidance_planner(), pos_before_loiter);
				}

#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
			}

		// FALLTHROUGH
		case RTLState::MOVE_TO_LOITER: {
				matrix::Vector2f direction{};
				get_vector_to_next_waypoint(pos_before_loiter(0), pos_before_loiter(1),
							    land_approach.lat, land_approach.lon, &direction(0), &direction(1));

				float move_to_land_dist{get_distance_to_next_waypoint(pos_before_loiter(0), pos_before_loiter(1), land_approach.lat, land_approach.lon)};

				if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
					move_to_land_dist = max(0.f, move_to_land_dist - land_approach.loiter_radius_m);
				}

				_rtl_time_estimator.addDistance(move_to_land_dist, direction, 0.f);
			}

		// FALLTHROUGH
		case RTLState::LOITER_DOWN: {
				// when descending, the target altitude is stored in the current mission item
				float initial_altitude = 0.f;

				if (start_state_for_estimate == RTLState::LOITER_DOWN) {
					// Take current vehicle altitude as the starting point for calculation
					initial_altitude = _global_pos_sub.get().alt;  // TODO: Check if this is in the right frame

				} else {
					// Take the return altitude as the starting point for the calculation
					initial_altitude = target.return_alt; // CLIMB and RETURN
				}

				_rtl_time_estimator.addVertDistance(loiter_altitude - initial_altitude);
			}

		// FALLTHROUGH
		case RTLState::LOITER_HOLD:
			// Add land delay (the short pause for deploying landing gear)
			_rtl_time_estimator.addWait(landDelay(target.destination_is_current_position));

			if (landDelay(target.destination_is_current_position) < -FLT_EPSILON) { // Set to loiter infinitely and not land. Stop calculation here
				break;
			}


		// FALLTHROUGH
		case RTLState::MOVE_TO_LAND:
		case RTLState::TRANSITION_TO_MC:
		case RTLState::MOVE_TO_LAND_HOVER: {
				// Add cruise segment to destination
				float move_to_land_dist{0.f};
				matrix::Vector2f direction{};

				if (start_state_for_estimate >= RTLState::MOVE_TO_LAND) {
					move_to_land_dist = get_distance_to_next_waypoint(
								    _global_pos_sub.get().lat, _global_pos_sub.get().lon, destination.lat, destination.lon);
					get_vector_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon, destination.lat, destination.lon,
								    &direction(0), &direction(1));

				} else {
					move_to_land_dist = get_distance_to_next_waypoint(
								    land_approach.lat, land_approach.lon, destination.lat, destination.lon);
					get_vector_to_next_waypoint(land_approach.lat, land_approach.lon, destination.lat, destination.lon, &direction(0),
								    &direction(1));
				}

				_rtl_time_estimator.addDistance(move_to_land_dist, direction, 0.f);
			}

		// FALLTHROUGH
		case RTLState::LAND: {
				// Rovers start Return in this state and drive all the way to the destination
				if (start_state_for_estimate == RTLState::LAND
				    && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
					matrix::Vector2f direction{};
					get_vector_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon, destination.lat,
								    destination.lon, &direction(0), &direction(1));
					_rtl_time_estimator.addDistance(get_distance_to_next_waypoint(_global_pos_sub.get().lat,
									_global_pos_sub.get().lon, destination.lat, destination.lon), direction, 0.f);
				}

				float initial_altitude;

				// Add land segment (second landing phase) which comes after LOITER
				if (start_state_for_estimate == RTLState::LAND) {
					// If we are in this phase, use the current vehicle altitude  instead
					// of the altitude paramteter to get a continous time estimate
					initial_altitude = _global_pos_sub.get().alt;


				} else {
					// If this phase is not active yet, simply use the loiter altitude,
					// which is where the LAND phase will start
					initial_altitude = loiter_altitude;
				}

				if (_vehicle_status_sub.get().is_vtol) {
					_rtl_time_estimator.setVehicleType(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
				}

				_rtl_time_estimator.addVertDistance(destination.alt - initial_altitude);
			}

			break;

		case RTLState::IDLE:
			// Remaining time is 0
			break;
		}
	}

	return _rtl_time_estimator.getEstimate();
}

void RtlDirect::parameters_update()
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		// If any parameter updated, call updateParams() to check if
		// this class attributes need updating (and do so).
		updateParams();
	}
}

float RtlDirect::landDelay(const bool destination_is_current_position) const
{
	// Without a destination there is no approved spot to land at: hold, and leave the landing to the
	// operator or the battery failsafe
	if (destination_is_current_position) {
		return -1.f;
	}

	return _param_rtl_land_delay.get();
}

loiter_point_s RtlDirect::sanitizeLandApproach(const loiter_point_s &land_approach,
		const PositionYawSetpoint &destination) const
{
	loiter_point_s sanitized_land_approach{land_approach};

	if (!PX4_ISFINITE(land_approach.lat) || !PX4_ISFINITE(land_approach.lon)) {
		sanitized_land_approach.lat = destination.lat;
		sanitized_land_approach.lon = destination.lon;
	}

	if (!PX4_ISFINITE(land_approach.height_m)) {
		sanitized_land_approach.height_m = destination.alt + _param_rtl_descend_alt.get();
	}

	if (!PX4_ISFINITE(land_approach.loiter_radius_m) || fabsf(land_approach.loiter_radius_m) <= FLT_EPSILON) {
		sanitized_land_approach.loiter_radius_m = _param_rtl_loiter_rad.get();
	}

	return sanitized_land_approach;
}

void RtlDirect::publish_rtl_direct_navigator_mission_item()
{
	navigator_mission_item_s navigator_mission_item{};

	navigator_mission_item.sequence_current = static_cast<uint16_t>(_rtl_state);
	navigator_mission_item.nav_cmd = _mission_item.nav_cmd;
	navigator_mission_item.latitude = _mission_item.lat;
	navigator_mission_item.longitude = _mission_item.lon;
	navigator_mission_item.altitude = _mission_item.altitude;

	navigator_mission_item.time_inside = get_time_inside(_mission_item);
	navigator_mission_item.acceptance_radius = _mission_item.acceptance_radius;
	navigator_mission_item.loiter_radius = _mission_item.loiter_radius;
	navigator_mission_item.yaw = _mission_item.yaw;

	navigator_mission_item.frame = _mission_item.frame;
	navigator_mission_item.origin = _mission_item.origin;

	navigator_mission_item.loiter_exit_xtrack = _mission_item.loiter_exit_xtrack;
	navigator_mission_item.force_heading = _mission_item.force_heading;
	navigator_mission_item.autocontinue = _mission_item.autocontinue;
	navigator_mission_item.vtol_back_transition = _mission_item.vtol_back_transition;

	navigator_mission_item.timestamp = hrt_absolute_time();

	_navigator_mission_item_pub.publish(navigator_mission_item);
}
