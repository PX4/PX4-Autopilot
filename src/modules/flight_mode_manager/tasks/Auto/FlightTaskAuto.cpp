/****************************************************************************
 *
 *   Copyright (c) 2018-2026 PX4 Development Team. All rights reserved.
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
 * @file FlightTaskAuto.cpp
 */

#include "FlightTaskAuto.hpp"
#include <mathlib/mathlib.h>
#include <float.h>

using namespace matrix;
using namespace time_literals;

bool FlightTaskAuto::activate(const trajectory_setpoint_s &last_setpoint)
{
	bool ret = FlightTask::activate(last_setpoint);

	// Set setpoints equal current state.
	_position_setpoint = _position;
	_velocity_setpoint = _velocity;
	_yaw_setpoint = _yaw;
	_yawspeed_setpoint = 0.0f;

	_manual_yaw_active = false;
	_triplet_yaw = NAN;
	_nav_state_prev = _sub_vehicle_status.get().nav_state;

	Vector3f vel_prev{last_setpoint.velocity};
	Vector3f pos_prev{last_setpoint.position};
	Vector3f accel_prev{last_setpoint.acceleration};

	_fillUnknownSetpoints(accel_prev, vel_prev, pos_prev);
	_position_smoothing.reset(accel_prev, vel_prev, pos_prev);

	_yaw_setpoint_previous = last_setpoint.yaw;
	_heading_smoothing.reset(PX4_ISFINITE(last_setpoint.yaw) ? last_setpoint.yaw : _yaw,
				 PX4_ISFINITE(last_setpoint.yawspeed) ? last_setpoint.yawspeed : 0.f);

	_updateTrajConstraints();
	_is_emergency_braking_active = false;
	_time_last_cruise_speed_override = 0;
	_lock_position_xy.setNaN();

	return ret;
}

void FlightTaskAuto::reActivate()
{
	FlightTask::reActivate();

	// On ground, start from zero acceleration and a small downward velocity for a smooth takeoff.
	// Keep the velocity within the descent limit or it triggers emergency braking, which blocks the takeoff.
	const float initial_velocity_down = math::min(0.7f, _param_mpc_z_vel_max_dn.get());
	_position_smoothing.reset({0.f, 0.f, 0.f}, {0.f, 0.f, initial_velocity_down}, _position);
}

bool FlightTaskAuto::updateInitialize()
{
	bool ret = FlightTask::updateInitialize();

	_sub_home_position.update();
	_sub_vehicle_status.update();
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	// Read status first so setpoint_adjusted cannot be paired with an older triplet.
	_prec_takeoff_status_sub.update();
	_takeoff_status_sub.update();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	_position_setpoint_triplet_sub.update();

	// require valid reference and valid target
	ret = ret && _evaluateGlobalReference() && _evaluatePositionSetpointTriplet();
	// require valid position
	ret = ret && _position.isAllFinite() && _velocity.isAllFinite();

	return ret;
}

FlightTaskAuto::LandGroundSource FlightTaskAuto::_evaluateHeightAboveGround()
{
	const int32_t sources = _param_mpc_land_gnd_src.get();
	const auto enabled = [sources](LandGroundSource source) {
		return (sources & (1 << static_cast<uint8_t>(source))) != 0;
	};

	const vehicle_local_position_s *lpos = &_sub_vehicle_local_position.get();

	if (enabled(LandGroundSource::kDistanceSensor)
	    && (lpos->dist_bottom_sensor_bitfield & vehicle_local_position_s::DIST_BOTTOM_SENSOR_RANGE)
	    && PX4_ISFINITE(_dist_to_bottom)) {
		_dist_to_ground = _dist_to_bottom;
		return LandGroundSource::kDistanceSensor;
	}

	// the landing target is only polled when it can be used
	if (enabled(LandGroundSource::kLandingTarget)) {
		_landing_target_pose_sub.update();

		const landing_target_pose_s *target = &_landing_target_pose_sub.get();

		// a pose older than the current global origin may be relative to a previous one, without origin (0) any pose is local
		const bool target_uses_current_origin = (target->timestamp >= lpos->ref_timestamp);

		// the landing target and the landing waypoint are only trusted below the vehicle
		if (target->abs_pos_valid && target_uses_current_origin
		    && (hrt_elapsed_time(&target->timestamp) < _timeout)
		    && PX4_ISFINITE(target->z_abs) && (target->z_abs > _position(2))) {
			_dist_to_ground = target->z_abs - _position(2);
			return LandGroundSource::kLandingTarget;
		}
	}

	if (enabled(LandGroundSource::kLandingWaypoint)) {
		// only a landing started by Mission or Return provides a landing altitude
		const uint8_t nav_state = _sub_vehicle_status.get().nav_state;
		const float landing_waypoint_z = ((nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
						  || (nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL)) ? _triplet_current(2) : NAN;

		if (PX4_ISFINITE(landing_waypoint_z) && (landing_waypoint_z > _position(2))) {
			_dist_to_ground = landing_waypoint_z - _position(2);
			return LandGroundSource::kLandingWaypoint;
		}
	}

	if (enabled(LandGroundSource::kHome)) {
		const home_position_s *home = &_sub_home_position.get();

		if (home->valid_lpos && PX4_ISFINITE(home->z)) {
			_dist_to_ground = home->z - _position(2);
			return LandGroundSource::kHome;
		}

	}

	// the ground is at the origin of the local frame
	if (enabled(LandGroundSource::kEkfOrigin)) {
		_dist_to_ground = -_position(2);
		return LandGroundSource::kEkfOrigin;
	}

	// no enabled source is valid, descend at MPC_LAND_SPEED
	_dist_to_ground = NAN;
	return LandGroundSource::kNone;
}

bool FlightTaskAuto::update()
{
	bool ret = FlightTask::update();
	// always reset constraints because they might change depending on the type
	_setDefaultConstraints();

	// The only time a thrust set-point is sent out is during
	// idle. Hence, reset thrust set-point to NAN in case the
	// vehicle exits idle.
	if (_type_previous == WaypointType::idle) {
		_acceleration_setpoint.setNaN();
	}

	// during mission and reposition, raise the landing gears but only
	// if altitude is high enough
	if (_highEnoughForLandingGear()) {
		_gear.landing_gear = landing_gear_s::GEAR_UP;
	}

	switch (_type) {
	case WaypointType::idle:
		// Send zero thrust setpoint
		_position_setpoint.setNaN(); // Don't require any position/velocity setpoints
		_velocity_setpoint.setNaN();
		_acceleration_setpoint = Vector3f(0.f, 0.f, 100.f); // High downwards acceleration to make sure there's no thrust
		break;

	case WaypointType::land:
		_prepareLandSetpoints();
		break;

	case WaypointType::velocity:
		// XY Velocity waypoint
		// TODO : Rewiew that. What is the expected behavior?
		_position_setpoint = Vector3f(NAN, NAN, _position(2));
		_velocity_setpoint.xy() = Vector2f(_velocity).unit_or_zero() * _mc_cruise_speed;
		_velocity_setpoint(2) = NAN;
		break;

	case WaypointType::takeoff:
		_position_setpoint = _triplet_current;
		_velocity_setpoint.setNaN();
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
		_preparePrecisionTakeoffSetpoints();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
		break;

	case WaypointType::loiter:
	case WaypointType::position:
	default:
		// Simple waypoint navigation: go to xyz target, with standard limitations
		_position_setpoint = _triplet_current;
		_velocity_setpoint.setNaN();
		break;
	}

	_checkEmergencyBraking();
	Vector3f waypoints[] = {_triplet_previous, _position_setpoint, _triplet_next};

	if (_type == WaypointType::position && _hasPassedCurrentWaypoint()) {
		// Anchor the leg at the current position to not extrapolate past an unreached waypoint
		waypoints[0] = _position;
	}

	if (isTargetModified()) {
		// In case the target has been modified, we take this as the next waypoints
		waypoints[2] = _position_setpoint;
	}

	const bool should_wait_for_yaw_align = _param_mpc_yaw_mode.get() == int32_t(yaw_mode::towards_waypoint_yaw_first)
					       && !_yaw_sp_aligned;
	const bool force_zero_velocity_setpoint = should_wait_for_yaw_align || _is_emergency_braking_active;
	_updateTrajConstraints();

	if (_is_emergency_braking_active) {
		// Keep the trajectory position on the vehicle so the position error doesn't get corrected at
		// the expense of the braking feedforward.
		_position_smoothing.forceSetPosition(_position);
	}

	PositionSmoothing::PositionSmoothingSetpoints smoothed_setpoints;
	_position_smoothing.generateSetpoints(
		_position,
		waypoints,
		_velocity_setpoint,
		_deltatime,
		force_zero_velocity_setpoint,
		smoothed_setpoints
	);

	_jerk_setpoint = smoothed_setpoints.jerk;
	_acceleration_setpoint = smoothed_setpoints.acceleration;
	_velocity_setpoint = smoothed_setpoints.velocity;
	_position_setpoint = smoothed_setpoints.position;

	_unsmoothed_velocity_setpoint = smoothed_setpoints.unsmoothed_velocity;
	_want_takeoff = smoothed_setpoints.unsmoothed_velocity(2) < -0.3f;

	if (!PX4_ISFINITE(_yaw_setpoint) && !PX4_ISFINITE(_yawspeed_setpoint) && !_manual_yaw_active) {
		// no valid heading -> generate heading in this flight task
		// Generate heading along trajectory if possible, otherwise hold the previous yaw setpoint
		if (!_generateHeadingAlongTraj()) {
			_yaw_setpoint = _yaw_setpoint_previous;
		}
	}

	// update previous type
	_type_previous = _type;

	const uint8_t nav_state = _sub_vehicle_status.get().nav_state;

	if (nav_state != _nav_state_prev) {
		_manual_yaw_active = false;
	}

	_nav_state_prev = nav_state;

	const bool rc_yaw_type = (_type == WaypointType::position || _type == WaypointType::takeoff
				  || _type == WaypointType::loiter || _type == WaypointType::land);
	const int nudging = _param_mpc_auto_nudging.get();
	const bool yaw_nudge_enabled = ((nudging & 1) && rc_yaw_type) || ((nudging & 2) && _type == WaypointType::land);

	if (yaw_nudge_enabled && _sticks.checkAndUpdateStickInputs()) {
		if (fabsf(_sticks.getYawExpo()) > FLT_EPSILON) {
			_manual_yaw_active = true;
		}

		if (_manual_yaw_active) {
			rcHelpModifyYaw(_yaw_setpoint);
		}

	} else {
		_manual_yaw_active = false;
	}

	_smoothYaw();
	_constraints.want_takeoff = _checkTakeoff();
	return ret;
}

void FlightTaskAuto::overrideCruiseSpeed(const float cruise_speed_m_s)
{
	_mc_cruise_speed = cruise_speed_m_s;
	_time_last_cruise_speed_override = hrt_absolute_time();
}

void FlightTaskAuto::rcHelpModifyYaw(float &yaw_sp)
{
	// Only set a yawrate setpoint if weather vane is not active or the yaw stick is out of its dead-zone
	if (!_weathervane.isActive() || fabsf(_sticks.getYawExpo()) > FLT_EPSILON) {
		_stick_yaw.generateYawSetpoint(_yawspeed_setpoint, yaw_sp, _sticks.getYawExpo(), _yaw, _deltatime);

		// Hack to make sure the MPC_YAW_MODE 4 alignment doesn't stop the vehicle from descending when there's yaw input
		_yaw_sp_aligned = true;
	}
}

void FlightTaskAuto::_prepareLandSetpoints()
{
	_velocity_setpoint.setNaN(); // Don't take over any smoothed velocity setpoint

	if (_type_previous != WaypointType::land) {
		_stick_acceleration_xy.resetPosition(Vector2f(_triplet_current));
		_initial_land_position = Vector3f(_triplet_current(0), _triplet_current(1), NAN);
		_land_best_ground_source = LandGroundSource::kNone;
		_land_ground_z = NAN;
	}

	// Selected after FlightTask::update() so a height above ground reset invalidates the distance sensor in this cycle
	LandGroundSource ground_source = _evaluateHeightAboveGround();

	// When the best source used during this landing is lost, keep its last ground altitude for kGroundHoldTimeout
	// before falling back to a lower priority source, which may be far off the actual ground.
	static constexpr hrt_abstime kGroundHoldTimeout = 1_s;

	if (ground_source <= _land_best_ground_source) {
		_land_ground_z = _position(2) + _dist_to_ground;
		_land_ground_z_timestamp = _time_stamp_current;

	} else if (PX4_ISFINITE(_land_ground_z) && PX4_ISFINITE(_position(2))
		   && (_time_stamp_current - _land_ground_z_timestamp < kGroundHoldTimeout)) {
		_dist_to_ground = _land_ground_z - _position(2);
		ground_source = _land_best_ground_source;
	}

	// Slow down automatic descend close to ground, descend at landing speed if the height above ground is unknown
	float vertical_speed = _param_mpc_land_speed.get();

	if (PX4_ISFINITE(_dist_to_ground)) {
		vertical_speed = math::interpolate(_dist_to_ground,
						   _param_mpc_land_alt2.get(), _param_mpc_land_alt1.get(),
						   _param_mpc_land_speed.get(), _param_mpc_z_vel_max_dn.get());
	}

	if ((ground_source == LandGroundSource::kDistanceSensor) && _dist_to_ground <= _param_mpc_land_alt3.get()) {
		vertical_speed = _param_mpc_land_crwl.get();
	}

	// Falling back to a lower priority source never speeds up the descent
	if (ground_source <= _land_best_ground_source) {
		_land_best_ground_source = ground_source;

	} else {
		vertical_speed = math::min(vertical_speed, _land_fallback_speed_limit);
	}

	_land_fallback_speed_limit = vertical_speed;

	// Update xy-position in case of landing position changes (etc. precision landing)
	_land_position = Vector3f(_triplet_current(0), _triplet_current(1), NAN);

	// User input assisted landing
	if ((_param_mpc_auto_nudging.get() & 2) && _sticks.checkAndUpdateStickInputs()) {
		// Stick full up -1 -> stop, stick full down 1 -> double the speed
		vertical_speed *= (1 - _sticks.getThrottleZeroCenteredExpo());

		Vector2f sticks_xy = _sticks.getPitchRollExpo();

		if (sticks_xy.longerThan(FLT_EPSILON)) {
			// Prevent unintended yaw during initial heading alignment when nudging horizontally
			_yaw_setpoint = _yaw_setpoint_previous;
		}

		// Yaw nudging is handled by the unified block in update(); use current _yaw_setpoint for XY rotation
		const float heading_for_xy = PX4_ISFINITE(_yaw_setpoint) ? _yaw_setpoint : _yaw;
		Vector2f sticks_ne = sticks_xy;
		Sticks::rotateIntoHeadingFrameXY(sticks_ne, _yaw, heading_for_xy);

		float max_speed = INFINITY;

		if (_param_mpc_land_radius.get() > FLT_EPSILON) {

			// = NaN if we are outside of the allowed circle and nudging does not point back towards it
			const float distance_to_circle = math::trajectory::getMaxDistanceToCircle(_position.xy(), _initial_land_position.xy(),
							 _param_mpc_land_radius.get(), sticks_ne);

			if (PX4_ISFINITE(distance_to_circle)) {

				// We are inside of the allowed circle. Limit speed so we can always brake in time to not leave the circle.
				max_speed = math::trajectory::computeMaxSpeedFromDistance(_stick_acceleration_xy.getMaxJerk(),
						_stick_acceleration_xy.getMaxAcceleration(), distance_to_circle, 0.f);

				if (max_speed < 0.5f) {
					sticks_xy.setZero();
				}

			} else {
				max_speed = 0.f;
				sticks_xy.setZero();
			}
		}

		_stick_acceleration_xy.setVelocityConstraint(max_speed);
		_stick_acceleration_xy.generateSetpoints(sticks_xy, _yaw, heading_for_xy, _position,
				_velocity_setpoint_feedback.xy(), _deltatime);
		_stick_acceleration_xy.getSetpoints(_land_position, _velocity_setpoint, _acceleration_setpoint);

	} else {
		// Make sure we have a valid land position even in the case we loose manual control while amending it
		if (!PX4_ISFINITE(_land_position(0))) {
			_land_position.xy() = Vector2f(_position);
		}
	}

	_position_setpoint = _land_position; // The last element of the land position has to stay NAN
	_velocity_setpoint(2) = vertical_speed;
	_gear.landing_gear = landing_gear_s::GEAR_DOWN;
}

void FlightTaskAuto::_smoothYaw()
{
	const float yawrate_max = math::radians(_param_mpc_yawrauto_max.get());
	_heading_smoothing.setMaxHeadingRate(yawrate_max);
	_heading_smoothing.setMaxHeadingAccel(math::radians(_param_mpc_yawrauto_acc.get()));

	_yaw_sp_aligned = true;

	if (PX4_ISFINITE(_yaw_setpoint)) {
		const float yaw_sp_unsmoothed = _yaw_setpoint;
		_heading_smoothing.update(_yaw_setpoint, _deltatime);
		_yaw_setpoint = _heading_smoothing.getSmoothedHeading();
		_yawspeed_setpoint = _heading_smoothing.getSmoothedHeadingRate();

		// The yaw setpoint is aligned when it is within tolerance
		_yaw_sp_aligned = fabsf(matrix::wrap_pi(yaw_sp_unsmoothed - _yaw_setpoint)) < math::radians(_param_mis_yaw_err.get());

	} else {
		_heading_smoothing.reset(_yaw, 0.f);
	}

	_yaw_setpoint_previous = _yaw_setpoint;

	if (PX4_ISFINITE(_yawspeed_setpoint)) {
		// The yaw setpoint is aligned when its rate is not saturated
		_yaw_sp_aligned = _yaw_sp_aligned && (fabsf(_yawspeed_setpoint) < yawrate_max);
	}
}

bool FlightTaskAuto::_evaluatePositionSetpointTriplet()
{
	const position_setpoint_triplet_s &position_setpoint_triplet = _position_setpoint_triplet_sub.get();

	// Check if triplet is valid. There must be at least a valid altitude.
	if (!position_setpoint_triplet.current.valid || !PX4_ISFINITE(position_setpoint_triplet.current.alt)) {
		// Best we can do is to just set all waypoints to current state
		_triplet_previous = _triplet_current = _triplet_next = _position;
		_type = WaypointType::loiter;
		_yaw_setpoint = _yaw;
		_yawspeed_setpoint = NAN;
		_target_acceptance_radius = position_setpoint_triplet.current.acceptance_radius;
		return true;
	}

	_type = (WaypointType)position_setpoint_triplet.current.type;

	// Prioritize cruise speed from the triplet when it's valid and more recent than the previously commanded cruise speed
	const float cruise_speed_from_triplet = position_setpoint_triplet.current.cruising_speed;

	if (PX4_ISFINITE(cruise_speed_from_triplet)
	    && (position_setpoint_triplet.current.timestamp > _time_last_cruise_speed_override)) {
		_mc_cruise_speed = cruise_speed_from_triplet;
	}

	if (!PX4_ISFINITE(_mc_cruise_speed) || (_mc_cruise_speed < FLT_EPSILON)) {
		// If no speed is planned use the default cruise speed as limit
		_mc_cruise_speed = _param_mpc_xy_cruise.get();
	}

	// Ensure planned cruise speed is below the maximum such that the smooth trajectory doesn't get capped
	_mc_cruise_speed = math::min(_mc_cruise_speed, _param_mpc_xy_vel_max.get());

	// Temporary target variable where we save the local reprojection of the latest navigator current triplet.
	Vector3f tmp_target;

	if (!PX4_ISFINITE(position_setpoint_triplet.current.lat) || !PX4_ISFINITE(position_setpoint_triplet.current.lon)) {
		// No position provided in xy. Lock position
		if (!_lock_position_xy.isAllFinite()) {
			tmp_target(0) = _lock_position_xy(0) = _position(0);
			tmp_target(1) = _lock_position_xy(1) = _position(1);

		} else {
			tmp_target(0) = _lock_position_xy(0);
			tmp_target(1) = _lock_position_xy(1);
		}

	} else {
		// reset locked position if current coordinates are valid
		_lock_position_xy.setNaN();

		// Convert from global to local frame.
		_reference_position.project(position_setpoint_triplet.current.lat, position_setpoint_triplet.current.lon, tmp_target(0), tmp_target(1));
	}

	tmp_target(2) = -(position_setpoint_triplet.current.alt - _reference_altitude);

	// Check if anything has changed. We do that by comparing the temporary target
	// to the internal _triplet_current.
	// TODO This is a hack and it would be much better if the navigator only sends out a waypoints once they have changed.

	const bool prev_next_validity_changed = (_prev_was_valid != position_setpoint_triplet.previous.valid)
						|| (_next_was_valid != position_setpoint_triplet.next.valid);

	if (_triplet_current.isAllFinite()
	    && fabsf(_triplet_current(0) - tmp_target(0)) < 0.001f
	    && fabsf(_triplet_current(1) - tmp_target(1)) < 0.001f
	    && fabsf(_triplet_current(2) - tmp_target(2)) < 0.001f
	    && !prev_next_validity_changed) {
		// Nothing has changed: just keep old waypoints.

	} else {
		_triplet_current = tmp_target;
		_target_acceptance_radius = position_setpoint_triplet.current.acceptance_radius;

		if (!Vector2f(_triplet_current).isAllFinite()) {
			// Horizontal target is not finite.
			_triplet_current(0) = _position(0);
			_triplet_current(1) = _position(1);
		}

		if (!PX4_ISFINITE(_triplet_current(2))) {
			_triplet_current(2) = _position(2);
		}

		if (_isFinite(position_setpoint_triplet.previous) && position_setpoint_triplet.previous.valid) {
			_reference_position.project(position_setpoint_triplet.previous.lat,
						    position_setpoint_triplet.previous.lon, _triplet_previous(0), _triplet_previous(1));
			_triplet_previous(2) = -(position_setpoint_triplet.previous.alt - _reference_altitude);

		} else {
			_triplet_previous = _triplet_current;
		}

		_prev_was_valid = position_setpoint_triplet.previous.valid;

		if (_type == WaypointType::loiter) {
			_triplet_next = _triplet_current;

		} else if (_isFinite(position_setpoint_triplet.next) && position_setpoint_triplet.next.valid) {
			_reference_position.project(position_setpoint_triplet.next.lat,
						    position_setpoint_triplet.next.lon, _triplet_next(0), _triplet_next(1));
			_triplet_next(2) = -(position_setpoint_triplet.next.alt - _reference_altitude);

		} else {
			_triplet_next = _triplet_current;
		}

		_next_was_valid = position_setpoint_triplet.next.valid;
	}

	// activation/deactivation of weather vane is based on parameter WV_EN and setting of navigator (allow_weather_vane)
	_weathervane.setNavigatorForceDisabled(PX4_ISFINITE(position_setpoint_triplet.current.yaw));

	// set heading
	_weathervane.update();

	if (_weathervane.isActive()) {
		_yaw_setpoint = NAN;
		// use the yawrate setpoint from WV only if not moving lateral (velocity setpoint below half of _param_mpc_xy_cruise)
		// otherwise, keep heading constant (as output from WV is not according to wind in this case)
		bool vehicle_is_moving_lateral = _velocity_setpoint.xy().longerThan(_param_mpc_xy_cruise.get() / 2.0f);

		if (vehicle_is_moving_lateral) {
			_yawspeed_setpoint = 0.0f;

		} else {
			_yawspeed_setpoint = _weathervane.getWeathervaneYawrate();
		}

	} else {
		if (!_is_yaw_good_for_control) {
			_yaw_lock = false;
			_yaw_setpoint = NAN;
			_yawspeed_setpoint = 0.f;
			_triplet_yaw = NAN; // force re-detection on recovery

		} else {
			const float triplet_yaw = position_setpoint_triplet.current.yaw;

			if (PX4_ISFINITE(triplet_yaw)) {
				// End of Return changes yaw once, precision land can change it all the time
				const bool yaw_changed = !PX4_ISFINITE(_triplet_yaw)
							 || fabsf(wrap_pi(triplet_yaw - _triplet_yaw)) > 1e-4f;

				if (!_manual_yaw_active || yaw_changed) {
					_yaw_setpoint = triplet_yaw;
					_yawspeed_setpoint = NAN;
					_manual_yaw_active = false; // navigator published a different yaw, reset nudge latch
				}

			} else if (!_manual_yaw_active && (_type != WaypointType::land || _type_previous != WaypointType::land)) {
				// Skip when manual yaw latch is active (nudge holds heading until mode switch) or
				// during ongoing land (heading initialised on first cycle, only nudging/weathervane may change it).
				_set_heading_from_mode();
			}

			_triplet_yaw = triplet_yaw; // NaN resets for future detection, finite value tracks last seen
		}
	}

	return true;
}

void FlightTaskAuto::_set_heading_from_mode()
{

	Vector2f v; // Vector that points towards desired location

	switch (yaw_mode(_param_mpc_yaw_mode.get())) {

	case yaw_mode::towards_waypoint: // Heading points towards the current waypoint.
	case yaw_mode::towards_waypoint_yaw_first: // Same as 0 but yaw first and then go
		v = Vector2f(_triplet_current) - Vector2f(_position);
		break;

	case yaw_mode::towards_home: // Heading points towards home.
		if (_sub_home_position.get().valid_lpos) {
			v = Vector2f(&_sub_home_position.get().x) - Vector2f(_position);
		}

		break;

	case yaw_mode::away_from_home: // Heading point away from home.
		if (_sub_home_position.get().valid_lpos) {
			v = Vector2f(_position) - Vector2f(&_sub_home_position.get().x);
		}

		break;

	case yaw_mode::along_trajectory: // Along trajectory.
		// The heading depends on the kind of setpoint generation. This needs to be implemented
		// in the subclasses where the velocity setpoints are generated.
		v.setAll(NAN);
		break;

	case yaw_mode::yaw_fixed: // Yaw fixed.
		// Yaw is operated via manual control or MAVLINK messages.
		break;

	}

	if (v.isAllFinite()) {
		// We only adjust yaw if vehicle is outside of acceptance radius. Once we enter acceptance
		// radius, lock yaw to current yaw.
		// This prevents excessive yawing.
		if (v.longerThan(_target_acceptance_radius)) {
			if (_compute_heading_from_2D_vector(_yaw_setpoint, v)) {
				_yaw_lock = true;
			}
		}

		if (!_yaw_lock) {
			_yaw_setpoint = _yaw;
			_yaw_lock = true;
		}

	} else {
		_yaw_lock = false;
		_yaw_setpoint = NAN;
	}

	_yawspeed_setpoint = NAN;
}

bool FlightTaskAuto::_isFinite(const position_setpoint_s &sp)
{
	return (PX4_ISFINITE(sp.lat) && PX4_ISFINITE(sp.lon) && PX4_ISFINITE(sp.alt));
}

bool FlightTaskAuto::_evaluateGlobalReference()
{
	// Without a global origin the reference is the local origin, which doesn't move. With one, refresh on
	// every cycle: EKF2 can move the altitude reference without a new ref_timestamp.
	if (_sub_vehicle_local_position.get().ref_timestamp == 0 && PX4_ISFINITE(_reference_altitude)) {
		return true;
	}

	double ref_lat = _sub_vehicle_local_position.get().ref_lat;
	double ref_lon = _sub_vehicle_local_position.get().ref_lon;
	_reference_altitude = _sub_vehicle_local_position.get().ref_alt;

	if (!_sub_vehicle_local_position.get().z_global) {
		// we have no valid global altitude
		// set global reference to local reference
		_reference_altitude = 0.0f;
	}

	if (!_sub_vehicle_local_position.get().xy_global) {
		// we have no valid global alt/lat
		// set global reference to local reference
		ref_lat = 0.0;
		ref_lon = 0.0;
	}

	// init the projection when its reference moved: the same reference gives the same projection.
	// A NaN on either side counts as moved, so a valid reference always replaces a NaN one.
	const bool reference_moved = !((fabs(ref_lat - _reference_lat) <= 0.0) && (fabs(ref_lon - _reference_lon) <= 0.0));

	if (reference_moved) {
		_reference_position.initReference(ref_lat, ref_lon, _time_stamp_current);
		_reference_lat = ref_lat;
		_reference_lon = ref_lon;
	}

	// check if everything is still finite
	return PX4_ISFINITE(_reference_altitude) && PX4_ISFINITE(ref_lat) && PX4_ISFINITE(ref_lon);
}

bool FlightTaskAuto::_compute_heading_from_2D_vector(float &heading, Vector2f v)
{
	if (PX4_ISFINITE(v.norm_squared()) && v.longerThan(1e-3f)) {
		v.normalize();
		// To find yaw: take dot product of x = (1,0) and v
		// and multiply by the sign given of cross product of x and v.
		// Dot product: (x(0)*v(0)+(x(1)*v(1)) = v(0)
		// Cross product: x(0)*v(1) - v(0)*x(1) = v(1)
		heading = sign(v(1)) * wrap_pi(acosf(v(0)));
		return true;
	}

	// heading unknown and therefore do not change heading
	return false;
}

/**
 * EKF reset handling functions
 * Those functions are called by the base FlightTask in
 * case of an EKF reset event
 */
void FlightTaskAuto::_ekfResetHandlerPositionXY(const matrix::Vector2f &delta_xy)
{
	_position_smoothing.forceSetPosition({_position(0), _position(1), NAN});

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	if (Vector2f(_takeoff_liftoff_position).isAllFinite()) {
		_takeoff_liftoff_position.xy() += delta_xy;
	}

#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
}

void FlightTaskAuto::_ekfResetHandlerVelocityXY(const matrix::Vector2f &delta_vxy)
{
	_position_smoothing.forceSetVelocity({_velocity(0), _velocity(1), NAN});
}

void FlightTaskAuto::_ekfResetHandlerPositionZ(const float delta_z)
{
	_position_smoothing.forceSetPosition({NAN, NAN, _position(2)});

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	if (PX4_ISFINITE(_takeoff_liftoff_position(2))) {
		_takeoff_liftoff_position(2) += delta_z;
	}

#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	if (PX4_ISFINITE(_land_ground_z)) {
		_land_ground_z += delta_z;
	}
}

void FlightTaskAuto::_ekfResetHandlerHagl(const float delta_hagl)
{
	// only a ground altitude given by the distance sensor follows the height above ground estimate
	if ((_land_best_ground_source == LandGroundSource::kDistanceSensor) && PX4_ISFINITE(_land_ground_z)) {
		_land_ground_z += delta_hagl;
	}
}

void FlightTaskAuto::_ekfResetHandlerVelocityZ(const float delta_vz)
{
	_position_smoothing.forceSetVelocity({NAN, NAN, _velocity(2)});
}

void FlightTaskAuto::_ekfResetHandlerHeading(const float delta_psi)
{
	_yaw_setpoint_previous = wrap_pi(_yaw_setpoint_previous + delta_psi);
	_heading_smoothing.reset(_heading_smoothing.getSmoothedHeading() + delta_psi);

	if (PX4_ISFINITE(_yaw_setpoint)) {
		_yaw_setpoint = wrap_pi(_yaw_setpoint + delta_psi);
	}
}

void FlightTaskAuto::_checkEmergencyBraking()
{
	if (!_is_emergency_braking_active) {
		// Activate emergency braking if either the vehicle or the trajectory is significantly outside of
		// velocity bounds. activate() seeds the trajectory from the previous task's setpoint, which
		// is not bounded by this task's limits.
		const float factor = 1.3f;
		const float speed_down = math::max(_velocity(2), _position_smoothing.getCurrentVelocityZ());
		const float speed_up = -math::min(_velocity(2), _position_smoothing.getCurrentVelocityZ());
		const float speed_horizontal = math::max(Vector2f(_velocity).norm(),
					       _position_smoothing.getCurrentVelocityXY().norm());
		// _updateTrajConstraints() lets ordinary descents past MPC_Z_VEL_MAX_DN, so the margin has to be
		// taken against what guidance can actually reach or a downdraft would trigger braking mid-mission.
		const float max_speed_down = math::max(_param_mpc_z_vel_max_dn.get(), 1.2f * _param_mpc_z_v_auto_dn.get());
		const bool is_vertical_speed_exceeded = (speed_down > factor * max_speed_down)
							|| (speed_up > factor * _param_mpc_z_vel_max_up.get());
		const bool is_horizontal_speed_exceeded = speed_horizontal > (factor * _param_mpc_xy_vel_max.get());

		if (is_vertical_speed_exceeded || is_horizontal_speed_exceeded) {
			_is_emergency_braking_active = true;
			// Start the braking ramp from the vehicle not the reference.
			_position_smoothing.forceSetVelocity(_velocity);

			_emergency_braking_best_speed = math::max(fabsf(_velocity(2)), Vector2f(_velocity).norm());
			_emergency_braking_progress_timestamp = _time_stamp_current;
		}

	} else {
		// Deactivate emergency braking once slow enough for ordinary guidance to finish the stop.
		// Check the measured velocity since the trajectory reaches zero well before the vehicle does.
		const bool is_slow_enough = math::isInRange(_velocity(2), -1.f, 1.f)
					    && !Vector2f(_velocity).longerThan(1.f);

		// Track the lowest speed reached and deactivate emergency braking if it stops improving.
		// Avoids getting stuck in emergency braking.
		const float speed = math::max(fabsf(_velocity(2)), Vector2f(_velocity).norm());

		if (speed < _emergency_braking_best_speed - 0.5f) {
			_emergency_braking_best_speed = speed;
			_emergency_braking_progress_timestamp = _time_stamp_current;
		}

		const bool is_not_slowing_down = _time_stamp_current > _emergency_braking_progress_timestamp + 3_s;

		if (is_slow_enough || is_not_slowing_down) {
			_is_emergency_braking_active = false;

			// Hand back a trajectory that ordinary guidance can take over. Emergency braking runs the smoother at
			// 1g right up to the release, so its acceleration state is still around 9.8 m/s^2 while its
			// velocity state is near zero.
			_position_smoothing.forceSetAcceleration({0.f, 0.f, 0.f});
		}
	}
}

bool FlightTaskAuto::_generateHeadingAlongTraj()
{
	bool res = false;
	Vector2f vel_sp_xy(_velocity_setpoint);
	Vector2f traj_to_target = Vector2f(_triplet_current) - Vector2f(_position);

	if ((vel_sp_xy.longerThan(.1f)) &&
	    (traj_to_target.longerThan(2.f))) {
		// Generate heading from velocity vector, only if it is long enough
		// and if the drone is far enough from the target
		_compute_heading_from_2D_vector(_yaw_setpoint, vel_sp_xy);
		res = true;
	}

	return res;
}

bool FlightTaskAuto::isTargetModified() const
{
	const bool xy_modified = (_triplet_current - _position_setpoint).xy().longerThan(FLT_EPSILON);
	const bool z_valid = PX4_ISFINITE(_position_setpoint(2));
	const bool z_modified =  z_valid && std::fabs((_triplet_current - _position_setpoint)(2)) > FLT_EPSILON;

	return xy_modified || z_modified;
}

bool FlightTaskAuto::_hasPassedCurrentWaypoint() const
{
	const Vector3f u_previous_to_current = (_triplet_current - _triplet_previous).unit_or_zero();
	return u_previous_to_current * (_triplet_current - _position) < 0.f;
}

void FlightTaskAuto::_updateTrajConstraints()
{
	// update params of the position smoothing
	_position_smoothing.setMaxAllowedHorizontalError(_param_mpc_xy_err_max.get());
	_position_smoothing.setMaxAllowedVerticalError(_param_mpc_z_err_max.get());
	_position_smoothing.setVerticalAcceptanceRadius(_param_nav_mc_alt_rad.get());
	_position_smoothing.setCruiseSpeed(_mc_cruise_speed);
	_position_smoothing.setHorizontalTrajectoryGain(_param_mpc_xy_traj_p.get());
	_position_smoothing.setTargetAcceptanceRadius(_target_acceptance_radius);

	// Update the constraints of the trajectories
	_position_smoothing.setMaxAccelerationXY(_param_mpc_acc_hor.get()); // TODO : Should be computed using heading
	_position_smoothing.setMaxVelocityXY(_param_mpc_xy_vel_max.get());
	_position_smoothing.setMaxJerk(_param_mpc_jerk_auto.get()); // TODO : Should be computed using heading

	if (_is_emergency_braking_active) {
		// When initializing with large velocity, allow 1g of
		// acceleration in 1s on all axes for fast braking
		_position_smoothing.setMaxAcceleration({CONSTANTS_ONE_G, CONSTANTS_ONE_G, CONSTANTS_ONE_G});
		_position_smoothing.setMaxJerk(CONSTANTS_ONE_G);

	} else if (_unsmoothed_velocity_setpoint(2) < 0.f) { // up
		float z_accel_constraint = _param_mpc_acc_up_max.get();
		float z_vel_constraint = _param_mpc_z_v_auto_up.get();

		// The constraints are broken because they are used as hard limits by the position controller, so put this here
		// until the constraints don't do things like cause controller integrators to saturate. Once the controller
		// doesn't use z speed constraints, this can go in _prepareTakeoffSetpoints(). Accel limit is to
		// emulate the motor ramp (also done in the controller) so that the controller can actually track the setpoint.
		if (_type == WaypointType::takeoff &&  _dist_to_ground < _param_mpc_land_alt1.get()) {
			z_vel_constraint = _param_mpc_tko_speed.get();
			z_accel_constraint = math::min(z_accel_constraint, _param_mpc_tko_speed.get() / _param_mpc_tko_ramp_t.get());

			// Keep the altitude setpoint at the current altitude
			// to avoid having it going down into the ground during
			// the initial ramp as the velocity does not start at 0
			_position_smoothing.forceSetPosition({NAN, NAN, _position(2)});
		}

		_position_smoothing.setMaxVelocityZ(z_vel_constraint);
		_position_smoothing.setMaxAccelerationZ(z_accel_constraint);

	} else { // down
		_position_smoothing.setMaxAccelerationZ(_param_mpc_acc_down_max.get());
		_position_smoothing.setMaxVelocityZ(_param_mpc_z_v_auto_dn.get());
	}

	// Stretch the constraints of the velocity controller to leave some room for an additional
	// correction required by the altitude/vertical position controller
	_constraints.speed_down = math::max(_constraints.speed_down, 1.2f * _param_mpc_z_v_auto_dn.get());;
	_constraints.speed_up = math::max(_constraints.speed_up, 1.2f * _param_mpc_z_v_auto_up.get());;
}

void FlightTaskAuto::updateParams()
{
	FlightTask::updateParams();

	// make sure that alt1 is above alt2
	_param_mpc_land_alt1.set(math::max(_param_mpc_land_alt1.get(), _param_mpc_land_alt2.get()));
}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
void FlightTaskAuto::_preparePrecisionTakeoffSetpoints()
{
	if (_type_previous != WaypointType::takeoff) {
		_takeoff_liftoff_position.setNaN();
		_time_stamp_airborne = 0;
	}

	const bool airborne = _takeoff_status_sub.get().takeoff_state >= takeoff_status_s::TAKEOFF_STATE_FLIGHT;

	if (!airborne) {
		_takeoff_liftoff_position = _position;
		_position_smoothing.forceSetPosition({_position(0), _position(1), NAN});
		_time_stamp_airborne = 0;

	} else if (_time_stamp_airborne == 0) {
		_time_stamp_airborne = _time_stamp_current;
	}

	// Hold the liftoff position until airborne for MIS_TKO_PREC_DLY and Navigator has moved the setpoint onto the target.
	if (Vector2f(_takeoff_liftoff_position).isAllFinite() && !_followPrecisionTakeoffTarget()) {
		_position_setpoint.xy() = _takeoff_liftoff_position.xy();
	}

	if (PX4_ISFINITE(_takeoff_liftoff_position(2)) && (_takeoff_liftoff_position(2) - _position(2)) < 1.f) {
		_position_smoothing.forceSetVelocity({_velocity(0), _velocity(1), NAN});
	}
}

bool FlightTaskAuto::_followPrecisionTakeoffTarget() const
{
	const float airborne_time_s = (_time_stamp_current - _time_stamp_airborne) * 1e-6f;
	const bool airborne_long_enough = (_time_stamp_airborne != 0) && (airborne_time_s >= _param_mis_tko_prec_dly.get());
	return airborne_long_enough && _prec_takeoff_status_sub.get().setpoint_adjusted;
}
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
