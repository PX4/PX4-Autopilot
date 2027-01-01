/****************************************************************************
 *
 *   Copyright (c) 2013-2021 PX4 Development Team. All rights reserved.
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
 * @file FixedwingLandDetector.cpp
 *
 * @author Johan Jansen <jnsn.johan@gmail.com>
 * @author Lorenz Meier <lorenz@px4.io>
 * @author Julian Oes <julian@oes.ch>
 */

#include "FixedwingLandDetector.h"

#include <lib/geo/geo.h>

namespace land_detector
{

FixedwingLandDetector::FixedwingLandDetector()
{
	// Use Trigger time when transitioning from in-air (false) to landed (true) / ground contact (true).
	_landed_hysteresis.set_hysteresis_time_from(false, _param_lndfw_trig_time.get() * 1_s);
}

bool FixedwingLandDetector::_get_ground_contact_state()
{
	// A vehicle that is still flying after an acceleration jump (e.g. a fast pull-up) keeps its speed. The speed
	// indicates flight if every available source is high. Without any source it cannot reject an impact.
	// The airspeed states are from the previous cycle, as they are updated in _get_landed_state().
	const bool ground_speed_valid = _vehicle_local_position.v_xy_valid
					&& hrt_elapsed_time(&_vehicle_local_position.timestamp) < 1_s;
	const float ground_speed = matrix::Vector2f(_vehicle_local_position.vx, _vehicle_local_position.vy).norm();
	const bool airspeed_valid = !_airspeed_invalid;

	const bool ground_speed_high = ground_speed > _param_lndfw_vel_xy_max.get();
	const bool airspeed_high = _airspeed_filtered > _param_lndfw_airspd_max.get();

	const bool speed_indicates_flight = (ground_speed_valid || airspeed_valid)
					    && (ground_speed_high || !ground_speed_valid)
					    && (airspeed_high || !airspeed_valid);

	return _ground_impact_detector.update(hrt_absolute_time(), _acceleration.norm(),
					      _armed && !_landed_hysteresis.get_state(), speed_indicates_flight);
}

bool FixedwingLandDetector::_get_landed_state()
{
	// Only trigger flight conditions if we are armed.
	if (!_armed) {
		_z_ground = NAN;
		return true;
	}

	// Remember the altitude of the ground while the vehicle sits on it and isn't rolling, so the takeoff roll
	// doesn't move it. Once the airspeed is gone the ground speed alone can't tell a landing from flying into a
	// headwind, the height above that ground can.
	if (_vehicle_local_position.z_valid) {
		const bool rolling = _vehicle_local_position.v_xy_valid
				     && sqrtf(_vehicle_local_position.vx * _vehicle_local_position.vx
					      + _vehicle_local_position.vy * _vehicle_local_position.vy) > _param_lndfw_vel_xy_max.get();

		if (_landed_hysteresis.get_state() && !rolling) {
			_z_ground = _vehicle_local_position.z;

		} else if (_vehicle_local_position.z_reset_counter != _z_reset_counter && PX4_ISFINITE(_z_ground)) {
			_z_ground += _vehicle_local_position.delta_z;
		}

		_z_reset_counter = _vehicle_local_position.z_reset_counter;
	}

	// Force the landed state to stay landed if we're currently in an early state of the takeoff state machines.
	// This prevents premature transitions to in-air during the early takeoff phase.
	if (_landed_hysteresis.get_state()) {
		launch_detection_status_s launch_detection_status{};
		_launch_detection_status_sub.copy(&launch_detection_status);

		fixed_wing_runway_control_s fixed_wing_runway_control{};
		_fixed_wing_runway_control_sub.copy(&fixed_wing_runway_control);

		const bool launch_status_fresh = hrt_elapsed_time(&launch_detection_status.timestamp) < 500_ms;
		const bool runway_status_fresh = hrt_elapsed_time(&fixed_wing_runway_control.timestamp) < 500_ms;

		// Check if we're in catapult/hand-launch waiting state
		const bool waiting_for_catapult_launch = launch_status_fresh
				&& launch_detection_status.launch_detection_state == launch_detection_status_s::STATE_WAITING_FOR_LAUNCH;

		// Check if we're in runway takeoff early phase (throttle ramp or clamped to runway)
		const bool waiting_for_auto_runway_climbout = runway_status_fresh
				&& fixed_wing_runway_control.runway_takeoff_state < fixed_wing_runway_control_s::STATE_CLIMBOUT;

		const bool in_auto_takeoff_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
						  || (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF);

		// Bridge the gap between arming and the takeoff status being published.
		const bool waiting_for_takeoff_status = in_auto_takeoff_mode
							&& !launch_status_fresh && !runway_status_fresh
							&& (_vehicle_status.takeoff_time == 0)
							&& (hrt_elapsed_time(&_vehicle_status.armed_time) < 1_s);

		if (waiting_for_catapult_launch || waiting_for_auto_runway_climbout || waiting_for_takeoff_status) {
			return true;
		}
	}

	bool landDetected = false;

	if (hrt_elapsed_time(&_vehicle_local_position.timestamp) < 1_s) {

		float val = 0.0f;

		if (_vehicle_local_position.v_xy_valid) {
			// Horizontal velocity complimentary filter.
			val = 0.97f * _velocity_xy_filtered + 0.03f * sqrtf(_vehicle_local_position.vx * _vehicle_local_position.vx +
					_vehicle_local_position.vy * _vehicle_local_position.vy);
		}

		if (PX4_ISFINITE(val)) {
			_velocity_xy_filtered = val;
		}

		// Vertical velocity complimentary filter.
		val = 0.99f * _velocity_z_filtered + 0.01f * fabsf(_vehicle_local_position.vz);

		if (PX4_ISFINITE(val)) {
			_velocity_z_filtered = val;
		}

		airspeed_validated_s airspeed_validated{};
		_airspeed_validated_sub.copy(&airspeed_validated);

		const bool airspeed_from_sensor = airspeed_validated.airspeed_source == airspeed_validated_s::SOURCE_SENSOR_1
						  || airspeed_validated.airspeed_source == airspeed_validated_s::SOURCE_SENSOR_2
						  || airspeed_validated.airspeed_source == airspeed_validated_s::SOURCE_SENSOR_3;

		// set _airspeed_filtered to 0 if airspeed data is invalid or not from an actual airspeed sensor
		if (!airspeed_from_sensor || !PX4_ISFINITE(airspeed_validated.true_airspeed_m_s)
		    || hrt_elapsed_time(&airspeed_validated.timestamp) > 1_s) {
			_airspeed_filtered = 0.0f;
			_airspeed_invalid = true;

		} else {
			_airspeed_invalid = false;
			_airspeed_filtered = 0.95f * _airspeed_filtered + 0.05f * airspeed_validated.true_airspeed_m_s;
		}

		// rotate the body-frame specific force to the earth frame and add gravity back,
		// such that a stationary vehicle measures ~0 at any attitude.
		vehicle_attitude_s vehicle_attitude;

		if (_vehicle_attitude_sub.copy(&vehicle_attitude)) {
			const matrix::Vector3f accel_earth = matrix::Quatf(vehicle_attitude.q).rotateVector(_acceleration)
							     + matrix::Vector3f(0.f, 0.f, CONSTANTS_ONE_G);
			const float acc_hor = matrix::Vector2f(accel_earth.xy()).norm();

			// A leaking lowpass prevents biases from building up, but
			// gives a mostly correct response for short impulses.
			_xy_accel_filtered = _xy_accel_filtered * 0.8f + acc_hor * 0.18f;
		}

		// Check for angular velocity
		const float rot_vel_hor = _angular_velocity.norm();
		val = _velocity_rot_filtered * 0.95f + rot_vel_hor * 0.05f;

		if (PX4_ISFINITE(val)) {
			_velocity_rot_filtered = val;
		}

		// make groundspeed threshold tighter if airspeed is invalid
		const float vel_xy_max_threshold   = _airspeed_invalid ? 0.7f * _param_lndfw_vel_xy_max.get() :
						     _param_lndfw_vel_xy_max.get();

		// only use the max rotational threshold if neither airspeed nor groundspeed can be used for landing detection
		const float max_rotation_threshold = (!_vehicle_local_position.v_xy_valid
						      && _airspeed_invalid) ? math::radians(_param_lndfw_rot_max.get()) : INFINITY;

		// Without airspeed a headwind can push the ground speed under the threshold in level flight. Once the
		// vehicle has taken off, a landing on ground speed alone also has to look like one, the vehicle
		// near the ground or the throttle back down.
		bool flying_on_power = false;

		if (_airspeed_invalid && _vehicle_status.takeoff_time != 0 && _param_lndfw_agl_max.get() > 0.f) {
			// an unknown height counts as not near the ground
			bool near_ground = false;
			bool height_known = false;

			if (_vehicle_local_position.dist_bottom_valid) {
				near_ground = _vehicle_local_position.dist_bottom < _param_lndfw_agl_max.get();
				height_known = true;

			} else if (_vehicle_local_position.z_valid && PX4_ISFINITE(_z_ground)) {
				near_ground = fabsf(_vehicle_local_position.z - _z_ground) < _param_lndfw_agl_max.get();
				height_known = true;
			}

			vehicle_thrust_setpoint_s thrust{};
			_vehicle_thrust_setpoint_sub.copy(&thrust);
			const bool throttle_up = hrt_elapsed_time(&thrust.timestamp) < 1_s && PX4_ISFINITE(thrust.xyz[0])
						 && thrust.xyz[0] > kThrottleUpFractionOfTrim * _param_fw_thr_trim.get();

			flying_on_power = !near_ground && throttle_up;

			if (height_known) {
				_land_detected.close_to_ground_or_skipped_check &= near_ground;
			}
		}

		// Crude land detector for fixedwing.
		landDetected = _airspeed_filtered         < _param_lndfw_airspd_max.get()
			       && _velocity_xy_filtered   < vel_xy_max_threshold
			       && _velocity_z_filtered    < _param_lndfw_vel_z_max.get()
			       && _xy_accel_filtered      < _param_lndfw_xyacc_max.get()
			       && _velocity_rot_filtered  < max_rotation_threshold
			       && !flying_on_power;

	} else {
		// Control state topic has timed out and we need to assume we're landed.
		landDetected = true;
	}

	return landDetected;
}

} // namespace land_detector
