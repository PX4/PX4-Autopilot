/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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

#include "AckermannAutoMode.hpp"

using namespace time_literals;

AckermannAutoMode::AckermannAutoMode(ModuleParams *parent) : ModuleParams(parent)
{
	updateParams();
	_surface_vehicle_position_setpoint_pub.advertise();
	_surface_vehicle_course_setpoint_pub.advertise();
}

void AckermannAutoMode::updateParams()
{
	ModuleParams::updateParams();
	_max_yaw_rate = _param_ro_yaw_rate_lim.get() * M_DEG_TO_RAD_F;

	if (_param_ra_wheel_base.get() > FLT_EPSILON && _max_yaw_rate > FLT_EPSILON
	    && _param_ra_max_str_ang.get() > FLT_EPSILON) {
		_min_speed = _param_ra_wheel_base.get() * _max_yaw_rate / tanf(_param_ra_max_str_ang.get());
	}
}

void AckermannAutoMode::autoControl()
{
	if (_position_setpoint_triplet_sub.updated()) {
		if (_vehicle_local_position_sub.updated()) {
			vehicle_local_position_s vehicle_local_position{};
			_vehicle_local_position_sub.copy(&vehicle_local_position);

			if (!_global_ned_proj_ref.isInitialized()
			    || (_global_ned_proj_ref.getProjectionReferenceTimestamp() != vehicle_local_position.ref_timestamp)) {
				_global_ned_proj_ref.initReference(vehicle_local_position.ref_lat, vehicle_local_position.ref_lon,
								   vehicle_local_position.ref_timestamp);
			}

			_curr_pos_ned = Vector2f(vehicle_local_position.x, vehicle_local_position.y);
		}

		updateWaypointsAndAcceptanceRadius();

		surface_vehicle_position_setpoint_s surface_vehicle_position_setpoint{};
		surface_vehicle_position_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_position_setpoint.target_ned[0] = _curr_wp_ned(0);
		surface_vehicle_position_setpoint.target_ned[1] = _curr_wp_ned(1);
		surface_vehicle_position_setpoint.start_ned[0] = _prev_wp_ned(0);
		surface_vehicle_position_setpoint.start_ned[1] = _prev_wp_ned(1);
		surface_vehicle_position_setpoint.arrival_speed = arrivalSpeed(_cruising_speed, _min_speed, _acceptance_radius, _curr_wp_type,
				_waypoint_transition_angle, _max_yaw_rate);
		surface_vehicle_position_setpoint.cruising_speed = _cruising_speed;
		surface_vehicle_position_setpoint.yaw = NAN;
		_surface_vehicle_position_setpoint_pub.publish(surface_vehicle_position_setpoint);
	}

}

void AckermannAutoMode::updateWaypointsAndAcceptanceRadius()
{
	position_setpoint_triplet_s position_setpoint_triplet{};
	_position_setpoint_triplet_sub.copy(&position_setpoint_triplet);
	_curr_wp_type = position_setpoint_triplet.current.type;

	RoverControl::globalToLocalSetpointTriplet(_curr_wp_ned, _prev_wp_ned, _next_wp_ned, position_setpoint_triplet,
			_curr_pos_ned, _global_ned_proj_ref);

	_waypoint_transition_angle = RoverControl::calcWaypointTransitionAngle(_prev_wp_ned, _curr_wp_ned, _next_wp_ned);

	// Update acceptance radius
	if (_param_ra_acc_rad_max.get() >= _param_nav_acc_rad.get()) {
		_acceptance_radius = updateAcceptanceRadius(_waypoint_transition_angle, _param_nav_acc_rad.get(),
				     _param_ra_acc_rad_gain.get(), _param_ra_acc_rad_max.get(), _param_ra_wheel_base.get(), _param_ra_max_str_ang.get());

	} else {
		_acceptance_radius = _param_nav_acc_rad.get();
	}

	// Waypoint cruising speed
	_cruising_speed = position_setpoint_triplet.current.cruising_speed > 0.f ? math::constrain(
				  position_setpoint_triplet.current.cruising_speed, 0.f, _param_ro_speed_lim.get()) : _param_ro_speed_lim.get();
}

float AckermannAutoMode::updateAcceptanceRadius(const float waypoint_transition_angle,
		const float default_acceptance_radius, const float acceptance_radius_gain,
		const float acceptance_radius_max, const float wheel_base, const float max_steer_angle)
{
	// Calculate acceptance radius s.t. the rover cuts the corner tangential to the current and next line segment
	float acceptance_radius = default_acceptance_radius;

	if (PX4_ISFINITE(_waypoint_transition_angle)) {
		const float theta = waypoint_transition_angle / 2.f;
		const float min_turning_radius = wheel_base / sinf(max_steer_angle);
		const float acceptance_radius_temp = min_turning_radius / tanf(theta);
		const float acceptance_radius_temp_scaled = acceptance_radius_gain *
				acceptance_radius_temp; // Scale geometric ideal acceptance radius to account for kinematic and dynamic effects
		acceptance_radius = math::constrain<float>(acceptance_radius_temp_scaled, default_acceptance_radius,
				    acceptance_radius_max);
	}

	// Publish updated acceptance radius
	position_controller_status_s pos_ctrl_status{};
	pos_ctrl_status.acceptance_radius = acceptance_radius;
	pos_ctrl_status.timestamp = hrt_absolute_time();
	_position_controller_status_pub.publish(pos_ctrl_status);
	return acceptance_radius;
}

float AckermannAutoMode::arrivalSpeed(const float cruising_speed, const float min_speed, const float acc_rad,
				      const int curr_wp_type, const float waypoint_transition_angle, const float max_yaw_rate)
{
	if (!PX4_ISFINITE(waypoint_transition_angle)
	    || curr_wp_type == position_setpoint_s::SETPOINT_TYPE_LAND
	    || curr_wp_type == position_setpoint_s::SETPOINT_TYPE_IDLE) {
		return 0.f; // Stop at the waypoint

	} else if (_param_ro_speed_red.get() > FLT_EPSILON) {
		const float speed_reduction = math::constrain(_param_ro_speed_red.get() * math::interpolate(
						      M_PI_F - waypoint_transition_angle,
						      0.f, M_PI_F, 0.f, 1.f), 0.f, 1.f);
		return math::constrain(_param_ro_max_thr_speed.get() * (1.f - speed_reduction), min_speed,
				       cruising_speed); // Slow down for cornering
	}

	return cruising_speed; // Fallthrough
}

void AckermannAutoMode::hold()
{
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = 0.f;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);

	surface_vehicle_steering_setpoint_s surface_vehicle_steering_setpoint{};
	surface_vehicle_steering_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_steering_setpoint.normalized_steering_setpoint = 0.f;
	_surface_vehicle_steering_setpoint_pub.publish(surface_vehicle_steering_setpoint);
}

void AckermannAutoMode::guidedCourse()
{
	position_setpoint_triplet_s position_setpoint_triplet{};
	_course_position_setpoint_triplet_sub.copy(&position_setpoint_triplet);
	const position_setpoint_s &current = position_setpoint_triplet.current;

	if (!current.valid || !PX4_ISFINITE(current.course)) {
		return;
	}

	// The speed is owned here rather than by the navigator, which cannot store a speed of zero. Until one is
	// commanded, the rover keeps going at the speed it entered the mode with, forwards only, so entered at rest
	// it does not drive off.
	if (!PX4_ISFINITE(_course_speed)) {
		vehicle_local_position_s vehicle_local_position{};
		_vehicle_local_position_sub.copy(&vehicle_local_position);
		const float heading = vehicle_local_position.heading;
		_course_speed = vehicle_local_position.v_xy_valid && PX4_ISFINITE(heading) ? math::max(vehicle_local_position.vx * cosf(
					heading) + vehicle_local_position.vy * sinf(heading), 0.f) : 0.f;
	}

	// Streamed, so the course is held again after the position controller was reset on a control mode change
	surface_vehicle_course_setpoint_s surface_vehicle_course_setpoint{};
	surface_vehicle_course_setpoint.timestamp = hrt_absolute_time();
	// The navigator publishes the course in [0, 2pi)
	surface_vehicle_course_setpoint.course = matrix::wrap_pi(current.course);
	surface_vehicle_course_setpoint.speed = math::min(_course_speed, _param_ro_speed_lim.get());
	surface_vehicle_course_setpoint.yaw = NAN;
	_surface_vehicle_course_setpoint_pub.publish(surface_vehicle_course_setpoint);
}
