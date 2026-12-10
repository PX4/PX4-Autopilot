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

#include "AckermannManualMode.hpp"

using namespace time_literals;

AckermannManualMode::AckermannManualMode(ModuleParams *parent) : ModuleParams(parent)
{
	updateParams();
	_surface_vehicle_thrust_setpoint_pub.advertise();
	_surface_vehicle_steering_setpoint_pub.advertise();
	_surface_vehicle_rate_setpoint_pub.advertise();
	_surface_vehicle_attitude_setpoint_pub.advertise();
	_surface_vehicle_speed_setpoint_pub.advertise();
	_surface_vehicle_position_setpoint_pub.advertise();
}

void AckermannManualMode::updateParams()
{
	ModuleParams::updateParams();
	_max_yaw_rate = _param_ro_yaw_rate_lim.get() * M_DEG_TO_RAD_F;
}

void AckermannManualMode::manual()
{
	manual_control_setpoint_s manual_control_setpoint{};
	_manual_control_setpoint_sub.copy(&manual_control_setpoint);
	const RoverControl::ManualSticks sticks = RoverControl::mapSticks(manual_control_setpoint,
			_param_ro_stick_map.get());
	surface_vehicle_steering_setpoint_s surface_vehicle_steering_setpoint{};
	surface_vehicle_steering_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_steering_setpoint.normalized_steering_setpoint = sticks.yaw;
	_surface_vehicle_steering_setpoint_pub.publish(surface_vehicle_steering_setpoint);
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = sticks.forward;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);
}

void AckermannManualMode::manualParking()
{
	manual_control_setpoint_s manual_control_setpoint{};
	_manual_control_setpoint_sub.copy(&manual_control_setpoint);
	const RoverControl::ManualSticks sticks = RoverControl::mapSticks(manual_control_setpoint,
			_param_ro_stick_map.get());
	surface_vehicle_steering_setpoint_s surface_vehicle_steering_setpoint{};
	surface_vehicle_steering_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_steering_setpoint.normalized_steering_setpoint = sticks.yaw;
	_surface_vehicle_steering_setpoint_pub.publish(surface_vehicle_steering_setpoint);

	const float max_throttle = _param_ro_park_thr_max.get();
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = max_throttle * sticks.forward;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);
}

void AckermannManualMode::acro()
{
	manual_control_setpoint_s manual_control_setpoint{};
	_manual_control_setpoint_sub.copy(&manual_control_setpoint);
	const RoverControl::ManualSticks sticks = RoverControl::mapSticks(manual_control_setpoint,
			_param_ro_stick_map.get());
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = sticks.forward;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);
	surface_vehicle_rate_setpoint_s surface_vehicle_rate_setpoint{};
	surface_vehicle_rate_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_rate_setpoint.yaw_rate_setpoint = matrix::sign(sticks.forward) * _max_yaw_rate *
			math::superexpo<float>
			(sticks.yaw, _param_ro_yaw_expo.get(), _param_ro_yaw_supexpo.get());
	_surface_vehicle_rate_setpoint_pub.publish(surface_vehicle_rate_setpoint);
}

void AckermannManualMode::stab()
{
	if (_vehicle_attitude_sub.updated()) {
		vehicle_attitude_s vehicle_attitude{};
		_vehicle_attitude_sub.copy(&vehicle_attitude);
		_vehicle_attitude_quaternion = matrix::Quatf(vehicle_attitude.q);
		_vehicle_yaw = matrix::Eulerf(_vehicle_attitude_quaternion).psi();
	}

	manual_control_setpoint_s manual_control_setpoint{};
	_manual_control_setpoint_sub.copy(&manual_control_setpoint);
	const RoverControl::ManualSticks sticks = RoverControl::mapSticks(manual_control_setpoint,
			_param_ro_stick_map.get());
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = sticks.forward;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);

	const float yaw_stick = math::deadzone(sticks.yaw, _param_ro_yaw_stick_dz.get());

	if (fabsf(yaw_stick) > FLT_EPSILON
	    || fabsf(surface_vehicle_thrust_setpoint.x) < FLT_EPSILON) {
		_stab_yaw_setpoint = NAN;

		// Rate control
		surface_vehicle_rate_setpoint_s surface_vehicle_rate_setpoint{};
		surface_vehicle_rate_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_rate_setpoint.yaw_rate_setpoint = matrix::sign(sticks.forward) * _max_yaw_rate *
				math::superexpo<float>(yaw_stick, _param_ro_yaw_expo.get(), _param_ro_yaw_supexpo.get());
		_surface_vehicle_rate_setpoint_pub.publish(surface_vehicle_rate_setpoint);

		// Set uncontrolled setpoint invalid
		surface_vehicle_attitude_setpoint_s surface_vehicle_attitude_setpoint{};
		surface_vehicle_attitude_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_attitude_setpoint.yaw_setpoint = NAN;
		_surface_vehicle_attitude_setpoint_pub.publish(surface_vehicle_attitude_setpoint);

	} else { // Heading control
		if (!PX4_ISFINITE(_stab_yaw_setpoint)) {
			_stab_yaw_setpoint = _vehicle_yaw;
		}

		surface_vehicle_attitude_setpoint_s surface_vehicle_attitude_setpoint{};
		surface_vehicle_attitude_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_attitude_setpoint.yaw_setpoint = _stab_yaw_setpoint;
		_surface_vehicle_attitude_setpoint_pub.publish(surface_vehicle_attitude_setpoint);
	}
}

void AckermannManualMode::position()
{
	if (_vehicle_attitude_sub.updated()) {
		vehicle_attitude_s vehicle_attitude{};
		_vehicle_attitude_sub.copy(&vehicle_attitude);
		_vehicle_attitude_quaternion = matrix::Quatf(vehicle_attitude.q);
		_vehicle_yaw = matrix::Eulerf(_vehicle_attitude_quaternion).psi();
	}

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

	manual_control_setpoint_s manual_control_setpoint{};
	_manual_control_setpoint_sub.copy(&manual_control_setpoint);
	const RoverControl::ManualSticks sticks = RoverControl::mapSticks(manual_control_setpoint,
			_param_ro_stick_map.get());

	const float speed_setpoint = math::interpolate<float>(sticks.forward,
				     -1.f, 1.f, -_param_ro_speed_lim.get(), _param_ro_speed_lim.get());

	const float yaw_stick = math::deadzone(sticks.yaw, _param_ro_yaw_stick_dz.get());

	if (fabsf(yaw_stick) > FLT_EPSILON
	    || fabsf(speed_setpoint) < FLT_EPSILON) {
		_pos_ctl_yaw = NAN;

		// Speed control
		surface_vehicle_speed_setpoint_s surface_vehicle_speed_setpoint{};
		surface_vehicle_speed_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_speed_setpoint.x = speed_setpoint;
		_surface_vehicle_speed_setpoint_pub.publish(surface_vehicle_speed_setpoint);

		// Rate control
		surface_vehicle_rate_setpoint_s surface_vehicle_rate_setpoint{};
		surface_vehicle_rate_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_rate_setpoint.yaw_rate_setpoint = matrix::sign(sticks.forward) * _max_yaw_rate *
				math::superexpo<float>(yaw_stick, _param_ro_yaw_expo.get(), _param_ro_yaw_supexpo.get());
		_surface_vehicle_rate_setpoint_pub.publish(surface_vehicle_rate_setpoint);

		// Set uncontrolled setpoints invalid
		surface_vehicle_attitude_setpoint_s surface_vehicle_attitude_setpoint{};
		surface_vehicle_attitude_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_attitude_setpoint.yaw_setpoint = NAN;
		_surface_vehicle_attitude_setpoint_pub.publish(surface_vehicle_attitude_setpoint);

		surface_vehicle_position_setpoint_s surface_vehicle_position_setpoint{};
		surface_vehicle_position_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_position_setpoint.target_ned[0] = NAN;
		surface_vehicle_position_setpoint.target_ned[1] = NAN;
		surface_vehicle_position_setpoint.start_ned[0] = NAN;
		surface_vehicle_position_setpoint.start_ned[1] = NAN;
		surface_vehicle_position_setpoint.arrival_speed = NAN;
		surface_vehicle_position_setpoint.cruising_speed = NAN;
		surface_vehicle_position_setpoint.yaw = NAN;
		_surface_vehicle_position_setpoint_pub.publish(surface_vehicle_position_setpoint);

	} else { // Follow an endless linear desired track
		if (!PX4_ISFINITE(_pos_ctl_yaw)) {
			_pos_ctl_yaw = _vehicle_yaw;
			_pos_ctl_start_position_ned = _curr_pos_ned;
		}

		// The bearing follows the stick: it points backwards when driving in reverse
		const float bearing = speed_setpoint > 0.f ? _pos_ctl_yaw : matrix::wrap_pi(_pos_ctl_yaw + M_PI_F);

		// Hold the linear desired track through the start position: the target is kept beyond the maximum lookahead, so it is never reached
		const Vector2f bearing_direction(cosf(bearing), sinf(bearing));
		const float distance_along_track = fabsf((_curr_pos_ned - _pos_ctl_start_position_ned) * bearing_direction);
		const Vector2f target_ned = _pos_ctl_start_position_ned + (distance_along_track + _param_pp_lookahd_max.get()) *
					    bearing_direction;

		surface_vehicle_position_setpoint_s surface_vehicle_position_setpoint{};
		surface_vehicle_position_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_position_setpoint.target_ned[0] = target_ned(0);
		surface_vehicle_position_setpoint.target_ned[1] = target_ned(1);
		surface_vehicle_position_setpoint.start_ned[0] = _pos_ctl_start_position_ned(0);
		surface_vehicle_position_setpoint.start_ned[1] = _pos_ctl_start_position_ned(1);
		surface_vehicle_position_setpoint.cruising_speed = speed_setpoint;
		// Arriving at the target with the cruising speed keeps the rover from braking for it
		surface_vehicle_position_setpoint.arrival_speed = fabsf(speed_setpoint);
		surface_vehicle_position_setpoint.yaw = NAN;
		_surface_vehicle_position_setpoint_pub.publish(surface_vehicle_position_setpoint);
	}
}

void AckermannManualMode::reset()
{
	_stab_yaw_setpoint = NAN;
	_pos_ctl_yaw = NAN;
	_pos_ctl_start_position_ned = Vector2f(NAN, NAN);
	_curr_pos_ned = Vector2f(NAN, NAN);
}
