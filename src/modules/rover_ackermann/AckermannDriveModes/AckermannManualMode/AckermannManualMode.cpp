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
	_sticks.checkAndUpdateStickInputs();
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();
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
	_sticks.checkAndUpdateStickInputs();
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();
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
	_sticks.checkAndUpdateStickInputs();
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();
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

void AckermannManualMode::stab(const float dt)
{
	if (_vehicle_attitude_sub.updated()) {
		vehicle_attitude_s vehicle_attitude{};
		_vehicle_attitude_sub.copy(&vehicle_attitude);
		_vehicle_attitude_quaternion = matrix::Quatf(vehicle_attitude.q);
		_vehicle_yaw = matrix::Eulerf(_vehicle_attitude_quaternion).psi();
	}

	updateLocalPosition();

	_sticks.checkAndUpdateStickInputs();
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();
	surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
	surface_vehicle_thrust_setpoint.timestamp = hrt_absolute_time();
	surface_vehicle_thrust_setpoint.x = sticks.forward;
	surface_vehicle_thrust_setpoint.y = 0.f;
	_surface_vehicle_thrust_setpoint_pub.publish(surface_vehicle_thrust_setpoint);

	// The turn direction follows the driving direction, and a rover at rest cannot turn
	float yaw_rate_setpoint{0.f};
	_stick_yaw.generateYawSetpoint(yaw_rate_setpoint, _stab_yaw_setpoint, matrix::sign(sticks.forward) * sticks.yaw, _vehicle_yaw, dt,
				       matrix::wrap_pi(_vehicle_yaw - _unaided_heading_offset));

	if (!PX4_ISFINITE(_stab_yaw_setpoint)) {
		// Rate control, also while the turn slows down after the stick is released
		surface_vehicle_rate_setpoint_s surface_vehicle_rate_setpoint{};
		surface_vehicle_rate_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_rate_setpoint.yaw_rate_setpoint = yaw_rate_setpoint;
		_surface_vehicle_rate_setpoint_pub.publish(surface_vehicle_rate_setpoint);

		// Set uncontrolled setpoint invalid
		surface_vehicle_attitude_setpoint_s surface_vehicle_attitude_setpoint{};
		surface_vehicle_attitude_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_attitude_setpoint.yaw_setpoint = NAN;
		_surface_vehicle_attitude_setpoint_pub.publish(surface_vehicle_attitude_setpoint);

	} else { // Heading control
		surface_vehicle_attitude_setpoint_s surface_vehicle_attitude_setpoint{};
		surface_vehicle_attitude_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_attitude_setpoint.yaw_setpoint = _stab_yaw_setpoint;
		_surface_vehicle_attitude_setpoint_pub.publish(surface_vehicle_attitude_setpoint);
	}
}

void AckermannManualMode::position(const float dt)
{
	if (_vehicle_attitude_sub.updated()) {
		vehicle_attitude_s vehicle_attitude{};
		_vehicle_attitude_sub.copy(&vehicle_attitude);
		_vehicle_attitude_quaternion = matrix::Quatf(vehicle_attitude.q);
		_vehicle_yaw = matrix::Eulerf(_vehicle_attitude_quaternion).psi();
	}

	updateLocalPosition();

	_sticks.checkAndUpdateStickInputs();
	const RoverControl::ManualSticks sticks = _sticks.getManualSticks();

	const float speed_setpoint = math::interpolate<float>(sticks.forward,
				     -1.f, 1.f, -_param_ro_speed_lim.get(), _param_ro_speed_lim.get());

	// The turn direction follows the driving direction, and a rover at rest cannot turn
	float yaw_rate_setpoint{0.f};
	_stick_yaw.generateYawSetpoint(yaw_rate_setpoint, _pos_ctl_yaw, matrix::sign(sticks.forward) * sticks.yaw, _vehicle_yaw, dt,
				       matrix::wrap_pi(_vehicle_yaw - _unaided_heading_offset));

	// Rate control while turning, while the turn slows down after the stick is released and while stopped
	if (!PX4_ISFINITE(_pos_ctl_yaw) || fabsf(speed_setpoint) < FLT_EPSILON) {
		// Start a new desired track with the heading held once driving
		_pos_ctl_yaw = NAN;
		_pos_ctl_start_position_ned = Vector2f(NAN, NAN);

		// Speed control
		surface_vehicle_speed_setpoint_s surface_vehicle_speed_setpoint{};
		surface_vehicle_speed_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_speed_setpoint.x = speed_setpoint;
		_surface_vehicle_speed_setpoint_pub.publish(surface_vehicle_speed_setpoint);

		// Rate control
		surface_vehicle_rate_setpoint_s surface_vehicle_rate_setpoint{};
		surface_vehicle_rate_setpoint.timestamp = hrt_absolute_time();
		surface_vehicle_rate_setpoint.yaw_rate_setpoint = yaw_rate_setpoint;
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
		if (!PX4_ISFINITE(_pos_ctl_start_position_ned(0))) {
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

void AckermannManualMode::updateLocalPosition()
{
	if (_vehicle_local_position_sub.updated()) {
		vehicle_local_position_s vehicle_local_position{};
		_vehicle_local_position_sub.copy(&vehicle_local_position);

		if (!_global_ned_proj_ref.isInitialized()
		    || (_global_ned_proj_ref.getProjectionReferenceTimestamp() != vehicle_local_position.ref_timestamp)) {
			_global_ned_proj_ref.initReference(vehicle_local_position.ref_lat, vehicle_local_position.ref_lon,
							   vehicle_local_position.ref_timestamp);
		}

		_curr_pos_ned = Vector2f(vehicle_local_position.x, vehicle_local_position.y);

		// The yaw comes from vehicle_attitude. Taking the offset of the unaided heading within one estimator sample
		// keeps the sample offset of the two topics during a turn from looking like a converging yaw estimate.
		_unaided_heading_offset = vehicle_local_position.heading - vehicle_local_position.unaided_heading;

		if (vehicle_local_position.heading_reset_counter != _heading_reset_counter) {
			_heading_reset_counter = vehicle_local_position.heading_reset_counter;

			// Move the held heading along with the reset, so the rover does not turn back to the heading before it
			if (PX4_ISFINITE(_stab_yaw_setpoint)) {
				_stab_yaw_setpoint = matrix::wrap_pi(_stab_yaw_setpoint + vehicle_local_position.delta_heading);
			}

			if (PX4_ISFINITE(_pos_ctl_yaw)) {
				_pos_ctl_yaw = matrix::wrap_pi(_pos_ctl_yaw + vehicle_local_position.delta_heading);
			}

			_stick_yaw.ekfResetHandler(vehicle_local_position.delta_heading);
		}
	}
}

void AckermannManualMode::reset()
{
	_stab_yaw_setpoint = NAN;
	_stick_yaw.reset();
	_pos_ctl_yaw = NAN;
	_pos_ctl_start_position_ned = Vector2f(NAN, NAN);
	_curr_pos_ned = Vector2f(NAN, NAN);
}
