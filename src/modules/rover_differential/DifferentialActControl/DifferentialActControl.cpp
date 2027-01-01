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

#include "DifferentialActControl.hpp"

using namespace time_literals;

DifferentialActControl::DifferentialActControl(ModuleParams *parent) :
	ModuleParams(parent),
	RoverControllerWorkItem("rover_differential_act_control", ORB_ID(vehicle_angular_velocity))
{
	// Paced by the gyro like the rate controller, so actuator setpoints are published every cycle,
	// also when no new steering setpoint arrives (e.g. the cycle after a mode change resets the rate controller)
	updateParams();
}

void DifferentialActControl::updateParams()
{
	ModuleParams::updateParams();

	if (_param_ro_accel_lim.get() > FLT_EPSILON && _param_ro_max_thr_speed.get() > FLT_EPSILON) {
		_adjusted_throttle_setpoint.setSlewRate(_param_ro_accel_lim.get() / _param_ro_max_thr_speed.get());
	}
}

void DifferentialActControl::updateActControl()
{
	const hrt_abstime timestamp_prev = _timestamp;
	_timestamp = hrt_absolute_time();
	const float dt = math::constrain(_timestamp - timestamp_prev, 1_ms, 10_ms) * 1e-6f;

	// Motor control
	if (_surface_vehicle_thrust_setpoint_sub.updated()) {
		surface_vehicle_thrust_setpoint_s surface_vehicle_thrust_setpoint{};
		_surface_vehicle_thrust_setpoint_sub.copy(&surface_vehicle_thrust_setpoint);
		_throttle_setpoint = surface_vehicle_thrust_setpoint.x;
	}

	if (_surface_vehicle_steering_setpoint_sub.updated()) {
		surface_vehicle_steering_setpoint_s surface_vehicle_steering_setpoint{};
		_surface_vehicle_steering_setpoint_sub.copy(&surface_vehicle_steering_setpoint);
		_speed_diff_setpoint = surface_vehicle_steering_setpoint.normalized_steering_setpoint;
	}

	// Stop until the active mode publishes the first setpoints, e.g. right after an external mode started
	if (!(PX4_ISFINITE(_throttle_setpoint) && PX4_ISFINITE(_speed_diff_setpoint))) {
		stopVehicle();
		return;
	}

	{
		actuator_motors_s actuator_motors_sub{};
		_actuator_motors_sub.copy(&actuator_motors_sub);
		const float current_throttle = (actuator_motors_sub.control[0] + actuator_motors_sub.control[1]) / 2.f;
		const float adjusted_throttle_setpoint = RoverControl::throttleControl(_adjusted_throttle_setpoint,
				_throttle_setpoint, current_throttle, _param_ro_accel_lim.get(),
				_param_ro_decel_lim.get(), _param_ro_max_thr_speed.get(), dt);
		actuator_motors_s actuator_motors{};
		actuator_motors.reversible_flags = _param_ca_r_rev.get();
		const Vector2f right_left = computeInverseKinematics(adjusted_throttle_setpoint, _speed_diff_setpoint);

		// Odd motor numbers are on the right side, even ones on the left, so each motor can have its own number
		for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
			actuator_motors.control[i] = right_left(i % 2);
		}

		actuator_motors.timestamp = _timestamp;
		_actuator_motors_pub.publish(actuator_motors);

	}

}

Vector2f DifferentialActControl::computeInverseKinematics(float throttle, const float speed_diff_normalized)
{
	float max_motor_command = fabsf(throttle) + fabsf(speed_diff_normalized);

	if (max_motor_command > 1.0f) { // Prioritize yaw rate if a normalized motor command exceeds limit of 1
		float excess = fabsf(max_motor_command - 1.0f);
		throttle -= sign(throttle) * excess;
	}

	// Calculate the left and right wheel speeds
	return Vector2f(throttle - speed_diff_normalized,
			throttle + speed_diff_normalized);
}

void DifferentialActControl::stopVehicle()
{
	_timestamp = hrt_absolute_time();
	actuator_motors_s actuator_motors{};
	actuator_motors.reversible_flags = _param_ca_r_rev.get();
	actuator_motors.control[0] = 0.f;
	actuator_motors.control[1] = 0.f;
	actuator_motors.timestamp = _timestamp;
	_actuator_motors_pub.publish(actuator_motors);
}

void DifferentialActControl::reset()
{
	_throttle_setpoint = NAN;
	_speed_diff_setpoint = NAN;

	// Drop setpoints published while the controller was idle, they belong to an earlier mode
	surface_vehicle_thrust_setpoint_s stale_thrust_setpoint{};
	_surface_vehicle_thrust_setpoint_sub.update(&stale_thrust_setpoint);
	surface_vehicle_steering_setpoint_s stale_steering_setpoint{};
	_surface_vehicle_steering_setpoint_sub.update(&stale_steering_setpoint);
}
