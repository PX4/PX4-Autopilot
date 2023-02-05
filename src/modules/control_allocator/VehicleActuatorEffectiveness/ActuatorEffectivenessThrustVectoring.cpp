/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

#include "ActuatorEffectivenessThrustVectoring.hpp"

using namespace matrix;

ActuatorEffectivenessThrustVectoring::ActuatorEffectivenessThrustVectoring(ModuleParams *parent)
	: ModuleParams(parent),
	  _rotors(this, ActuatorEffectivenessRotors::AxisConfiguration::FixedUpwards),
	  _control_surfaces(this)
{
	_param_handle_mpc_thr_hover = param_find("MPC_THR_HOVER");
	updateParams();
}

void ActuatorEffectivenessThrustVectoring::updateParams()
{
	ModuleParams::updateParams();

	float hover_thrust = 0.f;

	if ((_param_handle_mpc_thr_hover != PARAM_INVALID)
	    && (param_get(_param_handle_mpc_thr_hover, &hover_thrust) == PX4_OK)
	    && (hover_thrust > FLT_EPSILON)) {
		_hover_thrust = hover_thrust;
	}
}

bool
ActuatorEffectivenessThrustVectoring::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason external_update)
{
	if (external_update == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
		return false;
	}

	// The vanes provide the torque, the rotor only the thrust
	_rotors.enablePropellerTorque(false);
	const bool rotors_added_successfully = _rotors.addActuators(configuration);
	_rotors.setMotorDirectionBitmasks(_motor_direction_bitmasks);

	_first_control_surface_idx = configuration.num_actuators_matrix[0];
	const bool surfaces_added_successfully = _control_surfaces.addActuators(configuration);

	return (rotors_added_successfully && surfaces_added_successfully);
}

void ActuatorEffectivenessThrustVectoring::updateSetpoint(const matrix::Vector<float, NUM_AXES> &control_sp,
		int matrix_index, ActuatorVector &actuator_sp, const ActuatorVector &actuator_min,
		const ActuatorVector &actuator_max)
{
	// The vanes sit in the rotor wake, so their torque scales with the wake dynamic pressure,
	// that is with the thrust and with the square of the rotor speed.
	// The vane torque coefficients are defined at the trim rotor speed, assumed to be the hover one.
	updateHoverThrust();
	float airflow_scale = -control_sp(ControlAxis::THRUST_Z) / _hover_thrust;

	const float rotor_speed_trim = _param_ca_tvc_rpm_trim.get();
	const float rotor_speed = getRotorSpeed();

	if ((rotor_speed_trim > 0.f) && PX4_ISFINITE(rotor_speed)) {
		airflow_scale = math::sq(rotor_speed / rotor_speed_trim);
	}

	_control_surfaces.applyEffectivenessScale(math::max(airflow_scale, kMinEffectivenessScale),
			_first_control_surface_idx, actuator_sp, _actuator_effectiveness_scale);
}

void ActuatorEffectivenessThrustVectoring::updateHoverThrust()
{
	hover_thrust_estimate_s hover_thrust_estimate;

	if (_hover_thrust_estimate_sub.update(&hover_thrust_estimate) && hover_thrust_estimate.valid
	    && PX4_ISFINITE(hover_thrust_estimate.hover_thrust) && (hover_thrust_estimate.hover_thrust > FLT_EPSILON)) {
		_hover_thrust = hover_thrust_estimate.hover_thrust;
	}
}

float ActuatorEffectivenessThrustVectoring::getRotorSpeed()
{
	esc_status_s esc_status;
	const hrt_abstime now = hrt_absolute_time();

	if (_esc_status_sub.copy(&esc_status) && (now < esc_status.timestamp + kEscTimeout)) {
		for (int esc = 0; esc < math::min((int)esc_status.esc_count, MAX_NUM_ESCS); esc++) {
			const esc_report_s &esc_report = esc_status.esc[esc];
			const bool esc_connected = (esc_status.esc_online_flags & (1 << esc)) || (esc_report.esc_rpm != 0);

			if (esc_connected && (now < esc_report.timestamp + kEscTimeout)) {
				// Some ESCs report a signed speed, others always a positive one
				return fabsf(static_cast<float>(esc_report.esc_rpm));
			}
		}
	}

	return NAN;
}
