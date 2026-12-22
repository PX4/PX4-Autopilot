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

#include "RotorWakeEffectivenessScale.hpp"

#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

RotorWakeEffectivenessScale::RotorWakeEffectivenessScale(ModuleParams *parent, int rotor_index)
	: ModuleParams(parent),
	  _rotor_index(rotor_index)
{
	_param_handle_mpc_thr_hover = param_find("MPC_THR_HOVER");
	updateParams();
}

void RotorWakeEffectivenessScale::updateParams()
{
	ModuleParams::updateParams();

	float hover_thrust = 0.f;

	if ((_param_handle_mpc_thr_hover != PARAM_INVALID)
	    && (param_get(_param_handle_mpc_thr_hover, &hover_thrust) == PX4_OK)
	    && (hover_thrust > FLT_EPSILON)) {
		_hover_thrust = hover_thrust;
	}
}

float RotorWakeEffectivenessScale::update(const float rotor_speed_trim, const float thrust_setpoint)
{
	updateHoverThrust();
	float scale = thrust_setpoint / _hover_thrust;

	const float rotor_speed = getRotorSpeed();

	if ((rotor_speed_trim > 0.f) && PX4_ISFINITE(rotor_speed)) {
		scale = math::sq(rotor_speed / rotor_speed_trim);
	}

	return math::max(scale, kMinScale);
}

void RotorWakeEffectivenessScale::updateHoverThrust()
{
	hover_thrust_estimate_s hover_thrust_estimate;

	if (_hover_thrust_estimate_sub.update(&hover_thrust_estimate) && hover_thrust_estimate.valid
	    && PX4_ISFINITE(hover_thrust_estimate.hover_thrust) && (hover_thrust_estimate.hover_thrust > FLT_EPSILON)) {
		_hover_thrust = hover_thrust_estimate.hover_thrust;
	}
}

float RotorWakeEffectivenessScale::getRotorSpeed()
{
	esc_status_s esc_status;
	const hrt_abstime now = hrt_absolute_time();

	if (_esc_status_sub.copy(&esc_status) && (now < esc_status.timestamp + kEscTimeout)) {
		for (int esc = 0; esc < math::min((int)esc_status.esc_count, MAX_NUM_ESCS); esc++) {
			const esc_report_s &esc_report = esc_status.esc[esc];
			const bool esc_connected = (esc_status.esc_online_flags & (1 << esc)) || (esc_report.esc_rpm != 0);

			// ESCs that do not report their function are listed in the rotor order
			int rotor = esc;

			if ((esc_report.actuator_function >= esc_report_s::ACTUATOR_FUNCTION_MOTOR1)
			    && (esc_report.actuator_function <= esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
				rotor = esc_report.actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
			}

			if (esc_connected && (rotor == _rotor_index) && (now < esc_report.timestamp + kEscTimeout)) {
				// Some ESCs report a signed speed, others always a positive one
				return fabsf(static_cast<float>(esc_report.esc_rpm));
			}
		}
	}

	return NAN;
}
