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

#include "RotorAngularMomentum.hpp"

#include <lib/mathlib/mathlib.h>

RotorAngularMomentum::RotorAngularMomentum(ModuleParams *parent)
	: ModuleParams(parent)
{
	for (int i = 0; i < MAX_NUM_ROTORS; i++) {
		char param_name[17];
		snprintf(param_name, sizeof(param_name), "CA_ROTOR%u_KM", i);
		_param_handle_rotor_km[i] = param_find(param_name);
	}

	updateParams();
}

void RotorAngularMomentum::updateParams()
{
	ModuleParams::updateParams();

	for (int i = 0; i < MAX_NUM_ROTORS; i++) {
		float km = 0.f;

		if (_param_handle_rotor_km[i] != PARAM_INVALID) {
			param_get(_param_handle_rotor_km[i], &km);
		}

		// A CCW rotor (KM >= 0) seen from above has its angular momentum pointing up, along -z in FRD
		_rotor_momentum_direction_z[i] = (km < 0.f) ? 1.f : -1.f;
	}
}

float RotorAngularMomentum::update(const hrt_abstime now)
{
	esc_status_s esc_status;

	if (_esc_status_sub.update(&esc_status)) {
		float signed_rotor_speed_sum = 0.f;

		for (int esc = 0; esc < math::min((int)esc_status.esc_count, MAX_NUM_ESCS); esc++) {
			const esc_report_s &esc_report = esc_status.esc[esc];
			const bool esc_connected = (esc_status.esc_online_flags & (1 << esc)) || (esc_report.esc_rpm != 0);

			if (!esc_connected || (now > esc_report.timestamp + kEscTimeout)) {
				continue;
			}

			// ESCs that do not report their function are listed in the rotor order
			int rotor = esc;

			if ((esc_report.actuator_function >= esc_report_s::ACTUATOR_FUNCTION_MOTOR1)
			    && (esc_report.actuator_function <= esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
				rotor = esc_report.actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
			}

			if (rotor < MAX_NUM_ROTORS) {
				// The spin direction comes from the geometry: some ESCs report a signed speed, others always a positive one
				signed_rotor_speed_sum += _rotor_momentum_direction_z[rotor] * fabsf(static_cast<float>(esc_report.esc_rpm));
			}
		}

		_signed_rotor_speed_sum = signed_rotor_speed_sum;
		_esc_status_timestamp = esc_status.timestamp;
	}

	if (now > _esc_status_timestamp + kEscTimeout) {
		_signed_rotor_speed_sum = 0.f;
	}

	return _param_mc_precess_gain.get() * _signed_rotor_speed_sum;
}
