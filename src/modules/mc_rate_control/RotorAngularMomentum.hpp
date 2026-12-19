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

#pragma once

#include <drivers/drv_hrt.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/esc_status.h>

using namespace time_literals;

/**
 * Angular momentum of the rotors, assumed aligned with the body z axis, from the rotor speeds of the ESC telemetry.
 */
class RotorAngularMomentum : public ModuleParams
{
public:
	RotorAngularMomentum(ModuleParams *parent);
	virtual ~RotorAngularMomentum() = default;

	/**
	 * @return FRD z component, in normalized torque times seconds
	 */
	float update(hrt_abstime now);

private:
	void updateParams() override;

	static constexpr int MAX_NUM_ESCS = sizeof(esc_status_s::esc) / sizeof(esc_status_s::esc[0]);
	static constexpr int MAX_NUM_ROTORS = esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX - esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + 1;
	static constexpr hrt_abstime kEscTimeout = 1_s;

	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};

	param_t _param_handle_rotor_km[MAX_NUM_ROTORS];
	float _rotor_momentum_direction_z[MAX_NUM_ROTORS] {};
	float _signed_rotor_speed_sum{0.f}; ///< [rpm] sum of the rotor speeds, signed by their angular momentum direction
	hrt_abstime _esc_status_timestamp{0};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MC_PRECESS_GAIN>) _param_mc_precess_gain
	)
};
