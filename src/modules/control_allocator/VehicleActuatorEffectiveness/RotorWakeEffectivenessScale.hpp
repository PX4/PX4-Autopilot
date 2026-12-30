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

#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/hover_thrust_estimate.h>

using namespace time_literals;

/**
 * Effectiveness of the actuators deflecting the wake of a rotor, relative to the one at the trim rotor speed.
 *
 * Their force scales with the wake dynamic pressure, that is with the square of the rotor speed
 * and with the rotor thrust.
 */
class RotorWakeEffectivenessScale : public ModuleParams
{
public:
	/**
	 * @param rotor_index rotor whose wake is deflected, the one of the Motor function (rotor_index + 1)
	 */
	RotorWakeEffectivenessScale(ModuleParams *parent, int rotor_index);
	virtual ~RotorWakeEffectivenessScale() = default;

	/**
	 * @param rotor_speed_trim [rpm] rotor speed at which the scale is 1. With 0, or without ESC telemetry,
	 *        the scale is 1 at the hover thrust instead
	 * @param thrust_setpoint normalized thrust setpoint of the rotor
	 */
	float update(float rotor_speed_trim, float thrust_setpoint);

private:
	void updateParams() override;
	void updateHoverThrust();

	/** @return absolute rotor speed [rpm] from ESC telemetry, NAN if unavailable */
	float getRotorSpeed();

	static constexpr int MAX_NUM_ESCS = sizeof(esc_status_s::esc) / sizeof(esc_status_s::esc[0]);
	static constexpr hrt_abstime kEscTimeout = 1_s;

	// Caps the amplification of the actuator setpoints at 5x when there is little airflow (e.g. idle on the ground)
	static constexpr float kMinScale = 0.2f;

	const int _rotor_index;

	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::Subscription _hover_thrust_estimate_sub{ORB_ID(hover_thrust_estimate)};

	// MPC_THR_HOVER is not part of every build, so it is looked up at runtime
	param_t _param_handle_mpc_thr_hover{PARAM_INVALID};
	float _hover_thrust{0.5f};
};
