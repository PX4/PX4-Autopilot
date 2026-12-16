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


/**
 * @file RoverSticks.hpp
 *
 * Stick inputs of the rover manual modes, assigned to the rover motion with RO_STICK_MAP and with MAN_DEADZONE applied.
 * Header only, so that modules which link rover_control without a rover module, like commander, do not need
 * the RO_STICK_MAP and MAN_DEADZONE parameters.
 */

/**
 * @file RoverStickYaw.hpp
 *
 * Yaw stick handling of the rover Stabilized mode: shapes the yaw stick into a yaw rate command and holds the heading
 * once that command has decayed to zero, so a rover released out of a fast turn slows down first and does not swing
 * back to the heading it had at the release. Builds on StickYawBase, which the multicopter StickYaw shares, and like
 * the multicopter lets the held heading follow the convergence of the yaw estimate.
 * Header only, so that modules which link rover_control without a rover module do not need the rover parameters.
 */

#pragma once

#include <lib/mathlib/mathlib.h>
#include <lib/stick_yaw/StickYawBase.hpp>
#include <px4_platform_common/module_params.h>

class RoverStickYaw : public ModuleParams, public StickYawBase
{
public:
	explicit RoverStickYaw(ModuleParams *parent) : ModuleParams(parent) { updateParams(); }

	/**
	 * @param yaw_rate_setpoint yaw rate command [rad/s], written
	 * @param yaw_setpoint heading to hold [rad], NAN while turning, kept between calls by the caller, which also moves it
	 * along with heading resets and calls ekfResetHandler()
	 * @param stick_yaw yaw stick with the deadzone applied [-1, 1]
	 * @param yaw current heading [rad]
	 * @param dt time since the last call [s]
	 * @param unaided_yaw heading not aided by the yaw estimate, NAN if not available [rad]; the held heading follows the
	 * yaw estimate while it converges away from it
	 */
	void generateYawSetpoint(float &yaw_rate_setpoint, float &yaw_setpoint, float stick_yaw, float yaw, float dt,
				 float unaided_yaw = NAN)
	{
		if (_reset_pending) {
			// A mode starts without the yaw estimate convergence history of the previous one
			StickYawBase::reset(yaw, unaided_yaw);
			_reset_pending = false;
		}

		const float shaped_stick = math::superexpo<float>(stick_yaw, _param_ro_yaw_expo.get(), _param_ro_yaw_supexpo.get());
		StickYawBase::generateYawSetpoint(yaw_rate_setpoint, yaw_setpoint, shaped_stick, yaw, dt, unaided_yaw);

		if (fabsf(stick_yaw) < FLT_EPSILON && fabsf(yaw_rate_setpoint) < _stopped_yaw_rate) {
			resetYawspeed();
			yaw_rate_setpoint = 0.f;
		}
	}

	void reset()
	{
		resetYawspeed();
		_reset_pending = true;
	}

protected:
	void updateParams() override
	{
		ModuleParams::updateParams();
		const float max_yaw_rate = math::radians(_param_ro_yaw_rate_lim.get());
		setMaxYawspeed(max_yaw_rate);
		_stopped_yaw_rate = kStoppedYawRateRatio * max_yaw_rate;
		setTimeConstant(_param_ro_yaw_stick_tau.get());
	}

private:
	// Fraction of RO_YAW_RATE_LIM below which the turn counts as stopped after the stick is released
	static constexpr float kStoppedYawRateRatio = 0.01f;

	bool _reset_pending{true};
	float _stopped_yaw_rate{0.f}; // [rad/s]

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::RO_YAW_RATE_LIM>)  _param_ro_yaw_rate_lim,
		(ParamFloat<px4::params::RO_YAW_EXPO>)      _param_ro_yaw_expo,
		(ParamFloat<px4::params::RO_YAW_SUPEXPO>)   _param_ro_yaw_supexpo,
		(ParamFloat<px4::params::RO_YAW_STICK_TAU>) _param_ro_yaw_stick_tau
	)
};
