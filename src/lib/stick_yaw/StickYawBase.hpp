/****************************************************************************
 *
 *   Copyright (c) 2020-2023 PX4 Development Team. All rights reserved.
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
 * @file StickYawBase.hpp
 * @brief Generate yaw and angular yawspeed setpoints from stick input, without vehicle specific parameters
 * @author Matthias Grob <maetugr@gmail.com>
 */

#pragma once

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <px4_platform_common/defines.h>

// The vehicle specific classes supply the maximum yaw speed and the stick filter time constant from their parameters
class StickYawBase
{
public:
	void reset(float yaw, float unaided_yaw = NAN);

	void resetYawspeed() { _yawspeed_filter.reset(0.f); }
	void ekfResetHandler(float delta_yaw);
	/**
	 * @param yawspeed_setpoint filtered yaw speed command [rad/s], written
	 * @param yaw_setpoint locked heading [rad], NAN while turning, kept between calls by the caller
	 * @param stick_yaw yaw stick [-1, 1]
	 * @param yaw current heading [rad]
	 * @param deltatime time since the last call [s]
	 * @param unaided_yaw heading not aided by the yaw estimate, NAN if not available [rad]
	 *
	 * Uses the values of setMaxYawspeed() and setTimeConstant(), which the vehicle specific classes set from their parameters.
	 */
	void generateYawSetpoint(float &yawspeed_setpoint, float &yaw_setpoint, float stick_yaw, float yaw, float deltatime,
				 float unaided_yaw);
	void setYawspeedConstraint(float yawspeed) { _yawspeed_constraint = yawspeed; };
	void setTimeConstant(float time_constant) {_time_constant = time_constant;};
	void setMaxYawspeed(float max_yaw_speed) {_max_yawspeed = max_yaw_speed;};

private:
	AlphaFilter<float> _yawspeed_filter;

	float _yaw_error_ref{0.f};
	float _yaw_correction{0.f};
	bool _yaw_estimate_converging{false};
	bool _unaided_yaw_was_invalid{false};
	AlphaFilter<float> _yaw_error_lpf{_kYawErrorTimeConstant}; ///< used to create a high-pass filter
	static constexpr float _kYawErrorTimeConstant{1.f}; ///< time constant of the high-pass filter used to detect yaw convergence
	static constexpr float _kYawErrorChangeThreshold{radians(1.f)}; ///< we consider the yaw estimate as "converging" when above this threshold

	bool updateYawCorrection(float yaw, float unaided_yaw, float deltatime);

	/**
	 * Lock yaw when not currently turning
	 * When applying a yawspeed the vehicle is turning, when the speed is
	 * set to zero the vehicle needs to slow down and then lock at the yaw
	 * it stops at to not drift over time.
	 * @param yawspeed current yaw rotational rate state
	 * @param yaw current yaw rotational rate state
	 * @param yawspeed_setpoint rotation rate at which to turn around yaw axis
	 * @param yaw current yaw setpoint which then will be overwritten by the return value
	 * @return yaw setpoint to execute to have a yaw lock at the correct moment in time
	 */
	float updateYawLock(float yaw, float yawspeed_setpoint, float yaw_setpoint, float yaw_correction_prev) const;

	float _yawspeed_constraint{INFINITY};
	float _time_constant{0.08f};
	float _max_yawspeed{0.f}; // [rad/s] the yaw stick commands no yaw until a vehicle class sets its limit

};
