/****************************************************************************
 *
 *   Copyright (c) 2020-2026 PX4 Development Team. All rights reserved.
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
 * @file Sticks.hpp
 *
 * Library abstracting stick input from manual_control_setpoint
 *
 * @author Matthias Grob <maetugr@gmail.com>
 */

#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module_params.h>
#include <lib/mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/failsafe_flags.h>

class Sticks : public ModuleParams
{
public:
	Sticks(ModuleParams *parent);
	~Sticks() = default;

	// Checks for updated manual control input & updates internal values
	bool checkAndUpdateStickInputs();

	bool isAvailable() { return _input_available; };

	// Helper functions to get stick values more intuitively
	float getRoll() const { return _positions(0); }
	float getPitch() const { return _positions(1); }
	float getYaw() const { return _positions(2); }
	float getThrottleZeroCentered() const { return _positions(3); }

	float getRollExpo(float expo = .6f) const { return expoDeadzone(getRoll(), expo, _param_man_deadzone.get()); }
	float getPitchExpo(float expo = .6f) const { return expoDeadzone(getPitch(), expo, _param_man_deadzone.get()); }
	float getYawExpo(float expo = .6f) const { return expoDeadzone(getYaw(), expo, _param_man_deadzone.get()); }
	float getThrottleZeroCenteredExpo(float expo = .6f) const { return expoDeadzone(getThrottleZeroCentered(), expo, _param_man_deadzone.get()); }

	float getRollDeadzone() const { return math::deadzone(getRoll(), _param_man_deadzone.get()); }
	float getPitchDeadzone() const { return math::deadzone(getPitch(), _param_man_deadzone.get()); }
	float getYawDeadzone() const { return math::deadzone(getYaw(), _param_man_deadzone.get()); }
	float getThrottleZeroCenteredDeadzone() const { return math::deadzone(getThrottleZeroCentered(), _param_man_deadzone.get()); }

	static float expoDeadzone(float value, float expo, float deadzone);

	const matrix::Vector2f getPitchRoll() { return {getPitch(), getRoll()}; }
	const matrix::Vector2f getPitchRollExpo() { return {getPitchExpo(), getRollExpo()}; }

	// Raw aux channel values, may contain NaN for channels that are not mapped/present
	const matrix::Vector<float, 6> &getAuxRaw() const { return _aux_positions; }

	// Sanitized aux channel value (0-based index), NaN/non-finite is reported as 0.f
	float getAux(int idx) const { return PX4_ISFINITE(_aux_positions(idx)) ? _aux_positions(idx) : 0.f; }

	/**
	 * Pick a single aux channel value directly out of a manual_control_setpoint message
	 * @param manual_control_setpoint message to read from
	 * @param channel 1-based aux channel number (1-6), matching RC_MAP_AUXn / .auxN naming
	 * @return the raw (possibly NaN) field value, or NaN if channel is out of range
	 */
	static float getAuxValue(const manual_control_setpoint_s &manual_control_setpoint, int channel);

	/**
	 * Limit the the horizontal input from a square shaped joystick gimbal to a unit circle
	 * @param v Vector containing x, y, z axis of the joystick gimbal. x, y get adjusted
	 */
	static void limitStickUnitLengthXY(matrix::Vector2f &v);

	/**
	 * Rotate horizontal component of joystick input into the vehicle body orientation
	 * @param v Vector containing x, y, z axis of the joystick input.
	 * @param yaw Current vehicle yaw heading
	 * @param yaw_setpoint Current yaw setpoint if it's locked else NAN
	 */
	static void rotateIntoHeadingFrameXY(matrix::Vector2f &v, const float yaw, const float yaw_setpoint);

private:
	bool _input_available{false};
	matrix::Vector4f _positions; ///< unmodified manual stick inputs roll, pitch, yaw ,throttle

	matrix::Vector<float, 6> _aux_positions;

	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _failsafe_flags_sub{ORB_ID(failsafe_flags)};

	// Custom parent so that vehicle specific stick classes can add their own parameters
	DEFINE_PARAMETERS_CUSTOM_PARENT(ModuleParams,
					(ParamFloat<px4::params::MAN_DEADZONE>) _param_man_deadzone
				       )
};
