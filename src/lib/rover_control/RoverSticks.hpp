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
 * Stick inputs of the rover manual modes, read through the Sticks library so that MAN_DEADZONE applies.
 * Kept apart from RoverControl.hpp, which is also used by modules that do not build the MAN_DEADZONE parameter.
 */

#pragma once

#include "RoverControl.hpp"
#include <lib/sticks/Sticks.hpp>

namespace RoverControl
{
// An expo of 0 keeps the stick curve linear, so the Sticks getters only apply MAN_DEADZONE
static constexpr float kLinearStickCurve = 0.f;

/**
 * Assigns the stick inputs to forward, lateral and yaw motion, with MAN_DEADZONE applied to every stick.
 * @param sticks Stick inputs, updated with Sticks::checkAndUpdateStickInputs() beforehand
 * @param stick_map Selected mapping (RO_STICK_MAP), unknown values use StickMapping::Mode3
 * @return Stick inputs per motion axis
 */
inline ManualSticks mapSticks(const Sticks &sticks, int32_t stick_map)
{
	return mapStickAxes(sticks.getRollExpo(kLinearStickCurve), sticks.getPitchExpo(kLinearStickCurve),
			    sticks.getYawExpo(kLinearStickCurve), sticks.getThrottleZeroCenteredExpo(kLinearStickCurve), stick_map);
}

/**
 * Vertical stick inputs for tank-style driving: the left stick drives the left wheels, the right stick the right wheels.
 */
struct TankSticks {
	float left; ///< [-1, 1]
	float right; ///< [-1, 1]
};

/**
 * Reads the vertical sticks for tank-style driving, with MAN_DEADZONE applied.
 * @param sticks Stick inputs, updated with Sticks::checkAndUpdateStickInputs() beforehand
 * @return Left and right vertical stick inputs
 */
inline TankSticks tankSticks(const Sticks &sticks)
{
	return {sticks.getThrottleZeroCenteredExpo(kLinearStickCurve), sticks.getPitchExpo(kLinearStickCurve)};
}

} // namespace RoverControl
