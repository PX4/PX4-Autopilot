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

#pragma once

#include "RoverControl.hpp"
#include <lib/sticks/Sticks.hpp>

class RoverSticks : public Sticks
{
public:
	explicit RoverSticks(ModuleParams *parent) : Sticks(parent) {}

	/**
	 * @return Stick inputs per motion axis, call checkAndUpdateStickInputs() before
	 */
	RoverControl::ManualSticks getManualSticks() const
	{
		return RoverControl::mapStickAxes(getRollDeadzone(), getPitchDeadzone(), getYawDeadzone(),
						  getThrottleZeroCenteredDeadzone(), _param_ro_stick_map.get());
	}

	// Tank-style driving: the left vertical stick drives the left wheels, the right vertical stick the right wheels.
	// These ignore RO_STICK_MAP. Call checkAndUpdateStickInputs() before.
	float getTankLeft() const { return getThrottleZeroCenteredDeadzone(); }
	float getTankRight() const { return getPitchDeadzone(); }

private:
	DEFINE_PARAMETERS_CUSTOM_PARENT(Sticks,
					(ParamInt<px4::params::RO_STICK_MAP>) _param_ro_stick_map
				       )
};
