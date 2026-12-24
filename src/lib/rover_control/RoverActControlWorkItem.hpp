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

#include "RoverControllerWorkItem.hpp"

/**
 * @brief Base class for the actuator controller at the bottom of a rover controller cascade.
 *
 * Unlike the other controllers it stays enabled while the rover does not drive, and then publishes the stop outputs
 * itself, so they keep coming at the rate of its trigger whatever the rate of the module that decides to stop.
 */
class RoverActControlWorkItem : public RoverControllerWorkItem
{
public:
	/**
	 * @brief Stop the vehicle on every trigger instead of following the setpoints, e.g. while disarmed.
	 */
	void setStopped(bool stopped) { _stopped = stopped; }

protected:
	using RoverControllerWorkItem::RoverControllerWorkItem;

	/**
	 * @brief Turn the setpoints into actuator outputs.
	 *
	 * @param dt time since the previous run [s]
	 */
	virtual void updateActControl(float dt) = 0;

	/**
	 * @brief Publish the actuator outputs that stop the vehicle.
	 */
	virtual void stopVehicle() = 0;

private:
	void runController(float dt) final { _stopped ? stopVehicle() : updateActControl(dt); }

	bool _stopped{true};
};
