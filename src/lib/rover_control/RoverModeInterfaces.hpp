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
 * @file RoverModeInterfaces.hpp
 *
 * The drive modes RoverModule switches between. Each rover type implements them with its own setpoint generation.
 * RoverModule never owns or deletes a mode, so the destructors are protected and not virtual.
 */

#pragma once

class RoverManualModeInterface
{
public:
	virtual void manual() = 0;
	virtual void manualParking() = 0;
	virtual void acro() = 0;
	virtual void stab() = 0;
	virtual void position() = 0;

	/**
	 * @brief Forget the mode state, so the next entry into a manual mode starts fresh.
	 */
	virtual void reset() = 0;

protected:
	~RoverManualModeInterface() = default;
};

class RoverAutoModeInterface
{
public:
	/**
	 * @brief Follow the navigator setpoints in Mission, Hold, Return and Land.
	 */
	virtual void autoControl() = 0;
	virtual void guidedCourse() = 0;

	/**
	 * @param speed speed of Guided Course from DO_CHANGE_SPEED [m/s]
	 */
	virtual void setCourseSpeed(float speed) = 0;

	/**
	 * @brief Forget the mode state, e.g. the Guided Course speed, so the next entry starts fresh.
	 */
	virtual void reset() = 0;

protected:
	~RoverAutoModeInterface() = default;
};

class RoverOffboardModeInterface
{
public:
	virtual void offboardControl() = 0;

protected:
	~RoverOffboardModeInterface() = default;
};
