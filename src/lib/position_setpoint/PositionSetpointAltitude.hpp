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
 * @file PositionSetpointAltitude.hpp
 *
 * Setting and checking the altitude of a position setpoint.
 *
 * The altitude (alt) is only valid together with its reference (alt_ref): set it with these setters, and check it
 * with these functions instead of reading alt_ref directly.
 */

#pragma once

#include <px4_platform_common/defines.h>
#include <uORB/topics/position_setpoint.h>

/**
 * Set the AMSL altitude of a setpoint
 */
inline void set_setpoint_altitude_amsl(position_setpoint_s &setpoint, float altitude_amsl)
{
	setpoint.alt = altitude_amsl;
	setpoint.alt_ref = position_setpoint_s::ALT_REF_AMSL;
}

/**
 * Set the altitude of a setpoint above the terrain below the vehicle
 */
inline void set_setpoint_altitude_terrain(position_setpoint_s &setpoint, float altitude_above_terrain)
{
	setpoint.alt = altitude_above_terrain;
	setpoint.alt_ref = position_setpoint_s::ALT_REF_TERRAIN;
}

/**
 * @return true if the setpoint has a valid altitude, in any reference
 */
inline bool setpoint_altitude_is_valid(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref != position_setpoint_s::ALT_REF_UNSET && PX4_ISFINITE(setpoint.alt);
}

/**
 * @return true if the setpoint has a valid AMSL altitude
 */
inline bool setpoint_altitude_is_amsl(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref == position_setpoint_s::ALT_REF_AMSL && PX4_ISFINITE(setpoint.alt);
}

/**
 * @return true if the setpoint has a valid altitude above the terrain
 */
inline bool setpoint_altitude_is_terrain(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref == position_setpoint_s::ALT_REF_TERRAIN && PX4_ISFINITE(setpoint.alt);
}
