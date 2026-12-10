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
 * @file mavlink_commands.hpp
 *
 * MAV_CMDs navigator acknowledges, and the mission items it executes that differ
 * from the command, for mavlink to check on receipt.
 * See mavlink_command_rules.hpp.
 */

#pragma once

#include <modules/mavlink/mavlink_command_rules.hpp>

namespace mavlink_command_rules::navigator
{

inline constexpr CommandRules kCommands[] = {
	Command(MAV_CMD_DO_SET_MISSION_CURRENT).commandOnly()
	.param(1, Number().integer().min(-1))                   // -1: keep the current item
	.param(2, Number().oneOf(MAV_BOOL_FALSE, MAV_BOOL_TRUE)), // reset the jump counters

	Command(MAV_CMD_NAV_TAKEOFF).missionOnly()
	.frames(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT)
	.param(1, Ignored())             // minimum pitch, not used; QGC sets it
	.param(4, Number().optional())   // yaw in degrees
	.param(5, Latitude().optional())
	.param(6, Longitude().optional())
	.param(7, Number().optional()),

	Command(MAV_CMD_NAV_LAND).missionOnly()
	.frames(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT)
	.param(1, Number().optional()) // minimum abort altitude, <= 0 or NaN: MIS_LND_ABRT_ALT
	.param(2, Number().optional().oneOf(PRECISION_LAND_MODE_DISABLED, PRECISION_LAND_MODE_OPPORTUNISTIC,
					    PRECISION_LAND_MODE_REQUIRED))
	.param(4, Number().optional())   // yaw in degrees
	.param(5, Latitude().optional())
	.param(6, Longitude().optional())
	.param(7, Number().optional()),

	Command(MAV_CMD_NAV_RETURN_TO_LAUNCH).missionOnly(),
};

} // namespace mavlink_command_rules::navigator
