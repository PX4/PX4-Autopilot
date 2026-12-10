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
 * MAV_CMDs commander acknowledges, for mavlink to check on receipt.
 * Commander may only switch the mode and leave the rest to another module, e.g. navigator,
 * so the rules cover what that module reads too.
 * See mavlink_command_rules.hpp.
 */

#pragma once

#include <modules/mavlink/mavlink_command_rules.hpp>

namespace mavlink_command_rules::commander
{

inline constexpr CommandRules kCommands[] = {
	// Mode, main and sub mode are each taken as a uint8_t.
	Command(MAV_CMD_DO_SET_MODE).commandOnly()
	.param(1, Number().integer().range(0, 255))  // MAV_MODE_FLAG
	.param(2, Number().integer().range(0, 255))  // PX4_CUSTOM_MAIN_MODE
	.param(3, Number().integer().range(0, 255)), // PX4_CUSTOM_SUB_MODE

	// Applied by navigator. The altitude is taken as AMSL, so the global frame is the only one that is not misread.
	Command(MAV_CMD_DO_REPOSITION).commandOnly()
	.frames(MAV_FRAME_GLOBAL)
	.param(1, Number().optional())                                   // ground speed, <= 0 or NaN: default
	.param(2, Number().bitmask(MAV_DO_REPOSITION_FLAGS_CHANGE_MODE)) // RELATIVE_YAW is not supported
	.param(3, Ignored())                                             // loiter radius, not supported
	.param(4, Number().optional())                                   // yaw, NaN: unchanged
	.param(5, Latitude().optional())                                 // NaN: keep the position
	.param(6, Longitude().optional())
	.param(7, Number().optional()),                                  // NaN: keep the altitude

	// Applied by navigator. The altitude is taken as AMSL, so a frame in param2 other than the global one would be misread.
	Command(MAV_CMD_DO_CHANGE_ALTITUDE).commandOnly()
	.param(1, Number().optional()) // NaN: keep the altitude
	.param(2, Number().oneOf(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_INT)),

	// Applied by the orbit flight task (multicopter) or navigator (fixed-wing, which only uses the radius and center).
	// The altitude is taken as AMSL. Param4, the number of orbits, is not supported: only 0 (forever) or NaN pass.
	Command(MAV_CMD_DO_ORBIT).commandOnly()
	.frames(MAV_FRAME_GLOBAL)
	.param(1, Number().optional()) // radius, the sign is the direction; NaN: default
	.param(2, Number().optional()) // velocity; NaN: default
	.param(3, Number().optional().oneOf(ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TO_CIRCLE_CENTER,
					    ORBIT_YAW_BEHAVIOUR_HOLD_INITIAL_HEADING, ORBIT_YAW_BEHAVIOUR_UNCONTROLLED,
					    ORBIT_YAW_BEHAVIOUR_HOLD_FRONT_TANGENT_TO_CIRCLE, ORBIT_YAW_BEHAVIOUR_RC_CONTROLLED,
					    ORBIT_YAW_BEHAVIOUR_UNCHANGED))
	.param(5, Latitude().optional()) // NaN: the current position
	.param(6, Longitude().optional())
	.param(7, Number().optional()),  // NaN: the current altitude

	// Applied by navigator. The altitude is taken as AMSL. As a mission item, navigator declares it.
	Command(MAV_CMD_NAV_TAKEOFF).commandOnly()
	.frames(MAV_FRAME_GLOBAL)
	.param(1, Ignored())             // minimum pitch, not used; QGC sends -1 for multicopters
	.param(4, Number().optional())   // yaw in degrees, the course after the climbout for fixed-wing
	.param(5, Latitude().optional()) // NaN or 0: the current position
	.param(6, Longitude().optional())
	.param(7, Number().optional()),

	// Applied by navigator. Lands at the current position, without precision landing: a location (params 5, 6)
	// or a precision landing mode (param 2) would be ignored, so they must be unset.
	// As a mission item, navigator declares it.
	Command(MAV_CMD_NAV_LAND).commandOnly()
	.param(1, Ignored())  // minimum abort altitude, not used
	.param(4, Ignored())  // yaw, not used: the current yaw is kept
	.param(7, Ignored()), // landing altitude, not used: the vehicle descends until it detects the ground

	// Applied by navigator. As a mission item, navigator declares it.
	Command(MAV_CMD_NAV_RETURN_TO_LAUNCH).commandOnly(),

	// Also as a mission item, which navigator passes on.
	Command(MAV_CMD_COMPONENT_ARM_DISARM)
	.param(1, Number().oneOf(MAV_BOOL_FALSE, MAV_BOOL_TRUE)) // 0: disarm, 1: arm
	.param(2, Number().optional()),                          // 21196: force, any other value: not forced
};

} // namespace mavlink_command_rules::commander
