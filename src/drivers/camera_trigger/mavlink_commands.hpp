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
 * MAV_CMDs camera_trigger acknowledges, as commands and as mission items,
 * for mavlink to check on receipt.
 * See mavlink_command_rules.hpp.
 */

#pragma once

#include <modules/mavlink/mavlink_command_rules.hpp>

namespace mavlink_command_rules::camera_trigger
{

/** Target camera ID: 0 all cameras, 1 to 6 cameras on the autopilot, 7 to 255 MAVLink camera components. */
constexpr ParamRule CameraId() { return Number().optional().integer().range(0, 255); }

inline constexpr CommandRules kCommands[] = {
	Command(MAV_CMD_DO_DIGICAM_CONTROL)
	.param(5, Number().optional().oneOf(0, 1))  // shoot once
	.param(7, Number().optional().oneOf(0, 1)), // test shot: not counted, not forwarded for geotagging

	Command(MAV_CMD_DO_SET_CAM_TRIGG_DIST)
	.param(1, Number().min(-1))           // distance in m, 0: pause, -1: disable
	.param(2, Number().optional().min(-1)) // shutter integration time in ms, -1 or 0: unchanged
	.param(3, Number().optional().oneOf(MAV_BOOL_FALSE, MAV_BOOL_TRUE)) // trigger once immediately
	.param(4, CameraId()),

	Command(MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL)
	.param(1, Number().optional().min(-1)) // trigger interval in ms, -1 or 0: unchanged
	.param(2, Number().optional().min(-1)) // shutter integration time in ms, -1 or 0: unchanged
	.param(3, CameraId()),

	Command(MAV_CMD_DO_TRIGGER_CONTROL)
	.param(1, Number().optional().integer().range(-1, 1)) // 1: enable, 0: disable, -1: unchanged
	.param(2, Number().optional().integer().range(-1, 1)) // 1: reset the trigger sequence
	.param(3, Number().optional().integer().range(-1, 1)) // 1: pause, 0: resume, -1: unchanged
	.param(4, CameraId()),

	Command(MAV_CMD_OBLIQUE_SURVEY)
	.param(1, Number().min(-1))                      // distance in m, 0: pause, -1: disable
	.param(2, Number().optional().min(0))            // shutter integration time in ms, 0: unchanged
	.param(3, Number().optional().range(0, 10000))   // minimum trigger interval in ms, 0: unchanged
	.param(4, Number().optional().integer().min(0))  // number of roll positions, below 2: no rolling
	.param(5, Number().optional().min(0))            // roll angle limit in degrees
	.param(6, Number().optional().range(-180, 180)), // pitch angle in degrees
};

} // namespace mavlink_command_rules::camera_trigger
