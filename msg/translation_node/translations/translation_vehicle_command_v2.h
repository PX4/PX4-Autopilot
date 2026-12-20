/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <cmath>

// Translate VehicleCommand v1 <--> v2
#include <px4_msgs_old/msg/vehicle_command_v1.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

class VehicleCommandV2Translation {
public:
	using MessageOlder = px4_msgs_old::msg::VehicleCommandV1;
	static_assert(MessageOlder::MESSAGE_VERSION == 1);

	using MessageNewer = px4_msgs::msg::VehicleCommand;
	static_assert(MessageNewer::MESSAGE_VERSION == 2);

	static constexpr const char* kTopic = "fmu/in/vehicle_command";

	static void fromOlder(const MessageOlder &msg_older, MessageNewer &msg_newer) {
		msg_newer.timestamp = msg_older.timestamp;
		msg_newer.param1 = msg_older.param1;
		msg_newer.param2 = msg_older.param2;
		msg_newer.param3 = msg_older.param3;
		msg_newer.param4 = msg_older.param4;
		msg_newer.param5 = msg_older.param5;
		msg_newer.param6 = msg_older.param6;
		msg_newer.param7 = msg_older.param7;
		// v1 has no frame; param5/param6/param7 were always global (lat/lon/alt)
		msg_newer.frame = MessageNewer::VEHICLE_FRAME_GLOBAL;
		msg_newer.command = msg_older.command;
		msg_newer.target_system = msg_older.target_system;
		msg_newer.target_component = msg_older.target_component;
		msg_newer.source_system = msg_older.source_system;
		msg_newer.source_component = msg_older.source_component;
		msg_newer.confirmation = msg_older.confirmation;
		msg_newer.from_external = msg_older.from_external;
	}

	static void toOlder(const MessageNewer &msg_newer, MessageOlder &msg_older) {
		msg_older.timestamp = msg_newer.timestamp;
		msg_older.param1 = msg_newer.param1;
		msg_older.param2 = msg_newer.param2;
		msg_older.param3 = msg_newer.param3;
		msg_older.param4 = msg_newer.param4;

		// v1 has no frame field and assumes param5/param6/param7 are always global
		// (e.g. NAV_TAKEOFF's are documented as WGS-84 lat/lon/AMSL alt); passing through a
		// local-frame command's meter values would read as a wildly wrong but valid-looking
		// global position, so drop them instead of silently mistranslating.
		if (msg_newer.frame == MessageNewer::VEHICLE_FRAME_GLOBAL) {
			msg_older.param5 = msg_newer.param5;
			msg_older.param6 = msg_newer.param6;
			msg_older.param7 = msg_newer.param7;

		} else {
			msg_older.param5 = NAN;
			msg_older.param6 = NAN;
			msg_older.param7 = NAN;
		}

		msg_older.command = msg_newer.command;
		msg_older.target_system = msg_newer.target_system;
		msg_older.target_component = msg_newer.target_component;
		msg_older.source_system = msg_newer.source_system;
		msg_older.source_component = msg_newer.source_component;
		msg_older.confirmation = msg_newer.confirmation;
		msg_older.from_external = msg_newer.from_external;
	}
};

// Same message, published on a second topic
class VehicleCommandModeExecutorV2Translation : public VehicleCommandV2Translation {
public:
	static constexpr const char* kTopic = "fmu/in/vehicle_command_mode_executor";
};

REGISTER_TOPIC_TRANSLATION_DIRECT(VehicleCommandV2Translation);
REGISTER_TOPIC_TRANSLATION_DIRECT(VehicleCommandModeExecutorV2Translation);
