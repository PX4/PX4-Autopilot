/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

// Translate ModeCompleted v0 <--> v1
#include <px4_msgs_old/msg/mode_completed_v0.hpp>
#include <px4_msgs/msg/mode_completed.hpp>

class ModeCompletedV1Translation {
public:
	using MessageOlder = px4_msgs_old::msg::ModeCompletedV0;
	static_assert(MessageOlder::MESSAGE_VERSION == 0);

	using MessageNewer = px4_msgs::msg::ModeCompleted;
	static_assert(MessageNewer::MESSAGE_VERSION == 1);

	static constexpr const char* kTopic = "fmu/out/mode_completed";

	static void fromOlder(const MessageOlder &msg_older, MessageNewer &msg_newer) {
		msg_newer.timestamp = msg_older.timestamp;
		msg_newer.result = msg_older.result;
		msg_newer.nav_state = msg_older.nav_state;
		msg_newer.enable_handover_mode = false;
		msg_newer.handover_mode = 0;
	}

	static void toOlder(const MessageNewer &msg_newer, MessageOlder &msg_older) {
		msg_older.timestamp = msg_newer.timestamp;
		msg_older.result = msg_newer.result;
		msg_older.nav_state = msg_newer.nav_state;
	}
};

// External modes publish their completion on a separate input topic
class ModeCompletedInV1Translation : public ModeCompletedV1Translation {
public:
	static constexpr const char* kTopic = "fmu/in/mode_completed";
};

REGISTER_TOPIC_TRANSLATION_DIRECT(ModeCompletedV1Translation);
REGISTER_TOPIC_TRANSLATION_DIRECT(ModeCompletedInV1Translation);
