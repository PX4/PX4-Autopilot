/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <cmath>

// Translate AirspeedValidated v1 <--> v2
#include <px4_msgs_old/msg/airspeed_validated_v1.hpp>
#include <px4_msgs/msg/airspeed_validated.hpp>

class AirspeedValidatedV2Translation {
public:
	using MessageOlder = px4_msgs_old::msg::AirspeedValidatedV1;
	static_assert(MessageOlder::MESSAGE_VERSION == 1);

	using MessageNewer = px4_msgs::msg::AirspeedValidated;
	static_assert(MessageNewer::MESSAGE_VERSION == 2);

	static constexpr const char* kTopic = "fmu/out/airspeed_validated";

	static void fromOlder(const MessageOlder &msg_older, MessageNewer &msg_newer) {
		// Set msg_newer from msg_older
		msg_newer.timestamp = msg_older.timestamp;
		msg_newer.indicated_airspeed_m_s = msg_older.indicated_airspeed_m_s;
		msg_newer.calibrated_airspeed_m_s = msg_older.calibrated_airspeed_m_s;
		msg_newer.true_airspeed_m_s = msg_older.true_airspeed_m_s;
		msg_newer.airspeed_source = msg_older.airspeed_source;
		msg_newer.calibrated_ground_minus_wind_m_s = msg_older.calibrated_ground_minus_wind_m_s;
		msg_newer.calibraded_airspeed_synth_m_s = msg_older.calibraded_airspeed_synth_m_s;
		msg_newer.airspeed_derivative_filtered = msg_older.airspeed_derivative_filtered;
		msg_newer.throttle_filtered = msg_older.throttle_filtered;
		msg_newer.first_principle_acc_error = NAN;
	}

	static void toOlder(const MessageNewer &msg_newer, MessageOlder &msg_older) {
		// Set msg_older from msg_newer
		msg_older.timestamp = msg_newer.timestamp;
		msg_older.indicated_airspeed_m_s = msg_newer.indicated_airspeed_m_s;
		msg_older.calibrated_airspeed_m_s = msg_newer.calibrated_airspeed_m_s;
		msg_older.true_airspeed_m_s = msg_newer.true_airspeed_m_s;
		msg_older.airspeed_source = msg_newer.airspeed_source;
		msg_older.calibrated_ground_minus_wind_m_s = msg_newer.calibrated_ground_minus_wind_m_s;
		msg_older.calibraded_airspeed_synth_m_s = msg_newer.calibraded_airspeed_synth_m_s;
		msg_older.airspeed_derivative_filtered = msg_newer.airspeed_derivative_filtered;
		msg_older.throttle_filtered = msg_newer.throttle_filtered;
		msg_older.pitch_filtered = NAN;
	}
};

REGISTER_TOPIC_TRANSLATION_DIRECT(AirspeedValidatedV2Translation);
