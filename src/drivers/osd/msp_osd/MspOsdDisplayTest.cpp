/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include <drivers/drv_hrt.h>

#include "uorb_to_msp.hpp"
using namespace time_literals;

TEST(MspOsdDisplay, GroundSpeedUsesGnssMetresPerSecond)
{
	vehicle_gnss_s gnss{};
	gnss.receiver.ground_speed = 12.5f;

	const auto message = msp_osd::construct_rendor_GPS_SPEED(gnss);
	EXPECT_EQ(message.subCommand, 3);
	EXPECT_EQ(message.screenYPosition, 8);
	EXPECT_EQ(message.screenXPosition, 2);
	EXPECT_STREQ(message.str, "GS 12.50 \x9F");
}

TEST(MspOsdDisplay, AirspeedUsesIndicatedMetresPerSecond)
{
	airspeed_validated_s airspeed{};
	airspeed.timestamp = hrt_absolute_time();
	airspeed.airspeed_source = airspeed_validated_s::SOURCE_SENSOR_1;
	airspeed.indicated_airspeed_m_s = 18.25f;
	airspeed.true_airspeed_m_s = 22.f;

	const auto message = msp_osd::construct_rendor_AIRSPEED(airspeed);
	EXPECT_EQ(message.subCommand, 3);
	EXPECT_EQ(message.screenYPosition, 7);
	EXPECT_EQ(message.screenXPosition, 2);
	EXPECT_STREQ(message.str, "AS 18.25 \x9F");
}

TEST(MspOsdDisplay, AirspeedUnavailableWithoutValidRecentData)
{
	const hrt_abstime now = hrt_absolute_time();
	ASSERT_GT(now, 2_s);
	airspeed_validated_s airspeed{};
	airspeed.timestamp = now;
	airspeed.airspeed_source = airspeed_validated_s::SOURCE_DISABLED;
	airspeed.indicated_airspeed_m_s = 18.25f;
	EXPECT_STREQ(msp_osd::construct_rendor_AIRSPEED(airspeed).str, "AS --- \x9F");

	airspeed.timestamp = now - 2_s;
	airspeed.airspeed_source = airspeed_validated_s::SOURCE_SENSOR_1;
	EXPECT_STREQ(msp_osd::construct_rendor_AIRSPEED(airspeed).str, "AS --- \x9F");
}

TEST(MspOsdDisplay, ThrottleStickRangeAndGlyph)
{
	manual_control_setpoint_s manual_control{};
	manual_control.valid = true;
	manual_control.timestamp_sample = hrt_absolute_time();
	manual_control.throttle = -1.f;

	const auto message = msp_osd::construct_rendor_THROTTLE(manual_control);
	EXPECT_EQ(message.subCommand, 3);
	EXPECT_EQ(message.screenYPosition, 11);
	EXPECT_EQ(message.screenXPosition, 2);
	const auto *payload = reinterpret_cast<const uint8_t *>(&message);
	EXPECT_EQ(payload[4], 0x04);
	EXPECT_STREQ(reinterpret_cast<const char *>(payload + 5), "0%");

	manual_control.throttle = 0.f;
	EXPECT_STREQ(msp_osd::construct_rendor_THROTTLE(manual_control).str, "50%");

	manual_control.throttle = 1.f;
	EXPECT_STREQ(msp_osd::construct_rendor_THROTTLE(manual_control).str, "100%");
}

TEST(MspOsdDisplay, ThrottleUnavailableWithoutValidRecentData)
{
	const hrt_abstime now = hrt_absolute_time();
	ASSERT_GT(now, 2_s);
	manual_control_setpoint_s manual_control{};
	manual_control.timestamp_sample = now;
	manual_control.throttle = 0.5f;
	EXPECT_STREQ(msp_osd::construct_rendor_THROTTLE(manual_control).str, "--%");

	manual_control.valid = true;
	manual_control.timestamp_sample = now - 2_s;
	EXPECT_STREQ(msp_osd::construct_rendor_THROTTLE(manual_control).str, "--%");
}
