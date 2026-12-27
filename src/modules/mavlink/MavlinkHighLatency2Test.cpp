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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>

#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <mavlink.h>

#define DEFINE_GET_PX4_CUSTOM_MODE
#include <commander/px4_custom_mode.h>
#include "mavlink_simple_analyzer.h"
#include "mavlink_stream.h"

using namespace time_literals;

class Mavlink
{
public:
	bool should_transmit() const { return true; }
	uint8_t get_system_type() const { return MAV_TYPE_QUADROTOR; }
	mavlink_channel_t get_channel() const { return MAVLINK_COMM_0; }
};

MavlinkStream::MavlinkStream(Mavlink *mavlink) : _mavlink(mavlink) {}

int MavlinkStream::update(const hrt_abstime &t)
{
	(void)t;
	update_data();
	return send() ? 0 : -1;
}

static mavlink_high_latency2_t g_last_msg{};
static int g_sent_count = 0;

static void capture_high_latency2(const mavlink_high_latency2_t *msg)
{
	g_last_msg = *msg;
	++g_sent_count;
}

#define mavlink_msg_high_latency2_send_struct(channel, msg) capture_high_latency2(msg)
#include "streams/HIGH_LATENCY2.hpp"
#undef mavlink_msg_high_latency2_send_struct

class MavlinkHighLatency2Test : public ::testing::Test
{
protected:
	void SetUp() override
	{
		g_last_msg = {};
		g_sent_count = 0;
		_stream.reset(MavlinkStreamHighLatency2::new_instance(&_mavlink));
	}

	void publish_position_and_heading(double lat, double lon, float alt, float heading_deg)
	{
		const hrt_abstime now = hrt_absolute_time();

		vehicle_local_position_s local_pos{};
		local_pos.timestamp = now;
		ASSERT_TRUE(_local_pos_pub.publish(local_pos));

		vehicle_global_position_s global_pos{};
		global_pos.timestamp = now;
		global_pos.lat = lat;
		global_pos.lon = lon;
		global_pos.alt = alt;
		ASSERT_TRUE(_global_pos_pub.publish(global_pos));

		vehicle_attitude_s attitude{};
		attitude.timestamp = now;
		const matrix::Quatf q{matrix::Eulerf{0.0f, 0.0f, math::radians(heading_deg)}};
		q.copyTo(attitude.q);
		ASSERT_TRUE(_attitude_pub.publish(attitude));
	}

	void publish_air_temperature(float temp_c)
	{
		vehicle_air_data_s air_data{};
		air_data.timestamp = hrt_absolute_time();
		air_data.ambient_temperature = temp_c;
		ASSERT_TRUE(_air_data_pub.publish(air_data));
	}

	Mavlink _mavlink{};
	std::unique_ptr<MavlinkStream> _stream;
	uORB::Publication<vehicle_local_position_s> _local_pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> _global_pos_pub{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_air_data_s> _air_data_pub{ORB_ID(vehicle_air_data)};
};

TEST_F(MavlinkHighLatency2Test, PreservesPositionAndHeadingOnUnrelatedUpdate)
{
	// Before any publication, no frame should be sent.
	EXPECT_EQ(_stream->update(hrt_absolute_time()), -1);
	EXPECT_EQ(g_sent_count, 0);

	// Window 1: publish initial position and heading (47.25 N, 11.5 E, 143 m, 62 deg).
	publish_position_and_heading(47.25, 11.5, 143.0f, 62.0f);

	ASSERT_EQ(_stream->update(hrt_absolute_time()), 0);
	ASSERT_EQ(g_sent_count, 1);
	EXPECT_EQ(g_last_msg.latitude, 472500000);
	EXPECT_EQ(g_last_msg.longitude, 115000000);
	EXPECT_EQ(g_last_msg.altitude, 143);
	const uint8_t initial_heading = g_last_msg.heading;
	EXPECT_NEAR(initial_heading * 2, 62, 2);

	// Window 2: publish only an unrelated topic (air temperature).
	publish_air_temperature(23.0f);

	ASSERT_EQ(_stream->update(hrt_absolute_time()), 0);
	ASSERT_EQ(g_sent_count, 2);
	EXPECT_EQ(g_last_msg.temperature_air, 23);
	EXPECT_EQ(g_last_msg.latitude, 472500000);
	EXPECT_EQ(g_last_msg.longitude, 115000000);
	EXPECT_EQ(g_last_msg.altitude, 143);
	EXPECT_EQ(g_last_msg.heading, initial_heading);

	// Window 3: no topic updates should not trigger a redundant frame.
	EXPECT_EQ(_stream->update(hrt_absolute_time()), -1);
	EXPECT_EQ(g_sent_count, 2);

	// Window 4: updated position and heading should refresh the frame.
	publish_position_and_heading(48.10, 12.25, 210.0f, 120.0f);

	ASSERT_EQ(_stream->update(hrt_absolute_time()), 0);
	ASSERT_EQ(g_sent_count, 3);
	EXPECT_EQ(g_last_msg.latitude, 481000000);
	EXPECT_EQ(g_last_msg.longitude, 122500000);
	EXPECT_EQ(g_last_msg.altitude, 210);
	EXPECT_NEAR(g_last_msg.heading * 2, 120, 2);
}
