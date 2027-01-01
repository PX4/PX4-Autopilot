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

#include <memory>

#define DEFINE_GET_PX4_CUSTOM_MODE
#include <commander/px4_custom_mode.h>

#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/vehicle_air_data.h>
#include <mavlink.h>

#include "mavlink_simple_analyzer.h"
#include "mavlink_stream.h"

using namespace time_literals;

// Allow transmitting, and capture the outgoing message without starting a MAVLink task.
class Mavlink
{
public:
	bool should_transmit() const { return true; }
	uint8_t get_system_type() const { return MAV_TYPE_QUADROTOR; }
	mavlink_channel_t get_channel() const { return MAVLINK_COMM_0; }
};

MavlinkStream::MavlinkStream(Mavlink *mavlink) : _mavlink(mavlink) {}

// Only collect data: the test decides when to send.
int MavlinkStream::update(const hrt_abstime &)
{
	update_data();
	return 0;
}

static mavlink_high_latency2_t sent_message;

static void mavlink_msg_high_latency2_send_struct(mavlink_channel_t, const mavlink_high_latency2_t *msg)
{
	sent_message = *msg;
}

#include "streams/HIGH_LATENCY2.hpp"

class MavlinkHighLatency2Test : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// Let the update rate settle and drop what earlier tests published
		publish(0, false, -1.f);
		publish(1, false, -1.f);
		battery_in_next_message();
	}

	void publish(int instance, bool connected, float remaining)
	{
		battery_status_s battery{};
		battery.timestamp = hrt_absolute_time();
		battery.connected = connected;
		battery.remaining = remaining;
		ASSERT_TRUE(_battery_pubs[instance].publish(battery));
		ASSERT_EQ(_battery_pubs[instance].get_instance(), instance);
		update();
	}

	void update()
	{
		px4_usleep(1000);
		_stream->update(hrt_absolute_time());
	}

	// The temperature sample makes sure that a message is sent, also without a battery sample.
	int battery_in_next_message()
	{
		vehicle_air_data_s air_data{};
		air_data.timestamp = hrt_absolute_time();
		air_data.ambient_temperature = 20.f;
		EXPECT_TRUE(_air_data_pub.publish(air_data));
		update();

		EXPECT_TRUE(_stream->request_message());
		return sent_message.battery;
	}

	// Shared by all tests, because every new publication would get another instance
	static uORB::PublicationMulti<battery_status_s> _battery_pubs[2];

	Mavlink _mavlink;
	uORB::Publication<vehicle_air_data_s> _air_data_pub{ORB_ID(vehicle_air_data)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamHighLatency2::new_instance(&_mavlink)};
};

uORB::PublicationMulti<battery_status_s> MavlinkHighLatency2Test::_battery_pubs[2] {ORB_ID(battery_status), ORB_ID(battery_status)};

TEST_F(MavlinkHighLatency2Test, LowestConnectedBatteryIsReported)
{
	publish(0, true, 0.75f);
	publish(1, true, 0.5f);
	EXPECT_EQ(battery_in_next_message(), 50);

	publish(0, true, 0.25f);
	publish(1, true, 0.5f);
	EXPECT_EQ(battery_in_next_message(), 25);
}

TEST_F(MavlinkHighLatency2Test, DisconnectedBatteryIsIgnored)
{
	for (float disconnected_remaining : {-1.f, 0.f, 1.f}) {
		publish(0, false, disconnected_remaining);
		publish(1, true, 0.75f);
		EXPECT_EQ(battery_in_next_message(), 75) << "disconnected battery at " << disconnected_remaining;
	}

	publish(0, false, 0.f);
	publish(1, false, 0.f);
	EXPECT_EQ(battery_in_next_message(), -1);
}

TEST_F(MavlinkHighLatency2Test, NoBatterySampleIsUnavailable)
{
	publish(0, true, 0.75f);
	EXPECT_EQ(battery_in_next_message(), 75);
	EXPECT_EQ(battery_in_next_message(), -1);

	publish(0, true, 0.75f);
	EXPECT_EQ(battery_in_next_message(), 75);
}

TEST_F(MavlinkHighLatency2Test, SamplesFromBeforeReconnectAreNotAveraged)
{
	for (float disconnected_remaining : {0.f, -1.f}) {
		publish(0, false, disconnected_remaining);
		publish(0, false, disconnected_remaining);
		publish(0, true, 0.75f);
		EXPECT_EQ(battery_in_next_message(), 75) << "disconnected samples at " << disconnected_remaining;
	}
}

TEST_F(MavlinkHighLatency2Test, UnknownRemainingIsUnavailable)
{
	publish(0, true, -1.f);
	EXPECT_EQ(battery_in_next_message(), -1);
}

TEST_F(MavlinkHighLatency2Test, SamplesAreAveraged)
{
	publish(0, true, 0.6f);
	publish(0, true, 0.4f);
	EXPECT_EQ(battery_in_next_message(), 50);
}
