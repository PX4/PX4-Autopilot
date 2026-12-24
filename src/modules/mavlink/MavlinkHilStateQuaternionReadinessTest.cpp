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

#include <cstring>
#include <memory>

#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>

#include "mavlink_main.h"

// Capture the same MAVLink structure that the stream sends, without a transport.
static mavlink_hil_state_quaternion_t sent_state{};
static unsigned packets_sent = 0;

static void capture_hil_state(const mavlink_hil_state_quaternion_t *msg)
{
	sent_state = *msg;
	++packets_sent;
}

#define mavlink_msg_hil_state_quaternion_send_struct(channel, msg) capture_hil_state(msg)
#include "streams/HIL_STATE_QUATERNION.hpp"
#undef mavlink_msg_hil_state_quaternion_send_struct

namespace
{
constexpr uint64_t ATTITUDE_TIME = 123456;
constexpr uint64_t POSITION_TIME = 124000;

struct GroundTruth {
	uORB::Publication<vehicle_attitude_s> attitude{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_global_position_s> global{ORB_ID(vehicle_global_position_groundtruth)};
	uORB::Publication<vehicle_local_position_s> local{ORB_ID(vehicle_local_position_groundtruth)};
	uORB::Publication<vehicle_angular_velocity_s> angular{ORB_ID(vehicle_angular_velocity_groundtruth)};
	std::unique_ptr<MavlinkStream> stream{MavlinkStreamHILStateQuaternion::new_instance(nullptr)};

	~GroundTruth()
	{
		// Close the subscriptions and hide topics before the next arrival-order scenario.
		stream.reset();

		if (attitude.advertised()) { attitude.unadvertise(); }

		if (global.advertised()) { global.unadvertise(); }

		if (local.advertised()) { local.unadvertise(); }

		if (angular.advertised()) { angular.unadvertise(); }
	}

	bool publishAttitude()
	{
		vehicle_attitude_s sample{};
		sample.timestamp = ATTITUDE_TIME;
		sample.q[0] = 0.5f;
		sample.q[1] = -0.5f;
		sample.q[2] = 0.5f;
		sample.q[3] = -0.5f;
		return attitude.publish(sample);
	}

	bool publishGlobal(float altitude = 120.5f)
	{
		vehicle_global_position_s sample{};
		sample.timestamp = POSITION_TIME;
		sample.lat = 47.125;
		sample.lon = -122.25;
		sample.alt = altitude;
		return global.publish(sample);
	}

	bool publishMotion()
	{
		vehicle_local_position_s position{};
		position.timestamp = POSITION_TIME;
		position.vx = 1.25f;
		position.vy = -2.5f;
		position.vz = 3.75f;
		vehicle_angular_velocity_s velocity{};
		velocity.timestamp = POSITION_TIME;
		velocity.xyz[0] = 0.125f;
		velocity.xyz[1] = -0.25f;
		velocity.xyz[2] = 0.5f;
		return local.publish(position) && angular.publish(velocity);
	}
};

void expectAttitude()
{
	EXPECT_EQ(sent_state.time_usec, ATTITUDE_TIME);
	EXPECT_FLOAT_EQ(sent_state.attitude_quaternion[0], 0.5f);
	EXPECT_FLOAT_EQ(sent_state.attitude_quaternion[1], -0.5f);
	EXPECT_FLOAT_EQ(sent_state.attitude_quaternion[2], 0.5f);
	EXPECT_FLOAT_EQ(sent_state.attitude_quaternion[3], -0.5f);
}

mavlink_message_t wireMessage()
{
	mavlink_status_t status{};
	mavlink_message_t msg{};
	mavlink_msg_hil_state_quaternion_encode_status(1, 1, &status, &msg, &sent_state);
	return msg;
}
} // namespace

class MavlinkHilStateQuaternionReadinessTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		packets_sent = 0;
	}
};

TEST_F(MavlinkHilStateQuaternionReadinessTest, GlobalPositionWaitsForAttitude)
{
	GroundTruth input;
	ASSERT_TRUE(input.publishGlobal());
	EXPECT_GT(input.stream->get_size(), 0u);
	EXPECT_FALSE(input.stream->request_message());
	EXPECT_EQ(packets_sent, 0u);

	ASSERT_TRUE(input.publishAttitude());
	ASSERT_TRUE(input.stream->request_message());
	expectAttitude();
	EXPECT_EQ(sent_state.alt, 120500);
}

TEST_F(MavlinkHilStateQuaternionReadinessTest, PositionUpdateReusesTheLastAttitude)
{
	GroundTruth input;
	ASSERT_TRUE(input.publishAttitude());
	ASSERT_TRUE(input.stream->request_message());
	EXPECT_FALSE(input.stream->request_message());

	ASSERT_TRUE(input.publishGlobal(121.5f));
	ASSERT_TRUE(input.stream->request_message());
	EXPECT_EQ(packets_sent, 2u);
	expectAttitude();
	EXPECT_EQ(sent_state.alt, 121500);
}

TEST_F(MavlinkHilStateQuaternionReadinessTest, BothArrivalOrdersConvergeToTheSamePayload)
{
	mavlink_message_t position_first{};

	{
		GroundTruth input;
		ASSERT_TRUE(input.publishGlobal());
		EXPECT_FALSE(input.stream->request_message());
		ASSERT_TRUE(input.publishAttitude());
		ASSERT_TRUE(input.publishMotion());
		ASSERT_TRUE(input.stream->request_message());
		position_first = wireMessage();
	}

	GroundTruth input;
	ASSERT_TRUE(input.publishAttitude());
	ASSERT_TRUE(input.stream->request_message());
	ASSERT_TRUE(input.publishGlobal());
	ASSERT_TRUE(input.publishMotion());
	ASSERT_TRUE(input.stream->request_message());
	const mavlink_message_t attitude_first = wireMessage();

	ASSERT_EQ(attitude_first.len, position_first.len);
	EXPECT_EQ(std::memcmp(_MAV_PAYLOAD(&attitude_first), _MAV_PAYLOAD(&position_first), attitude_first.len), 0);
	expectAttitude();
	EXPECT_EQ(sent_state.lat, 471250000);
	EXPECT_EQ(sent_state.lon, -1222500000);
	EXPECT_EQ(sent_state.alt, 120500);
	EXPECT_EQ(sent_state.vx, 125);
	EXPECT_EQ(sent_state.vy, -250);
	EXPECT_EQ(sent_state.vz, 375);
	EXPECT_FLOAT_EQ(sent_state.rollspeed, 0.125f);
	EXPECT_FLOAT_EQ(sent_state.pitchspeed, -0.25f);
	EXPECT_FLOAT_EQ(sent_state.yawspeed, 0.5f);
}
