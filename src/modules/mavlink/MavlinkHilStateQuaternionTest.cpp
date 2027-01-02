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
#include <memory>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include <lib/geo/geo.h>

#include "mavlink_main.h"

static mavlink_hil_state_quaternion_t sent_state{};
static bool state_sent = false;

static void capture_state(const mavlink_hil_state_quaternion_t *msg)
{
	sent_state = *msg;
	state_sent = true;
}

#define mavlink_msg_hil_state_quaternion_send_struct(channel, msg) capture_state(msg)
#include "streams/HIL_STATE_QUATERNION.hpp"
#undef mavlink_msg_hil_state_quaternion_send_struct

class MavlinkHilStateQuaternionTest : public ::testing::Test
{
protected:
	bool send(float ax, float ay, float az)
	{
		vehicle_attitude_s att{};
		att.timestamp_sample = hrt_absolute_time();
		att.timestamp = hrt_absolute_time();
		att.q[0] = 1.f;

		vehicle_global_position_s gpos{};
		gpos.timestamp_sample = att.timestamp_sample;
		gpos.timestamp = hrt_absolute_time();
		gpos.lat = 47.397742;
		gpos.lon = 8.545594;
		gpos.alt = 488.f;

		vehicle_local_position_s lpos{};
		lpos.timestamp_sample = att.timestamp_sample;
		lpos.timestamp = hrt_absolute_time();
		lpos.x = 1.f;
		lpos.y = 2.f;
		lpos.z = -3.f;
		lpos.vx = 0.5f;
		lpos.vy = -0.25f;
		lpos.vz = 0.125f;
		lpos.ax = ax;
		lpos.ay = ay;
		lpos.az = az;

		vehicle_angular_velocity_s angular_velocity{};
		angular_velocity.timestamp_sample = att.timestamp_sample;
		angular_velocity.timestamp = hrt_absolute_time();

		state_sent = false;
		return _att_pub.publish(att)
		       && _gpos_pub.publish(gpos)
		       && _lpos_pub.publish(lpos)
		       && _angular_velocity_pub.publish(angular_velocity)
		       && _stream->request_message() && state_sent;
	}

	uORB::Publication<vehicle_attitude_s> _att_pub{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_global_position_s> _gpos_pub{ORB_ID(vehicle_global_position_groundtruth)};
	uORB::Publication<vehicle_local_position_s> _lpos_pub{ORB_ID(vehicle_local_position_groundtruth)};
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_pub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamHILStateQuaternion::new_instance(nullptr)};
};

TEST_F(MavlinkHilStateQuaternionTest, AccelerationIsSentInMilliG)
{
	// 1 g on each axis must arrive as ~1000 mG, not ~10.
	ASSERT_TRUE(send(CONSTANTS_ONE_G, CONSTANTS_ONE_G, CONSTANTS_ONE_G));
	EXPECT_NEAR(sent_state.xacc, 1000, 1);
	EXPECT_NEAR(sent_state.yacc, 1000, 1);
	EXPECT_NEAR(sent_state.zacc, 1000, 1);
}

TEST_F(MavlinkHilStateQuaternionTest, AccelerationScalesWithInput)
{
	// -2 g down must arrive as ~-2000 mG.
	ASSERT_TRUE(send(0.f, 0.f, -2.f * CONSTANTS_ONE_G));
	EXPECT_EQ(sent_state.xacc, 0);
	EXPECT_EQ(sent_state.yacc, 0);
	EXPECT_NEAR(sent_state.zacc, -2000, 1);
}
