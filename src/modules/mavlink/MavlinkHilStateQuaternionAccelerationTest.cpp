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

#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>

#include "mavlink_main.h"

// Follow MavlinkAltitudeTest: exercise the production stream with real uORB
// publications and capture its output without starting a MAVLink transport.
static mavlink_hil_state_quaternion_t sent_state{};
static bool state_sent = false;

static void capture_hil_state(const mavlink_hil_state_quaternion_t *msg)
{
	sent_state = *msg;
	state_sent = true;
}

#define mavlink_msg_hil_state_quaternion_send_struct(channel, msg) capture_hil_state(msg)
#include "streams/HIL_STATE_QUATERNION.hpp"
#undef mavlink_msg_hil_state_quaternion_send_struct

class MavlinkHilStateQuaternionAccelerationTest : public ::testing::Test
{
protected:
	bool send(float ax, float ay, float az, float vx = 0.f, float vy = 0.f, float vz = 0.f)
	{
		vehicle_angular_velocity_s angular_velocity{};
		vehicle_attitude_s attitude{};
		vehicle_global_position_s global_position{};
		vehicle_local_position_s local_position{};
		angular_velocity.timestamp = attitude.timestamp = global_position.timestamp = local_position.timestamp = hrt_absolute_time();
		attitude.q[0] = 1.f;
		local_position.ax = ax;
		local_position.ay = ay;
		local_position.az = az;
		local_position.vx = vx;
		local_position.vy = vy;
		local_position.vz = vz;

		state_sent = false;
		return _angular_velocity_pub.publish(angular_velocity) && _attitude_pub.publish(attitude)
		       && _global_position_pub.publish(global_position) && _local_position_pub.publish(local_position)
		       && _stream->request_message() && state_sent;
	}

	static void expectAcceleration(int16_t x, int16_t y, int16_t z)
	{
		EXPECT_EQ(sent_state.xacc, x);
		EXPECT_EQ(sent_state.yacc, y);
		EXPECT_EQ(sent_state.zacc, z);
	}

	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_pub{ORB_ID(vehicle_angular_velocity_groundtruth)};
	uORB::Publication<vehicle_attitude_s> _attitude_pub{ORB_ID(vehicle_attitude_groundtruth)};
	uORB::Publication<vehicle_global_position_s> _global_position_pub{ORB_ID(vehicle_global_position_groundtruth)};
	uORB::Publication<vehicle_local_position_s> _local_position_pub{ORB_ID(vehicle_local_position_groundtruth)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamHILStateQuaternion::new_instance(nullptr)};
};

TEST_F(MavlinkHilStateQuaternionAccelerationTest, OneGravityOnEachAxisIsOneThousandMilligravity)
{
	ASSERT_TRUE(send(9.80665f, 0.f, 0.f));
	expectAcceleration(1000, 0, 0);
	ASSERT_TRUE(send(0.f, 9.80665f, 0.f));
	expectAcceleration(0, 1000, 0);
	ASSERT_TRUE(send(0.f, 0.f, 9.80665f));
	expectAcceleration(0, 0, 1000);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, NegativeContinuousMotionExample)
{
	ASSERT_TRUE(send(-7.40099f, 0.f, 0.f));
	// Independent reference: -7.40099 * 1000 / 9.80665 = -754.69095 mG.
	expectAcceleration(-755, 0, 0);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, ZeroAccelerationStaysZero)
{
	ASSERT_TRUE(send(0.f, 0.f, 0.f));
	expectAcceleration(0, 0, 0);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, MixedAxesRemainIndependent)
{
	ASSERT_TRUE(send(9.80665f, -7.40099f, 4.903325f));
	expectAcceleration(1000, -755, 500);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, RoundsPositiveAndNegativeFractionalCounts)
{
	constexpr float ONE_MILLIGRAVITY = 9.80665f / 1000.f;
	ASSERT_TRUE(send(0.6f * ONE_MILLIGRAVITY, -0.6f * ONE_MILLIGRAVITY, 0.4f * ONE_MILLIGRAVITY));
	expectAcceleration(1, -1, 0);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, SaturatesEachAxisWithoutChangingSign)
{
	ASSERT_TRUE(send(500.f, -500.f, 1000.f));
	expectAcceleration(INT16_MAX, INT16_MIN, INT16_MAX);
	ASSERT_TRUE(send(-1000.f, 500.f, -500.f));
	expectAcceleration(INT16_MIN, INT16_MAX, INT16_MIN);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, RoundingAtInt16LimitsRemainsRepresentable)
{
	constexpr float ONE_MILLIGRAVITY = 9.80665f / 1000.f;
	ASSERT_TRUE(send(32766.4f * ONE_MILLIGRAVITY, -32767.4f * ONE_MILLIGRAVITY,
			 32767.6f * ONE_MILLIGRAVITY));
	expectAcceleration(32766, -32767, INT16_MAX);
	ASSERT_TRUE(send(-32767.6f * ONE_MILLIGRAVITY, 32767.f * ONE_MILLIGRAVITY,
			 -32768.f * ONE_MILLIGRAVITY));
	expectAcceleration(INT16_MIN, INT16_MAX, INT16_MIN);
}

TEST_F(MavlinkHilStateQuaternionAccelerationTest, VelocityConversionIsUnaffectedByAcceleration)
{
	ASSERT_TRUE(send(9.80665f, -7.40099f, 500.f, 1.25f, -2.5f, 0.75f));
	EXPECT_EQ(sent_state.vx, 125);
	EXPECT_EQ(sent_state.vy, -250);
	EXPECT_EQ(sent_state.vz, 75);
}
