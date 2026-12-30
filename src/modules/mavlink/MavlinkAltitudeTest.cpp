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
#include <utility>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mavlink_main.h"

// Capture the stream's outgoing payload without starting a MAVLink transport.
static mavlink_altitude_t sent_altitude{};
static bool altitude_sent = false;

static void capture_altitude(const mavlink_altitude_t *msg)
{
	sent_altitude = *msg;
	altitude_sent = true;
}

#define mavlink_msg_altitude_send_struct(channel, msg) capture_altitude(msg)
#include "streams/ALTITUDE.hpp"
#undef mavlink_msg_altitude_send_struct

class MavlinkAltitudeTest : public ::testing::Test
{
protected:
	bool send(float z, bool z_valid, float dist_bottom, bool dist_bottom_valid)
	{
		vehicle_local_position_s local_pos{};
		local_pos.timestamp = hrt_absolute_time();
		local_pos.z = z;
		local_pos.z_valid = z_valid;
		local_pos.dist_bottom = dist_bottom;
		local_pos.dist_bottom_valid = dist_bottom_valid;

		altitude_sent = false;
		return _local_pos_pub.publish(local_pos) && _stream->request_message() && altitude_sent;
	}

	uORB::Publication<vehicle_local_position_s> _local_pos_pub{ORB_ID(vehicle_local_position)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamAltitude::new_instance(nullptr)};
};

TEST_F(MavlinkAltitudeTest, TerrainHeightDoesNotDependOnLocalOrigin)
{
	// H = 510 m and G = 504 m; change only local origin O.
	for (float z : {-30.f, -10.f, -2.f}) {
		ASSERT_TRUE(send(z, true, 6.f, true));
		EXPECT_FLOAT_EQ(sent_altitude.altitude_terrain, 6.f);
		EXPECT_FLOAT_EQ(sent_altitude.bottom_clearance, 6.f);
	}
}

TEST_F(MavlinkAltitudeTest, TerrainHeightTracksClimbAboveFlatGround)
{
	// G = 504 m, O = 500 m; H = 510, 512, 514 m.
	const struct {
		float z;
		float height;
	} cases[] = {{-10.f, 6.f}, {-12.f, 8.f}, {-14.f, 10.f}};

	for (const auto &test_case : cases) {
		ASSERT_TRUE(send(test_case.z, true, test_case.height, true));
		EXPECT_FLOAT_EQ(sent_altitude.altitude_terrain, test_case.height);
		EXPECT_FLOAT_EQ(sent_altitude.bottom_clearance, test_case.height);
	}
}

TEST_F(MavlinkAltitudeTest, InvalidPositionOrBottomLeavesBothFieldsUnknown)
{
	ASSERT_TRUE(send(-10.f, true, 6.f, true));

	for (const auto &valid : {std::pair{true, false}, std::pair{false, true}, std::pair{false, false}}) {
		ASSERT_TRUE(send(-10.f, valid.first, 6.f, valid.second));
		EXPECT_TRUE(std::isnan(sent_altitude.altitude_terrain));
		EXPECT_TRUE(std::isnan(sent_altitude.bottom_clearance));
	}
}
