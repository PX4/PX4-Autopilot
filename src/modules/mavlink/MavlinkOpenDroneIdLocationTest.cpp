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

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mavlink_main.h"
#include "open_drone_id_translations.hpp"

// Capture the stream's outgoing payload without starting a MAVLink transport.
static mavlink_open_drone_id_location_t sent_location{};
static bool location_sent = false;

static void capture_location(const mavlink_open_drone_id_location_t *msg)
{
	sent_location = *msg;
	location_sent = true;
}

#define mavlink_msg_open_drone_id_location_send_struct(channel, msg) capture_location(msg)
#include "streams/OPEN_DRONE_ID_LOCATION.hpp"
#undef mavlink_msg_open_drone_id_location_send_struct

static constexpr float kAltitudeUnknown = -1000.f;

class MavlinkOpenDroneIdLocationTest : public ::testing::Test
{
protected:
	bool send(uint8_t fix_type, double altitude_msl, double altitude_ellipsoid)
	{
		vehicle_gnss_s vehicle_gnss{};
		vehicle_gnss.timestamp = hrt_absolute_time();
		vehicle_gnss.receiver.fix_type = fix_type;
		vehicle_gnss.receiver.altitude_msl = altitude_msl;
		vehicle_gnss.receiver.altitude_ellipsoid = altitude_ellipsoid;

		location_sent = false;
		return _vehicle_gnss_pub.publish(vehicle_gnss) && _stream->request_message() && location_sent;
	}

	uORB::Publication<vehicle_gnss_s> _vehicle_gnss_pub{ORB_ID(vehicle_gnss)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamOpenDroneIdLocation::new_instance(nullptr)};
};

TEST_F(MavlinkOpenDroneIdLocationTest, GeodeticAltitudeIsEllipsoidHeight)
{
	ASSERT_TRUE(send(sensor_gnss_s::FIX_TYPE_3D, 488.0, 535.0));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, 535.f);

	// The geoid is below the ellipsoid, so the height above the ellipsoid is negative near sea level
	ASSERT_TRUE(send(sensor_gnss_s::FIX_TYPE_3D, 3.0, -30.0));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, -30.f);
}

TEST_F(MavlinkOpenDroneIdLocationTest, GeodeticAltitudeUnknownWithoutEllipsoidHeight)
{
	// Drivers whose receiver protocol has no ellipsoid height only set altitude_msl
	ASSERT_TRUE(send(sensor_gnss_s::FIX_TYPE_3D, 488.0, 0.0));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, kAltitudeUnknown);
}

TEST_F(MavlinkOpenDroneIdLocationTest, GeodeticAltitudeUnknownWithout3dFix)
{
	ASSERT_TRUE(send(sensor_gnss_s::FIX_TYPE_2D, 488.0, 535.0));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, kAltitudeUnknown);
}
