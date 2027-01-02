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

#include "mavlink_main.h"
#include <modules/mavlink/open_drone_id_translations.hpp>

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

class MavlinkOpenDroneIdLocationTest : public ::testing::Test
{
protected:
	bool send(double altitude_msl, double altitude_ellipsoid, uint8_t fix_type)
	{
		vehicle_gnss_s gnss{};
		gnss.timestamp = hrt_absolute_time();
		gnss.receiver.latitude = 47.397742;
		gnss.receiver.longitude = 8.545594;
		gnss.receiver.altitude_msl = altitude_msl;
		gnss.receiver.altitude_ellipsoid = altitude_ellipsoid;
		gnss.receiver.fix_type = fix_type;
		gnss.receiver.eph = 1.f;
		gnss.receiver.epv = 2.f;

		location_sent = false;
		return _gnss_pub.publish(gnss) && _stream->request_message() && location_sent;
	}

	uORB::Publication<vehicle_gnss_s> _gnss_pub{ORB_ID(vehicle_gnss)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamOpenDroneIdLocation::new_instance(nullptr)};
};

TEST_F(MavlinkOpenDroneIdLocationTest, AltitudeGeodeticUsesEllipsoidHeight)
{
	// MSL 100 m, geoid separation ~5 m: geodetic must be the ellipsoid height.
	ASSERT_TRUE(send(100.0, 105.4, sensor_gnss_s::FIX_TYPE_3D));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, 105.f);
}

TEST_F(MavlinkOpenDroneIdLocationTest, AltitudeGeodeticUnknownWithoutEllipsoid)
{
	ASSERT_TRUE(send(100.0, NAN, sensor_gnss_s::FIX_TYPE_3D));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, -1000.f);
}

TEST_F(MavlinkOpenDroneIdLocationTest, AltitudeGeodeticUnknownWithout3DFix)
{
	ASSERT_TRUE(send(100.0, 105.4, sensor_gnss_s::FIX_TYPE_2D));
	EXPECT_FLOAT_EQ(sent_location.altitude_geodetic, -1000.f);
}
