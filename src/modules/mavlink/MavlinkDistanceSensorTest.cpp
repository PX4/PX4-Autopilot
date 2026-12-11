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

#include "mavlink_main.h"

static uint8_t sent_type;

static void capture_distance_sensor(const mavlink_distance_sensor_t *msg)
{
	sent_type = msg->type;
}

#define mavlink_msg_distance_sensor_send_struct(channel, msg) capture_distance_sensor(msg)
#include "streams/DISTANCE_SENSOR.hpp"
#undef mavlink_msg_distance_sensor_send_struct

TEST(MavlinkDistanceSensorTest, PreservesSensorType)
{
	uORB::Publication<distance_sensor_s> publication{ORB_ID(distance_sensor)};
	std::unique_ptr<MavlinkStream> stream{MavlinkStreamDistanceSensor::new_instance(nullptr)};

	const struct {
		uint8_t uorb_type;
		MAV_DISTANCE_SENSOR mavlink_type;
	} cases[] = {
		{distance_sensor_s::MAV_DISTANCE_SENSOR_RADAR, MAV_DISTANCE_SENSOR_RADAR},
		{distance_sensor_s::MAV_DISTANCE_SENSOR_LASER, MAV_DISTANCE_SENSOR_LASER},
		{distance_sensor_s::MAV_DISTANCE_SENSOR_ULTRASOUND, MAV_DISTANCE_SENSOR_ULTRASOUND},
		{distance_sensor_s::MAV_DISTANCE_SENSOR_INFRARED, MAV_DISTANCE_SENSOR_INFRARED},
		{UINT8_MAX, MAV_DISTANCE_SENSOR_LASER},
	};

	for (const auto &test_case : cases) {
		SCOPED_TRACE(static_cast<unsigned>(test_case.uorb_type));
		distance_sensor_s sensor{};
		sensor.timestamp = hrt_absolute_time();
		sensor.type = test_case.uorb_type;

		sent_type = UINT8_MAX;
		ASSERT_TRUE(publication.publish(sensor));
		ASSERT_TRUE(stream->request_message());
		EXPECT_EQ(sent_type, test_case.mavlink_type);
	}
}
