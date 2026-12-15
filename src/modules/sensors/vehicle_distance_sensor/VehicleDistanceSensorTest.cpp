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

#include <cmath>
#include <gtest/gtest.h>
#include "VehicleDistanceSensor.hpp"

TEST(VehicleDistanceSensorTest, DedicatedSourcePublishesEveryReturn)
{
	sensors::VehicleDistanceSensor publisher(nullptr);
	uORB::Subscription output{ORB_ID(vehicle_distance_sensor)};
	uORB::Publication<sensor_optical_flow_s> flow_pub{ORB_ID(sensor_optical_flow)};
	uORB::Publication<distance_sensor_s> distance_pub{ORB_ID(distance_sensor)};

	// The functional runner keeps uORB alive across test iterations.
	vehicle_distance_sensor_s out{};
	output.copy(&out);

	sensor_optical_flow_s flow{};
	flow.timestamp = 2000000;
	flow.distance_available = true;
	flow.distance_m = 4.f;
	ASSERT_TRUE(flow_pub.publish(flow));

	distance_sensor_s sensor{};
	sensor.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
	sensor.timestamp = flow.timestamp;
	sensor.device_id = 7;
	sensor.signal_quality = -1;
	sensor.min_distance = 0.2f;
	sensor.max_distance = 8.f;
	sensor.current_distance = 3.f;
	ASSERT_TRUE(distance_pub.publish(sensor));
	publisher.update(sensor.timestamp);

	ASSERT_TRUE(output.update(&out));
	EXPECT_EQ(out.source, vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR);
	EXPECT_EQ(out.state, vehicle_distance_sensor_s::STATE_VALID);
	EXPECT_EQ(out.device_id, sensor.device_id);
	EXPECT_FALSE(output.updated());

	// Invalid returns must make it to the consumer, even when it reads them in a batch.
	sensor.timestamp += 20000;
	sensor.current_distance = 0.1f;
	ASSERT_TRUE(distance_pub.publish(sensor));
	publisher.update(sensor.timestamp);
	sensor.timestamp += 20000;
	sensor.current_distance = NAN;
	ASSERT_TRUE(distance_pub.publish(sensor));
	publisher.update(sensor.timestamp);

	ASSERT_TRUE(output.update(&out));
	EXPECT_EQ(out.state, vehicle_distance_sensor_s::STATE_TOO_CLOSE);
	ASSERT_TRUE(output.update(&out));
	EXPECT_EQ(out.state, vehicle_distance_sensor_s::STATE_NO_RETURN);
	EXPECT_EQ(out.timestamp, sensor.timestamp);
	EXPECT_TRUE(std::isnan(out.distance));
	EXPECT_FALSE(output.updated());

	flow.timestamp = sensor.timestamp + 1000000;
	flow.device_id = 11;
	flow.quality = 0;
	flow.max_ground_distance = 6.f;
	ASSERT_TRUE(flow_pub.publish(flow));
	publisher.update(flow.timestamp);
	ASSERT_TRUE(output.update(&out));
	EXPECT_EQ(out.source, vehicle_distance_sensor_s::SOURCE_OPTICAL_FLOW);
	EXPECT_EQ(out.selection_count, 1);
	EXPECT_EQ(out.state, vehicle_distance_sensor_s::STATE_BAD_QUALITY);
	EXPECT_FALSE(output.updated());
}
