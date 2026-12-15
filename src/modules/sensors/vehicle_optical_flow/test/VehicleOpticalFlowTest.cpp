/****************************************************************************
 *
 *   Copyright (c) 2024-2026 PX4 Development Team. All rights reserved.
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
#include "../VehicleOpticalFlow.hpp"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/uORBManager.hpp>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/vehicle_distance_sensor.h>
#include <uORB/topics/vehicle_optical_flow.h>

static vehicle_distance_sensor_s createVehicleDistanceMessage(uint64_t ts, uint8_t state, float distance,
		uint8_t selection_count = 1)
{
	vehicle_distance_sensor_s message{};
	message.timestamp = ts;
	message.timestamp_sample = ts;
	message.source = vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR;
	message.selection_count = selection_count;
	message.distance = distance;
	message.min_distance = 0.2f;
	message.max_distance = 50.f;
	message.signal_quality = 100;
	message.state = state;
	message.beam_direction[2] = 1.f;
	return message;
}

static sensor_optical_flow_s createRawFlowMessage(uint64_t ts, uint32_t integration_us, float raw_dist_m)
{
	sensor_optical_flow_s flow{};
	flow.timestamp = ts;
	flow.timestamp_sample = ts;
	flow.device_id = 42;
	flow.integration_timespan_us = integration_us;
	flow.pixel_flow[0] = 0.01f;
	flow.pixel_flow[1] = -0.01f;
	flow.delta_angle_available = true;
	flow.distance_available = true;
	flow.distance_m = raw_dist_m;
	flow.quality = 200;
	return flow;
}

class VehicleOpticalFlowTest : public ::testing::Test
{
public:
	class VehicleOpticalFlowTestable : public sensors::VehicleOpticalFlow
	{
	public:
		using sensors::VehicleOpticalFlow::VehicleOpticalFlow;

		void UpdatePublic() { VehicleOpticalFlow::Update(); }
	};

	void SetUp() override
	{
		uORB::Manager::initialize();
		param_control_autosave(false);
		_flow_slot_binder.init("SENS_FLOW%u_ID", sensors::VehicleOpticalFlow::MAX_FLOW_INSTANCES);
	}

	SensorSlotBinder _flow_slot_binder{};
	sensors::VehicleOpticalFlow::Publications _flow_pubs{};
};

TEST_F(VehicleOpticalFlowTest, UsesQualifiedTopicNotRawFlowDistance)
{
	uORB::Publication<vehicle_distance_sensor_s> vds_pub{ORB_ID(vehicle_distance_sensor)};
	uORB::Publication<sensor_optical_flow_s> raw_flow_pub{ORB_ID(sensor_optical_flow)};
	uORB::Subscription flow_out_sub{ORB_ID(vehicle_optical_flow)};
	VehicleOpticalFlowTestable testable{0, _flow_slot_binder, _flow_pubs};

	// Qualified distance is 2.0 m while raw optical flow carries 4.0 m: must publish 2.0 m.
	const uint64_t t0 = 1'000'000;
	vds_pub.publish(createVehicleDistanceMessage(t0, vehicle_distance_sensor_s::STATE_VALID, 2.0f, 1));
	raw_flow_pub.publish(createRawFlowMessage(t0 + 10'000, 20'000, 4.0f));
	testable.UpdatePublic();

	vehicle_optical_flow_s out{};
	ASSERT_TRUE(flow_out_sub.update(&out));
	EXPECT_FLOAT_EQ(out.distance_m, 2.0f);

	// When qualified distance becomes BAD_QUALITY, raw flow's 4.0 m must NOT bypass it.
	vds_pub.publish(createVehicleDistanceMessage(t0 + 30'000, vehicle_distance_sensor_s::STATE_BAD_QUALITY, 2.0f, 1));
	raw_flow_pub.publish(createRawFlowMessage(t0 + 40'000, 20'000, 4.0f));
	testable.UpdatePublic();

	ASSERT_TRUE(flow_out_sub.update(&out));
	EXPECT_FALSE(PX4_ISFINITE(out.distance_m));
}

TEST_F(VehicleOpticalFlowTest, SourceSwitchClearsAccumulatedDistanceAndRespectsAgeLimit)
{
	uORB::Publication<vehicle_distance_sensor_s> vds_pub{ORB_ID(vehicle_distance_sensor)};
	uORB::Publication<sensor_optical_flow_s> raw_flow_pub{ORB_ID(sensor_optical_flow)};
	uORB::Subscription flow_out_sub{ORB_ID(vehicle_optical_flow)};
	VehicleOpticalFlowTestable testable{0, _flow_slot_binder, _flow_pubs};

	vehicle_optical_flow_s out{};

	while (flow_out_sub.update(&out)) {}

	// First sub-frame (10 ms < 14.3 ms publish interval) accumulates 2.0 m from source 1.
	const uint64_t t0 = 2'000'000;
	vds_pub.publish(createVehicleDistanceMessage(t0, vehicle_distance_sensor_s::STATE_VALID, 2.0f, 1));
	raw_flow_pub.publish(createRawFlowMessage(t0 + 5'000, 10'000, 9.0f));
	testable.UpdatePublic();
	EXPECT_FALSE(flow_out_sub.update(&out));

	// Source switches to selection_count=2 with 4.0 m: accumulated 2.0 m must be cleared (output 4.0, not 3.0).
	vds_pub.publish(createVehicleDistanceMessage(t0 + 12'000, vehicle_distance_sensor_s::STATE_VALID, 4.0f, 2));
	raw_flow_pub.publish(createRawFlowMessage(t0 + 15'000, 10'000, 9.0f));
	testable.UpdatePublic();
	ASSERT_TRUE(flow_out_sub.update(&out));
	EXPECT_FLOAT_EQ(out.distance_m, 4.0f);

	// Exact age boundary: 99,999 us matches, 100,000 us does not.
	const uint64_t t_rng = 3'000'000;
	vds_pub.publish(createVehicleDistanceMessage(t_rng, vehicle_distance_sensor_s::STATE_VALID, 2.5f, 3));
	raw_flow_pub.publish(createRawFlowMessage(t_rng + 99'999, 20'000, 9.0f));
	testable.UpdatePublic();
	ASSERT_TRUE(flow_out_sub.update(&out));
	EXPECT_FLOAT_EQ(out.distance_m, 2.5f);

	raw_flow_pub.publish(createRawFlowMessage(t_rng + 100'000, 20'000, 9.0f));
	testable.UpdatePublic();
	ASSERT_TRUE(flow_out_sub.update(&out));
	EXPECT_FALSE(PX4_ISFINITE(out.distance_m));
}
