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
#include "RangeFinderSelector.hpp"

using Range = vehicle_distance_sensor_s;

class RangeFinderSelectorTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		_sensor.timestamp = 2000000;
		_sensor.device_id = 42;
		_sensor.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
		_sensor.min_distance = 0.2f;
		_sensor.max_distance = 10.f;
		_sensor.current_distance = 3.f;
		_sensor.signal_quality = -1;
		_flow.timestamp = _sensor.timestamp;
		_flow.device_id = 17;
		_flow.distance_available = true;
		_flow.distance_m = 2.f;
		_flow.min_ground_distance = 0.1f;
		_flow.max_ground_distance = 6.f;
		_flow.quality = 255;
	}

	RangeFinderSelector _selector;
	distance_sensor_s _sensor{};
	sensor_optical_flow_s _flow{};
	Range _out{};
};

TEST_F(RangeFinderSelectorTest, OnlyDownwardAndBuiltInRange)
{
	_sensor.orientation = distance_sensor_s::ROTATION_FORWARD_FACING;
	EXPECT_FALSE(_selector.update(_sensor.timestamp, 0, _sensor, _out));
	_flow.distance_available = false;
	EXPECT_FALSE(_selector.update(_flow.timestamp, 0, _flow, _out));
	_flow.distance_available = true;
	ASSERT_TRUE(_selector.update(_flow.timestamp, 1, _flow, _out));
	EXPECT_EQ(_out.source, Range::SOURCE_OPTICAL_FLOW);
	EXPECT_EQ(_out.selection_count, 0);
	EXPECT_EQ(_out.signal_quality, 100);
	EXPECT_TRUE(std::isnan(_out.variance));
	EXPECT_FLOAT_EQ(_out.min_distance, 0.1f);
	EXPECT_FLOAT_EQ(_out.max_distance, 6.f);
}

TEST_F(RangeFinderSelectorTest, OnlySilenceReleasesSelection)
{
	ASSERT_TRUE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	EXPECT_EQ(_out.source, Range::SOURCE_DISTANCE_SENSOR);
	EXPECT_EQ(_out.selection_count, 0);
	EXPECT_FALSE(_selector.update(_flow.timestamp, 0, _flow, _out));

	_sensor.current_distance = NAN;
	_sensor.timestamp += 900000;
	ASSERT_TRUE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	EXPECT_EQ(_out.state, Range::STATE_NO_RETURN);
	_flow.timestamp = _sensor.timestamp + 999999;
	EXPECT_FALSE(_selector.update(_flow.timestamp, 0, _flow, _out));
	_flow.timestamp++;
	ASSERT_TRUE(_selector.update(_flow.timestamp, 0, _flow, _out));
	EXPECT_EQ(_out.selection_count, 1);
	EXPECT_EQ(_out.device_id, _flow.device_id);

	// A returning dedicated sensor cannot preempt a live flow range.
	_sensor.timestamp = _flow.timestamp + 100000;
	EXPECT_FALSE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	_sensor.timestamp += 1000000;
	ASSERT_TRUE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	EXPECT_EQ(_out.selection_count, 2);
	EXPECT_EQ(_out.device_id, _sensor.device_id);
}

TEST_F(RangeFinderSelectorTest, SeparateInstancesWithoutDeviceIds)
{
	_sensor.device_id = 0;
	ASSERT_TRUE(_selector.update(_sensor.timestamp, 0, _sensor, _out));
	_sensor.timestamp += 500000;
	EXPECT_FALSE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	_sensor.timestamp += 500000;
	ASSERT_TRUE(_selector.update(_sensor.timestamp, 1, _sensor, _out));
	EXPECT_EQ(_out.selection_count, 1);
}

TEST_F(RangeFinderSelectorTest, InclusiveLimitsAndMissingReturns)
{
	_selector.setParameters(0.f, 1.f, 0.f, 0.f, 0.f, 0.f);
	const struct {
		float distance;
		uint8_t state;
	} cases[] = {
		{0.1f, Range::STATE_TOO_CLOSE},
		{0.2f, Range::STATE_VALID},
		{10.f, Range::STATE_VALID},
		{10.1f, Range::STATE_NO_RETURN},
		{NAN, Range::STATE_NO_RETURN},
		{INFINITY, Range::STATE_NO_RETURN}
	};

	for (const auto &test : cases) {
		_sensor.current_distance = test.distance;
		_sensor.timestamp += 20000;
		ASSERT_TRUE(_selector.update(_sensor.timestamp, 0, _sensor, _out));
		EXPECT_EQ(_out.state, test.state);
		EXPECT_EQ(_out.signal_quality, -1);
		EXPECT_EQ(_out.selection_count, 0);
	}
}

TEST_F(RangeFinderSelectorTest, QualityMustRecoverContinuously)
{
	_selector.setParameters(0.f, 0.5f, 0.f, 0.f, 0.f, 0.f);
	auto feed = [&](uint64_t dt, int8_t quality, uint8_t state) {
		_sensor.timestamp += dt;
		_sensor.signal_quality = quality;
		ASSERT_TRUE(_selector.update(_sensor.timestamp, 0, _sensor, _out));
		EXPECT_EQ(_out.state, state);
	};
	feed(0, 70, Range::STATE_BAD_QUALITY);
	feed(500000, 70, Range::STATE_VALID);
	feed(10000, 0, Range::STATE_BAD_QUALITY);
	feed(10000, 1, Range::STATE_BAD_QUALITY);
	feed(499999, 1, Range::STATE_BAD_QUALITY);
	feed(1, 80, Range::STATE_VALID);
	feed(1100000, 80, Range::STATE_BAD_QUALITY);
	EXPECT_EQ(_out.selection_count, 0);
}

TEST_F(RangeFinderSelectorTest, DelayAndMounting)
{
	_selector.setParameters(5.5f, 0.f, 0.5f, 0.1f, -0.2f, 0.3f);
	_sensor.variance = 0.04f;
	ASSERT_TRUE(_selector.update(_sensor.timestamp + 100, 0, _sensor, _out));
	EXPECT_EQ(_out.timestamp, _sensor.timestamp + 100);
	EXPECT_EQ(_out.timestamp_sample, _sensor.timestamp - 5500);
	EXPECT_FLOAT_EQ(_out.distance, 3.f);
	EXPECT_FLOAT_EQ(_out.variance, 0.04f);
	EXPECT_NEAR(_out.beam_direction[0], 0.479426f, 1e-6f);
	EXPECT_FLOAT_EQ(_out.beam_direction[1], 0.f);
	EXPECT_NEAR(_out.beam_direction[2], 0.877583f, 1e-6f);
	EXPECT_NEAR(hypotf(_out.beam_direction[0], _out.beam_direction[2]), 1.f, 1e-6f);
	EXPECT_FLOAT_EQ(_out.position[0], 0.1f);
	EXPECT_FLOAT_EQ(_out.position[1], -0.2f);
	EXPECT_FLOAT_EQ(_out.position[2], 0.3f);
}

TEST_F(RangeFinderSelectorTest, FlowSampleTimeAndQuality)
{
	_selector.setParameters(5.f, 0.f, 0.f, 0.f, 0.f, 0.f);
	_flow.timestamp_sample = _flow.timestamp - 3000;
	_flow.quality = 1;
	ASSERT_TRUE(_selector.update(_flow.timestamp, 0, _flow, _out));
	EXPECT_EQ(_out.timestamp_sample, _flow.timestamp_sample - 5000);
	EXPECT_EQ(_out.signal_quality, 1);
	EXPECT_EQ(_out.state, Range::STATE_VALID);
	_flow.timestamp += 20000;
	_flow.quality = 0;
	ASSERT_TRUE(_selector.update(_flow.timestamp, 0, _flow, _out));
	EXPECT_EQ(_out.state, Range::STATE_BAD_QUALITY);

	_flow.distance_available = false;
	_flow.timestamp += 20000;
	ASSERT_TRUE(_selector.update(_flow.timestamp, 0, _flow, _out));
	EXPECT_EQ(_out.state, Range::STATE_NO_RETURN);
	EXPECT_TRUE(std::isnan(_out.distance));
}
