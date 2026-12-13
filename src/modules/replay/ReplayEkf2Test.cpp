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
#include <atomic>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include <fstream>
#include <string>
#include <vector>

#include <lib/parameters/param.h>
#include <modules/logger/messages.h>
#include <modules/sensors/vehicle_distance_sensor/VehicleDistanceSensor.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/vehicle_distance_sensor.h>

#include "ReplayEkf2.hpp"

namespace px4
{
class ReplayEkf2TestPeer : public ReplayEkf2
{
public:
	void registerSubscription(uint16_t msg_id, const orb_metadata *meta, uint8_t multi_id,
				  std::streampos first_pos, uint64_t first_ts)
	{
		if (_subscriptions.size() <= msg_id) {
			_subscriptions.resize(msg_id + 1, nullptr);
		}

		auto *sub = new Subscription();
		sub->orb_meta = meta;
		sub->multi_id = multi_id;
		sub->timestamp_offset = 0;
		sub->next_read_pos = first_pos;
		sub->next_timestamp = first_ts;
		_subscriptions[msg_id] = sub;
		onSubscriptionAdded(*sub, msg_id);
	}

	bool stepSynthesize(uint64_t up_to_ts, std::ifstream &file)
	{
		return synthesizeVehicleDistanceSensor(up_to_ts, file);
	}

	void refreshParams()
	{
		updateRangeSelectorParams();
	}

	bool stepPublishEkf2Topics(const ekf2_timestamps_s &ts, std::ifstream &file)
	{
		return publishEkf2Topics(ts, file);
	}
};
} // namespace px4

using namespace px4;

namespace
{
using ReplayEkf2Harness = px4::ReplayEkf2TestPeer;

distance_sensor_s makeDistance(uint64_t ts, uint32_t device_id, float dist_m)
{
	distance_sensor_s s{};
	s.timestamp = ts;
	s.device_id = device_id;
	s.min_distance = 0.2f;
	s.max_distance = 20.f;
	s.current_distance = dist_m;
	s.variance = 0.02f;
	s.signal_quality = 100;
	s.type = distance_sensor_s::MAV_DISTANCE_SENSOR_LASER;
	s.orientation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
	s.mode = distance_sensor_s::MODE_ENABLED;
	return s;
}

sensor_optical_flow_s makeFlow(uint64_t ts, uint32_t device_id, float dist_m)
{
	sensor_optical_flow_s f{};
	f.timestamp = ts;
	f.timestamp_sample = ts;
	f.device_id = device_id;
	f.distance_m = dist_m;
	f.distance_available = true;
	f.min_ground_distance = 0.2f;
	f.max_ground_distance = 10.f;
	f.quality = 200;
	return f;
}

template<typename T>
std::streampos writeUlogDataRecord(std::ofstream &out, uint16_t msg_id, const orb_metadata *meta, const T &sample)
{
	const std::streampos pos = out.tellp();
	ulog_message_header_s hdr{};
	hdr.msg_size = static_cast<uint16_t>(meta->o_size_no_padding + sizeof(msg_id));
	hdr.msg_type = static_cast<uint8_t>(ULogMessageType::DATA);
	out.write(reinterpret_cast<const char *>(&hdr), ULOG_MSG_HEADER_LEN);
	out.write(reinterpret_cast<const char *>(&msg_id), sizeof(msg_id));
	out.write(reinterpret_cast<const char *>(&sample), meta->o_size_no_padding);
	return pos;
}

struct ParamParent : public ModuleParams {
	ParamParent() : ModuleParams(nullptr) {}
	void triggerUpdate() { updateParams(); }
};

struct LiveBatchRunner {
	ParamParent parent{};
	sensors::VehicleDistanceSensor live{&parent};
	uORB::PublicationMulti<distance_sensor_s> dist_pub[2] {
		uORB::PublicationMulti<distance_sensor_s>{ORB_ID(distance_sensor)},
		uORB::PublicationMulti<distance_sensor_s>{ORB_ID(distance_sensor)},
	};
	uORB::PublicationMulti<sensor_optical_flow_s> flow_pub{ORB_ID(sensor_optical_flow)};
	uORB::Subscription vds_sub{ORB_ID(vehicle_distance_sensor)};

	LiveBatchRunner()
	{
		dist_pub[0].advertise();
		dist_pub[1].advertise();
		flow_pub.advertise();
	}

	void drainPending()
	{
		vehicle_distance_sensor_s dummy{};

		while (vds_sub.update(&dummy)) {}
	}

	std::vector<vehicle_distance_sensor_s> runBatch(uint64_t batch_now,
			const std::vector<std::pair<uint8_t, distance_sensor_s>> &dists,
			const std::vector<sensor_optical_flow_s> &flows)
	{
		drainPending();

		for (const auto &kv : dists) {
			dist_pub[kv.first].publish(kv.second);
		}

		for (const auto &f : flows) {
			flow_pub.publish(f);
		}

		live.update(batch_now);

		std::vector<vehicle_distance_sensor_s> out;
		vehicle_distance_sensor_s msg{};

		while (vds_sub.update(&msg)) {
			out.push_back(msg);
		}

		return out;
	}
};

void expectVdsMatches(const std::vector<vehicle_distance_sensor_s> &replay_out,
		      const std::vector<vehicle_distance_sensor_s> &live_out,
		      const char *label)
{
	ASSERT_EQ(replay_out.size(), live_out.size()) << label;

	for (size_t i = 0; i < replay_out.size(); i++) {
		EXPECT_EQ(replay_out[i].source, live_out[i].source) << label << " frame " << i;
		EXPECT_EQ(replay_out[i].device_id, live_out[i].device_id) << label << " frame " << i;
		EXPECT_EQ(replay_out[i].selection_count, live_out[i].selection_count) << label << " frame " << i;
		EXPECT_EQ(replay_out[i].state, live_out[i].state) << label << " frame " << i;
		EXPECT_EQ(replay_out[i].timestamp_sample, live_out[i].timestamp_sample) << label << " frame " << i;
		EXPECT_NEAR(replay_out[i].beam_direction[0], live_out[i].beam_direction[0], 1e-5f) << label << " frame " << i;
		EXPECT_NEAR(replay_out[i].beam_direction[2], live_out[i].beam_direction[2], 1e-5f) << label << " frame " << i;
	}
}

class ReplayEkf2Test : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
		static std::atomic<uint32_t> counter{0};
		_tmp_path = "/tmp/test_replay_ekf2_synth_" + std::to_string(static_cast<long>(getpid()))
			    + "_" + std::to_string(counter.fetch_add(1)) + ".ulg";
	}

	void TearDown() override
	{
		std::remove(_tmp_path.c_str());
	}

	std::string _tmp_path;
};

TEST_F(ReplayEkf2Test, MatchesLivePriorityAcrossSameBatchOrderStaleSwitchAndDynamicPitch)
{
	// Scenario covers:
	// 1. Same batch, different timestamps: flow arrives at t+1 ms, dedicated dist arrives at t+2 ms (batch at t+10 ms).
	//    Live VehicleDistanceSensor picks dedicated; replay must match.
	// 2. Equal timestamps in same batch.
	// 3. Reverse ULog subscription registration order (distance_sensor multi_id=1 registered before multi_id=0).
	// 4. Stale/expired primary switch (dedicated stops > 1 s -> switches to optical flow).
	// 5. Dynamic SENS_RNG_PITCH parameter update via parameter_update topic.

	struct Batch {
		uint64_t now;
		std::vector<std::pair<uint8_t, distance_sensor_s>> dists;
		std::vector<sensor_optical_flow_s> flows;
		bool change_pitch{false};
	};

	std::vector<Batch> batches;
	// Batch 0: flow earlier (1,001,000), dedicated multi_id=1 (1,002,000), dedicated multi_id=0 (1,003,000) -> must pick multi_id=0 (ID 100)
	batches.push_back({1'010'000,
		{{1, makeDistance(1'002'000, 101, 2.5f)}, {0, makeDistance(1'003'000, 100, 2.0f)}},
		{makeFlow(1'001'000, 200, 2.2f)}});
	// Batch 1: equal timestamps (1,060,000)
	batches.push_back({1'060'000,
		{{0, makeDistance(1'060'000, 100, 2.0f)}, {1, makeDistance(1'060'000, 101, 2.5f)}},
		{makeFlow(1'060'000, 200, 2.2f)}});
	// Batch 2: dynamic SENS_RNG_PITCH change to 0.2 rad
	batches.push_back({1'110'000,
		{{0, makeDistance(1'110'000, 100, 2.0f)}},
		{makeFlow(1'110'000, 200, 2.2f)},
		true});
	// Batch 3: dedicated sensors stop for > 1 s (RangeFinderSelector::TimeoutUs); flow takes over
	batches.push_back({2'200'000,
	{},
	{makeFlow(2'195'000, 200, 2.3f)}});

	// Write ULog data stream with reverse distance_sensor registration (msg_id 0 -> multi_id 1, msg_id 1 -> multi_id 0, msg_id 2 -> flow 0)
	std::streampos first_d1 = -1;
	std::streampos first_d0 = -1;
	std::streampos first_f0 = -1;
	uint64_t ts_d1 = 0;
	uint64_t ts_d0 = 0;
	uint64_t ts_f0 = 0;

	{
		std::ofstream out(_tmp_path, std::ios::binary);
		ASSERT_TRUE(out.is_open());

		for (const auto &b : batches) {
			for (const auto &f : b.flows) {
				const std::streampos pos = writeUlogDataRecord(out, 2, ORB_ID(sensor_optical_flow), f);

				if (first_f0 == std::streampos(-1)) {
					first_f0 = pos;
					ts_f0 = f.timestamp;
				}
			}

			for (const auto &kv : b.dists) {
				const uint16_t msg_id = (kv.first == 1) ? 0 : 1;
				const std::streampos pos = writeUlogDataRecord(out, msg_id, ORB_ID(distance_sensor), kv.second);

				if (kv.first == 1 && first_d1 == std::streampos(-1)) {
					first_d1 = pos;
					ts_d1 = kv.second.timestamp;

				} else if (kv.first == 0 && first_d0 == std::streampos(-1)) {
					first_d0 = pos;
					ts_d0 = kv.second.timestamp;
				}
			}
		}
	}

	// Run live VehicleDistanceSensor first
	LiveBatchRunner live_runner;
	std::vector<vehicle_distance_sensor_s> live_frames;

	for (const auto &b : batches) {
		if (b.change_pitch) {
			float pitch = 0.2f;
			param_set(param_find("SENS_RNG_PITCH"), &pitch);
			live_runner.parent.triggerUpdate();
		}

		auto res = live_runner.runBatch(b.now, b.dists, b.flows);
		live_frames.insert(live_frames.end(), res.begin(), res.end());
	}

	// Reset SENS_RNG_PITCH back to 0 for ReplayEkf2 run
	{
		float pitch = 0.f;
		param_set(param_find("SENS_RNG_PITCH"), &pitch);
	}

	ReplayEkf2Harness replay;
	replay.refreshParams();
	// Intentionally register multi_id=1 before multi_id=0 and flow alongside them
	replay.registerSubscription(0, ORB_ID(distance_sensor), 1, first_d1, ts_d1);
	replay.registerSubscription(1, ORB_ID(distance_sensor), 0, first_d0, ts_d0);
	replay.registerSubscription(2, ORB_ID(sensor_optical_flow), 0, first_f0, ts_f0);

	std::ifstream in(_tmp_path, std::ios::binary);
	ASSERT_TRUE(in.is_open());

	uORB::Subscription vds_sub{ORB_ID(vehicle_distance_sensor)};
	vehicle_distance_sensor_s drain{};

	while (vds_sub.update(&drain)) {}

	uORB::Publication<parameter_update_s> param_pub{ORB_ID(parameter_update)};
	std::vector<vehicle_distance_sensor_s> replay_frames;

	for (const auto &b : batches) {
		if (b.change_pitch) {
			float pitch = 0.2f;
			param_set(param_find("SENS_RNG_PITCH"), &pitch);
			parameter_update_s pu{};
			pu.timestamp = b.now;
			param_pub.publish(pu);
		}

		replay.stepSynthesize(b.now, in);

		vehicle_distance_sensor_s msg{};

		while (vds_sub.update(&msg)) {
			replay_frames.push_back(msg);
		}
	}

	ASSERT_EQ(live_frames.size(), 4u);
	// Verify expected semantics before frame-by-frame equivalence
	EXPECT_EQ(live_frames[0].source, vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR);
	EXPECT_EQ(live_frames[0].device_id, 100u);
	EXPECT_NEAR(live_frames[2].beam_direction[0], sinf(0.2f), 1e-5f);
	EXPECT_EQ(live_frames[3].source, vehicle_distance_sensor_s::SOURCE_OPTICAL_FLOW);
	EXPECT_EQ(live_frames[3].device_id, 200u);

	expectVdsMatches(replay_frames, live_frames, "multi_source_priority_and_switch");
}

TEST_F(ReplayEkf2Test, SynthesizesEvenWhenLegacyRelativeTimestampInvalid)
{
	// Legacy logs where ekf2_timestamps.distance_sensor_timestamp_rel == RELATIVE_TIMESTAMP_INVALID
	// must still synthesize vehicle_distance_sensor up to ekf2_timestamps.timestamp.
	distance_sensor_s d0 = makeDistance(1'005'000, 100, 2.0f);
	d0.signal_quality = -1;
	float delay_ms = 0.f;
	param_set(param_find("SENS_RNG_DELAY"), &delay_ms);
	std::streampos pos_d0 = -1;

	{
		std::ofstream out(_tmp_path, std::ios::binary);
		ASSERT_TRUE(out.is_open());
		pos_d0 = writeUlogDataRecord(out, 0, ORB_ID(distance_sensor), d0);
	}

	ReplayEkf2Harness replay;
	replay.refreshParams();
	replay.registerSubscription(0, ORB_ID(distance_sensor), 0, pos_d0, d0.timestamp);

	std::ifstream in(_tmp_path, std::ios::binary);
	ASSERT_TRUE(in.is_open());

	uORB::Subscription vds_sub{ORB_ID(vehicle_distance_sensor)};
	vehicle_distance_sensor_s msg{};

	while (vds_sub.update(&msg)) {}

	ekf2_timestamps_s ts{};
	ts.timestamp = 1'010'000;
	ts.airspeed_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.airspeed_validated_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.distance_sensor_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.optical_flow_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.vehicle_air_data_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.vehicle_magnetometer_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;
	ts.visual_odometry_timestamp_rel = ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID;

	replay.stepPublishEkf2Topics(ts, in);

	ASSERT_TRUE(vds_sub.update(&msg));
	EXPECT_EQ(msg.source, vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR);
	EXPECT_EQ(msg.device_id, 100u);
	EXPECT_EQ(msg.state, vehicle_distance_sensor_s::STATE_VALID);
	EXPECT_EQ(msg.timestamp_sample, d0.timestamp);
}

} // namespace
