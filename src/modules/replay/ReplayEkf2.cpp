/****************************************************************************
 *
 *   Copyright (c) 2016-2019 PX4 Development Team. All rights reserved.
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

#include <cstring>
#include <time.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/posix.h>

#include <lib/ekf2_timestamps/RelativeTimestamp.hpp>
#include <lib/parameters/param.h>

// for ekf2 replay
#include <uORB/topics/airspeed.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/estimator_fusion_control.h>
#include <uORB/topics/landing_target_pose.h>
#include <uORB/topics/launch_detection_status.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_distance_sensor.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_gnss.h>
#include <uORB/topics/vehicle_gnss_heading.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/vehicle_optical_flow.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/ranging_beacon.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/aux_global_position.h>

#include "ReplayEkf2.hpp"

namespace px4
{

bool
ReplayEkf2::handleTopicUpdate(Subscription &sub, void *data, std::ifstream &replay_file)
{
	if (sub.orb_meta == ORB_ID(ekf2_timestamps)) {
		ekf2_timestamps_s ekf2_timestamps;
		memcpy(&ekf2_timestamps, data, sub.orb_meta->o_size);

		if (!publishEkf2Topics(ekf2_timestamps, replay_file)) {
			return false;
		}

		// Wait for modules to process the data
		px4_lockstep_wait_for_components();

		return true;

	} else if (sub.orb_meta == ORB_ID(sensor_combined) && !_ekf2_timestamps_exists) {
		// No ekf2_timestamps topic, publish with approximate timestamps
		sensor_combined_s sensor_combined;
		memcpy(&sensor_combined, data, sub.orb_meta->o_size);

		if (!publishEkf2Topics(sensor_combined, replay_file)) {
			return false;
		}

		// Wait for modules to process the data
		px4_lockstep_wait_for_components();

		return true;

	} // else: do not publish

	return false;
}

void
ReplayEkf2::onSubscriptionAdded(Subscription &sub, uint16_t msg_id)
{
	const bool per_ekf2_instance = sub.orb_meta == ORB_ID(ekf2_timestamps)
				       || sub.orb_meta == ORB_ID(estimator_fusion_control);

	if (per_ekf2_instance && sub.multi_id != 0) {
		// only the first instance of a multi-EKF log is replayed
		sub.ignored = true;
		return;
	}

	if (sub.orb_meta == ORB_ID(sensor_combined)) {
		_sensor_combined_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(airspeed)) {
		_airspeed_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(airspeed_validated)) {
		_airspeed_validated_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_distance_sensor)) {
		_vehicle_distance_sensor_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(distance_sensor)) {
		insertSortedByMultiId(_distance_sensor_msg_ids, msg_id, sub.multi_id);

	} else if (sub.orb_meta == ORB_ID(sensor_optical_flow)) {
		insertSortedByMultiId(_sensor_optical_flow_msg_ids, msg_id, sub.multi_id);

	} else if (sub.orb_meta == ORB_ID(vehicle_optical_flow)) {
		_optical_flow_msg_ids.push_back(msg_id);

	} else if (sub.orb_meta == ORB_ID(vehicle_air_data)) {
		_vehicle_air_data_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_magnetometer)) {
		_vehicle_magnetometer_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_visual_odometry)) {
		_vehicle_visual_odometry_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(aux_global_position)) {
		_aux_global_position_msg_ids.push_back(msg_id);

	} else if (sub.orb_meta == ORB_ID(vehicle_local_position_groundtruth)) {
		_vehicle_local_position_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_attitude_groundtruth)) {
		_vehicle_attitude_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_global_position_groundtruth)) {
		_vehicle_global_position_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(ranging_beacon)) {
		_ranging_beacon_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_gnss)) {
		_vehicle_gnss_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_gnss_heading)) {
		_vehicle_gnss_heading_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_land_detected)) {
		_vehicle_land_detected_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_status)) {
		_vehicle_status_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(sensor_selection)) {
		_sensor_selection_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(launch_detection_status)) {
		_launch_detection_status_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(estimator_fusion_control)) {
		_estimator_fusion_control_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(ekf2_timestamps)) {
		_ekf2_timestamps_exists = true;

		if (_sensor_combined_msg_id != msg_id_invalid) {
			_subscriptions[_sensor_combined_msg_id]->ignored = true;
		}
	}

	// The main loop only drives ekf2_timestamps, everything ekf2 consumes is published from within
	// the lockstep barrier in publishEkf2Topics(). sensor_combined carries the same timestamp as
	// ekf2_timestamps, so leaving it to the main loop would let it win the tie and consume the
	// sample without publishing it, shifting the whole IMU stream one update ahead of the sensors.
	sub.ignored = sub.orb_meta != ORB_ID(ekf2_timestamps)
		      && !(sub.orb_meta == ORB_ID(sensor_combined) && !_ekf2_timestamps_exists);
}

bool
ReplayEkf2::publishEkf2Topics(sensor_combined_s &sensor_combined, std::ifstream &replay_file)
{
	findTimestampAndPublish(sensor_combined.timestamp, _airspeed_msg_id, replay_file);

	if (_vehicle_distance_sensor_msg_id != msg_id_invalid) {
		findTimestampAndPublish(sensor_combined.timestamp, _vehicle_distance_sensor_msg_id, replay_file);

	} else {
		synthesizeVehicleDistanceSensor(sensor_combined.timestamp, replay_file);
	}

	findTimestampAndPublish(sensor_combined.timestamp, _optical_flow_msg_ids, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_air_data_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_magnetometer_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_visual_odometry_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _aux_global_position_msg_ids, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _ranging_beacon_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_gnss_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_gnss_heading_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_land_detected_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_status_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _sensor_selection_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _launch_detection_status_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _estimator_fusion_control_msg_id, replay_file);

	// sensor_combined: publish last because ekf2 is polling on this
	if (_last_sensor_combined_timestamp > 0) {
		// Some samples might be missing so compensate for this by holding the last value
		const uint32_t true_dt = static_cast<uint32_t>(sensor_combined.timestamp - _last_sensor_combined_timestamp);
		sensor_combined.gyro_integral_dt = true_dt;
		sensor_combined.accelerometer_integral_dt = true_dt;
	}

	_last_sensor_combined_timestamp = sensor_combined.timestamp;

	publishSensorCombined(*_subscriptions[_sensor_combined_msg_id], &sensor_combined);

	return true;
}

bool
ReplayEkf2::publishEkf2Topics(const ekf2_timestamps_s &ekf2_timestamps, std::ifstream &replay_file)
{
	auto handle_sensor_publication = [&](int16_t timestamp_relative, uint16_t msg_id) {
		if (timestamp_relative != ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID) {
			const uint64_t latest_sample_timestamp = ekf2_relative_timestamp::latestSampleTimestamp(ekf2_timestamps.timestamp,
					timestamp_relative);
			findTimestampAndPublish(latest_sample_timestamp, msg_id, replay_file);
		}
	};



	handle_sensor_publication(ekf2_timestamps.airspeed_timestamp_rel, _airspeed_msg_id);
	handle_sensor_publication(ekf2_timestamps.airspeed_validated_timestamp_rel, _airspeed_validated_msg_id);

	if (_vehicle_distance_sensor_msg_id != msg_id_invalid) {
		handle_sensor_publication(ekf2_timestamps.distance_sensor_timestamp_rel, _vehicle_distance_sensor_msg_id);

	} else {
		synthesizeVehicleDistanceSensor(ekf2_timestamps.timestamp, replay_file);
	}

	handle_sensor_publication(ekf2_timestamps.vehicle_air_data_timestamp_rel, _vehicle_air_data_msg_id);
	handle_sensor_publication(ekf2_timestamps.vehicle_magnetometer_timestamp_rel, _vehicle_magnetometer_msg_id);
	handle_sensor_publication(ekf2_timestamps.visual_odometry_timestamp_rel, _vehicle_visual_odometry_msg_id);

	// These have no relative timestamp in ekf2_timestamps, so reproduce what the original run saw:
	// everything published up to the current ekf2 update. Publishing them here rather than from the
	// main loop keeps them inside the lockstep barrier, which is what makes the cycle they land in
	// reproducible.
	findTimestampAndPublish(ekf2_timestamps.timestamp, _optical_flow_msg_ids, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _aux_global_position_msg_ids, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _ranging_beacon_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_local_position_groundtruth_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_global_position_groundtruth_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_attitude_groundtruth_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_gnss_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_gnss_heading_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_land_detected_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _vehicle_status_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _sensor_selection_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _launch_detection_status_msg_id, replay_file);
	findTimestampAndPublish(ekf2_timestamps.timestamp, _estimator_fusion_control_msg_id, replay_file);

	// sensor_combined: publish last because ekf2 is polling on this
	return publishMatchingSensorCombined(ekf2_timestamps.timestamp, replay_file);
}

bool
ReplayEkf2::publishMatchingSensorCombined(uint64_t timestamp, std::ifstream &replay_file)
{
	if (_sensor_combined_msg_id == msg_id_invalid) {
		return false;
	}

	Subscription &sub = *_subscriptions[_sensor_combined_msg_id];

	while (sub.orb_meta && sub.next_timestamp < timestamp) {
		readTopicDataToBuffer(sub, replay_file);
		publishSensorCombined(sub, _read_buffer.data());
		memcpy(&_last_sensor_combined, _read_buffer.data(), sizeof(_last_sensor_combined));
		++_sensor_combined_unmatched;
		nextDataMessage(replay_file, sub, _sensor_combined_msg_id);
	}

	if (sub.orb_meta && sub.next_timestamp == timestamp) {
		readTopicDataToBuffer(sub, replay_file);
		publishSensorCombined(sub, _read_buffer.data());
		memcpy(&_last_sensor_combined, _read_buffer.data(), sizeof(_last_sensor_combined));
		nextDataMessage(replay_file, sub, _sensor_combined_msg_id);
		return true;
	}

	++_sensor_combined_missing;

	const bool stream_ended = !sub.orb_meta;

	if (stream_ended || _last_sensor_combined.timestamp == 0 || timestamp <= _last_sensor_combined.timestamp) {
		return false;
	}

	sensor_combined_s synthesized = _last_sensor_combined;
	const uint32_t dt = static_cast<uint32_t>(timestamp - _last_sensor_combined.timestamp);
	synthesized.timestamp = timestamp;
	synthesized.gyro_integral_dt = dt;
	synthesized.accelerometer_integral_dt = dt;
	_last_sensor_combined = synthesized;
	publishSensorCombined(sub, &synthesized);
	return true;
}

bool
ReplayEkf2::findTimestampAndPublish(uint64_t timestamp, uint16_t msg_id, std::ifstream &replay_file)
{
	if (msg_id == msg_id_invalid) {
		// could happen if a topic is not logged
		return false;
	}

	Subscription &sub = *_subscriptions[msg_id];

	bool topic_published = false;

	while (sub.next_timestamp <= timestamp && sub.orb_meta) {
		if (timestamp - sub.next_timestamp >= ekf2_relative_timestamp::kResolutionUs) {
			// Not the exact sample, publish but notify error
			PX4_DEBUG("No timestamp match found for topic %s (%" PRIu64 ", %" PRIu64 ")\n", sub.orb_meta->o_name,
				  sub.next_timestamp,
				  timestamp);
			++sub.approx_timestamp_counter;
		}

		readTopicDataToBuffer(sub, replay_file);
		publishTopic(sub, _read_buffer.data());
		topic_published = true;

		nextDataMessage(replay_file, sub, msg_id);
	}

	return topic_published;
}

bool
ReplayEkf2::findTimestampAndPublish(uint64_t timestamp, const std::vector<uint16_t> &msg_ids,
				    std::ifstream &replay_file)
{
	bool topic_published = false;

	for (uint16_t msg_id : msg_ids) {
		topic_published |= findTimestampAndPublish(timestamp, msg_id, replay_file);
	}

	return topic_published;
}

void
ReplayEkf2::updateRangeSelectorParams()
{
	float delay_ms = 0.f;
	float quality_time_s = 1.f;
	float pitch = 0.f;
	float pos_x = 0.f;
	float pos_y = 0.f;
	float pos_z = 0.f;

	auto load_param = [](const char *name, float & val) {
		const param_t handle = param_find(name);

		if (handle != PARAM_INVALID) {
			param_get(handle, &val);
		}
	};

	load_param("SENS_RNG_DELAY", delay_ms);
	load_param("SENS_RNG_QLTY_T", quality_time_s);
	load_param("SENS_RNG_PITCH", pitch);
	load_param("SENS_RNG_POS_X", pos_x);
	load_param("SENS_RNG_POS_Y", pos_y);
	load_param("SENS_RNG_POS_Z", pos_z);

	_range_selector.setParameters(delay_ms, quality_time_s, pitch, pos_x, pos_y, pos_z);
}

bool
ReplayEkf2::synthesizeVehicleDistanceSensor(uint64_t up_to_timestamp, std::ifstream &replay_file)
{
	if (_distance_sensor_msg_ids.empty() && _sensor_optical_flow_msg_ids.empty()) {
		return false;
	}

	if (_param_update_sub.updated()) {
		parameter_update_s param_update;
		_param_update_sub.copy(&param_update);
		updateRangeSelectorParams();
	}

	bool published = false;

	// Match live VehicleDistanceSensor::update(): within each ekf2 batch, drain dedicated
	// distance_sensor instances in ascending multi_id order before sensor_optical_flow instances,
	// preserving each stream's chronological sample order.
	published |= drainRangeSource<distance_sensor_s>(_distance_sensor_msg_ids, up_to_timestamp, replay_file);
	published |= drainRangeSource<sensor_optical_flow_s>(_sensor_optical_flow_msg_ids, up_to_timestamp, replay_file);

	return published;
}

void
ReplayEkf2::insertSortedByMultiId(std::vector<uint16_t> &msg_ids, uint16_t msg_id, uint8_t multi_id) const
{
	auto it = msg_ids.begin();

	while ((it != msg_ids.end()) && (_subscriptions[*it]->multi_id <= multi_id)) {
		++it;
	}

	msg_ids.insert(it, msg_id);
}

template<typename T>
bool
ReplayEkf2::drainRangeSource(const std::vector<uint16_t> &msg_ids, uint64_t up_to_timestamp, std::ifstream &replay_file)
{
	bool published = false;

	for (uint16_t msg_id : msg_ids) {
		Subscription &sub = *_subscriptions[msg_id];

		while (sub.orb_meta && (sub.next_timestamp <= up_to_timestamp)) {
			readTopicDataToBuffer(sub, replay_file);
			T sample{};
			memcpy(&sample, _read_buffer.data(), sizeof(sample));
			vehicle_distance_sensor_s vds{};

			if (_range_selector.update(up_to_timestamp, sub.multi_id, sample, vds)) {
				_vehicle_distance_sensor_pub.publish(vds);
				++_synthesized_vehicle_distance_sensor_count;
				published = true;
			}

			++sub.publication_counter;
			nextDataMessage(replay_file, sub, msg_id);
		}
	}

	return published;
}

void
ReplayEkf2::publishSensorCombined(Subscription &sub, void *data)
{
	const unsigned updates_before = _ekf2_update_signal.updates();

	if (!publishTopic(sub, data) || !_ekf2_sync_enabled) {
		return;
	}

	if (_ekf2_update_signal.waitForUpdateAfter(updates_before, kEkf2UpdateTimeoutMs)) {
		_ekf2_consecutive_timeouts = 0;
		return;
	}

	++_ekf2_update_timeouts;

	if (++_ekf2_consecutive_timeouts >= kEkf2MaxConsecutiveTimeouts) {
		PX4_ERR("ekf2 does not process sensor_combined, replay continues unsynchronized (results not reproducible)");
		_ekf2_sync_enabled = false;
	}
}

ReplayEkf2::Ekf2UpdateSignal::~Ekf2UpdateSignal()
{
	unregisterCallback();
	pthread_mutex_destroy(&_mutex);
	pthread_cond_destroy(&_cond);
}

void
ReplayEkf2::Ekf2UpdateSignal::call(unsigned generation)
{
	// runs on the publishing (ekf2) thread
	pthread_mutex_lock(&_mutex);
	++_updates;
	pthread_cond_signal(&_cond);
	pthread_mutex_unlock(&_mutex);
}

unsigned
ReplayEkf2::Ekf2UpdateSignal::updates()
{
	pthread_mutex_lock(&_mutex);
	const unsigned updates = _updates;
	pthread_mutex_unlock(&_mutex);
	return updates;
}

bool
ReplayEkf2::Ekf2UpdateSignal::waitForUpdateAfter(unsigned updates_before, unsigned timeout_ms)
{
	struct timespec ts;
	system_clock_gettime(CLOCK_REALTIME, &ts);
	ts.tv_sec += timeout_ms / 1000;
	ts.tv_nsec += (timeout_ms % 1000) * 1000000;

	if (ts.tv_nsec >= 1000000000) {
		ts.tv_sec += 1;
		ts.tv_nsec -= 1000000000;
	}

	pthread_mutex_lock(&_mutex);
	int ret = 0;

	while (_updates == updates_before && ret == 0) {
		ret = system_pthread_cond_timedwait(&_cond, &_mutex, &ts);
	}

	const bool updated = _updates != updates_before;
	pthread_mutex_unlock(&_mutex);

	return updated;
}

void
ReplayEkf2::onEnterMainLoop()
{
	_speed_factor = 0.f; // iterate as fast as possible

	// disable parameter auto save
	param_control_autosave(false);

	updateRangeSelectorParams();

	if (!_ekf2_update_signal.registerCallback()) {
		PX4_ERR("failed to subscribe to ekf2_timestamps, replay runs unsynchronized (results not reproducible)");
		_ekf2_sync_enabled = false;
	}
}

void
ReplayEkf2::onExitMainLoop()
{
	_ekf2_update_signal.unregisterCallback();

	// print statistics
	auto print_sensor_statistics = [this](uint16_t msg_id, const char *name) {
		if (msg_id != msg_id_invalid) {
			Subscription &sub = *_subscriptions[msg_id];

			if (sub.publication_counter > 0 || sub.approx_timestamp_counter > 0) {
				PX4_INFO("%s: %i (%i)", name, sub.publication_counter, sub.approx_timestamp_counter);
			}
		}
	};

	auto print_multi_sensor_statistics = [this](const std::vector<uint16_t> &msg_ids, const char *name) {
		for (uint16_t msg_id : msg_ids) {
			Subscription &sub = *_subscriptions[msg_id];

			if (sub.publication_counter > 0 || sub.approx_timestamp_counter > 0) {
				PX4_INFO("%s[%u]: %i (%i)", name, sub.multi_id, sub.publication_counter, sub.approx_timestamp_counter);
			}
		}
	};

	PX4_INFO("");

	if (!_ekf2_timestamps_exists) {
		PX4_INFO("/!\\ Approximate replay (ekf2_timestamps not found)\n");
	}

	PX4_INFO("Topic, Num Published (Num approximate timestamp found):");

	print_sensor_statistics(_airspeed_msg_id, "airspeed");
	print_sensor_statistics(_airspeed_validated_msg_id, "airspeed_validated");
	print_sensor_statistics(_vehicle_distance_sensor_msg_id, "vehicle_distance_sensor");

	if (_synthesized_vehicle_distance_sensor_count > 0) {
		PX4_INFO("vehicle_distance_sensor (synthesized): %i", _synthesized_vehicle_distance_sensor_count);
	}

	print_multi_sensor_statistics(_distance_sensor_msg_ids, "distance_sensor");
	print_multi_sensor_statistics(_optical_flow_msg_ids, "vehicle_optical_flow");
	print_sensor_statistics(_sensor_combined_msg_id, "sensor_combined");

	if (_sensor_combined_unmatched > 0 || _sensor_combined_missing > 0) {
		PX4_INFO("sensor_combined: %u samples without ekf2_timestamps entry (published), %u missing in the log (synthesized)",
			 _sensor_combined_unmatched, _sensor_combined_missing);
	}

	print_sensor_statistics(_vehicle_air_data_msg_id, "vehicle_air_data");
	print_sensor_statistics(_vehicle_magnetometer_msg_id, "vehicle_magnetometer");
	print_sensor_statistics(_vehicle_visual_odometry_msg_id, "vehicle_visual_odometry");
	print_multi_sensor_statistics(_aux_global_position_msg_ids, "aux_global_position");
	print_sensor_statistics(_ranging_beacon_msg_id, "ranging_beacon");

	if (_ekf2_update_timeouts > 0) {
		PX4_WARN("ekf2 did not process %u sensor_combined samples within %u ms", _ekf2_update_timeouts,
			 kEkf2UpdateTimeoutMs);
	}
}

} // namespace px4
