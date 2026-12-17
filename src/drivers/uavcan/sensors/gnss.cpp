/****************************************************************************
 *
 *   Copyright (c) 2014-2022 PX4 Development Team. All rights reserved.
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

/**
 * @file gnss.cpp
 *
 * @author Pavel Kirienko <pavel.kirienko@gmail.com>
 * @author Andrew Chambers <achamber@gmail.com>
 *
 */

#include "gnss.hpp"

#include <cstdint>

#include <drivers/drv_hrt.h>
#include <systemlib/err.h>
#include <systemlib/system_time_source.h>
#include <mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <lib/parameters/param.h>

using namespace time_literals;

const char *const UavcanGnssBridge::NAME = "gnss";

UavcanGnssBridge::UavcanGnssBridge(uavcan::INode &node, NodeInfoPublisher *node_info_publisher) :
	UavcanSensorBridgeBase("uavcan_gnss", ORB_ID(sensor_gnss), node_info_publisher),
	_node(node),
	_sub_auxiliary(node),
	_sub_fix(node),
	_sub_fix2(node),
	_sub_moving_baseline_data(node),
	_pub_moving_baseline_data(node),
	_pub_rtcm_stream(node),
	_channel_using_fix2(new bool[_max_channels])
{
	for (uint8_t i = 0; i < _max_channels; i++) {
		_channel_using_fix2[i] = false;
	}

	set_device_type(DRV_GPS_DEVTYPE_UAVCAN);
}

UavcanGnssBridge::~UavcanGnssBridge()
{
	delete [] _channel_using_fix2;
	perf_free(_rtcm_stream_pub_perf);
	perf_free(_rtcm_stream_pub_failed_perf);
	perf_free(_moving_baseline_data_pub_perf);
	perf_free(_moving_baseline_data_pub_failed_perf);
	perf_free(_moving_baseline_data_sub_perf);
}

int
UavcanGnssBridge::init()
{
	int res = _sub_auxiliary.start(AuxiliaryCbBinder(this, &UavcanGnssBridge::gnss_auxiliary_sub_cb));

	if (res < 0) {
		PX4_WARN("GNSS auxiliary sub failed %i", res);
		return res;
	}

	res = _sub_fix.start(FixCbBinder(this, &UavcanGnssBridge::gnss_fix_sub_cb));

	if (res < 0) {
		PX4_WARN("GNSS fix sub failed %i", res);
		return res;
	}

	res = _sub_fix2.start(Fix2CbBinder(this, &UavcanGnssBridge::gnss_fix2_sub_cb));

	if (res < 0) {
		PX4_WARN("GNSS fix2 sub failed %i", res);
		return res;
	}

	// UAVCAN_PUB_RTCM
	int32_t uavcan_pub_rtcm = 0;
	param_get(param_find("UAVCAN_PUB_RTCM"), &uavcan_pub_rtcm);

	if (uavcan_pub_rtcm == 1) {
		_publish_rtcm_stream = true;
		_pub_rtcm_stream.setPriority(uavcan::TransferPriority::NumericallyMax);
		_rtcm_stream_pub_perf = perf_alloc(PC_INTERVAL, "uavcan: gnss: rtcm stream pub");
		_rtcm_stream_pub_failed_perf = perf_alloc(PC_COUNT, "uavcan: gnss: rtcm stream pub failed");
	}

	// UAVCAN_PUB_MBD
	int32_t uavcan_pub_mbd = 0;
	param_get(param_find("UAVCAN_PUB_MBD"), &uavcan_pub_mbd);

	if (uavcan_pub_mbd == 1) {
		_publish_moving_baseline_data = true;
		_pub_moving_baseline_data.setPriority(uavcan::TransferPriority::NumericallyMax);
		_moving_baseline_data_pub_perf = perf_alloc(PC_INTERVAL, "uavcan: gnss: moving baseline data rtcm stream pub");
		_moving_baseline_data_pub_failed_perf = perf_alloc(PC_COUNT, "uavcan: gnss: moving baseline data rtcm stream pub failed");
	}

	// UAVCAN_SUB_MBD
	int32_t uavcan_sub_mbd = 0;
	param_get(param_find("UAVCAN_SUB_MBD"), &uavcan_sub_mbd);

	if (uavcan_sub_mbd == 1) {
		res = _sub_moving_baseline_data.start(MovingBaselineDataCbBinder(this, &UavcanGnssBridge::moving_baseline_data_sub_cb));
		_moving_baseline_data_sub_perf = perf_alloc(PC_INTERVAL, "uavcan: gnss: moving baseline data rtcm stream sub");
	}

	return res;
}

void
UavcanGnssBridge::gnss_auxiliary_sub_cb(const uavcan::ReceivedDataStructure<uavcan::equipment::gnss::Auxiliary> &msg)
{
	// store latest hdop and vdop for use in process_fix();
	_last_gnss_auxiliary_timestamp = hrt_absolute_time();
	_last_gnss_auxiliary_hdop = msg.hdop;
	_last_gnss_auxiliary_vdop = msg.vdop;
}

void
UavcanGnssBridge::gnss_fix_sub_cb(const uavcan::ReceivedDataStructure<uavcan::equipment::gnss::Fix> &msg)
{
	// Check to see if this node is also publishing a Fix2 message.
	// If so, ignore the old "Fix" message for this node.
	const int8_t ch = get_channel_index_for_node(msg.getSrcNodeID().get());

	if (ch > -1 && _channel_using_fix2[ch]) {
		return;
	}

	uint8_t fix_type = msg.status;

	const bool valid_pos_cov = !msg.position_covariance.empty();
	const bool valid_vel_cov = !msg.velocity_covariance.empty();

	float pos_cov[9];
	msg.position_covariance.unpackSquareMatrix(pos_cov);

	float vel_cov[9];
	msg.velocity_covariance.unpackSquareMatrix(vel_cov);

	process_fix(extractFixFields(msg), fix_type, pos_cov, vel_cov, valid_pos_cov, valid_vel_cov, -1, -1, 0, 0);
}

void
UavcanGnssBridge::gnss_fix2_sub_cb(const uavcan::ReceivedDataStructure<uavcan::equipment::gnss::Fix2> &msg)
{
	using uavcan::equipment::gnss::Fix2;

	const int8_t ch = get_channel_index_for_node(msg.getSrcNodeID().get());

	if (ch > -1 && !_channel_using_fix2[ch]) {
		PX4_WARN("GNSS Fix2 msg detected for ch %d; disabling Fix msg for this node", ch);
		_channel_using_fix2[ch] = true;
	}

	uint8_t fix_type = msg.status;

	switch (msg.mode) {
	case Fix2::MODE_DGPS:
		fix_type = 4; // RTCM code differential
		break;

	case Fix2::MODE_RTK:
		switch (msg.sub_mode) {
		case Fix2::SUB_MODE_RTK_FLOAT:
			fix_type = 5; // RTK float
			break;

		case Fix2::SUB_MODE_RTK_FIXED:
			fix_type = 6; // RTK fixed
			break;
		}

		break;
	}

	float pos_cov[9] {};
	float vel_cov[9] {};
	bool valid_covariances = true;

	switch (msg.covariance.size()) {
	case 1: {
			// Scalar matrix
			const auto x = msg.covariance[0];

			pos_cov[0] = x;
			pos_cov[4] = x;
			pos_cov[8] = x;

			vel_cov[0] = x;
			vel_cov[4] = x;
			vel_cov[8] = x;
		}
		break;

	case 6: {
			// Diagonal matrix (the most common case)
			pos_cov[0] = msg.covariance[0];
			pos_cov[4] = msg.covariance[1];
			pos_cov[8] = msg.covariance[2];

			vel_cov[0] = msg.covariance[3];
			vel_cov[4] = msg.covariance[4];
			vel_cov[8] = msg.covariance[5];

		}
		break;


	case 21: {
			// Upper triangular matrix.
			// This code has been carefully optimized by hand. We could use unpackSquareMatrix(), but it's slow.
			// Sub-matrix indexes (empty squares contain velocity-position covariance data):
			// 0  1  2
			// 1  6  7
			// 2  7 11
			//         15 16 17
			//         16 18 19
			//         17 19 20
			pos_cov[0] = msg.covariance[0];
			pos_cov[1] = msg.covariance[1];
			pos_cov[2] = msg.covariance[2];
			pos_cov[3] = msg.covariance[1];
			pos_cov[4] = msg.covariance[6];
			pos_cov[5] = msg.covariance[7];
			pos_cov[6] = msg.covariance[2];
			pos_cov[7] = msg.covariance[7];
			pos_cov[8] = msg.covariance[11];

			vel_cov[0] = msg.covariance[15];
			vel_cov[1] = msg.covariance[16];
			vel_cov[2] = msg.covariance[17];
			vel_cov[3] = msg.covariance[16];
			vel_cov[4] = msg.covariance[18];
			vel_cov[5] = msg.covariance[19];
			vel_cov[6] = msg.covariance[17];
			vel_cov[7] = msg.covariance[19];
			vel_cov[8] = msg.covariance[20];
		}
		break;

	case 36: {
			// Full matrix 6x6.
			// This code has been carefully optimized by hand. We could use unpackSquareMatrix(), but it's slow.
			// Sub-matrix indexes (empty squares contain velocity-position covariance data):
			//  0  1  2
			//  6  7  8
			// 12 13 14
			//          21 22 23
			//          27 28 29
			//          33 34 35
			pos_cov[0] = msg.covariance[0];
			pos_cov[1] = msg.covariance[1];
			pos_cov[2] = msg.covariance[2];
			pos_cov[3] = msg.covariance[6];
			pos_cov[4] = msg.covariance[7];
			pos_cov[5] = msg.covariance[8];
			pos_cov[6] = msg.covariance[12];
			pos_cov[7] = msg.covariance[13];
			pos_cov[8] = msg.covariance[14];

			vel_cov[0] = msg.covariance[21];
			vel_cov[1] = msg.covariance[22];
			vel_cov[2] = msg.covariance[23];
			vel_cov[3] = msg.covariance[27];
			vel_cov[4] = msg.covariance[28];
			vel_cov[5] = msg.covariance[29];
			vel_cov[6] = msg.covariance[33];
			vel_cov[7] = msg.covariance[34];
			vel_cov[8] = msg.covariance[35];
		}

	/* FALLTHROUGH */
	default: {
			// Either empty or invalid sized, interpret as zero matrix
			valid_covariances = false;
			break;	// Nothing to do
		}
	}

	int32_t noise_per_ms = -1;
	int32_t jamming_indicator = -1;
	uint8_t jamming_state = 0;
	uint8_t spoofing_state = 0;

	// HACK: Use ecef_position_velocity for noise, jamming and spoofing, which Fix2 has no fields for. Its velocity_xyz
	// carried the heading from older node firmware, which is ignored: heading only comes from RelPosHeading.
	if (!msg.ecef_position_velocity.empty()) {
		noise_per_ms = msg.ecef_position_velocity[0].position_xyz_mm[0];
		jamming_indicator = msg.ecef_position_velocity[0].position_xyz_mm[1];

		jamming_state = msg.ecef_position_velocity[0].position_xyz_mm[2] >> 8;
		spoofing_state = msg.ecef_position_velocity[0].position_xyz_mm[2] & 0xFF;
	}

	process_fix(extractFixFields(msg), fix_type, pos_cov, vel_cov, valid_covariances, valid_covariances, noise_per_ms,
		    jamming_indicator, jamming_state, spoofing_state);
}

void UavcanGnssBridge::moving_baseline_data_sub_cb(const
		uavcan::ReceivedDataStructure<ardupilot::gnss::MovingBaselineData> &msg)
{
	perf_count(_moving_baseline_data_sub_perf);

	size_t total_bytes = msg.data.size();
	size_t written = 0;

	while (written < total_bytes) {
		gps_dump_s dump = {};
		dump.timestamp = hrt_absolute_time();

		DeviceId device_id = {};
		device_id.devid_s.bus_type = DeviceBusType::DeviceBusType_UAVCAN;
		device_id.devid_s.bus = 0;
		device_id.devid_s.address = msg.getSrcNodeID().get() & 0xFF;
		device_id.devid_s.devtype = DRV_GPS_DEVTYPE_UAVCAN;

		dump.instance = 0; // TODO: How can we determine the instance? Startup order of CANnodes is non-deterministic.
		dump.device_id = device_id.devid;

		size_t remaining = total_bytes - written;
		size_t write_len = remaining < sizeof(dump.data) ? remaining : sizeof(dump.data);

		memcpy(dump.data, msg.data.begin() + written, write_len);
		dump.len = write_len;
		dump.len &= 0x7F; // MSB of len is direction - 0 is from the device

		written += write_len;

		_gps_dump_pub.publish(dump);
	}
}

// Fix and Fix2 define UTC = GPS - num_leap_seconds + 9 = TAI - num_leap_seconds - 10, in seconds.
// Zero means unknown, so a timestamp smaller than the correction must not wrap into a valid-looking time.
static uint64_t gnss_time_to_utc_usec(uint8_t gnss_time_standard, uint8_t num_leap_seconds, uint64_t gnss_ts_usec)
{
	using uavcan::equipment::gnss::Fix;
	using uavcan::equipment::gnss::Fix2;
	static_assert(Fix::GNSS_TIME_STANDARD_UTC == Fix2::GNSS_TIME_STANDARD_UTC
		      && Fix::GNSS_TIME_STANDARD_GPS == Fix2::GNSS_TIME_STANDARD_GPS
		      && Fix::GNSS_TIME_STANDARD_TAI == Fix2::GNSS_TIME_STANDARD_TAI
		      && Fix::NUM_LEAP_SECONDS_UNKNOWN == Fix2::NUM_LEAP_SECONDS_UNKNOWN,
		      "Fix and Fix2 time constants differ");

	int64_t correction_usec = 0;

	switch (gnss_time_standard) {
	case Fix2::GNSS_TIME_STANDARD_UTC:
		return gnss_ts_usec;

	case Fix2::GNSS_TIME_STANDARD_GPS:
		correction_usec = (num_leap_seconds - 9) * 1'000'000LL;
		break;

	case Fix2::GNSS_TIME_STANDARD_TAI:
		correction_usec = (num_leap_seconds + 10) * 1'000'000LL;
		break;

	default:
		return 0;
	}

	if (num_leap_seconds == Fix2::NUM_LEAP_SECONDS_UNKNOWN) {
		return 0;
	}

	// gnss_timestamp is uint56, so it fits in int64.
	const int64_t utc_usec = static_cast<int64_t>(gnss_ts_usec) - correction_usec;
	return utc_usec > 0 ? static_cast<uint64_t>(utc_usec) : 0;
}

void UavcanGnssBridge::process_fix(const FixFields &fix,
				   uint8_t fix_type,
				   const float (&pos_cov)[9], const float (&vel_cov)[9],
				   const bool valid_pos_cov, const bool valid_vel_cov,
				   const int32_t noise_per_ms,
				   const int32_t jamming_indicator, const uint8_t jamming_state,
				   const uint8_t spoofing_state)
{
	sensor_gnss_s sensor_gnss{};

	sensor_gnss.device_id = make_uavcan_device_id(fix.node_id, fix.iface_index);

	// Register GPS capability with NodeInfoPublisher after first successful message
	if (_node_info_publisher != nullptr) {
		_node_info_publisher->registerDeviceCapability(fix.node_id,
				sensor_gnss.device_id,
				device_information_s::DEVICE_TYPE_GPS);
	}

	/*
	 * FIXME HACK
	 * There used to be the following line of code:
	 * 	sensor_gnss.timestamp_position = msg.getMonotonicTimestamp().toUSec();
	 * It stopped working when the time sync feature has been introduced, because it caused libuavcan
	 * to use an independent time source (based on hardware TIM5) instead of HRT.
	 * The proper solution is to be developed.
	 */
	sensor_gnss.timestamp = hrt_absolute_time();

	sensor_gnss.latitude           = fix.latitude_deg_1e8 / 1e8;
	sensor_gnss.longitude          = fix.longitude_deg_1e8 / 1e8;
	sensor_gnss.altitude_msl       = fix.height_msl_mm / 1e3;
	sensor_gnss.altitude_ellipsoid = fix.height_ellipsoid_mm / 1e3;

	if (valid_pos_cov) {
		// Horizontal position uncertainty
		const float horizontal_pos_variance = math::max(pos_cov[0], pos_cov[4]);
		sensor_gnss.eph = (horizontal_pos_variance > 0) ? sqrtf(horizontal_pos_variance) : -1.0F;

		// Vertical position uncertainty
		sensor_gnss.epv = (pos_cov[8] > 0) ? sqrtf(pos_cov[8]) : -1.0F;

	} else {
		sensor_gnss.eph = -1.0F;
		sensor_gnss.epv = -1.0F;
	}

	if (valid_vel_cov) {
		sensor_gnss.speed_accuracy = math::max(vel_cov[0], vel_cov[4], vel_cov[8]);

		/* There is a nonlinear relationship between the velocity vector and the heading.
		 * Use Jacobian to transform velocity covariance to heading covariance
		 *
		 * Nonlinear equation:
		 * heading = atan2(vel_east, vel_north)
		 * For math, see http://en.wikipedia.org/wiki/Atan2#Derivative
		 *
		 * To calculate the variance of heading from the variance of velocity,
		 * cov(heading) = J(velocity)*cov(velocity)*J(velocity)^T
		 */
		float vel_n = fix.ned_velocity[0];
		float vel_e = fix.ned_velocity[1];
		float vel_n_sq = vel_n * vel_n;
		float vel_e_sq = vel_e * vel_e;
		sensor_gnss.course_accuracy =
			(vel_e_sq * vel_cov[0] +
			 -2 * vel_n * vel_e * vel_cov[1] +	// Covariance matrix is symmetric
			 vel_n_sq * vel_cov[4]) / ((vel_n_sq + vel_e_sq) * (vel_n_sq + vel_e_sq));

	} else {
		sensor_gnss.speed_accuracy = -1.0F;
		sensor_gnss.course_accuracy = -1.0F;
	}

	sensor_gnss.fix_type = fix_type;

	sensor_gnss.vel_north = fix.ned_velocity[0];
	sensor_gnss.vel_east = fix.ned_velocity[1];
	sensor_gnss.vel_down = fix.ned_velocity[2];
	sensor_gnss.ground_speed = matrix::Vector3f(fix.ned_velocity).norm();
	sensor_gnss.course = atan2f(sensor_gnss.vel_east, sensor_gnss.vel_north);
	sensor_gnss.vel_ned_valid = true;

	sensor_gnss.timestamp_time_relative = 0;

	const uint64_t gnss_ts_usec = fix.gnss_ts_usec;

	sensor_gnss.time_utc_usec = gnss_time_to_utc_usec(fix.gnss_time_standard, fix.num_leap_seconds, gnss_ts_usec);

	// Recover the navigation epoch in HRT: map msg.timestamp (node send UTC)
	// into HRT, then subtract (msg.timestamp - msg.gnss_timestamp), which is
	// the node-measured receiver processing delay. Nodes that leave
	// msg.timestamp unset or on a non-UTC timebase fail the guard and fall
	// through to the SENS_GNSS*_DELAY path in VehicleGPSPosition.
	const uint64_t msg_ts_usec = fix.msg_ts_usec;

	// Sanity-bound the node-measured processing delay before it drives the clock
	// estimator: a remote UTC discontinuity (leap second, receiver glitch) must
	// not pin the offset low for the rest of the flight. Implausible values fall
	// through to the SENS_GNSS*_DELAY path.
	static constexpr uint64_t kMaxProcessingDelayUs = 500'000;

	if (msg_ts_usec > gnss_ts_usec && gnss_ts_usec > 0
	    && (msg_ts_usec - gnss_ts_usec) < kMaxProcessingDelayUs) {
		const int node_id = fix.node_id;
		ClockOffsetEstimator *estimator = nullptr;

		for (auto &slot : _clock_estimator_slots) {
			if (slot.node_id == node_id) {
				estimator = &slot.estimator;
				break;
			}
		}

		if (estimator == nullptr) {
			for (auto &slot : _clock_estimator_slots) {
				if (slot.node_id < 0) {
					slot.node_id = node_id;
					estimator = &slot.estimator;
					break;
				}
			}
		}

		if (estimator != nullptr) {
			const hrt_abstime send_hrt = estimator->toLocal(msg_ts_usec, sensor_gnss.timestamp);

			if (send_hrt > 0) {
				const int64_t processing_us = static_cast<int64_t>(msg_ts_usec - gnss_ts_usec);
				const int64_t pvt_hrt = static_cast<int64_t>(send_hrt) - processing_us;

				if (pvt_hrt > 0 && pvt_hrt < static_cast<int64_t>(sensor_gnss.timestamp)) {
					sensor_gnss.timestamp_sample = static_cast<hrt_abstime>(pvt_hrt);
				}
			}
		}
	}

	// If we haven't already done so, set the system clock using GPS data
	if (sensor_gnss.time_utc_usec != 0 && (fix_type >= sensor_gnss_s::FIX_TYPE_2D) && !_system_clock_set) {
		int32_t sys_time_src = 0;
		param_get(param_find("SYS_TIME_SRC"), &sys_time_src);

		if (sys_time_src & SYS_TIME_SRC_GPS) {
			timespec ts{};

			// get the whole microseconds
			ts.tv_sec = sensor_gnss.time_utc_usec / 1000000ULL;

			// get the remainder microseconds and convert to nanoseconds
			ts.tv_nsec = (sensor_gnss.time_utc_usec % 1000000ULL) * 1000;

			px4_clock_settime(CLOCK_REALTIME, &ts);
		}

		_system_clock_set = true;
	}

	sensor_gnss.satellites_used = fix.sats_used;

	if (hrt_elapsed_time(&_last_gnss_auxiliary_timestamp) < 2_s) {
		sensor_gnss.hdop = _last_gnss_auxiliary_hdop;
		sensor_gnss.vdop = _last_gnss_auxiliary_vdop;

	} else {
		// Using PDOP for HDOP and VDOP
		// Relevant discussion: https://github.com/PX4/Firmware/issues/5153
		sensor_gnss.hdop = fix.pdop;
		sensor_gnss.vdop = fix.pdop;
	}

	sensor_gnss.noise = noise_per_ms;
	sensor_gnss.jamming_indicator = jamming_indicator;
	sensor_gnss.jamming_state = jamming_state;
	sensor_gnss.spoofing_state = spoofing_state;

	sensor_gnss.selected_rtcm_instance = _selected_rtcm_instance;
	sensor_gnss.rtcm_injection_rate = _rtcm_injection_rate;

	_failure_config.update();

	const int node_id = fix.node_id;
	const int8_t channel = get_channel_index_for_node(node_id);
	const int instance = get_orb_instance_for_node(node_id);

	if (channel >= 0 && instance >= 0
	    && !failure_injection::process_gnss(_failure_config, instance, sensor_gnss, _stuck[channel])) {
		return;
	}

	publish(fix.node_id, &sensor_gnss);
}

void UavcanGnssBridge::update()
{
	handleInjectDataTopic();
}

// Moves bytes into data until it holds max_len or sub has nothing queued, so a transfer is filled across chunks
// rather than a stream of short chunks going out in short transfers. Returns the number of chunks taken from sub.
template<typename Array>
unsigned UavcanGnssBridge::fillTransfer(uORB::Subscription &sub, PendingChunk &pending, Array &data, size_t max_len)
{
	unsigned chunks = 0;

	while (data.size() < max_len) {
		if (!pending.valid) {
			const unsigned last_generation = sub.get_last_generation();

			if (!sub.update(&pending.msg)) {
				break;
			}

			if (sub.get_last_generation() != last_generation + 1) {
				PX4_WARN("%s lost, generation %u -> %u", sub.get_topic()->o_name,
					 last_generation, sub.get_last_generation());
			}

			pending.offset = 0;
			pending.valid = true;
			chunks++;
		}

		// uXRCE-DDS passes the publisher's len through unchecked
		const size_t len = math::min<size_t>(pending.msg.len, sizeof(pending.msg.data));

		while ((pending.offset < len) && (data.size() < max_len)) {
			data.push_back(pending.msg.data[pending.offset++]);
		}

		if (pending.offset >= len) {
			pending.valid = false;
		}
	}

	return chunks;
}

// Drains rtcm_corrections (fixed-base RTCM from a GCS over MAVLink, or CAN nodes) to
// uavcan::RTCMStream. Several sources may be active (one uORB instance each); switch to a
// different instance if the selected one goes stale.
//
// A ground station hands over each NTRIP epoch at once, 2 to 3 kB. Pushed onto CAN in one go, such a burst overflowed
// the TX queue, and a GPS node can't take frames at bus speed either (an ARK X20's receive queue overflowed). Either way
// one lost frame costs the receiver the whole RTCM frame. So one full transfer goes out at most every
// kRtcmTransferInterval, 6.4 kB/s as ArduPilot sends it, and the rest of an epoch waits in the uORB queue.
void UavcanGnssBridge::drainRtcmCorrections()
{
	const hrt_abstime now = hrt_absolute_time();

	if (!_rtcm_pending.valid && (now > _last_rtcm_injection_time + 5_s)) {
		for (int instance = 0; instance < _rtcm_corrections_sub.size(); instance++) {
			if (_rtcm_corrections_sub[instance].advertised() && _rtcm_corrections_sub[instance].copy(&_rtcm_pending.msg)) {
				if (now < _rtcm_pending.msg.timestamp + 5_s) {
					_selected_rtcm_instance = instance;
					_rtcm_pending.offset = 0;
					_rtcm_pending.valid = true;
					_rtcm_injection_rate_message_count++;
					_last_rtcm_injection_time = now;
					break;
				}
			}
		}
	}

	if ((now < _rtcm_next_send) || !txQueueHasRoom()) {
		return;
	}

	uavcan::equipment::gnss::RTCMStream msg;
	msg.protocol_id = uavcan::equipment::gnss::RTCMStream::PROTOCOL_ID_RTCM3;

	const unsigned chunks = fillTransfer(_rtcm_corrections_sub[_selected_rtcm_instance], _rtcm_pending, msg.data,
					     msg.data.capacity());

	if (chunks > 0) {
		_rtcm_injection_rate_message_count += chunks;
		_last_rtcm_injection_time = hrt_absolute_time();
	}

	if (msg.data.size() > 0) {
		perf_count(_rtcm_stream_pub_perf);

		if (_pub_rtcm_stream.broadcast(msg) < 0) {
			perf_count(_rtcm_stream_pub_failed_perf);
		}

		_rtcm_next_send = now + kRtcmTransferInterval;
	}
}

// RTCM goes out at the lowest priority, so it only waits while every interface with a node on it is at most a quarter
// full: higher-priority frames then never have to evict a piece of a transfer. An interface that received nothing for
// kNoNodeTimeout has no node to deliver to, and its queue only empties as frames expire (an unconnected interface still
// counts frames as sent), so it doesn't hold the stream back.
bool UavcanGnssBridge::txQueueHasRoom()
{
	auto &io = _node.getDispatcher().getCanIOManager();
	const hrt_abstime now = hrt_absolute_time();
	const uint8_t num_ifaces = math::min(io.getNumIfaces(), static_cast<uint8_t>(uavcan::MaxCanIfaces));

	for (uint8_t i = 0; i < num_ifaces; i++) {
		IfaceRx &rx = _iface_rx[i];
		const uint64_t frames_rx = io.getIfacePerfCounters(i).frames_rx;

		if (frames_rx != rx.frames) {
			rx.frames = frames_rx;
			rx.last_change = now;
		}

		if ((rx.last_change == 0) || (now > rx.last_change + kNoNodeTimeout)) {
			continue;
		}

		const uavcan::CanTxQueuePerfCounters txq = io.getTxQueuePerfCounters(i);

		if (txq.used_blocks > txq.block_limit / 4) {
			return false;
		}
	}

	return true;
}

// Drains rtcm_moving_baseline (a moving base's RTCM from a GPS on this flight controller) to
// ardupilot::MovingBaselineData. Single publisher (instance 0), so no stale-link selection.
//
// A rover can't take frames at bus speed any more than a corrections receiver can, so this stream is paced the same
// way, only faster: the rover solves an epoch only once the base's observations for it are in, and u-blox wants them
// within the navigation period less 50 ms, 150 ms at a moving base's 5 Hz. One 128-byte transfer every 5 ms, which the
// 3 ms loop stretches to about 6, moves an MSM7 epoch of 1.2 kB in about 60 ms. Short transfers keep any one from
// filling much of a node's receive queue.
void UavcanGnssBridge::drainMovingBaseline()
{
	const hrt_abstime now = hrt_absolute_time();

	if ((now < _moving_baseline_next_send) || !txQueueHasRoom()) {
		return;
	}

	ardupilot::gnss::MovingBaselineData msg;
	fillTransfer(_rtcm_moving_baseline_sub, _moving_baseline_pending, msg.data, kMovingBaselineTransferSize);

	if (msg.data.size() > 0) {
		perf_count(_moving_baseline_data_pub_perf);

		if (_pub_moving_baseline_data.broadcast(msg) < 0) {
			perf_count(_moving_baseline_data_pub_failed_perf);
		}

		_moving_baseline_next_send = now + kMovingBaselineTransferInterval;
	}
}


// The two RTCM streams use separate CAN publishers: fixed-base corrections go to
// uavcan::RTCMStream and moving-baseline RTCM to ardupilot::MovingBaselineData, so corrections
// are never mirrored onto the moving-baseline message.
void UavcanGnssBridge::handleInjectDataTopic()
{
	const hrt_abstime now = hrt_absolute_time();

	// Measure the fixed-base corrections injection rate every 5 seconds (moving-baseline forwarding
	// is tracked separately via _moving_baseline_data_pub_perf, so it is excluded here).
	if (now > _last_rate_measurement + 5_s) {
		float dt = (now - _last_rate_measurement) / 1e6f;
		_rtcm_injection_rate = _rtcm_injection_rate_message_count / dt;
		_last_rate_measurement = now;
		_rtcm_injection_rate_message_count = 0;
	}

	if (_publish_rtcm_stream) {
		drainRtcmCorrections();
	}

	if (_publish_moving_baseline_data) {
		drainMovingBaseline();
	}
}

void UavcanGnssBridge::print_status() const
{
	UavcanSensorBridgeBase::print_status();
	perf_print_counter(_rtcm_stream_pub_perf);
	perf_print_counter(_rtcm_stream_pub_failed_perf);
	perf_print_counter(_moving_baseline_data_pub_perf);
	perf_print_counter(_moving_baseline_data_pub_failed_perf);
	perf_print_counter(_moving_baseline_data_sub_perf);
}
