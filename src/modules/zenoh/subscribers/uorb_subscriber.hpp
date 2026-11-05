/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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
 * @file uorb_subscriber.hpp
 *
 * Defines generic, templatized uORB over Zenoh / ROS2
 *
 * @author Peter van der Perk <peter.vanderperk@nxp.com>
 */

#pragma once

#include "zenoh_subscriber.hpp"
#include "timestamp_offset.hpp"
#include <uORB/topics/input_rc.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/actuator_outputs.h>
#include <perf/perf_counter.h>

class uORB_Zenoh_Subscriber : public Zenoh_Subscriber
{
public:
	// d_instance: < (default if not in CSV) if we should create a new instance (safe), nonzero if we should use the 0 instance
	// timestamp_sample_offset: offset of timestamp_sample in the uORB struct, -1 if none
	// time_offset: peer time minus PX4 time, nullptr if none
	uORB_Zenoh_Subscriber(const orb_metadata *meta, const uint32_t *ops, int d_instance,
			      int32_t timestamp_sample_offset = -1, const ZenohTimeOffset *time_offset = nullptr) :
		Zenoh_Subscriber(),
		_uorb_meta{meta},
		_cdr_ops(ops),
		_timestamp_sample_offset(timestamp_sample_offset),
		_time_offset(time_offset)
	{
		if (d_instance < 0) { // default=-1; allocate a new instance
			int instance;
			_uorb_pub_handle = orb_advertise_multi(_uorb_meta, nullptr, &instance);

		} else {
			_uorb_pub_handle = orb_advertise(_uorb_meta, nullptr);
		}
	};

	~uORB_Zenoh_Subscriber()
	{
		undeclare_subscriber();
		orb_unadvertise(_uorb_pub_handle);
		perf_free(_payload_drop_perf);
	}

	// Update the uORB Subscription and broadcast a Zenoh ROS2 message
	void data_handler(const z_loaned_sample_t *sample) override
	{
		char data[_uorb_meta->o_size + CDR_SAFETY_MARGIN];

		// TODO process rmw_zenoh attachment
		const z_loaned_bytes_t *payload = z_sample_payload(sample);
		size_t len = z_bytes_len(payload);

		// Bound payload before stack allocation to reject oversized/truncated input.
		// Allow the CDR_SAFETY_MARGIN the publisher budgets for padding (see dds_serializer.h).
		const size_t max_payload_size = _uorb_meta->o_size + 4 + CDR_SAFETY_MARGIN;

		if (len > max_payload_size || len < 4) {
			perf_count(_payload_drop_perf);
			return;
		}

#if defined(Z_FEATURE_UNSTABLE_API)
		// Check if payload is contiguous so we can decode directly on that pointer
		z_view_slice_t view;

		if (z_bytes_get_contiguous_view(payload, &view) == Z_OK) {
			const uint8_t *ptr = z_slice_data(z_loan(view));

			dds_istream_t is = {.m_buffer = (unsigned char *)(ptr + 4), .m_size = static_cast<int>(len - 4),
					    .m_index = 0, .m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_1
					   };
			dds_stream_read(&is, data, &dds_allocator, _cdr_ops);

		} else
#endif
		{
			unsigned char reassembled_payload[len];
			z_bytes_reader_t reader = z_bytes_get_reader(payload);
			z_bytes_reader_read(&reader, reassembled_payload, len);

			dds_istream_t is = {.m_buffer = &reassembled_payload[4], .m_size = static_cast<int>(len - 4),
					    .m_index = 0, .m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_1
					   };
			dds_stream_read(&is, data, &dds_allocator, _cdr_ops);
		}

		// Peer time to PX4 time, as uxrce_dds_client does
		zenoh_timestamps::to_px4_time(reinterpret_cast<uint8_t *>(data), _timestamp_sample_offset,
					      _time_offset ? _time_offset->load() : 0, hrt_absolute_time());

		// ORB_ID::input_rc needs additional timestamp fixup
		if (static_cast<ORB_ID>(_uorb_meta->o_id) == ORB_ID::input_rc) {
			memcpy(&data[8], data, sizeof(hrt_abstime));
		}

		orb_publish(_uorb_meta, _uorb_pub_handle, &data);
	};

	void print() override
	{
		Zenoh_Subscriber::print("uORB", _uorb_meta->o_name);
	}

protected:
	// Default payload-size function -- can specialize in derived class
	size_t get_payload_size()
	{
		return _uorb_meta->o_size;
	}

private:
	const orb_metadata *_uorb_meta;
	orb_advert_t _uorb_pub_handle;
	const uint32_t *_cdr_ops;
	const int32_t _timestamp_sample_offset;
	const ZenohTimeOffset *_time_offset;
	perf_counter_t _payload_drop_perf{perf_alloc(PC_COUNT, "zenoh: rx invalid size")};
};
