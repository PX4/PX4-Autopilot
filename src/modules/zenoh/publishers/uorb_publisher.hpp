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
 * @file uorb_publisher.hpp
 *
 * Defines generic, templatized uORB over Zenoh / ROS2
 *
 * @author Peter van der Perk <peter.vanderperk@nxp.com>
 */

#pragma once

#include "zenoh_publisher.hpp"
#include "timestamp_offset.hpp"
#include <math.h>
#include <uORB/Subscription.hpp>
#include <dds_serializer.h>

class uORB_Zenoh_Publisher : public Zenoh_Publisher
{
public:
	// timestamp_sample_offset: offset of timestamp_sample in the uORB struct, -1 if none
	uORB_Zenoh_Publisher(const orb_metadata *meta, const uint32_t *ops, int instance,
			     int16_t timestamp_sample_offset = -1) :
		Zenoh_Publisher(),
		_uorb_meta{meta},
		_cdr_ops(ops),
		_timestamp_sample_offset(timestamp_sample_offset)
	{
		if (instance <= 0) { // default (<0) or =0
			_uorb_sub = orb_subscribe(meta); // orb_subscribe subscribes to the 0th/first instance by default

		} else { // otherwise
			_uorb_sub = orb_subscribe_multi(meta, instance);
		}

		setRateLimit(ZENOH_RATE_LIMIT_DEFAULT);
	};

	~uORB_Zenoh_Publisher() override
	{
		if (_uorb_sub != ORB_SUB_INVALID) {
			orb_unsubscribe(_uorb_sub);
		}
	}

	// Update the uORB Subscription and broadcast a Zenoh ROS2 message
	virtual z_result_t update() override
	{
#ifdef CONFIG_ZENOH_PUB_ON_MATCHING
		z_matching_status_t status;

		if (z_publisher_get_matching_status(z_loan(_pub), &status) == _Z_RES_OK && !status.matching) {
			return _Z_RES_OK;
		}

#endif
		uint8_t data[_uorb_meta->o_size];
		orb_copy(_uorb_meta, _uorb_sub, data);

		// PX4 time to peer time, as uxrce_dds_client does
		zenoh_timestamps::to_peer_time(data, _timestamp_sample_offset, zenoh_timestamps::time_offset.load());

		uint8_t buf[_uorb_meta->o_size + 4 + CDR_SAFETY_MARGIN];
		memcpy(buf, ros2_header, sizeof(ros2_header));

		dds_ostream_t os;
		os.m_buffer = &buf[4];
		os.m_index = 0;
		os.m_size = (uint32_t)sizeof(ros2_header) + _uorb_meta->o_size + CDR_SAFETY_MARGIN;
		os.m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_1;

		if (dds_stream_write(&os,
				     &dds_allocator,
				     (const char *)&data,
				     _cdr_ops)) {
			return publish((const uint8_t *)buf, os.m_size);

		} else {
			return _Z_ERR_MESSAGE_SERIALIZATION_FAILED;
		}
	};

	// Limit the publication rate to rate_hz: the default rate when rate_hz < 0
	// (ZENOH_RATE_LIMIT_DEFAULT), unlimited when rate_hz == 0 (ZENOH_RATE_LIMIT_UNLIMITED)
	void setRateLimit(float rate_hz)
	{
		if (rate_hz > 0.f) {
			// Anything finer than 1ms cannot be expressed: clamp to a 1ms floor
			const float interval_ms = 1e3f / rate_hz;
			_publish_interval_ms = interval_ms < 1.f ? 1u : static_cast<unsigned>(lroundf(interval_ms));

		} else if (rate_hz < 0.f) {
			_publish_interval_ms = ZENOH_DEFAULT_PUBLISH_INTERVAL_MS;

		} else {
			_publish_interval_ms = 0;
		}

		orb_set_interval(_uorb_sub, _publish_interval_ms);
	}

	void setPollFD(px4_pollfd_struct_t *pfd)
	{
		pfd->fd = _uorb_sub;
		pfd->events = POLLIN;
	}

	void print() override
	{
		if (_publish_interval_ms > 0) {
			printf("uORB %s (min interval %u ms) -> ", _uorb_meta->o_name, _publish_interval_ms);

		} else {
			printf("uORB %s (unlimited rate) -> ", _uorb_meta->o_name);
		}

		Zenoh_Publisher::print();
	}

	const char *getName()
	{
		return _uorb_meta->o_name;
	}

private:
	const orb_metadata *_uorb_meta;
	orb_sub_t _uorb_sub{ORB_SUB_INVALID};
	const uint32_t *_cdr_ops;
	const int16_t _timestamp_sample_offset;
	unsigned _publish_interval_ms{ZENOH_DEFAULT_PUBLISH_INTERVAL_MS};
};
