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

/**
 * @file zenoh_timesync.cpp
 *
 * Time synchronization with the Zenoh peers
 */

#include "zenoh_timesync.hpp"

#include <inttypes.h>

// uORB compatible IDL header: px4_msgs_msg_TimesyncStatus is timesync_status_s
#include <px4/msg/TimesyncStatus.h>

namespace
{

// CDR encapsulation header (representation identifier and options)
constexpr size_t kCdrHeaderSize = 4;

// TimesyncStatus serialized in CDR: timestamp, source_protocol (padded to 8 bytes),
// remote_timestamp, observed_offset, estimated_offset and round_trip_time
constexpr size_t kCdrPayloadSize = 8 + 8 + 8 + 8 + 8 + 4;

// Serialization buffer, with a margin so that the stream never needs to grow (the
// uORB struct, whose fields are sorted by size, is smaller than the CDR payload)
constexpr size_t kBufferSize = kCdrHeaderSize + kCdrPayloadSize + 8;

const uint32_t *cdr_ops()
{
	return px4_msgs_msg_TimesyncStatus_cdrstream_desc.ops.ops;
}

} // namespace

Zenoh_Timesync::Zenoh_Timesync(ZenohTimeOffset &time_offset) :
	_time_offset(time_offset)
{
	z_internal_null(&_sub);
}

Zenoh_Timesync::~Zenoh_Timesync()
{
	// Stop the responses before the request publisher is destroyed
	undeclare_subscriber();
}

int Zenoh_Timesync::declare(z_owned_session_t s, const char *request_keyexpr, const char *response_keyexpr,
			    uint8_t *gid)
{
	// Default publisher options: the ZENOH_PUB_* parameters only apply to the bridged uORB topics
	if (_request_publisher.declare_publisher(s, request_keyexpr, gid, nullptr) < 0) {
		return -1;
	}

	return declare_subscriber(s, response_keyexpr);
}

void Zenoh_Timesync::update(hrt_abstime now)
{
	const bool converged = _converged.load();

	if (converged != _reported_converged) {
		_reported_converged = converged;

		if (converged) {
			PX4_INFO("timesync converged, time offset %" PRId64 " us", _time_offset.load());

		} else {
			PX4_WARN("timesync lost");
		}
	}

	if (_last_request != 0 && now - _last_request < kRequestInterval) {
		return;
	}

	_last_request = now;

	timesync_status_s request{};
	request.timestamp = now;
	request.source_protocol = timesync_status_s::SOURCE_PROTOCOL_ZENOH;
	request.remote_timestamp = 0;
	// As published by lib/timesync: PX4 time minus peer time
	request.estimated_offset = -_time_offset.load();

	uint8_t buf[kBufferSize];
	memcpy(buf, ros2_header, sizeof(ros2_header));
	dds_ostream_t os = {.m_buffer = &buf[kCdrHeaderSize], .m_size = kBufferSize - kCdrHeaderSize,
			    .m_index = 0, .m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_1
			   };

	if (dds_stream_write(&os, &dds_allocator, (const char *)&request, cdr_ops()) == nullptr) {
		_failed_requests.fetch_add(1);
		return;
	}

	// Before sending: the response may arrive before send() returns
	_pending_request.store(request.timestamp);

	if (_request_publisher.send(buf, kCdrHeaderSize + os.m_index) != Z_OK) {
		_pending_request.store(0);
		_failed_requests.fetch_add(1);
		return;
	}

	_requests.fetch_add(1);
}

void Zenoh_Timesync::data_handler(const z_loaned_sample_t *sample)
{
	// Arrival time of the response, as early as possible
	const hrt_abstime now = hrt_absolute_time();

	const z_loaned_bytes_t *payload = z_sample_payload(sample);
	const size_t len = z_bytes_len(payload);
	uint8_t buf[kBufferSize] {};

	// Only little endian CDR (the encapsulation flag is the LSB of the second byte)
	z_bytes_reader_t reader = z_bytes_get_reader(payload);

	if (len < kCdrHeaderSize + kCdrPayloadSize || len > kBufferSize
	    || z_bytes_reader_read(&reader, buf, len) != len || (buf[1] & 0x01) == 0) {
		_ignored_responses.fetch_add(1);
		return;
	}

	timesync_status_s response{};
	dds_istream_t is = {.m_buffer = &buf[kCdrHeaderSize], .m_size = static_cast<uint32_t>(len - kCdrHeaderSize),
			    .m_index = 0, .m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_1
			   };
	dds_stream_read(&is, (char *)&response, &dds_allocator, cdr_ops());

	// Only the first response to the latest request
	uint64_t expected = response.timestamp;

	if (response.remote_timestamp == 0 || expected == 0 || !_pending_request.compare_exchange(&expected, 0)) {
		_ignored_responses.fetch_add(1);
		return;
	}

	if (_last_response != 0 && now - _last_response > kResponseTimeout) {
		_timesync.reset_filter();
	}

	_last_response = now;

	_timesync.update(now, static_cast<int64_t>(response.remote_timestamp) * 1000,
			 static_cast<int64_t>(response.timestamp) * 1000);

	// lib/timesync estimates PX4 time minus peer time
	_time_offset.store(-_timesync.offset());
	_converged.store(_timesync.sync_converged());
	_responses.fetch_add(1);
}

void Zenoh_Timesync::print()
{
	Zenoh_Subscriber::print("timesync", "responses");
	printf("  requests -> ");
	_request_publisher.print();
	printf("  converged: %s, time offset: %" PRId64 " us\n", _converged.load() ? "yes" : "no", _time_offset.load());
	printf("  requests: %" PRIu32 " (failed: %" PRIu32 "), responses: %" PRIu32 " (ignored: %" PRIu32 ")\n",
	       _requests.load(), _failed_requests.load(), _responses.load(), _ignored_responses.load());
}
