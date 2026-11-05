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
 * @file zenoh_timesync.hpp
 *
 * Time synchronization with the Zenoh peers, as uxrce_dds_client does with its agent
 */

#pragma once

#include "publishers/zenoh_publisher.hpp"
#include "subscribers/zenoh_subscriber.hpp"
#include "timestamp_offset.hpp"

#include <drivers/drv_hrt.h>
#include <lib/timesync/Timesync.hpp>
#include <px4_platform_common/atomic.h>

/**
 * Estimates the offset between PX4 time and the time of a Zenoh peer, for the
 * conversion of the timestamps of the bridged messages (timestamp_offset.hpp).
 *
 * The exchange follows MAVLink's TIMESYNC, with TimesyncStatus messages:
 * - PX4 publishes a request on kRequestTopic every kRequestInterval, with its
 *   time in `timestamp`, `remote_timestamp` 0 and `source_protocol`
 *   SOURCE_PROTOCOL_ZENOH; `estimated_offset` carries its current estimate.
 * - The peer answers on kResponseTopic, at once, with a copy of the request whose
 *   `remote_timestamp` is its time [us].
 *
 * Only the response to the latest request is used. The offset is estimated by
 * lib/timesync, which also publishes timesync_status.
 */
class Zenoh_Timesync : public Zenoh_Subscriber
{
public:
	static constexpr const char *kRequestTopic = "/fmu/out/timesync_request";
	static constexpr const char *kResponseTopic = "/fmu/in/timesync_response";
	static constexpr const char *kTypeName = "TimesyncStatus";

	/// As the MAVLink TIMESYNC stream (10 Hz)
	static constexpr hrt_abstime kRequestInterval = 100000;

	/// Without a response for this long, the peer is considered gone: the filter
	/// restarts with the next response, which may come from another clock.
	static constexpr hrt_abstime kResponseTimeout = 5000000;

	/**
	 * @param time_offset where the estimate is stored: peer time minus PX4 time
	 */
	explicit Zenoh_Timesync(ZenohTimeOffset &time_offset);
	~Zenoh_Timesync() override;

	/**
	 * Declares the request publisher, then the response subscriber.
	 * @return 0 on success, < 0 otherwise
	 */
	int declare(z_owned_session_t s, const char *request_keyexpr, const char *response_keyexpr, uint8_t *gid);

	/**
	 * Sends a request when kRequestInterval elapsed, and reports convergence changes.
	 * Call from the module's main loop, at least every kRequestInterval / 2.
	 */
	void update(hrt_abstime now);

	/// Handles a response, from the zenoh-pico read task.
	void data_handler(const z_loaned_sample_t *sample) override;

	void print() override;

private:
	class Request_Publisher : public Zenoh_Publisher
	{
	public:
		Request_Publisher() { z_internal_null(&_pub); }

		// Requests are sent by Zenoh_Timesync::update, not from the uORB poll loop
		z_result_t update() override { return Z_OK; }

		z_result_t send(const uint8_t *buf, int size) { return publish(buf, size); }
	};

	Request_Publisher _request_publisher;
	ZenohTimeOffset &_time_offset;

	// Read task only
	Timesync _timesync{timesync_status_s::SOURCE_PROTOCOL_ZENOH};
	hrt_abstime _last_response{0};

	// Main loop only
	hrt_abstime _last_request{0};
	bool _reported_converged{false};

	// Shared: the timestamp of the request awaiting its response, 0 if none
	px4::atomic<uint64_t> _pending_request{0};
	px4::atomic<bool> _converged{false};

	px4::atomic<uint32_t> _requests{0};
	px4::atomic<uint32_t> _failed_requests{0};
	px4::atomic<uint32_t> _responses{0};
	px4::atomic<uint32_t> _ignored_responses{0};
};
