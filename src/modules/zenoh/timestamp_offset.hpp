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
 * @file timestamp_offset.hpp
 *
 * Conversion of the timestamps of bridged uORB messages between PX4 time and the
 * time of the Zenoh peers, with the offset estimated by the time synchronization
 * (zenoh_timesync.hpp). Outgoing, the `timestamp` and, if present, `timestamp_sample`
 * fields are converted to peer time, as uxrce_dds_client does
 * (Tools/msg/templates/ucdr/msg.h.em). Incoming, `timestamp` is the uORB publication
 * time in PX4 time, and only `timestamp_sample` is converted from peer time.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <px4_platform_common/atomic.h>

#include <stdint.h>
#include <string.h>

/**
 * Peer time minus PX4 time [us]: 0 until the time synchronization has an
 * estimate, and when it is disabled.
 */
using ZenohTimeOffset = px4::atomic<int64_t>;

namespace zenoh_timestamps
{

/**
 * The offset shared by the time synchronization, which writes it, and every
 * bridged publisher and subscriber, which read it. Defined in zenoh.cpp.
 */
extern ZenohTimeOffset time_offset;

/// Offset of the timestamp in every uORB struct (asserted in the generated factory).
static constexpr int16_t kTimestampOffset = 0;

/**
 * Outgoing message: PX4 time to peer time, `t + offset`, for `timestamp` and
 * `timestamp_sample`.
 * @param data uORB struct
 * @param timestamp_sample_offset offset of `timestamp_sample` in it, -1 if none
 */
static inline void to_peer_time(uint8_t *data, int16_t timestamp_sample_offset, int64_t offset)
{
	const int16_t fields[] = {kTimestampOffset, timestamp_sample_offset};

	for (const int16_t field : fields) {
		if (field >= 0) {
			uint64_t t;
			memcpy(&t, data + field, sizeof(t));
			t += offset;
			memcpy(data + field, &t, sizeof(t));
		}
	}
}

/**
 * Incoming message: `timestamp` becomes `now`, the time the message is published
 * to uORB. `timestamp_sample` goes from peer time to PX4 time, `t - offset`, never
 * later than `now`; a zero `timestamp_sample`, i.e. not set by the sender, becomes `now`.
 * @param data uORB struct
 * @param timestamp_sample_offset offset of `timestamp_sample` in it, -1 if none
 */
static inline void to_px4_time(uint8_t *data, int16_t timestamp_sample_offset, int64_t offset, hrt_abstime now)
{
	memcpy(data + kTimestampOffset, &now, sizeof(now));

	if (timestamp_sample_offset >= 0) {
		uint64_t t;
		memcpy(&t, data + timestamp_sample_offset, sizeof(t));

		if (t == 0) {
			t = now;

		} else {
			// Wraps for times before PX4 booted, which then become now, as in uxrce_dds_client
			t -= offset;

			if (t > now) {
				t = now;
			}
		}

		memcpy(data + timestamp_sample_offset, &t, sizeof(t));
	}
}

} // namespace zenoh_timestamps
