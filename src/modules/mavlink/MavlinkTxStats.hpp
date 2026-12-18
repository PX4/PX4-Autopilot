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

#pragma once

#include "mavlink_bridge_header.h"

#include <drivers/drv_hrt.h>

class MavlinkTxStats
{
public:
	static constexpr unsigned MAX_IDS = 32;

	struct Counts {
		uint32_t frames{};
		uint32_t bytes{};

		void add(unsigned size)
		{
			++frames;
			bytes += size;
		}
	};

	struct Row {
		uint32_t id{};
		Counts counts{};
	};

	struct Snapshot {
		hrt_abstime start{};
		hrt_abstime duration{};
		Row rows[MAX_IDS] {};
		unsigned count{};
		Counts other{};
	};

	explicit MavlinkTxStats(hrt_abstime now) : _window_start(now) {}

	// Caller must serialize access.
	void record(const uint8_t *frame, unsigned size)
	{
		uint32_t id;

		if (!message_id(frame, size, id)) {
			return;
		}

		for (unsigned i = 0; i < _count; ++i) {
			if (_slots[i].id == id) {
				_slots[i].counts.add(size);
				return;
			}
		}

		if (_count < MAX_IDS) {
			Row &slot = _slots[_count++];
			slot.id = id;
			slot.counts.add(size);

		} else {
			_other.add(size);
		}
	}

	void update(hrt_abstime now)
	{
		constexpr hrt_abstime WINDOW_US = 1000000;

		if (now < _window_start || now - _window_start < WINDOW_US) {
			return;
		}

		_latest.start = _window_start;
		_latest.duration = now - _window_start;
		_latest.count = _count;
		_latest.other = _other;

		for (unsigned i = 0; i < _count; ++i) {
			_latest.rows[i] = _slots[i];
			_slots[i].counts = {};
		}

		_other = {};
		_window_start = now;
	}

	const Snapshot &latest() const { return _latest; }

private:
	static bool message_id(const uint8_t *frame, unsigned size, uint32_t &id)
	{
		constexpr unsigned v1_header_size = MAVLINK_CORE_HEADER_MAVLINK1_LEN + 1;

		if (size < v1_header_size + MAVLINK_NUM_CHECKSUM_BYTES) {
			return false;
		}

		const unsigned payload_size = frame[1];

		if (frame[0] == MAVLINK_STX_MAVLINK1) {
			if (size != v1_header_size + payload_size + MAVLINK_NUM_CHECKSUM_BYTES) {
				return false;
			}

			id = frame[v1_header_size - 1];
			return true;
		}

		if (frame[0] != MAVLINK_STX || size < MAVLINK_NUM_NON_PAYLOAD_BYTES) {
			return false;
		}

		// Follow _mav_header_pack(): the extra source ID bytes precede the
		// message ID, whereas the optional target ID follows it.
		const uint8_t flags = frame[2];
		const unsigned source_extra = (flags & MAVLINK_IFLAG_SYSID32) ? MAVLINK_SYSID32_HEADER_EXTRA : 0;
		const unsigned target_extra = (flags & MAVLINK_IFLAG_TARGET32) ? MAVLINK_TARGET32_HEADER_EXTRA : 0;
		const unsigned signature_size = (flags & MAVLINK_IFLAG_SIGNED) ? MAVLINK_SIGNATURE_BLOCK_LEN : 0;
		const unsigned frame_size = MAVLINK_NUM_NON_PAYLOAD_BYTES + source_extra + target_extra
					    + payload_size + signature_size;

		if ((flags & ~MAVLINK_IFLAG_MASK) || size != frame_size) {
			return false;
		}

		const uint8_t *id_bytes = frame + MAVLINK_NUM_HEADER_BYTES - 3 + source_extra;
		id = uint32_t{id_bytes[0]} | (uint32_t{id_bytes[1]} << 8) | (uint32_t{id_bytes[2]} << 16);
		return true;
	}

	Row _slots[MAX_IDS] {};
	unsigned _count{};
	Counts _other{};
	Snapshot _latest{};
	hrt_abstime _window_start{0};
};
