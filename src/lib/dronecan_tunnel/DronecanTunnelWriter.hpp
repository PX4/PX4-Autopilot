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

#include <drivers/drv_hrt.h>
#include <lib/mathlib/math/Limits.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/dronecan_tunnel.h>

#include <string.h>

/**
 * Packs a byte stream into dronecan_tunnel_tx messages for a CAN node to send over the DroneCAN tunnel.
 * Bytes stay in order; a message goes out when it is full or on flush().
 */
class DronecanTunnelWriter
{
public:
	// A uavcan.tunnel.Broadcast with 59 bytes of data fills exactly 9 classic CAN frames, one more byte takes 10.
	static constexpr uint8_t kChunkSize = 59;

	DronecanTunnelWriter(uint8_t protocol, uint8_t channel_id)
	{
		_msg.protocol = protocol;
		_msg.channel_id = channel_id;
	}

	void write(const uint8_t *data, size_t len)
	{
		while (len > 0) {
			const size_t n = math::min(len, static_cast<size_t>(kChunkSize - _msg.len));
			memcpy(&_msg.data[_msg.len], data, n);
			_msg.len += n;
			data += n;
			len -= n;

			if (_msg.len == kChunkSize) {
				flush();
			}
		}
	}

	void flush()
	{
		if (_msg.len > 0) {
			_msg.timestamp = hrt_absolute_time();
			_pub.publish(_msg);
			_msg.len = 0;
		}
	}

private:
	static_assert(kChunkSize <= sizeof(dronecan_tunnel_s::data), "chunk does not fit the message");

	uORB::Publication<dronecan_tunnel_s> _pub{ORB_ID(dronecan_tunnel_tx)};
	dronecan_tunnel_s _msg{};
};
