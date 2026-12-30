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

#include <cstdint>
#include <mathlib/math/Limits.hpp>

/// Byte budget for one FTP burst on a radio link.
class MavlinkFtpPacing
{
public:
	/// Call before sending a reply. Only an accepted reply advances the counters.
	bool try_send(uint64_t now, unsigned tx_bytes, unsigned packet_size, float datarate, float reserved_share,
		      bool can_borrow)
	{
		// Send the first reply immediately. Never save idle credit for later packets.
		if (_last_send != 0) {
			const float budget = (float)(now - _last_send) * 1e-6f * datarate;
			const float packet = (float)packet_size;

			// Count all traffic since the last reply, including that reply. Charge
			// at least one packet even if the TX counter has not caught up yet.
			const float used = fmaxf(packet, (float)(tx_bytes - _last_tx_bytes));
			const float debt = _debt + used - budget;

			if (budget * reserved_share < packet && (!can_borrow || debt > 0.f)) {
				return false;
			}

			// Carry up to one second of traffic (one typical RADIO_STATUS
			// interval). A spike delays borrowing, never the reserved share.
			_debt = math::constrain(debt, 0.f, datarate);
		}

		_last_send = now;
		_last_tx_bytes = tx_bytes;
		return true;
	}

private:
	uint64_t _last_send{0};
	unsigned _last_tx_bytes{0};
	float _debt{0.f};
};
