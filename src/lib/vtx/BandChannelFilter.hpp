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

#include <stdint.h>

namespace vtx
{

/**
 * VTX_BAND and VTX_CHANNEL are two parameters, so a change of both is written in two steps.
 * A reader that catches it in between sees the new band with the old channel, which is the
 * frequency of an unrelated slot. This takes a new pair only once it read the same on two
 * reads in a row, so a pair that existed only for the moment between two writes is skipped.
 */
class BandChannelFilter
{
public:
	/// Feed one read. Returns true when the accepted pair changed.
	bool update(int band, int channel)
	{
		const bool repeated = _next_valid && band == _next_band && channel == _next_channel;
		bool changed = false;

		if (band != _band || channel != _channel) {
			// The very first read is taken as it is: there is no earlier selection to keep
			if (!_read || repeated) {
				_band = band;
				_channel = channel;
				changed = true;
			}
		}

		_next_band = band;
		_next_channel = channel;
		_next_valid = true;
		_read = true;
		return changed;
	}

	int band() const { return _band; }
	int channel() const { return _channel; }

private:
	int _band{0};
	int _channel{0};
	int _next_band{0};
	int _next_channel{0};
	bool _next_valid{false};
	bool _read{false};
};

/**
 * Whether a settings readback shows that the VTX took what it was sent.
 *
 * @param by_index the VTX was set by band and channel index and maps them to a frequency of its
 *                 own, as SmartAudio does for FACTORY bands: the table frequency is only
 *                 indicative then, so the indexes it reads back are compared instead
 * @param frequency the frequency sent otherwise, 0 if there was no valid one
 */
inline bool readback_matches(bool by_index, int band, int channel, uint16_t frequency,
			     int readback_band, int readback_channel, uint16_t readback_frequency)
{
	if (by_index) {
		// the protocols that set a channel by index carry 3 bits each
		return (readback_band == (band & 0b111)) && (readback_channel == (channel & 0b111));
	}

	return (frequency != 0) && (readback_frequency == frequency);
}

} // namespace vtx
