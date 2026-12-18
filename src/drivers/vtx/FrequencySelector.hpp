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

namespace vtx
{

/**
 * VTX_BAND and VTX_CHANNEL are two parameters, so a change of both is written in two steps.
 * A reader that catches it in between sees the new band with the old channel, which is the
 * frequency of an unrelated slot. This takes a new pair only once it read the same on two
 * reads in a row, so a pair that existed only for the moment between two writes is skipped.
 *
 * A second write held up for longer than one read period still gets through. A writer that
 * has to be safe against that masks the pair with VTX_FREQUENCY while it writes, see
 * FrequencySelector.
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
		_settled = repeated;
		return changed;
	}

	/// Forget the last read, so settled() needs two new reads in a row
	void restart()
	{
		_next_valid = false;
		_settled = false;
	}

	/// The last two reads were the same pair, and it is the accepted one
	bool settled() const { return _settled; }

	int band() const { return _band; }
	int channel() const { return _channel; }

private:
	int _band{0};
	int _channel{0};
	int _next_band{0};
	int _next_channel{0};
	bool _next_valid{false};
	bool _read{false};
	bool _settled{false};
};

/**
 * Picks what the VTX driver commands from VTX_BAND, VTX_CHANNEL and VTX_FREQUENCY, each read
 * on its own at an arbitrary moment relative to the writes of another thread.
 *
 * A non-zero VTX_FREQUENCY overrides the pair, so a writer can mask a band/channel change with
 * it. When the mask is lifted, the pair the filter accepted meanwhile may be a half written one
 * read twice while a write was held up. So the frequency is kept until the pair read the same
 * twice after the lift: the VTX only ever goes from the masked frequency to the final pair.
 */
class FrequencySelector
{
public:
	/// Feed one read of the three parameters. Returns true when the commanded frequency may have changed.
	bool update(int band, int channel, int frequency)
	{
		const bool pair_changed = _filter.update(band, channel);

		// a pair change is of no consequence while the frequency overrides it
		bool changed = pair_changed && (_frequency == 0);

		if (frequency == _frequency) {
			_lifting = false;

		} else if (frequency == 0) {
			if (!_lifting) {
				// this read of the pair may predate the lift
				_lifting = true;
				_filter.restart();

			} else if (_filter.settled()) {
				_lifting = false;
				_frequency = 0;
				changed = true;
			}

		} else {
			_lifting = false;
			_frequency = frequency;
			changed = true;
		}

		return changed;
	}

	int band() const { return _filter.band(); }
	int channel() const { return _filter.channel(); }
	int frequency() const { return _frequency; }	///< 0: the band/channel pair applies

private:
	BandChannelFilter _filter{};
	int _frequency{0};
	bool _lifting{false};
};

} // namespace vtx
