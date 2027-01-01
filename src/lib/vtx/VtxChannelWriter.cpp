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

#include "VtxChannelWriter.hpp"

namespace vtx
{

VtxChannelWriter::Result VtxChannelWriter::write(int32_t band, int32_t channel)
{
	_error = nullptr;

	int32_t old_band = -1;
	int32_t old_channel = -1;
	int32_t frequency = -1;

	if (!_store.get(Setting::BAND, &old_band) || !_store.get(Setting::CHANNEL, &old_channel)
	    || !_store.get(Setting::FREQUENCY, &frequency)) {
		return fail("PARAM ERROR");
	}

	// It would override the selection
	if (frequency != 0) {
		return fail("VTX_FREQUENCY ON");
	}

	if (old_band == band && old_channel == channel) {
		return Result::UNCHANGED;
	}

	const bool set = _store.set(Setting::BAND, band) && _store.set(Setting::CHANNEL, channel);

	int32_t stored_band = -1;
	int32_t stored_channel = -1;
	const bool stored = set && _store.get(Setting::BAND, &stored_band) && _store.get(Setting::CHANNEL, &stored_channel)
			    && (stored_band == band) && (stored_channel == channel);

	if (!stored) {
		// Do not leave half a change behind
		_store.set(Setting::BAND, old_band);
		_store.set(Setting::CHANNEL, old_channel);
		return fail("PARAM ERROR");
	}

	return Result::WRITTEN;
}

} // namespace vtx
