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

namespace osd
{

const char *VtxChannelWriter::start(uint64_t now, int32_t band, int32_t channel, uint16_t frequency)
{
	if (busy()) {
		return "BUSY";
	}

	if (frequency == 0) {
		return "NO FREQUENCY";
	}

	int32_t old_band = -1;
	int32_t old_channel = -1;
	int32_t old_frequency = -1;

	if (!_store.get(Param::BAND, &old_band) || !_store.get(Param::CHANNEL, &old_channel)
	    || !_store.get(Param::FREQUENCY, &old_frequency)) {
		return "PARAM ERROR";
	}

	// It would override the selection, and it is the mask this relies on
	if (old_frequency != 0) {
		return "VTX_FREQUENCY ON";
	}

	_error = nullptr;

	if (old_band == band && old_channel == channel) {
		_phase = Phase::DONE;
		return nullptr;
	}

	if (!_store.set(Param::FREQUENCY, frequency)) {
		// it may have been stored all the same, lifting the mask is harmless either way
		_store.set(Param::FREQUENCY, 0);
		return "PARAM ERROR";
	}

	_mask = frequency;
	_expected_band = band;
	_expected_channel = channel;

	if (!_store.set(Param::BAND, band) || !_store.set(Param::CHANNEL, channel)) {
		_error = "PARAM ERROR";
		// Do not leave half a change behind. Whether this worked is checked before the mask
		// is lifted, it stays on otherwise.
		_expected_band = old_band;
		_expected_channel = old_channel;
		_store.set(Param::BAND, old_band);
		_store.set(Param::CHANNEL, old_channel);
	}

	_phase = Phase::HOLD;
	_hold_since = now;
	return nullptr;
}

bool VtxChannelWriter::lift()
{
	int32_t band = -1;
	int32_t channel = -1;
	int32_t frequency = -1;

	if (!_store.get(Param::BAND, &band) || !_store.get(Param::CHANNEL, &channel)
	    || !_store.get(Param::FREQUENCY, &frequency)) {
		return false;
	}

	// Someone else changed VTX_FREQUENCY meanwhile: it is theirs now, leave it alone
	if (frequency != _mask) {
		return false;
	}

	if (band != _expected_band || channel != _expected_channel) {
		return false;
	}

	return _store.set(Param::FREQUENCY, 0);
}

VtxChannelWriter::Event VtxChannelWriter::update(uint64_t now, bool may_lift)
{
	switch (_phase) {
	case Phase::IDLE:
		return Event::NONE;

	case Phase::DONE:
		_phase = Phase::IDLE;
		return _error ? Event::FAILED : Event::DONE;

	case Phase::HOLD:
		if (now - _hold_since < HOLD_US || !may_lift) {
			return Event::NONE;
		}

		if (!lift()) {
			// the VTX stays on the new frequency, through VTX_FREQUENCY
			_error = "FREQ PARAM KEPT";
		}

		_phase = Phase::IDLE;
		return _error ? Event::FAILED : Event::DONE;
	}

	return Event::NONE;
}

} // namespace osd
