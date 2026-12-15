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

#include "RangeFinderSelector.hpp"

#include <cmath>

using Range = vehicle_distance_sensor_s;

void RangeFinderSelector::setParameters(float delay_ms, float quality_time_s, float pitch, float x, float y, float z)
{
	_delay_us = static_cast<uint32_t>(delay_ms * 1000.f);
	_quality_time_us = static_cast<uint32_t>(quality_time_s * 1e6f);
	// A downward beam pitched about body Y points towards body X for positive pitch.
	_beam_x = sinf(pitch);
	_beam_z = cosf(pitch);
	_position[0] = x;
	_position[1] = y;
	_position[2] = z;
}

bool RangeFinderSelector::select(uint64_t now, uint64_t timestamp, uint8_t source, uint8_t instance, uint32_t device_id)
{
	if (timestamp == 0 || now >= timestamp + TimeoutUs) {
		return false;
	}

	const bool changed = source != _source || instance != _instance || device_id != _device_id;
	const bool timed_out = now >= _last_update + TimeoutUs;

	if (changed && _last_update != 0 && !timed_out) {
		return false;
	}

	if (changed || timed_out) {
		if (changed && _last_update != 0) {
			_selection_count++;
		}

		_good_since = 0;
		_source = source;
		_instance = instance;
		_device_id = device_id;
	}

	_last_update = timestamp;
	return true;
}

bool RangeFinderSelector::update(uint64_t now, uint8_t instance, const distance_sensor_s &sample, Range &out)
{
	if (sample.orientation != distance_sensor_s::ROTATION_DOWNWARD_FACING
	    || !select(now, sample.timestamp, Range::SOURCE_DISTANCE_SENSOR, instance, sample.device_id)) {
		return false;
	}

	out.distance = sample.current_distance;
	out.variance = sample.variance > 0.f ? sample.variance : NAN;
	out.min_distance = sample.min_distance;
	out.max_distance = sample.max_distance;
	out.signal_quality = sample.signal_quality;
	qualify(now, sample.timestamp, out);
	return true;
}

bool RangeFinderSelector::update(uint64_t now, uint8_t instance, const sensor_optical_flow_s &sample, Range &out)
{
	// A flow-only device must not acquire the selection. Once a built-in range
	// has been seen, a missing return from that device is itself a result.
	const bool selected = _source == Range::SOURCE_OPTICAL_FLOW && _instance == instance && _device_id == sample.device_id;

	if ((!sample.distance_available && !selected)
	    || !select(now, sample.timestamp, Range::SOURCE_OPTICAL_FLOW, instance, sample.device_id)) {
		return false;
	}

	out.distance = sample.distance_available ? sample.distance_m : NAN;
	out.variance = NAN;
	out.min_distance = sample.min_ground_distance;
	out.max_distance = sample.max_ground_distance;
	// Preserve zero as the only bad quality code when converting 0..255 to percent.
	out.signal_quality = (sample.quality * 100 + 254) / 255;
	qualify(now, sample.timestamp_sample != 0 ? sample.timestamp_sample : sample.timestamp, out);
	return true;
}

void RangeFinderSelector::qualify(uint64_t now, uint64_t sample_time, Range &out)
{
	out.timestamp = now;
	out.timestamp_sample = sample_time > _delay_us ? sample_time - _delay_us : 0;
	out.source = _source;
	out.device_id = _device_id;
	out.selection_count = _selection_count;
	out.beam_direction[0] = _beam_x;
	out.beam_direction[1] = 0.f;
	out.beam_direction[2] = _beam_z;

	for (int i = 0; i < 3; i++) {
		out.position[i] = _position[i];
	}

	if (out.signal_quality <= 0) {
		_good_since = 0;

	} else if (_good_since == 0 || _last_update < _good_since) {
		_good_since = _last_update;
	}

	if (!std::isfinite(out.distance) || out.distance > out.max_distance) {
		out.state = Range::STATE_NO_RETURN;

	} else if (out.distance < out.min_distance) {
		out.state = Range::STATE_TOO_CLOSE;

	} else if (out.signal_quality == 0
		   || (out.signal_quality > 0 && _last_update - _good_since < _quality_time_us)) {
		out.state = Range::STATE_BAD_QUALITY;

	} else {
		out.state = Range::STATE_VALID;
	}
}
