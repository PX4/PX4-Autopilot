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

/**
 * Encoding of the *_timestamp_rel fields of ekf2_timestamps
 */
namespace ekf2_relative_timestamp
{

static constexpr uint64_t kResolutionUs = 100;

/**
 * Both timestamps are truncated to the resolution before the difference is taken. Recorded logs
 * are encoded this way, and latestSampleTimestamp() relies on it.
 */
constexpr int16_t encode(const uint64_t sample_timestamp_us, const uint64_t reference_timestamp_us)
{
	// signed division: the unsigned one is expanded inline at every call site on 32-bit ARM
	constexpr int64_t resolution_us = kResolutionUs;

	return static_cast<int16_t>(static_cast<int64_t>(sample_timestamp_us) / resolution_us
				    - static_cast<int64_t>(reference_timestamp_us) / resolution_us);
}

/**
 * @return the latest sample timestamp that encode() maps to timestamp_rel
 */
constexpr uint64_t latestSampleTimestamp(const uint64_t reference_timestamp_us, const int16_t timestamp_rel)
{
	const int64_t sample_timestamp_truncated = static_cast<int64_t>(reference_timestamp_us / kResolutionUs) + timestamp_rel;

	return static_cast<uint64_t>(sample_timestamp_truncated + 1) * kResolutionUs - 1;
}

} // namespace ekf2_relative_timestamp
