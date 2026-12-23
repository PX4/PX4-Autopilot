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

/**
 * @file VtxChannelWriter.hpp
 *
 * Writes a new VTX band/channel to VTX_BAND and VTX_CHANNEL.
 *
 * The two parameters are written back to back. The VTX driver reads them on its own thread
 * and may catch the new band with the old channel in between, but it takes a pair only once
 * it read the same on two reads in a row, see vtx::BandChannelFilter.
 *
 * A non-zero VTX_FREQUENCY overrides the pair, so nothing is written while it is set.
 */

#include <stdint.h>

namespace vtx
{

class VtxChannelWriter
{
public:
	enum class Setting : uint8_t {
		BAND,
		CHANNEL,
		FREQUENCY,
	};

	/// Access to the parameters, so the sequence can be tested without the parameter system
	class SettingStore
	{
	public:
		virtual ~SettingStore() = default;
		virtual bool get(Setting setting, int32_t *value) = 0;
		virtual bool set(Setting setting, int32_t value) = 0;
	};

	enum class Result : uint8_t {
		WRITTEN,	///< the new pair is stored
		UNCHANGED,	///< the pair was stored already, nothing written
		FAILED,		///< see error(), the old pair is kept where possible
	};

	explicit VtxChannelWriter(SettingStore &store) : _store(store) {}

	Result write(int32_t band, int32_t channel);

	/// Why the last write failed, a static string of at most 16 characters
	const char *error() const { return _error; }

private:
	Result fail(const char *reason)
	{
		_error = reason;
		return Result::FAILED;
	}

	SettingStore &_store;
	const char *_error{nullptr};
};

} // namespace vtx
