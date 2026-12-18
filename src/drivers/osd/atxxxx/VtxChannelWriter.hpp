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
 * Writes a new VTX band/channel so that the VTX driver, which reads the parameters on its
 * own thread at any moment, only ever sees the old frequency or the new one.
 *
 * VTX_BAND and VTX_CHANNEL cannot be written together. Caught in between, they name an
 * unrelated slot, which may lie outside the band the pilot may use. A non-zero VTX_FREQUENCY
 * overrides both, so it is used as a mask:
 *
 *  1. VTX_FREQUENCY = the new frequency   the driver goes there, band/channel do not matter
 *  2. VTX_BAND, VTX_CHANNEL = new pair    still masked, however long the writes take
 *  3. wait HOLD_US, and while armed       the driver settles on the new pair
 *  4. check the stored pair               it has to be exactly the new one
 *  5. VTX_FREQUENCY = 0                   the driver goes to the new pair: the same frequency
 *
 * If step 2 fails, the old pair is written back, and step 4 expects the old pair instead.
 *
 * Whenever the stored pair is not the expected one at step 4 (the restore failed as well, or
 * something else wrote meanwhile), or anything fails, the mask stays: VTX_FREQUENCY keeps the
 * new frequency, which is a frequency from the table. Lifting it then would hand the VTX an
 * unchecked pair. The same holds when the driver is stopped before step 5. The menu then
 * refuses to run until VTX_FREQUENCY is cleared by hand.
 *
 * The mask is not lifted while armed: lifting it makes the VTX driver send the same frequency
 * once more, and some VTX drop the video for a moment when they get a frequency command.
 *
 * Lifting it is safe against a driver that runs late as well: the VTX driver keeps the masked
 * frequency until it read the pair twice after the lift, see vtx::FrequencySelector.
 */

#include <stdint.h>

namespace osd
{

class VtxChannelWriter
{
public:
	enum class Param : uint8_t {
		BAND,
		CHANNEL,
		FREQUENCY,
	};

	/// Access to the parameters, so the sequence can be tested without the parameter system
	class Store
	{
	public:
		virtual ~Store() = default;
		virtual bool get(Param param, int32_t *value) = 0;
		virtual bool set(Param param, int32_t value) = 0;
	};

	/// Time for the VTX driver (50 ms cycle) to read the new pair twice before the mask is lifted
	static constexpr uint64_t HOLD_US{300000};

	enum class Event : uint8_t {
		NONE,
		DONE,	///< written, or already configured
		FAILED,	///< see error()
	};

	explicit VtxChannelWriter(Store &store) : _store(store) {}

	/**
	 * Begin writing. Returns nullptr when started, or a short reason why nothing was written.
	 * @param frequency the frequency of band/channel in the VTX table, must not be 0
	 */
	const char *start(uint64_t now, int32_t band, int32_t channel, uint16_t frequency);

	/**
	 * Call every cycle, also while the menu is closed: an unfinished write must be completed.
	 * @param may_lift false while the vehicle is armed, or its state is not known
	 */
	Event update(uint64_t now, bool may_lift);

	bool busy() const { return _phase != Phase::IDLE; }
	const char *error() const { return _error; }

private:
	enum class Phase : uint8_t {
		IDLE,
		DONE,	///< nothing to write, report on the next update
		HOLD,	///< masked, waiting to lift VTX_FREQUENCY
	};

	/// Check the stored parameters are band/channel with the mask still in place, then lift it
	bool lift();

	Store &_store;
	Phase _phase{Phase::IDLE};
	uint64_t _hold_since{0};
	const char *_error{nullptr};

	int32_t _expected_band{0};	///< the pair that has to be stored when the mask is lifted
	int32_t _expected_channel{0};
	int32_t _mask{0};		///< the frequency written as the mask
};

} // namespace osd
