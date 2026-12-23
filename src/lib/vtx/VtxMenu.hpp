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
 * @file VtxMenu.hpp
 *
 * Stick driven OSD menu that picks the VTX band and channel, in the spirit of the
 * Betaflight CMS: hold throttle centred, yaw left and pitch forward to open it while
 * disarmed, then move with pitch and change values with roll. Throttle down with the other
 * sticks centred closes it.
 *
 * Only the menu logic lives here, without uORB, parameters or the OSD chip, so it can
 * be tested on the host. The driver feeds it the sticks, the arming state and the
 * report of the VTX driver, writes the parameters when asked to and draws its lines.
 *
 * Safety rules it enforces:
 * - it opens only while disarmed, from a live RC link, and closes the moment either is gone
 * - every stick action needs the sticks back at the centre first, so a held stick acts once
 * - only band/channel pairs with a frequency in the VTX table can be picked
 * - nothing is changed until APPLY is confirmed with a second roll right
 * - success is shown only when the VTX driver confirms a readback it took after it began
 *   commanding the new selection, while it still hears the VTX
 */

#include <stddef.h>
#include <stdint.h>

namespace vtx
{

class VtxMenu
{
public:
	static constexpr uint8_t MAX_BANDS{24};
	static constexpr uint8_t MAX_CHANNELS{16};
	static constexpr uint8_t BAND_NAME_LENGTH{12};

	static constexpr uint64_t GESTURE_HOLD_US{1000000};	///< how long the open and close gestures have to be held
	static constexpr uint64_t CONFIRM_TIMEOUT_US{5000000};	///< second roll right has to come within this
	static constexpr uint64_t APPLY_TIMEOUT_US{8000000};	///< VTX readback has to confirm within this
	static constexpr uint64_t IDLE_TIMEOUT_US{60000000};	///< menu closes after this long untouched

	static constexpr float DEFLECTED{0.7f};	///< a stick past this counts as pushed
	static constexpr float CENTRED{0.3f};	///< a stick inside this counts as released
	static constexpr float THROTTLE_MID{0.35f};	///< entry gesture: throttle within this of centre

	/// Copy of the VTX table taken when the menu opens. A frequency of 0 marks an unusable entry.
	struct Table {
		uint8_t bands;
		uint8_t channels;
		uint16_t frequency[MAX_BANDS][MAX_CHANNELS];
		char letter[MAX_BANDS];
		char name[MAX_BANDS][BAND_NAME_LENGTH + 1];
	};

	struct Sticks {
		bool valid;		///< a fresh sample from a live link
		float roll;		///< [-1, 1], right is positive
		float pitch;		///< [-1, 1], forward is positive
		float yaw;		///< [-1, 1], right is positive
		float throttle;		///< [-1, 1]
	};

	/// Values of vtx_s::FREQUENCY_STATE_*
	enum class FrequencyState : uint8_t {
		UNKNOWN = 0,
		PENDING = 1,
		CONFIRMED = 2,
		FAILED = 3,
	};

	/// What the VTX driver publishes
	struct VtxReport {
		bool valid;		///< a report was received at all
		bool readback;		///< the driver hears the VTX and read it back recently, so frequency is a readback
		uint16_t frequency;	///< MHz
		FrequencyState frequency_state;
		uint64_t readback_time;	///< when the driver last read the VTX settings, 0 for never
	};

	/// What update() asks the caller to do
	enum class Request : uint8_t {
		NONE,
		OPEN,	///< entry gesture completed: fill table() and call open()
		CLOSED,	///< menu left: restore the normal screen
		APPLY,	///< confirmed: write selected_band()/selected_channel(), then call written() or refuse()
	};

	enum class Mode : uint8_t {
		CLOSED,
		BROWSE,		///< moving through the rows and changing values
		CONFIRM,	///< APPLY picked once, waiting for the second roll right
		WAIT,		///< written, waiting for the VTX to read the frequency back
		RESULT,		///< outcome on screen until the next stick action
	};

	enum class Row : uint8_t {
		BAND,
		CHANNEL,
		APPLY,
		EXIT,
		COUNT,
	};

	enum class Outcome : uint8_t {
		NONE,
		CONFIRMED,	///< the VTX read back the selected frequency
		REFUSED,	///< the VTX driver gave up: refused, or reads back another frequency
		NO_REPLY,	///< timed out without hearing the VTX
		TIMEOUT,	///< timed out while the VTX still reported something else
		NO_TABLE,	///< no usable entry in the VTX table
		BLOCKED,	///< not written, see the reason passed to refuse()
	};

	/// Feed one cycle
	Request update(uint64_t now, const Sticks &sticks, bool disarmed, const VtxReport &vtx);

	/// The table to fill before open()
	Table &table() { return _table; }

	/// Open on the band/channel currently configured. Picks the first usable pair if that one is not.
	void open(uint64_t now, int band, int channel);

	/**
	 * The selection is in the parameters now. Only readbacks taken after this count.
	 * @param changed the parameters were changed: the driver has to report that it began
	 * commanding the new selection before its reports count
	 */
	void written(uint64_t now, bool changed);

	/// The caller could not write the selection: show why. reason must be a static string of at
	/// most 16 characters, the room left on its line.
	/// Both only act while the menu waits for the outcome of an APPLY.
	void refuse(const char *reason);

	void close();

	bool is_open() const { return _mode != Mode::CLOSED; }
	Mode mode() const { return _mode; }
	Row cursor() const { return _cursor; }
	Outcome outcome() const { return _outcome; }
	uint8_t selected_band() const { return _band; }
	uint8_t selected_channel() const { return _channel; }
	uint16_t selected_frequency() const { return usable(_band, _channel) ? _table.frequency[_band][_channel] : 0; }

	bool usable(int band, int channel) const;

	static constexpr uint8_t LINE_COUNT{10};
	static constexpr uint8_t LINE_WIDTH{28};

	/// Text of one screen line, padded with spaces to LINE_WIDTH
	void format_line(uint8_t line, const VtxReport &vtx, char *buf, size_t size) const;

private:
	enum class Action : uint8_t { NONE, UP, DOWN, LEFT, RIGHT };

	Action read_action(const Sticks &sticks);
	bool band_usable(int band) const;
	void step_band(int direction);
	void step_channel(int direction);
	void evaluate(uint64_t now, const VtxReport &vtx);

	Table _table{};

	Mode _mode{Mode::CLOSED};
	Row _cursor{Row::BAND};
	Outcome _outcome{Outcome::NONE};
	const char *_reason{nullptr};

	uint8_t _band{0};
	uint8_t _channel{0};

	bool _exit_held{false};
	uint64_t _exit_since{0};

	bool _gesture_held{false};
	bool _gesture_released{true};	///< the entry gesture has to be let go before it opens the menu again
	uint64_t _gesture_since{0};

	bool _centred{false};		///< sticks were back at the centre since the last action
	uint64_t _last_activity{0};
	uint64_t _confirm_since{0};
	uint64_t _apply_since{0};
	uint64_t _written_at{0};	///< 0 while the parameters are not written yet
	bool _command_seen{false};	///< the driver reported commanding the new selection
};

} // namespace vtx
