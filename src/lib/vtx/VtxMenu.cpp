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

#include "VtxMenu.hpp"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace vtx
{

VtxMenu::Request VtxMenu::update(uint64_t now, const Sticks &sticks, bool disarmed, const VtxReport &vtx)
{
	if (_mode == Mode::CLOSED) {
		// Betaflight's gesture. The throttle is centred, so it cannot be mistaken for the stick
		// arming gesture, which needs the throttle at the bottom.
		const bool gesture = disarmed && sticks.valid
				     && fabsf(sticks.throttle) < THROTTLE_MID
				     && sticks.yaw < -DEFLECTED
				     && sticks.pitch > DEFLECTED
				     && fabsf(sticks.roll) < CENTRED;

		if (!gesture) {
			_gesture_held = false;
			_gesture_released = true;
			return Request::NONE;
		}

		if (!_gesture_released) {
			return Request::NONE;
		}

		if (!_gesture_held) {
			_gesture_held = true;
			_gesture_since = now;
		}

		if (now - _gesture_since >= GESTURE_HOLD_US) {
			_gesture_held = false;
			_gesture_released = false;
			return Request::OPEN;
		}

		return Request::NONE;
	}

	// Leave at once, whatever is shown, when the vehicle arms or the link is gone. A selection
	// that was not confirmed yet is dropped.
	if (!disarmed || !sticks.valid) {
		close();
		return Request::CLOSED;
	}

	// Throttle down with the other sticks centred, where a pilot leaves them before arming
	const bool exit_gesture = sticks.throttle < -DEFLECTED
				  && fabsf(sticks.roll) < CENTRED
				  && fabsf(sticks.pitch) < CENTRED
				  && fabsf(sticks.yaw) < CENTRED;

	if (!exit_gesture) {
		_exit_held = false;

	} else if (!_exit_held) {
		_exit_held = true;
		_exit_since = now;

	} else if (now - _exit_since >= GESTURE_HOLD_US) {
		close();
		return Request::CLOSED;
	}

	const Action action = read_action(sticks);

	if (action != Action::NONE) {
		_last_activity = now;
	}

	switch (_mode) {
	case Mode::BROWSE:
		if (action == Action::UP) {
			_cursor = static_cast<Row>((static_cast<uint8_t>(_cursor) + static_cast<uint8_t>(Row::COUNT) - 1)
						   % static_cast<uint8_t>(Row::COUNT));

		} else if (action == Action::DOWN) {
			_cursor = static_cast<Row>((static_cast<uint8_t>(_cursor) + 1) % static_cast<uint8_t>(Row::COUNT));

		} else if (action == Action::LEFT || action == Action::RIGHT) {
			const int direction = (action == Action::RIGHT) ? 1 : -1;

			switch (_cursor) {
			case Row::BAND:
				step_band(direction);
				break;

			case Row::CHANNEL:
				step_channel(direction);
				break;

			case Row::APPLY:
				if (action == Action::RIGHT) {
					_mode = Mode::CONFIRM;
					_confirm_since = now;
				}

				break;

			case Row::EXIT:
				if (action == Action::RIGHT) {
					close();
					return Request::CLOSED;
				}

				break;

			case Row::COUNT:
				break;
			}
		}

		break;

	case Mode::CONFIRM:
		if (action == Action::RIGHT) {
			_mode = Mode::WAIT;
			_apply_since = now;
			_written_at = 0;
			_command_seen = false;
			_outcome = Outcome::NONE;
			return Request::APPLY;
		}

		// anything else, or nothing for a while, backs out without changing anything
		if (action != Action::NONE || now - _confirm_since >= CONFIRM_TIMEOUT_US) {
			_mode = Mode::BROWSE;
		}

		break;

	case Mode::WAIT:
		// sticks are ignored until the VTX answered or the wait timed out
		evaluate(now, vtx);
		break;

	case Mode::RESULT:
		if (action != Action::NONE) {
			if (_outcome == Outcome::NO_TABLE) {
				close();
				return Request::CLOSED;
			}

			_mode = Mode::BROWSE;
			_outcome = Outcome::NONE;
			_reason = nullptr;
		}

		break;

	case Mode::CLOSED:
		break;
	}

	if (_mode != Mode::WAIT && now - _last_activity >= IDLE_TIMEOUT_US) {
		close();
		return Request::CLOSED;
	}

	return Request::NONE;
}

void VtxMenu::open(uint64_t now, int band, int channel)
{
	_mode = Mode::BROWSE;
	_cursor = Row::BAND;
	_outcome = Outcome::NONE;
	_reason = nullptr;
	_last_activity = now;
	_exit_held = false;

	// The entry gesture still holds pitch forward. It must not count as the first action.
	_centred = false;

	int selected_band = -1;

	if (band_usable(band)) {
		selected_band = band;

	} else {
		for (int b = 0; b < MAX_BANDS; b++) {
			if (band_usable(b)) {
				selected_band = b;
				break;
			}
		}
	}

	if (selected_band < 0) {
		_band = 0;
		_channel = 0;
		_mode = Mode::RESULT;
		_outcome = Outcome::NO_TABLE;
		return;
	}

	_band = static_cast<uint8_t>(selected_band);

	if (usable(_band, channel)) {
		_channel = static_cast<uint8_t>(channel);

	} else {
		_channel = 0;
		step_channel(1);
	}
}

void VtxMenu::written(uint64_t now, bool changed)
{
	if (_mode == Mode::WAIT && _written_at == 0) {
		// strictly later readbacks only: one taken in this very microsecond may predate the write
		_written_at = now;
		// unchanged parameters keep the command the driver reports on already
		_command_seen = !changed;
	}
}

void VtxMenu::refuse(const char *reason)
{
	if (_mode != Mode::WAIT) {
		// the menu was closed meanwhile, or this is late: do not bring it back
		return;
	}

	_mode = Mode::RESULT;
	_outcome = Outcome::BLOCKED;
	_reason = reason;
}

void VtxMenu::close()
{
	_mode = Mode::CLOSED;
	_outcome = Outcome::NONE;
	_reason = nullptr;
	_gesture_held = false;
	// the entry gesture has to be let go before it can open the menu again
	_gesture_released = false;
}

bool VtxMenu::usable(int band, int channel) const
{
	if (band < 0 || channel < 0 || band >= MAX_BANDS || channel >= MAX_CHANNELS
	    || band >= _table.bands || channel >= _table.channels) {
		return false;
	}

	return _table.frequency[band][channel] != 0;
}

bool VtxMenu::band_usable(int band) const
{
	for (int c = 0; c < MAX_CHANNELS; c++) {
		if (usable(band, c)) {
			return true;
		}
	}

	return false;
}

void VtxMenu::step_band(int direction)
{
	const int count = (_table.bands < MAX_BANDS) ? _table.bands : MAX_BANDS;

	for (int i = 1; i <= count; i++) {
		const int b = (((_band + direction * i) % count) + count) % count;

		if (band_usable(b)) {
			_band = static_cast<uint8_t>(b);

			// keep the channel number when the new band has it
			if (!usable(_band, _channel)) {
				_channel = 0;

				if (!usable(_band, _channel)) {
					step_channel(1);
				}
			}

			return;
		}
	}
}

void VtxMenu::step_channel(int direction)
{
	const int count = (_table.channels < MAX_CHANNELS) ? _table.channels : MAX_CHANNELS;

	for (int i = 1; i <= count; i++) {
		const int c = (((_channel + direction * i) % count) + count) % count;

		if (usable(_band, c)) {
			_channel = static_cast<uint8_t>(c);
			return;
		}
	}
}

VtxMenu::Action VtxMenu::read_action(const Sticks &sticks)
{
	const bool roll_centred = fabsf(sticks.roll) < CENTRED;
	const bool pitch_centred = fabsf(sticks.pitch) < CENTRED;

	if (roll_centred && pitch_centred) {
		_centred = true;
		return Action::NONE;
	}

	if (!_centred) {
		return Action::NONE;
	}

	// One axis at a time: a diagonal stick is ambiguous and does nothing
	Action action = Action::NONE;

	if (roll_centred) {
		if (sticks.pitch > DEFLECTED) {
			action = Action::UP;

		} else if (sticks.pitch < -DEFLECTED) {
			action = Action::DOWN;
		}

	} else if (pitch_centred) {
		if (sticks.roll > DEFLECTED) {
			action = Action::RIGHT;

		} else if (sticks.roll < -DEFLECTED) {
			action = Action::LEFT;
		}
	}

	if (action != Action::NONE) {
		_centred = false;
	}

	return action;
}

void VtxMenu::evaluate(uint64_t now, const VtxReport &vtx)
{
	Outcome outcome = Outcome::NONE;

	if (vtx.valid && _written_at != 0) {
		// Until the driver took over the new selection, whatever it says is about the previous
		// one. It reports PENDING from then on until it read the VTX back.
		if (vtx.frequency_state == FrequencyState::PENDING) {
			_command_seen = true;
		}

		// A readback older than the write is about the previous selection as well
		const bool fresh = _command_seen && vtx.readback && (vtx.readback_time > _written_at);

		// The driver judges the readback against what it sent, which is not always the table
		// frequency, and the band and channel the VTX reports are its own numbering
		if (fresh && vtx.frequency_state == FrequencyState::CONFIRMED) {
			outcome = Outcome::CONFIRMED;

		} else if (fresh && vtx.frequency_state == FrequencyState::FAILED) {
			outcome = Outcome::REFUSED;
		}
	}

	if (outcome == Outcome::NONE && now - _apply_since >= APPLY_TIMEOUT_US) {
		outcome = (vtx.valid && vtx.readback) ? Outcome::TIMEOUT : Outcome::NO_REPLY;
	}

	if (outcome != Outcome::NONE) {
		_outcome = outcome;
		_mode = Mode::RESULT;
		_last_activity = now;
	}
}

void VtxMenu::format_line(uint8_t line, const VtxReport &vtx, char *buf, size_t size) const
{
	if (size == 0) {
		return;
	}

	buf[0] = '\0';

	const bool browsing = (_mode == Mode::BROWSE || _mode == Mode::CONFIRM);
	const bool has_table = (_outcome != Outcome::NO_TABLE) && usable(_band, _channel);

	const auto cursor = [&](Row row) {
		return (browsing && _cursor == row) ? '>' : ' ';
	};

	switch (line) {
	case 0:
		snprintf(buf, size, "  VTX BAND / CHANNEL");
		break;

	case 2:
		if (has_table) {
			snprintf(buf, size, "%cBAND  %c %s", cursor(Row::BAND), _table.letter[_band], _table.name[_band]);

		} else {
			snprintf(buf, size, "%cBAND  --", cursor(Row::BAND));
		}

		break;

	case 3:
		if (has_table) {
			snprintf(buf, size, "%cCHAN  %d  %u MHZ", cursor(Row::CHANNEL), _channel + 1,
				 static_cast<unsigned>(selected_frequency()));

		} else {
			snprintf(buf, size, "%cCHAN  --", cursor(Row::CHANNEL));
		}

		break;

	case 4:
		snprintf(buf, size, "%cAPPLY%s", cursor(Row::APPLY), (_mode == Mode::CONFIRM) ? " ?" : "");
		break;

	case 5:
		snprintf(buf, size, "%cEXIT", cursor(Row::EXIT));
		break;

	case 7:

		// Only a readback is shown as a frequency: without one the driver reports what it asked for
		if (!vtx.valid) {
			snprintf(buf, size, " VTX   NO DRIVER");

		} else if (!vtx.readback) {
			snprintf(buf, size, " VTX   NO REPLY");

		} else {
			snprintf(buf, size, " VTX   READS %u MHZ", static_cast<unsigned>(vtx.frequency));
		}

		break;

	case 8:
		switch (_mode) {
		case Mode::CONFIRM:
			snprintf(buf, size, " ROLL RIGHT AGAIN TO SAVE");
			break;

		case Mode::WAIT:
			snprintf(buf, size, " SAVED, WAITING FOR VTX");
			break;

		case Mode::RESULT:
			switch (_outcome) {
			case Outcome::CONFIRMED:
				snprintf(buf, size, " OK  VTX ON %c%d %u", _table.letter[_band], _channel + 1,
					 static_cast<unsigned>(selected_frequency()));
				break;

			case Outcome::REFUSED:
				snprintf(buf, size, " FAILED: VTX REFUSED");
				break;

			case Outcome::NO_REPLY:
				snprintf(buf, size, " FAILED: NO VTX REPLY");
				break;

			case Outcome::TIMEOUT:
				snprintf(buf, size, " FAILED: NOT CONFIRMED");
				break;

			case Outcome::NO_TABLE:
				snprintf(buf, size, " NO VTX TABLE LOADED");
				break;

			case Outcome::BLOCKED:
				snprintf(buf, size, " NOT SAVED: %s", _reason ? _reason : "?");
				break;

			case Outcome::NONE:
				break;
			}

			break;

		case Mode::BROWSE:
		case Mode::CLOSED:
			break;
		}

		break;

	case 9:
		if (_mode == Mode::RESULT) {
			snprintf(buf, size, " MOVE A STICK TO GO ON");

		} else if (_mode != Mode::WAIT) {
			snprintf(buf, size, " PITCH:MOVE  ROLL:CHANGE");
		}

		break;

	default:
		break;
	}

	// pad so a shorter text does not leave characters of the previous one behind
	const size_t width = (size - 1 < LINE_WIDTH) ? size - 1 : LINE_WIDTH;

	for (size_t i = strlen(buf); i < width; i++) {
		buf[i] = ' ';
	}

	buf[width] = '\0';
}

} // namespace vtx
