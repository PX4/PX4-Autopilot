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

#include "VtxMenuScreen.hpp"

#include <string.h>

namespace vtx
{

void VtxMenuScreen::open(uint8_t rows)
{
	_rows = rows;
	_open = true;
	_erasing = false;
	_blanked = 0;
	memset(_shown, ' ', sizeof(_shown));
}

void VtxMenuScreen::close()
{
	if (_open) {
		_open = false;
		_erasing = true;
	}
}

void VtxMenuScreen::update(const VtxMenu &menu, const VtxMenu::VtxReport &vtx)
{
	uint16_t budget = CHARS_PER_UPDATE;

	if (_open) {
		draw(menu, vtx, budget);

	} else if (_erasing) {
		erase(budget);
	}
}

void VtxMenuScreen::draw(const VtxMenu &menu, const VtxMenu::VtxReport &vtx, uint16_t &budget)
{
	const uint16_t size = static_cast<uint16_t>(_columns * _rows);

	// Whatever the flight screen left goes first. A failed write is tried again, or it would
	// stay on screen where the menu lines hold spaces.
	while (_blanked < size && budget > 0) {
		budget--;

		if (_display.put(' ', static_cast<uint8_t>(_blanked % _columns), static_cast<uint8_t>(_blanked / _columns))) {
			_blanked++;
		}
	}

	// the menu goes on a blank screen, so blanking cannot overwrite it
	if (_blanked < size) {
		return;
	}

	char buf[VtxMenu::LINE_WIDTH + 1];

	for (uint8_t line = 0; line < VtxMenu::LINE_COUNT; line++) {
		const uint8_t row = static_cast<uint8_t>(top() + line);

		if (row >= _rows) {
			return;
		}

		menu.format_line(line, vtx, buf, sizeof(buf));

		for (uint8_t i = 0; i < VtxMenu::LINE_WIDTH; i++) {
			if (buf[i] == _shown[line][i]) {
				continue;
			}

			if (budget == 0) {
				return;
			}

			budget--;

			if (_display.put(buf[i], static_cast<uint8_t>(1 + i), row)) {
				_shown[line][i] = buf[i];
			}
		}
	}
}

void VtxMenuScreen::erase(uint16_t &budget)
{
	for (uint8_t line = 0; line < VtxMenu::LINE_COUNT; line++) {
		for (uint8_t i = 0; i < VtxMenu::LINE_WIDTH; i++) {
			if (_shown[line][i] == ' ') {
				continue;
			}

			if (budget == 0) {
				return;
			}

			budget--;

			// Not retried: the flight screen waits for this, and draws over its own places anyway
			_display.put(' ', static_cast<uint8_t>(1 + i), static_cast<uint8_t>(top() + line));
			_shown[line][i] = ' ';
		}
	}

	_erasing = false;
}

} // namespace vtx
