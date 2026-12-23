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
 * @file VtxMenuScreen.hpp
 *
 * Puts the VtxMenu on a character OSD a few characters at a time.
 *
 * Writing a character to an OSD chip like the MAX7456 takes several SPI transfers, and the bus
 * may be shared with sensors. Blanking and drawing a whole screen at once would hold it for tens
 * of milliseconds, so each update sends at most CHARS_PER_UPDATE characters, about what the
 * normal flight screen sends, and continues on the next one.
 */

#include <stdint.h>

#include "VtxMenu.hpp"

namespace vtx
{

class VtxMenuScreen
{
public:
	static constexpr uint16_t CHARS_PER_UPDATE{32};

	/// The OSD, so the drawing can be tested without one
	class Display
	{
	public:
		virtual ~Display() = default;
		virtual bool put(char c, uint8_t x, uint8_t y) = 0;
	};

	VtxMenuScreen(Display &display, uint8_t columns) : _display(display), _columns(columns) {}

	/// Begin blanking the screen for the menu, which is drawn once the screen is blank
	void open(uint8_t rows);

	/// Begin erasing what the menu drew
	void close();

	/// The screen belongs to the menu: open, or not erased yet
	bool busy() const { return _open || _erasing; }

	/// Send the next characters, at most CHARS_PER_UPDATE
	void update(const VtxMenu &menu, const VtxMenu::VtxReport &vtx);

	/// The first row of the menu, centred, which also keeps it on the shorter NTSC frame
	uint8_t top() const { return (_rows > VtxMenu::LINE_COUNT) ? (_rows - VtxMenu::LINE_COUNT) / 2 : 0; }

private:
	void draw(const VtxMenu &menu, const VtxMenu::VtxReport &vtx, uint16_t &budget);
	void erase(uint16_t &budget);

	Display &_display;
	const uint8_t _columns;
	uint8_t _rows{0};

	bool _open{false};
	bool _erasing{false};
	uint16_t _blanked{0};	///< characters of the screen blanked so far, row by row

	/// What the menu lines on the screen hold, so only changed characters are sent
	char _shown[VtxMenu::LINE_COUNT][VtxMenu::LINE_WIDTH] {};
};

} // namespace vtx
