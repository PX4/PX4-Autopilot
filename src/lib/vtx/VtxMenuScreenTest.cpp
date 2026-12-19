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

#include <gtest/gtest.h>

#include <string.h>
#include <string>

#include "VtxMenuScreen.hpp"

using vtx::VtxMenu;
using vtx::VtxMenuScreen;

namespace
{

constexpr uint8_t COLUMNS{30};
constexpr uint8_t ROWS{16};	// PAL

class FakeDisplay : public VtxMenuScreen::Display
{
public:
	FakeDisplay() { memset(screen, '#', sizeof(screen)); }	// what the flight screen left

	bool put(char c, uint8_t x, uint8_t y) override
	{
		EXPECT_LT(x, COLUMNS);
		EXPECT_LT(y, ROWS);
		puts++;

		if (fail) { return false; }

		screen[y][x] = c;
		return true;
	}

	std::string row(uint8_t y) const { return std::string(screen[y], COLUMNS); }

	char screen[ROWS][COLUMNS];
	int puts{0};
	bool fail{false};
};

class VtxMenuScreenTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		VtxMenu::Table &table = menu.table();
		memset(&table, 0, sizeof(table));
		table.bands = 5;
		table.channels = 8;
		table.letter[4] = 'R';
		strncpy(table.name[4], "RACEBAND", VtxMenu::BAND_NAME_LENGTH);
		table.frequency[4][4] = 5806;
		table.frequency[4][3] = 5769;

		// open it as the OSD driver does
		const VtxMenu::Sticks gesture{true, 0.f, 1.f, -1.f, 0.f};

		for (uint64_t t = 50000; menu.update(t, gesture, true, vtx) != VtxMenu::Request::OPEN; t += 50000) {}

		menu.open(2000000, 4, 4);
	}

	// one OSD update, returns the characters it sent
	int update()
	{
		const int before = display.puts;
		screen.update(menu, vtx);
		return display.puts - before;
	}

	int update_until_idle()
	{
		int updates = 0;

		while (update() > 0) {
			updates++;
		}

		return updates;
	}

	std::string line(uint8_t index) const
	{
		char buf[VtxMenu::LINE_WIDTH + 1];
		menu.format_line(index, vtx, buf, sizeof(buf));
		return std::string(buf);
	}

	VtxMenu menu{};
	VtxMenu::VtxReport vtx{true, true, 5806, VtxMenu::FrequencyState::CONFIRMED, 1};
	FakeDisplay display{};
	VtxMenuScreen screen{display, COLUMNS};
};

} // namespace

TEST_F(VtxMenuScreenTest, SendsAFewCharactersPerUpdate)
{
	screen.open(ROWS);

	for (int i = 0; i < 100; i++) {
		EXPECT_LE(update(), VtxMenuScreen::CHARS_PER_UPDATE);
	}
}

TEST_F(VtxMenuScreenTest, BlanksTheScreenThenDrawsTheMenu)
{
	screen.open(ROWS);
	update_until_idle();

	const uint8_t top = screen.top();
	EXPECT_EQ(top, 3);

	for (uint8_t y = 0; y < ROWS; y++) {
		const bool menu_row = (y >= top) && (y < top + VtxMenu::LINE_COUNT);
		const std::string expected = menu_row
					     ? " " + line(static_cast<uint8_t>(y - top)) + " "
					     : std::string(COLUMNS, ' ');
		EXPECT_EQ(display.row(y), expected) << "row " << int(y);
	}
}

TEST_F(VtxMenuScreenTest, OnlyChangesAreSentOnceDrawn)
{
	screen.open(ROWS);
	update_until_idle();
	EXPECT_EQ(update(), 0);

	// the cursor moves from BAND to CHAN: two characters change
	menu.update(3000000, VtxMenu::Sticks{true, 0.f, 0.f, 0.f, 0.f}, true, vtx);
	menu.update(3050000, VtxMenu::Sticks{true, 0.f, -1.f, 0.f, 0.f}, true, vtx);
	EXPECT_EQ(update(), 2);
	EXPECT_EQ(update(), 0);
}

TEST_F(VtxMenuScreenTest, FitsTheNtscFrame)
{
	screen.open(13);
	update_until_idle();
	EXPECT_EQ(screen.top(), 1);
	EXPECT_EQ(display.row(1).substr(1, VtxMenu::LINE_WIDTH), line(0));
	EXPECT_EQ(display.row(10).substr(1, VtxMenu::LINE_WIDTH), line(9));
	EXPECT_EQ(display.row(14), std::string(COLUMNS, '#'));	// beyond the NTSC frame
}

TEST_F(VtxMenuScreenTest, CloseErasesOnlyTheMenu)
{
	screen.open(ROWS);
	update_until_idle();
	int nonblank = 0;

	for (uint8_t y = 0; y < ROWS; y++) {
		for (char c : display.row(y)) { nonblank += (c != ' '); }
	}

	screen.close();
	EXPECT_TRUE(screen.busy());
	int sent = 0;

	for (int i = 0; i < 100 && screen.busy(); i++) {
		const int n = update();
		EXPECT_LE(n, VtxMenuScreen::CHARS_PER_UPDATE);
		sent += n;
	}

	EXPECT_FALSE(screen.busy());
	EXPECT_EQ(sent, nonblank);

	for (uint8_t y = 0; y < ROWS; y++) {
		EXPECT_EQ(display.row(y), std::string(COLUMNS, ' '));
	}
}

TEST_F(VtxMenuScreenTest, CloseWhileBlankingErasesWhatWasDrawn)
{
	screen.open(ROWS);
	update();
	screen.close();
	update_until_idle();
	EXPECT_FALSE(screen.busy());
}

TEST_F(VtxMenuScreenTest, FailedWritesAreRetriedButErasingEnds)
{
	screen.open(ROWS);
	display.fail = true;

	for (int i = 0; i < 40; i++) { update(); }

	display.fail = false;
	update_until_idle();
	EXPECT_EQ(display.row(screen.top()).substr(1, VtxMenu::LINE_WIDTH), line(0));

	display.fail = true;
	screen.close();

	for (int i = 0; i < 40 && screen.busy(); i++) { update(); }

	EXPECT_FALSE(screen.busy());
}

TEST_F(VtxMenuScreenTest, NotBusyUntilOpened)
{
	EXPECT_FALSE(screen.busy());
	screen.close();
	EXPECT_FALSE(screen.busy());
	EXPECT_EQ(update(), 0);
}
