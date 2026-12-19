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

#include "VtxMenu.hpp"

using vtx::VtxMenu;
using Request = VtxMenu::Request;
using Mode = VtxMenu::Mode;
using Row = VtxMenu::Row;
using Outcome = VtxMenu::Outcome;
using FrequencyState = VtxMenu::FrequencyState;

namespace
{

constexpr uint64_t MS{1000};

// Raceband only within 5650-5850 MHz, like the table on the aircraft: bands A, B, E, F
// fully blank except a few channels, R with R1/R2/R7/R8 blanked.
void fill_table(VtxMenu::Table &table)
{
	memset(&table, 0, sizeof(table));
	table.bands = 5;
	table.channels = 8;

	const char letters[] = {'A', 'B', 'E', 'F', 'R'};
	const char *names[] = {"BOSCAM_A", "BOSCAM_B", "BOSCAM_E", "FATSHARK", "RACEBAND"};

	for (int b = 0; b < 5; b++) {
		table.letter[b] = letters[b];
		strncpy(table.name[b], names[b], VtxMenu::BAND_NAME_LENGTH);
	}

	// band A: only A8 (5725)
	table.frequency[0][7] = 5725;
	// band B: nothing usable
	// band E: E4 (5665), E5 (5885 is out of band, left blank)
	table.frequency[2][3] = 5665;
	// band F: F1..F8 except F8
	const uint16_t fatshark[] = {5740, 5760, 5780, 5800, 5820, 5840, 5860};

	for (int c = 0; c < 7; c++) {
		table.frequency[3][c] = fatshark[c];
	}

	// band R: R3..R6
	table.frequency[4][2] = 5732;
	table.frequency[4][3] = 5769;
	table.frequency[4][4] = 5806;
	table.frequency[4][5] = 5843;
}

VtxMenu::Sticks centred()
{
	return VtxMenu::Sticks{true, 0.f, 0.f, 0.f, 0.f};
}

VtxMenu::Sticks entry_gesture()
{
	return VtxMenu::Sticks{true, 0.f, 1.f, -1.f, 0.f};
}

VtxMenu::Sticks stick(float roll, float pitch)
{
	return VtxMenu::Sticks{true, roll, pitch, 0.f, 0.f};
}

class VtxMenuTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		fill_table(menu.table());
		vtx = VtxMenu::VtxReport{true, true, 5806, FrequencyState::CONFIRMED, 1};
	}

	Request step(const VtxMenu::Sticks &sticks, uint64_t dt = 50 * MS, bool disarmed = true)
	{
		now += dt;
		return menu.update(now, sticks, disarmed, vtx);
	}

	// one stick flick: push, then release
	Request flick(float roll, float pitch)
	{
		const Request event = step(stick(roll, pitch));
		step(centred());
		return event;
	}

	void open_on(int band, int channel)
	{
		Request event = Request::NONE;

		for (int i = 0; i < 30 && event != Request::OPEN; i++) {
			event = step(entry_gesture());
		}

		ASSERT_EQ(event, Request::OPEN);
		menu.open(now, band, channel);
		// release the gesture
		step(centred());
	}

	std::string line(uint8_t index)
	{
		char buf[VtxMenu::LINE_WIDTH + 1];
		menu.format_line(index, vtx, buf, sizeof(buf));
		return std::string(buf);
	}

	VtxMenu menu{};
	VtxMenu::VtxReport vtx{};
	uint64_t now{1000 * MS};
};

} // namespace

TEST_F(VtxMenuTest, GestureNeedsOneSecondHold)
{
	EXPECT_EQ(step(entry_gesture()), Request::NONE);
	EXPECT_EQ(step(entry_gesture(), 900 * MS), Request::NONE);
	EXPECT_EQ(step(entry_gesture(), 100 * MS), Request::OPEN);
}

TEST_F(VtxMenuTest, GestureInterruptedRestartsTheHold)
{
	step(entry_gesture());
	step(entry_gesture(), 800 * MS);
	step(centred());
	EXPECT_EQ(step(entry_gesture()), Request::NONE);
	EXPECT_EQ(step(entry_gesture(), 800 * MS), Request::NONE);
	EXPECT_EQ(step(entry_gesture(), 200 * MS), Request::OPEN);
}

TEST_F(VtxMenuTest, NoOpeningWhileArmedOrWithoutLink)
{
	for (int i = 0; i < 100; i++) {
		EXPECT_EQ(step(entry_gesture(), 50 * MS, false), Request::NONE);
	}

	VtxMenu::Sticks lost = entry_gesture();
	lost.valid = false;

	for (int i = 0; i < 100; i++) {
		EXPECT_EQ(step(lost), Request::NONE);
	}

	EXPECT_FALSE(menu.is_open());
}

TEST_F(VtxMenuTest, ArmingGestureDoesNotOpen)
{
	// throttle low, yaw right: the stick arming gesture
	const VtxMenu::Sticks arm{true, 0.f, 0.f, 1.f, -1.f};
	// throttle low, yaw left: stick disarm, plus pitch forward
	const VtxMenu::Sticks disarm_pitch{true, 0.f, 1.f, -1.f, -1.f};

	for (int i = 0; i < 100; i++) {
		EXPECT_EQ(step(arm), Request::NONE);
		EXPECT_EQ(step(disarm_pitch), Request::NONE);
	}
}

TEST_F(VtxMenuTest, OpensOnTheConfiguredChannel)
{
	open_on(4, 4);
	EXPECT_TRUE(menu.is_open());
	EXPECT_EQ(menu.mode(), Mode::BROWSE);
	EXPECT_EQ(menu.cursor(), Row::BAND);
	EXPECT_EQ(menu.selected_band(), 4);
	EXPECT_EQ(menu.selected_channel(), 4);
	EXPECT_EQ(menu.selected_frequency(), 5806);
}

TEST_F(VtxMenuTest, OpensOnAUsableChannelWhenTheConfiguredOneIsNot)
{
	// R1 is blank in the table
	open_on(4, 0);
	EXPECT_EQ(menu.selected_band(), 4);
	EXPECT_EQ(menu.selected_channel(), 2);

	menu.close();
	step(centred());

	// band B has nothing at all, and an out of range band neither
	open_on(1, 0);
	EXPECT_TRUE(menu.usable(menu.selected_band(), menu.selected_channel()));

	menu.close();
	step(centred());
	open_on(-1, -1);
	EXPECT_TRUE(menu.usable(menu.selected_band(), menu.selected_channel()));
}

TEST_F(VtxMenuTest, HeldEntryGestureDoesNotMoveTheCursor)
{
	Request event = Request::NONE;

	while (event != Request::OPEN) {
		event = step(entry_gesture());
	}

	menu.open(now, 4, 4);

	// keep holding pitch forward
	for (int i = 0; i < 20; i++) {
		step(entry_gesture());
	}

	EXPECT_EQ(menu.cursor(), Row::BAND);
}

TEST_F(VtxMenuTest, HeldStickActsOnce)
{
	open_on(4, 4);

	for (int i = 0; i < 40; i++) {
		step(stick(0.f, -1.f));
	}

	EXPECT_EQ(menu.cursor(), Row::CHANNEL);

	step(centred());
	step(stick(0.f, -1.f));
	EXPECT_EQ(menu.cursor(), Row::APPLY);
}

TEST_F(VtxMenuTest, SmallOrDiagonalSticksDoNothing)
{
	open_on(4, 4);
	flick(0.f, -0.5f);
	EXPECT_EQ(menu.cursor(), Row::BAND);
	flick(1.f, -1.f);
	EXPECT_EQ(menu.cursor(), Row::BAND);
	EXPECT_EQ(menu.selected_band(), 4);
}

TEST_F(VtxMenuTest, CursorWraps)
{
	open_on(4, 4);
	flick(0.f, 1.f);
	EXPECT_EQ(menu.cursor(), Row::EXIT);
	flick(0.f, -1.f);
	EXPECT_EQ(menu.cursor(), Row::BAND);
}

TEST_F(VtxMenuTest, BandStepsSkipBandsWithoutFrequencies)
{
	open_on(4, 4);

	// R -> A (wraps) -> E (B has nothing) -> F -> R
	flick(1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 0);
	EXPECT_EQ(menu.selected_channel(), 7);	// A8 is the only one
	flick(1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 2);
	EXPECT_EQ(menu.selected_channel(), 3);
	flick(1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 3);
	flick(1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 4);

	// and backwards
	flick(-1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 3);
	flick(-1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 2);
	flick(-1.f, 0.f);
	EXPECT_EQ(menu.selected_band(), 0);
}

TEST_F(VtxMenuTest, ChannelKeptWhenTheNewBandHasIt)
{
	open_on(4, 4);	// R5
	flick(-1.f, 0.f);	// F
	EXPECT_EQ(menu.selected_band(), 3);
	EXPECT_EQ(menu.selected_channel(), 4);	// F5
}

TEST_F(VtxMenuTest, ChannelStepsSkipBlankEntries)
{
	open_on(4, 5);	// R6
	flick(0.f, -1.f);	// cursor to CHAN
	flick(1.f, 0.f);
	EXPECT_EQ(menu.selected_channel(), 2);	// wraps past R7, R8, R1, R2
	flick(-1.f, 0.f);
	EXPECT_EQ(menu.selected_channel(), 5);

	for (int i = 0; i < 20; i++) {
		flick(1.f, 0.f);
		EXPECT_NE(menu.selected_frequency(), 0);
	}
}

TEST_F(VtxMenuTest, EveryReachableSelectionIsInTheTable)
{
	open_on(4, 4);

	for (int i = 0; i < 50; i++) {
		flick((i % 3 == 0) ? -1.f : 1.f, 0.f);	// band
		EXPECT_TRUE(menu.usable(menu.selected_band(), menu.selected_channel()));
		flick(0.f, -1.f);
		flick((i % 2 == 0) ? -1.f : 1.f, 0.f);	// channel
		EXPECT_TRUE(menu.usable(menu.selected_band(), menu.selected_channel()));
		flick(0.f, 1.f);
	}
}

TEST_F(VtxMenuTest, ApplyNeedsASecondRollRight)
{
	open_on(4, 4);
	flick(0.f, -1.f);
	flick(0.f, -1.f);
	ASSERT_EQ(menu.cursor(), Row::APPLY);

	EXPECT_EQ(flick(1.f, 0.f), Request::NONE);
	EXPECT_EQ(menu.mode(), Mode::CONFIRM);
	EXPECT_EQ(step(stick(1.f, 0.f)), Request::APPLY);
	EXPECT_EQ(menu.mode(), Mode::WAIT);
}

TEST_F(VtxMenuTest, ConfirmBacksOutOnOtherSticksOrTimeout)
{
	open_on(4, 4);
	flick(0.f, -1.f);
	flick(0.f, -1.f);

	flick(1.f, 0.f);
	EXPECT_EQ(flick(-1.f, 0.f), Request::NONE);
	EXPECT_EQ(menu.mode(), Mode::BROWSE);

	flick(1.f, 0.f);
	EXPECT_EQ(flick(0.f, 1.f), Request::NONE);
	EXPECT_EQ(menu.mode(), Mode::BROWSE);

	ASSERT_EQ(menu.cursor(), Row::APPLY);
	flick(1.f, 0.f);
	EXPECT_EQ(menu.mode(), Mode::CONFIRM);
	step(centred(), VtxMenu::CONFIRM_TIMEOUT_US);
	EXPECT_EQ(menu.mode(), Mode::BROWSE);
	EXPECT_NE(step(stick(1.f, 0.f)), Request::APPLY);
}

TEST_F(VtxMenuTest, NoApplyFromBandOrChannelRows)
{
	open_on(4, 4);

	for (int i = 0; i < 10; i++) {
		EXPECT_NE(flick(1.f, 0.f), Request::APPLY);
	}

	flick(0.f, -1.f);

	for (int i = 0; i < 10; i++) {
		EXPECT_NE(flick(1.f, 0.f), Request::APPLY);
	}
}

TEST_F(VtxMenuTest, ExitRowCloses)
{
	open_on(4, 4);
	flick(0.f, 1.f);
	ASSERT_EQ(menu.cursor(), Row::EXIT);
	EXPECT_EQ(step(stick(1.f, 0.f)), Request::CLOSED);
	EXPECT_FALSE(menu.is_open());
}

TEST_F(VtxMenuTest, ArmingClosesWithoutApplying)
{
	open_on(4, 4);
	flick(0.f, -1.f);
	flick(0.f, -1.f);
	flick(1.f, 0.f);
	ASSERT_EQ(menu.mode(), Mode::CONFIRM);

	EXPECT_EQ(step(stick(1.f, 0.f), 50 * MS, false), Request::CLOSED);
	EXPECT_FALSE(menu.is_open());
}

TEST_F(VtxMenuTest, LinkLossCloses)
{
	open_on(4, 4);
	VtxMenu::Sticks lost = centred();
	lost.valid = false;
	EXPECT_EQ(step(lost), Request::CLOSED);
	EXPECT_FALSE(menu.is_open());
}

TEST_F(VtxMenuTest, ReopeningNeedsTheGestureReleased)
{
	open_on(4, 4);
	menu.close();

	for (int i = 0; i < 40; i++) {
		EXPECT_EQ(step(entry_gesture()), Request::NONE);
	}

	step(centred());
	open_on(4, 4);
	EXPECT_TRUE(menu.is_open());
}

TEST_F(VtxMenuTest, IdleTimeoutCloses)
{
	open_on(4, 4);
	EXPECT_EQ(step(centred(), VtxMenu::IDLE_TIMEOUT_US - 100 * MS), Request::NONE);
	EXPECT_EQ(step(centred(), 100 * MS), Request::CLOSED);
}

TEST_F(VtxMenuTest, ThrottleDownClosesAfterAHold)
{
	open_on(4, 4);
	const VtxMenu::Sticks rest{true, 0.f, 0.f, 0.f, -1.f};
	EXPECT_EQ(step(rest), Request::NONE);
	EXPECT_EQ(step(rest, VtxMenu::GESTURE_HOLD_US - 100 * MS), Request::NONE);
	EXPECT_EQ(step(rest, 100 * MS), Request::CLOSED);
	EXPECT_FALSE(menu.is_open());
}

TEST_F(VtxMenuTest, ThrottleDownWithAStickPushedDoesNotClose)
{
	open_on(4, 4);

	for (int i = 0; i < 40; i++) {
		EXPECT_EQ(step(VtxMenu::Sticks{true, 0.f, -1.f, 0.f, -1.f}), Request::NONE);
		EXPECT_EQ(step(VtxMenu::Sticks{true, 0.f, 0.f, 1.f, -1.f}), Request::NONE);
	}

	EXPECT_TRUE(menu.is_open());
}

TEST_F(VtxMenuTest, ThrottleDownInterruptedRestartsTheHold)
{
	open_on(4, 4);
	const VtxMenu::Sticks rest{true, 0.f, 0.f, 0.f, -1.f};
	step(rest);
	step(rest, 800 * MS);
	step(centred());
	EXPECT_EQ(step(rest), Request::NONE);
	EXPECT_EQ(step(rest, 800 * MS), Request::NONE);
	EXPECT_EQ(step(rest, 200 * MS), Request::CLOSED);
}

class VtxMenuApplyTest : public VtxMenuTest
{
protected:
	VtxMenu::VtxReport report(uint16_t frequency, FrequencyState state, uint64_t readback_time, bool readback = true)
	{
		return VtxMenu::VtxReport{true, readback, frequency, state, readback_time};
	}

	// select R4 (5769) and confirm, the VTX still on R5
	void apply_r4()
	{
		open_on(4, 4);
		flick(0.f, -1.f);
		flick(-1.f, 0.f);
		ASSERT_EQ(menu.selected_frequency(), 5769);
		flick(0.f, -1.f);
		flick(1.f, 0.f);
		ASSERT_EQ(step(stick(1.f, 0.f)), Request::APPLY);
		written_at = now;
		step(centred());
	}

	// the driver took over the new selection, not read back yet
	void pending()
	{
		vtx = report(5806, FrequencyState::PENDING, written_at - 1);
		step(centred());
	}

	void write(bool changed = true)
	{
		menu.written(written_at, changed);
	}

	uint64_t written_at{0};
};

TEST_F(VtxMenuApplyTest, ConfirmedOnlyAfterTheDriverTookTheSelection)
{
	apply_r4();
	write();

	// the driver has not taken the new pair yet: its confirmation is about R5
	vtx = report(5806, FrequencyState::CONFIRMED, now + 1);

	for (int i = 0; i < 10; i++) {
		step(centred());
	}

	EXPECT_EQ(menu.mode(), Mode::WAIT);

	pending();
	EXPECT_EQ(menu.mode(), Mode::WAIT);

	vtx = report(5769, FrequencyState::CONFIRMED, now + 1);
	step(centred());
	EXPECT_EQ(menu.mode(), Mode::RESULT);
	EXPECT_EQ(menu.outcome(), Outcome::CONFIRMED);
	EXPECT_NE(line(8).find("OK"), std::string::npos);
	EXPECT_NE(line(8).find("5769"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, NoSuccessBeforeTheWrite)
{
	apply_r4();
	pending();
	vtx = report(5769, FrequencyState::CONFIRMED, now + 1);

	for (int i = 0; i < 20; i++) {
		step(centred());
		EXPECT_NE(menu.outcome(), Outcome::CONFIRMED);
	}

	step(centred(), VtxMenu::APPLY_TIMEOUT_US);
	EXPECT_EQ(menu.outcome(), Outcome::TIMEOUT);
	EXPECT_EQ(line(8).find("OK"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, NoSuccessFromAReadbackOlderThanTheWrite)
{
	apply_r4();
	write();
	pending();

	vtx = report(5769, FrequencyState::CONFIRMED, written_at - 1);
	step(centred());
	vtx.readback_time = written_at;
	step(centred());
	EXPECT_EQ(menu.mode(), Mode::WAIT);

	vtx.readback_time = written_at + 1;
	step(centred());
	EXPECT_EQ(menu.outcome(), Outcome::CONFIRMED);
}

TEST_F(VtxMenuApplyTest, NoSuccessWithoutReadback)
{
	apply_r4();
	write();
	pending();

	// the driver lost the VTX: what it publishes is the commanded frequency
	vtx = report(5769, FrequencyState::CONFIRMED, now + 1, false);

	for (int i = 0; i < 20; i++) {
		step(centred());
		EXPECT_NE(menu.outcome(), Outcome::CONFIRMED);
	}

	step(centred(), VtxMenu::APPLY_TIMEOUT_US);
	EXPECT_EQ(menu.mode(), Mode::RESULT);
	EXPECT_EQ(menu.outcome(), Outcome::NO_REPLY);
	EXPECT_EQ(line(8).find("OK"), std::string::npos);
	EXPECT_NE(line(8).find("FAILED"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, TheDriverJudgesTheReadback)
{
	// A FACTORY band on SmartAudio: the VTX sits on its own frequency for R4, which the
	// driver confirmed by the band and channel it read back
	apply_r4();
	write();
	pending();
	vtx = report(5765, FrequencyState::CONFIRMED, now + 1);
	step(centred());
	EXPECT_EQ(menu.outcome(), Outcome::CONFIRMED);
}

TEST_F(VtxMenuApplyTest, UnchangedSelectionStillNeedsAFreshReadback)
{
	// the VTX reported R5 earlier, and R5 is applied again: nothing is written
	vtx = report(5806, FrequencyState::CONFIRMED, now);
	open_on(4, 4);
	flick(0.f, -1.f);
	flick(0.f, -1.f);
	flick(1.f, 0.f);
	ASSERT_EQ(step(stick(1.f, 0.f)), Request::APPLY);
	step(centred());
	menu.written(now, false);
	const uint64_t written = now;

	for (int i = 0; i < 10; i++) {
		step(centred());
	}

	EXPECT_EQ(menu.mode(), Mode::WAIT);

	// the driver keeps commanding R5, so no PENDING comes
	vtx.readback_time = written + 1;
	step(centred());
	EXPECT_EQ(menu.outcome(), Outcome::CONFIRMED);
}

TEST_F(VtxMenuApplyTest, RefusedWhenTheDriverGivesUp)
{
	apply_r4();
	write();
	pending();
	vtx = report(5806, FrequencyState::FAILED, now + 1);
	step(centred());
	EXPECT_EQ(menu.outcome(), Outcome::REFUSED);
	EXPECT_NE(line(8).find("FAILED"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, StaleFailuresAreIgnored)
{
	// of the previous selection
	apply_r4();
	write();
	vtx = report(5362, FrequencyState::FAILED, now + 1);
	step(centred());
	EXPECT_EQ(menu.mode(), Mode::WAIT);

	// of the new selection, but read back before the write
	pending();
	vtx = report(5362, FrequencyState::FAILED, written_at);
	step(centred());
	EXPECT_EQ(menu.mode(), Mode::WAIT);
}

TEST_F(VtxMenuApplyTest, FailureWithoutReadbackIsNoReply)
{
	// the commands failed because the VTX does not answer at all
	apply_r4();
	write();
	pending();
	vtx = report(5769, FrequencyState::FAILED, now + 1, false);
	step(centred());
	EXPECT_EQ(menu.mode(), Mode::WAIT);

	step(centred(), VtxMenu::APPLY_TIMEOUT_US);
	EXPECT_EQ(menu.outcome(), Outcome::NO_REPLY);
}

TEST_F(VtxMenuApplyTest, RefusedByTheCaller)
{
	apply_r4();
	menu.refuse("TABLE CHANGED");
	EXPECT_EQ(menu.outcome(), Outcome::BLOCKED);
	EXPECT_NE(line(8).find("TABLE CHANGED"), std::string::npos);
	EXPECT_EQ(line(8).find("OK"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, LongestReasonFitsTheLine)
{
	// reasons are kept to 16 characters, which is what is left after " NOT SAVED: "
	apply_r4();
	menu.refuse("AUX SETS CHANNEL");
	EXPECT_EQ(line(8).size(), VtxMenu::LINE_WIDTH);
	EXPECT_NE(line(8).find("NOT SAVED: AUX SETS CHANNEL"), std::string::npos);
}

TEST_F(VtxMenuApplyTest, LateReportsDoNotReopenTheMenu)
{
	apply_r4();

	// arming closes the menu while it waits for the VTX
	EXPECT_EQ(step(centred(), 50 * MS, false), Request::CLOSED);
	menu.refuse("PARAM ERROR");
	menu.written(now, true);
	EXPECT_FALSE(menu.is_open());
	EXPECT_EQ(menu.outcome(), Outcome::NONE);
}

TEST_F(VtxMenuApplyTest, WrittenOutsideAWaitIsIgnored)
{
	open_on(4, 4);
	menu.written(now, true);
	menu.refuse("PARAM ERROR");
	EXPECT_EQ(menu.mode(), Mode::BROWSE);
}

TEST_F(VtxMenuApplyTest, SticksIgnoredWhileWaiting)
{
	apply_r4();
	write();

	for (int i = 0; i < 10; i++) {
		EXPECT_EQ(flick(1.f, 0.f), Request::NONE);
		EXPECT_EQ(flick(0.f, 1.f), Request::NONE);
	}

	EXPECT_EQ(menu.mode(), Mode::WAIT);
	EXPECT_EQ(menu.selected_frequency(), 5769);
}

TEST_F(VtxMenuApplyTest, ArmingWhileWaitingCloses)
{
	apply_r4();
	write();
	EXPECT_EQ(step(centred(), 50 * MS, false), Request::CLOSED);
}

TEST_F(VtxMenuApplyTest, ResultLeftWithAStick)
{
	apply_r4();
	write();
	pending();
	vtx = report(5769, FrequencyState::CONFIRMED, now + 1);
	step(centred());
	ASSERT_EQ(menu.mode(), Mode::RESULT);
	flick(0.f, -1.f);
	EXPECT_EQ(menu.mode(), Mode::BROWSE);
	EXPECT_EQ(menu.outcome(), Outcome::NONE);
}

TEST_F(VtxMenuTest, EmptyTableOffersNothing)
{
	menu.table().bands = 0;
	menu.table().channels = 0;
	open_on(4, 4);

	EXPECT_EQ(menu.mode(), Mode::RESULT);
	EXPECT_EQ(menu.outcome(), Outcome::NO_TABLE);
	EXPECT_NE(line(8).find("NO VTX TABLE"), std::string::npos);

	// no stick sequence gets to APPLY, and the first one closes
	EXPECT_EQ(flick(1.f, 0.f), Request::CLOSED);
}

TEST_F(VtxMenuTest, TableWithOnlyBlankFrequenciesOffersNothing)
{
	VtxMenu::Table &table = menu.table();
	memset(table.frequency, 0, sizeof(table.frequency));
	open_on(4, 4);
	EXPECT_EQ(menu.outcome(), Outcome::NO_TABLE);
	EXPECT_EQ(menu.selected_frequency(), 0);
}

TEST_F(VtxMenuTest, LinesFitTheScreen)
{
	open_on(4, 4);

	for (uint8_t i = 0; i < VtxMenu::LINE_COUNT; i++) {
		EXPECT_EQ(line(i).size(), VtxMenu::LINE_WIDTH);
	}

	EXPECT_NE(line(2).find("R RACEBAND"), std::string::npos);
	EXPECT_NE(line(3).find("5806"), std::string::npos);
	EXPECT_EQ(line(2)[0], '>');

	vtx.readback = false;
	EXPECT_NE(line(7).find("NO REPLY"), std::string::npos);
	EXPECT_EQ(line(7).find("5806"), std::string::npos);

	vtx.valid = false;
	EXPECT_NE(line(7).find("NO DRIVER"), std::string::npos);
}
