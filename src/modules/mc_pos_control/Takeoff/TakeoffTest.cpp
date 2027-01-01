/****************************************************************************
 *
 *   Copyright (C) 2019 PX4 Development Team. All rights reserved.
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
#include <Takeoff.hpp>
#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>

TEST(TakeoffTest, Initialization)
{
	TakeoffHandling takeoff;
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::disarmed);
}

TEST(TakeoffTest, RegularTakeoffRamp)
{
	TakeoffHandling takeoff;
	takeoff.setSpoolupTime(1.f);
	takeoff.setTakeoffRampTime(2.f);
	takeoff.generateInitialRampValue(CONSTANTS_ONE_G / 0.5f);

	// disarmed, landed, don't want takeoff
	takeoff.updateTakeoffState(false, true, false, 1.f, false, 0);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::disarmed);

	// armed, not landed anymore, don't want takeoff
	takeoff.updateTakeoffState(true, false, false, 1.f, false, 500_ms);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::spoolup);

	// armed, not landed, don't want takeoff yet, spoolup time passed
	takeoff.updateTakeoffState(true, false, false, 1.f, false, 2_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::ready_for_takeoff);

	// armed, not landed, want takeoff
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 0.f);
	takeoff.updateTakeoffState(true, false, true, 1.f, false, 3_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::rampup);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 0.f);

	// armed, not landed, want takeoff, ramping up
	takeoff.updateTakeoffState(true, false, true, 1.f, false, 4_s);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), 0.f);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), .25f);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), .5f);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), .5f);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), 1.f);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), 1.5f);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 1.f);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), 1.5f);

	// armed, not landed, want takeoff, rampup time passed
	takeoff.updateTakeoffState(true, false, true, 1.f, false, 6500_ms);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::flight);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 1.f);
}

TEST(TakeoffTest, SkippedTakeoffHasCompletedRamp)
{
	TakeoffHandling takeoff;
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 0.f);

	// armed, not landed, skip takeoff e.g. when switching into an altitude controlled mode in the air
	takeoff.updateTakeoffState(true, false, false, 1.f, true, 0);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::flight);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 1.f);

	// disarmed again, the next takeoff starts with a new ramp
	takeoff.updateTakeoffState(false, true, false, 1.f, false, 1_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::disarmed);
	EXPECT_FLOAT_EQ(takeoff.getRampProgress(), 0.f);
}

TEST(TakeoffTest, SkipTakeoffWaitsForSpoolupAndSkipsRampOnceAirborne)
{
	TakeoffHandling takeoff;
	takeoff.setSpoolupTime(1.f);
	takeoff.setTakeoffRampTime(2.f);
	takeoff.generateInitialRampValue(CONSTANTS_ONE_G / 0.5f);

	// armed, landed, skip takeoff: spoolup is still waited out
	takeoff.updateTakeoffState(true, true, false, 1.f, true, 0);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::spoolup);

	takeoff.updateTakeoffState(true, true, false, 1.f, true, 500_ms);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::spoolup);

	// spoolup time passed, still landed: ready for takeoff, not flight
	takeoff.updateTakeoffState(true, true, false, 1.f, true, 1_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::ready_for_takeoff);

	// airborne: flight without a ramp
	takeoff.updateTakeoffState(true, false, false, 1.f, true, 2_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::flight);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(.5f, 1.5f), 1.5f);

	// landed again: back to ready for takeoff
	takeoff.updateTakeoffState(true, true, false, 1.f, true, 3_s);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::ready_for_takeoff);
}

TEST(TakeoffTest, SkipTakeoffSkipsSpoolupOnceAirborne)
{
	TakeoffHandling takeoff;
	takeoff.setSpoolupTime(1.f);
	takeoff.setTakeoffRampTime(2.f);

	// armed and landed: spooling up
	takeoff.updateTakeoffState(true, true, false, 1.f, true, 0);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::spoolup);

	// airborne before the spoolup time passed, e.g. throttle up right after arming in Acro
	takeoff.updateTakeoffState(true, false, false, 1.f, true, 500_ms);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::flight);

	// and it stays in flight once the spoolup time passed
	takeoff.updateTakeoffState(true, false, false, 1.f, true, 1500_ms);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::flight);
}
