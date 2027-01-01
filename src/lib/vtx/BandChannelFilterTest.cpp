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

#include "BandChannelFilter.hpp"

using vtx::BandChannelFilter;
using vtx::readback_matches;

TEST(BandChannelFilterTest, TakesAPairReadTwice)
{
	BandChannelFilter filter;
	EXPECT_TRUE(filter.update(4, 4));	// first read is taken as it is
	EXPECT_EQ(filter.band(), 4);

	EXPECT_FALSE(filter.update(3, 4));	// half written
	EXPECT_FALSE(filter.update(3, 1));	// complete, read once
	EXPECT_EQ(filter.band(), 4);
	EXPECT_EQ(filter.channel(), 4);
	EXPECT_TRUE(filter.update(3, 1));
	EXPECT_EQ(filter.band(), 3);
	EXPECT_EQ(filter.channel(), 1);
}

TEST(BandChannelFilterTest, AnOldCandidateIsForgotten)
{
	BandChannelFilter filter;
	filter.update(4, 4);
	EXPECT_FALSE(filter.update(3, 4));	// read once
	EXPECT_FALSE(filter.update(4, 4));	// back to the current pair
	EXPECT_FALSE(filter.update(3, 4));	// read once again, not twice in a row
	EXPECT_EQ(filter.band(), 4);
}

TEST(BandChannelFilterTest, FirstReadOfTheDefaultPair)
{
	BandChannelFilter filter;
	EXPECT_FALSE(filter.update(0, 0));
	EXPECT_FALSE(filter.update(3, 1));
	EXPECT_TRUE(filter.update(3, 1));
}

TEST(BandChannelFilterTest, HalfWrittenPairNeverTaken)
{
	// R5 to F2 written back to back, with one read caught in between at every point
	BandChannelFilter filter;
	filter.update(4, 4);

	EXPECT_FALSE(filter.update(3, 4));	// F5: new band, old channel
	EXPECT_FALSE(filter.update(3, 1));
	EXPECT_TRUE(filter.update(3, 1));
	EXPECT_EQ(filter.band(), 3);
	EXPECT_EQ(filter.channel(), 1);
}

TEST(ReadbackMatchesTest, FrequencyWhenSetByFrequency)
{
	EXPECT_TRUE(readback_matches(false, 4, 3, 5769, -1, -1, 5769));
	EXPECT_FALSE(readback_matches(false, 4, 3, 5769, -1, -1, 5770));
}

TEST(ReadbackMatchesTest, NoFrequencyNeverMatches)
{
	EXPECT_FALSE(readback_matches(false, 1, 0, 0, -1, -1, 0));
}

TEST(ReadbackMatchesTest, IndexWhenSetByIndex)
{
	// FACTORY band: the VTX uses its own frequency for R4, the table one is only indicative
	EXPECT_TRUE(readback_matches(true, 4, 3, 5769, 4, 3, 5765));
	EXPECT_FALSE(readback_matches(true, 4, 3, 5769, 4, 2, 5769));
	EXPECT_FALSE(readback_matches(true, 4, 3, 5769, 3, 3, 5769));
}

TEST(ReadbackMatchesTest, IndexesCarryThreeBits)
{
	// band 9 goes out as band 1
	EXPECT_TRUE(readback_matches(true, 9, 2, 0, 1, 2, 0));
}
