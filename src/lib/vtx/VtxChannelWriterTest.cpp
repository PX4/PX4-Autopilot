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

#include <stdint.h>
#include <vector>

#include "BandChannelFilter.hpp"
#include "VtxChannelWriter.hpp"

using vtx::VtxChannelWriter;
using Setting = VtxChannelWriter::Setting;
using Result = VtxChannelWriter::Result;

namespace
{

// Parameter store that logs every write, and can fail chosen ones
class FakeStore : public VtxChannelWriter::SettingStore
{
public:
	bool get(Setting setting, int32_t *value) override
	{
		if (fail_get) { return false; }

		*value = values[static_cast<int>(setting)];
		return true;
	}

	bool set(Setting setting, int32_t value) override
	{
		const int index = static_cast<int>(setting);
		writes.push_back(values[0] * 100 + values[1]);	// the pair before this write

		if (fail_set[index] > 0) {
			fail_set[index]--;
			return false;
		}

		if (ignore_set[index]) {
			return true;
		}

		values[index] = value;
		return true;
	}

	int32_t value(Setting setting) const { return values[static_cast<int>(setting)]; }

	int32_t values[3] {4, 4, 0};	// band, channel, frequency: R5
	int fail_set[3] {};
	bool ignore_set[3] {};	///< reports success without storing
	bool fail_get{false};
	std::vector<int32_t> writes;
};

class VtxChannelWriterTest : public ::testing::Test
{
protected:
	FakeStore store{};
	VtxChannelWriter writer{store};
};

} // namespace

TEST_F(VtxChannelWriterTest, WritesBandAndChannel)
{
	EXPECT_EQ(writer.write(3, 1), Result::WRITTEN);
	EXPECT_EQ(store.value(Setting::BAND), 3);
	EXPECT_EQ(store.value(Setting::CHANNEL), 1);
	EXPECT_EQ(store.value(Setting::FREQUENCY), 0);
	EXPECT_EQ(writer.error(), nullptr);
}

TEST_F(VtxChannelWriterTest, NeverTouchesTheFrequency)
{
	writer.write(3, 1);
	EXPECT_EQ(store.writes.size(), 2u);
}

TEST_F(VtxChannelWriterTest, UnchangedPairWritesNothing)
{
	EXPECT_EQ(writer.write(4, 4), Result::UNCHANGED);
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, RefusesWhileTheFrequencyOverrides)
{
	store.values[2] = 5800;
	EXPECT_EQ(writer.write(3, 1), Result::FAILED);
	EXPECT_STREQ(writer.error(), "VTX_FREQUENCY ON");
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, RefusesWhenTheParametersCannotBeRead)
{
	store.fail_get = true;
	EXPECT_EQ(writer.write(3, 1), Result::FAILED);
	EXPECT_STREQ(writer.error(), "PARAM ERROR");
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, BandFailureKeepsTheOldPair)
{
	store.fail_set[0] = 1;
	EXPECT_EQ(writer.write(3, 1), Result::FAILED);
	EXPECT_EQ(store.value(Setting::BAND), 4);
	EXPECT_EQ(store.value(Setting::CHANNEL), 4);
}

TEST_F(VtxChannelWriterTest, ChannelFailureRestoresTheBand)
{
	store.fail_set[1] = 1;
	EXPECT_EQ(writer.write(3, 1), Result::FAILED);
	EXPECT_STREQ(writer.error(), "PARAM ERROR");
	EXPECT_EQ(store.value(Setting::BAND), 4);
	EXPECT_EQ(store.value(Setting::CHANNEL), 4);
}

TEST_F(VtxChannelWriterTest, NotStoredRestoresThePair)
{
	store.ignore_set[1] = true;
	EXPECT_EQ(writer.write(3, 1), Result::FAILED);
	EXPECT_EQ(store.value(Setting::BAND), 4);
	EXPECT_EQ(store.value(Setting::CHANNEL), 4);
}

TEST_F(VtxChannelWriterTest, ErrorClearedByTheNextWrite)
{
	store.fail_set[0] = 1;
	writer.write(3, 1);
	EXPECT_EQ(writer.write(3, 1), Result::WRITTEN);
	EXPECT_EQ(writer.error(), nullptr);
}

TEST_F(VtxChannelWriterTest, DriverNeverTakesAHalfWrittenPair)
{
	// The VTX driver may read between any two writes. Whatever it reads once there is
	// skipped, so it only ever takes the old pair or the new one.
	for (const int32_t target : {301, 404, 107, 400}) {
		store.writes.clear();
		const int32_t before = store.values[0] * 100 + store.values[1];
		writer.write(target / 100, target % 100);
		store.writes.push_back(store.values[0] * 100 + store.values[1]);

		for (size_t caught = 0; caught < store.writes.size(); caught++) {
			vtx::BandChannelFilter filter;
			filter.update(before / 100, before % 100);
			filter.update(store.writes[caught] / 100, store.writes[caught] % 100);
			filter.update(target / 100, target % 100);
			filter.update(target / 100, target % 100);

			EXPECT_EQ(filter.band() * 100 + filter.channel(), target);
		}

		// and the pair caught in between is never taken on its own
		for (size_t caught = 1; caught + 1 < store.writes.size(); caught++) {
			vtx::BandChannelFilter filter;
			filter.update(before / 100, before % 100);
			filter.update(store.writes[caught] / 100, store.writes[caught] % 100);
			EXPECT_EQ(filter.band() * 100 + filter.channel(), before);
		}
	}
}
