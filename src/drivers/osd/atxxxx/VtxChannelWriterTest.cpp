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
#include <string.h>
#include <vector>

#include "VtxChannelWriter.hpp"
#include "../../vtx/FrequencySelector.hpp"

using osd::VtxChannelWriter;
using Param = VtxChannelWriter::Param;
using Event = VtxChannelWriter::Event;

namespace
{

constexpr uint64_t MS{1000};

// Raceband and Fatshark with every slot filled, including the ones outside the 5650-5850 MHz
// band, so a half written pair shows up as a frequency of its own.
uint16_t table_frequency(int band, int channel)
{
	static const uint16_t fatshark[8] = {5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880};
	static const uint16_t raceband[8] = {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917};

	if (channel < 0 || channel >= 8) {
		return 0;
	}

	if (band == 3) { return fatshark[channel]; }

	if (band == 4) { return raceband[channel]; }

	return 0;
}

struct Write {
	uint64_t time;
	Param param;
	int32_t value;
};

// Parameter store with a clock. A write can block for a while, as param_set() does when it
// waits for the parameter lock, and every write is logged with the time it took effect.
class FakeStore : public VtxChannelWriter::Store
{
public:
	bool get(Param param, int32_t *value) override
	{
		if (fail_get) { return false; }

		*value = values[static_cast<int>(param)];
		return true;
	}

	bool set(Param param, int32_t value) override
	{
		if (block_us) {
			*clock += block_us();
		}

		const int index = static_cast<int>(param);

		if (param == Param::BAND && fail_band_after > 0 && band_writes++ >= fail_band_after) {
			return false;
		}

		if (fail_set[index] > 0) {
			fail_set[index]--;
			return false;
		}

		values[index] = value;
		writes.push_back(Write{*clock, param, value});
		return true;
	}

	int32_t value(Param param) const { return values[static_cast<int>(param)]; }

	int32_t values[3] {4, 4, 0};	// band, channel, frequency: R5
	int fail_set[3] {};
	int fail_band_after{0};	///< when set, BAND writes fail after this many went through
	bool fail_get{false};
	uint64_t *clock{nullptr};
	uint64_t (*block_us)() {nullptr};
	std::vector<Write> writes;
	int band_writes{0};
};

class VtxChannelWriterTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		store.clock = &now;
	}

	// run the writer the way the OSD does, every 50 ms, until it reports
	Event finish()
	{
		for (int i = 0; i < 100; i++) {
			now += 50 * MS;
			const Event event = writer.update(now, true);

			if (event != Event::NONE) {
				return event;
			}
		}

		return Event::NONE;
	}

	uint64_t now{1000 * MS};
	FakeStore store{};
	VtxChannelWriter writer{store};
};

} // namespace

TEST_F(VtxChannelWriterTest, MasksThePairWithTheFrequency)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_TRUE(writer.busy());

	// frequency first, then the pair, and the mask is still on
	ASSERT_EQ(store.writes.size(), 3u);
	EXPECT_EQ(store.writes[0].param, Param::FREQUENCY);
	EXPECT_EQ(store.writes[0].value, 5760);
	EXPECT_EQ(store.writes[1].param, Param::BAND);
	EXPECT_EQ(store.writes[2].param, Param::CHANNEL);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);

	// lifted only after the hold
	now += VtxChannelWriter::HOLD_US - 1;
	EXPECT_EQ(writer.update(now, true), Event::NONE);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);

	now += 1;
	EXPECT_EQ(writer.update(now, true), Event::DONE);
	EXPECT_EQ(store.value(Param::FREQUENCY), 0);
	EXPECT_EQ(store.value(Param::BAND), 3);
	EXPECT_EQ(store.value(Param::CHANNEL), 1);
	EXPECT_FALSE(writer.busy());
	EXPECT_EQ(writer.update(now, true), Event::NONE);
}

TEST_F(VtxChannelWriterTest, UnchangedPairWritesNothing)
{
	ASSERT_EQ(writer.start(now, 4, 4, 5806), nullptr);
	EXPECT_EQ(writer.update(now, true), Event::DONE);
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, RefusesWhenTheFrequencyParameterIsSet)
{
	store.values[2] = 5800;
	EXPECT_STREQ(writer.start(now, 3, 1, 5760), "VTX_FREQUENCY ON");
	EXPECT_TRUE(store.writes.empty());
	EXPECT_FALSE(writer.busy());
}

TEST_F(VtxChannelWriterTest, RefusesWithoutAFrequency)
{
	EXPECT_NE(writer.start(now, 4, 0, 0), nullptr);
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, RefusesWhenTheParametersCannotBeRead)
{
	store.fail_get = true;
	EXPECT_NE(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_TRUE(store.writes.empty());
}

TEST_F(VtxChannelWriterTest, RefusesWhileBusy)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_STREQ(writer.start(now, 4, 2, 5732), "BUSY");
	EXPECT_EQ(finish(), Event::DONE);
	EXPECT_EQ(store.value(Param::BAND), 3);
}

TEST_F(VtxChannelWriterTest, MaskFailureChangesNothing)
{
	store.fail_set[2] = 1;
	EXPECT_NE(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_FALSE(writer.busy());
	EXPECT_EQ(store.value(Param::BAND), 4);
	EXPECT_EQ(store.value(Param::CHANNEL), 4);
	EXPECT_EQ(store.value(Param::FREQUENCY), 0);
}

TEST_F(VtxChannelWriterTest, BandFailureKeepsTheOldPair)
{
	store.fail_set[0] = 1;
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);	// still masked during the hold
	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_STREQ(writer.error(), "PARAM ERROR");
	EXPECT_EQ(store.value(Param::BAND), 4);
	EXPECT_EQ(store.value(Param::CHANNEL), 4);
	EXPECT_EQ(store.value(Param::FREQUENCY), 0);
}

TEST_F(VtxChannelWriterTest, ChannelFailureRestoresTheBandBeforeTheMaskIsLifted)
{
	store.fail_set[1] = 1;
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);

	// the band is back to the old one while the mask is still on
	EXPECT_EQ(store.value(Param::BAND), 4);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);

	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_EQ(store.value(Param::BAND), 4);
	EXPECT_EQ(store.value(Param::CHANNEL), 4);
	EXPECT_EQ(store.value(Param::FREQUENCY), 0);
}

TEST_F(VtxChannelWriterTest, LiftFailureLeavesTheVtxOnTheNewFrequency)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	store.fail_set[2] = 1;
	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_STREQ(writer.error(), "FREQ PARAM KEPT");
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);
}

TEST_F(VtxChannelWriterTest, FailedRestoreKeepsTheMask)
{
	// band 3 is written, the channel write fails, then writing the old band back fails too
	store.fail_set[1] = 1;
	store.fail_band_after = 1;
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	EXPECT_EQ(store.value(Param::BAND), 3);
	EXPECT_EQ(store.value(Param::CHANNEL), 4);

	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_STREQ(writer.error(), "FREQ PARAM KEPT");
	// F5, the half written pair, is never handed to the VTX: the mask stays
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);
}

TEST_F(VtxChannelWriterTest, PairChangedMeanwhileKeepsTheMask)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	store.values[1] = 6;	// someone else writes the channel during the hold
	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);
}

TEST_F(VtxChannelWriterTest, FrequencyChangedMeanwhileIsLeftAlone)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);
	store.values[2] = 5800;
	EXPECT_EQ(finish(), Event::FAILED);
	EXPECT_EQ(store.value(Param::FREQUENCY), 5800);
}

TEST_F(VtxChannelWriterTest, MaskNotLiftedWhileArmed)
{
	ASSERT_EQ(writer.start(now, 3, 1, 5760), nullptr);

	for (int i = 0; i < 100; i++) {
		now += 50 * MS;
		EXPECT_EQ(writer.update(now, false), Event::NONE);
	}

	EXPECT_TRUE(writer.busy());
	EXPECT_EQ(store.value(Param::FREQUENCY), 5760);
	EXPECT_STREQ(writer.start(now, 4, 2, 5732), "BUSY");

	now += 50 * MS;
	EXPECT_EQ(writer.update(now, true), Event::DONE);
	EXPECT_EQ(store.value(Param::FREQUENCY), 0);
}

// ------------------------------------------------------------------------------------------
// What the VTX driver commands with the parameters, read at arbitrary moments around the writes.

namespace
{

uint32_t rng_state = 1;

uint32_t rng()
{
	rng_state = rng_state * 1664525u + 1013904223u;
	return rng_state >> 8;
}

// A write held up for up to 400 ms now and then, as by a parameter save in progress
uint64_t random_block()
{
	return (rng() % 4 == 0) ? (rng() % 400) * MS : 0;
}

int32_t value_at(const std::vector<Write> &writes, Param param, int32_t initial, uint64_t time)
{
	int32_t value = initial;

	for (const Write &write : writes) {
		if (write.param == param && write.time <= time) {
			value = write.value;
		}
	}

	return value;
}

// Frequencies the driver commands over a stretch of time. It reads band, channel and frequency
// one after the other, with up to 45 ms between the first and the last read, as when it is
// preempted in the middle. Its cycle is 50 ms, but a cycle that waits for the VTX on the serial
// link takes up to about half a second, so the gap between two reads varies that much.
std::vector<uint16_t> driver_targets(const std::vector<Write> &writes, const int32_t initial[3],
				     uint64_t start, uint64_t end, bool selector)
{
	std::vector<uint16_t> targets;
	vtx::FrequencySelector frequency_selector;

	for (uint64_t cycle = start + (rng() % 50) * MS; cycle < end; cycle += (50 + rng() % 460) * MS) {
		const uint64_t t_band = cycle;
		const uint64_t t_channel = t_band + (rng() % 20) * MS;
		const uint64_t t_frequency = t_channel + (rng() % 25) * MS;

		const int band = value_at(writes, Param::BAND, initial[0], t_band);
		const int channel = value_at(writes, Param::CHANNEL, initial[1], t_channel);
		const int frequency = value_at(writes, Param::FREQUENCY, initial[2], t_frequency);

		if (selector) {
			frequency_selector.update(band, channel, frequency);
			targets.push_back(frequency_selector.frequency() ? static_cast<uint16_t>(frequency_selector.frequency())
					  : table_frequency(frequency_selector.band(), frequency_selector.channel()));

		} else {
			targets.push_back(frequency ? static_cast<uint16_t>(frequency) : table_frequency(band, channel));
		}
	}

	return targets;
}

constexpr uint16_t OLD_FREQUENCY{5806};	// R5
constexpr uint16_t NEW_FREQUENCY{5760};	// F2. Half written: R2 5695 or F5 5800

struct Scenario {
	int fail_channel;	///< channel writes that fail
	int fail_band_after;	///< band writes that go through before they fail, 0 for never
	int armed_cycles;	///< OSD cycles during which the vehicle is armed after the start
	bool stop_osd;		///< the OSD driver is stopped right after the start
};

// Returns the first seed for which the driver commanded a third frequency, 0 if none did, and
// the frequency the driver ends up on for the last seed.
uint32_t run_scenario(const Scenario &scenario, uint16_t *final_frequency)
{
	for (uint32_t seed = 1; seed <= 3000; seed++) {
		rng_state = seed;
		uint64_t now = 1000 * MS;
		FakeStore store;
		store.clock = &now;
		store.block_us = random_block;
		store.fail_set[1] = scenario.fail_channel;
		store.fail_band_after = scenario.fail_band_after;
		VtxChannelWriter writer{store};
		const int32_t initial[3] {4, 4, 0};
		const uint64_t begin = now;

		// the OSD runs on its own cycle, so the write starts somewhere within it
		now += (rng() % 50) * MS;

		if (writer.start(now, 3, 1, NEW_FREQUENCY) != nullptr) {
			return seed;
		}

		for (int cycle = 0; !scenario.stop_osd && writer.busy() && cycle < 1000; cycle++) {
			now += 50 * MS;
			writer.update(now, cycle >= scenario.armed_cycles);
		}

		const std::vector<uint16_t> targets = driver_targets(store.writes, initial, begin, now + 5000 * MS, true);

		for (const uint16_t target : targets) {
			if (target != OLD_FREQUENCY && target != NEW_FREQUENCY) {
				return seed;
			}
		}

		*final_frequency = targets.back();
	}

	return 0;
}

} // namespace

TEST_F(VtxChannelWriterTest, DriverOnlyEverSeesTheOldOrTheNewFrequency)
{
	uint16_t final_frequency = 0;
	EXPECT_EQ(run_scenario(Scenario{0, 0, 0, false}, &final_frequency), 0u);
	EXPECT_EQ(final_frequency, NEW_FREQUENCY);
}

TEST_F(VtxChannelWriterTest, SimulatedChannelFailure)
{
	uint16_t final_frequency = 0;
	EXPECT_EQ(run_scenario(Scenario{1, 0, 0, false}, &final_frequency), 0u);
	EXPECT_EQ(final_frequency, OLD_FREQUENCY);
}

TEST_F(VtxChannelWriterTest, SimulatedChannelAndRestoreFailure)
{
	uint16_t final_frequency = 0;
	EXPECT_EQ(run_scenario(Scenario{1, 1, 0, false}, &final_frequency), 0u);
	// masked for good
	EXPECT_EQ(final_frequency, NEW_FREQUENCY);
}

TEST_F(VtxChannelWriterTest, SimulatedArmedDuringTheWrite)
{
	uint16_t final_frequency = 0;
	EXPECT_EQ(run_scenario(Scenario{0, 0, 40, false}, &final_frequency), 0u);
	EXPECT_EQ(final_frequency, NEW_FREQUENCY);
}

TEST_F(VtxChannelWriterTest, SimulatedOsdStoppedDuringTheWrite)
{
	uint16_t final_frequency = 0;
	EXPECT_EQ(run_scenario(Scenario{0, 0, 0, true}, &final_frequency), 0u);
	EXPECT_EQ(final_frequency, NEW_FREQUENCY);
}

// The simulation has to be able to catch the problem in the first place: writing the two
// parameters directly, or lifting a mask without the driver waiting, reaches the VTX with a
// third frequency.
TEST_F(VtxChannelWriterTest, SimulationCatchesUnsafeWrites)
{
	int plain = 0;
	int unwaited_lift = 0;

	for (uint32_t seed = 1; seed <= 3000; seed++) {
		rng_state = seed;
		now = 1000 * MS;
		FakeStore sim;
		sim.clock = &now;
		sim.block_us = random_block;
		const int32_t initial[3] {4, 4, 0};
		const uint64_t begin = now;

		now += (rng() % 50) * MS;
		sim.set(Param::BAND, 3);
		sim.set(Param::CHANNEL, 1);

		for (const uint16_t target : driver_targets(sim.writes, initial, begin, now + 2000 * MS, false)) {
			if (target != OLD_FREQUENCY && target != NEW_FREQUENCY) {
				plain++;
				break;
			}
		}

		// masked, but the driver takes the pair it last accepted the moment the mask goes
		rng_state = seed;
		now = 1000 * MS;
		FakeStore masked;
		masked.clock = &now;
		masked.block_us = random_block;
		masked.set(Param::FREQUENCY, NEW_FREQUENCY);
		masked.set(Param::BAND, 3);
		masked.set(Param::CHANNEL, 1);
		now += VtxChannelWriter::HOLD_US;
		masked.set(Param::FREQUENCY, 0);

		vtx::BandChannelFilter filter;
		int band = 4;
		int channel = 4;

		for (uint64_t cycle = begin; cycle < now + 3000 * MS; cycle += (50 + rng() % 460) * MS) {
			if (filter.update(value_at(masked.writes, Param::BAND, 4, cycle),
					  value_at(masked.writes, Param::CHANNEL, 4, cycle + (rng() % 20) * MS))) {
				band = filter.band();
				channel = filter.channel();
			}

			const int frequency = value_at(masked.writes, Param::FREQUENCY, 0, cycle + 45 * MS);
			const uint16_t target = frequency ? static_cast<uint16_t>(frequency) : table_frequency(band, channel);

			if (target != OLD_FREQUENCY && target != NEW_FREQUENCY) {
				unwaited_lift++;
				break;
			}
		}
	}

	EXPECT_TRUE(plain > 0);
	EXPECT_TRUE(unwaited_lift > 0);
}

TEST(FrequencySelectorTest, KeepsTheMaskUntilThePairSettlesAfterTheLift)
{
	vtx::FrequencySelector selector;
	selector.update(4, 4, 0);
	EXPECT_EQ(selector.frequency(), 0);

	// masked, a half written pair read twice gets accepted underneath
	EXPECT_TRUE(selector.update(4, 4, 5760));
	EXPECT_EQ(selector.frequency(), 5760);
	EXPECT_FALSE(selector.update(3, 4, 5760));
	EXPECT_FALSE(selector.update(3, 4, 5760));
	EXPECT_EQ(selector.band(), 3);

	// lifted: this read may predate it, then two reads of the final pair are needed
	EXPECT_FALSE(selector.update(3, 1, 0));
	EXPECT_EQ(selector.frequency(), 5760);
	EXPECT_FALSE(selector.update(3, 1, 0));
	EXPECT_EQ(selector.frequency(), 5760);
	EXPECT_TRUE(selector.update(3, 1, 0));
	EXPECT_EQ(selector.frequency(), 0);
	EXPECT_EQ(selector.band(), 3);
	EXPECT_EQ(selector.channel(), 1);
}

TEST(FrequencySelectorTest, PairChangesUnderTheMaskCommandNothing)
{
	vtx::FrequencySelector selector;
	selector.update(4, 4, 5760);
	EXPECT_FALSE(selector.update(3, 1, 5760));
	EXPECT_FALSE(selector.update(3, 1, 5760));
	EXPECT_EQ(selector.frequency(), 5760);
}

TEST(FrequencySelectorTest, ANewFrequencyIsTakenAtOnce)
{
	vtx::FrequencySelector selector;
	selector.update(4, 4, 0);
	EXPECT_TRUE(selector.update(4, 4, 5800));
	EXPECT_EQ(selector.frequency(), 5800);
	EXPECT_TRUE(selector.update(4, 4, 5760));
	EXPECT_EQ(selector.frequency(), 5760);
}

TEST(FrequencySelectorTest, MaskBackDuringTheLift)
{
	vtx::FrequencySelector selector;
	selector.update(4, 4, 5760);
	selector.update(4, 4, 0);	// lift seen once
	EXPECT_FALSE(selector.update(4, 4, 5760));	// and back
	EXPECT_EQ(selector.frequency(), 5760);
	selector.update(4, 4, 0);
	selector.update(4, 4, 0);
	EXPECT_EQ(selector.frequency(), 5760);
	selector.update(4, 4, 0);
	EXPECT_EQ(selector.frequency(), 0);
}

TEST(BandChannelFilterTest, TakesAPairReadTwice)
{
	vtx::BandChannelFilter filter;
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
	vtx::BandChannelFilter filter;
	filter.update(4, 4);
	EXPECT_FALSE(filter.update(3, 4));	// read once
	EXPECT_FALSE(filter.update(4, 4));	// back to the current pair
	EXPECT_FALSE(filter.update(3, 4));	// read once again, not twice in a row
	EXPECT_EQ(filter.band(), 4);
}

TEST(BandChannelFilterTest, FirstReadOfTheDefaultPair)
{
	vtx::BandChannelFilter filter;
	EXPECT_FALSE(filter.update(0, 0));
	EXPECT_FALSE(filter.update(3, 1));
	EXPECT_TRUE(filter.update(3, 1));
}
