/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "benewake_parser.h"

using benewake::Parser;
using Result = Parser::Result;

namespace
{

std::array<uint8_t, benewake::FRAME_SIZE> make_frame(uint16_t distance_cm, uint16_t strength, uint16_t temp = 0)
{
	std::array<uint8_t, benewake::FRAME_SIZE> f{0x59, 0x59,
			static_cast<uint8_t>(distance_cm & 0xFF), static_cast<uint8_t>(distance_cm >> 8),
			static_cast<uint8_t>(strength & 0xFF), static_cast<uint8_t>(strength >> 8),
			static_cast<uint8_t>(temp & 0xFF), static_cast<uint8_t>(temp >> 8), 0};

	uint8_t sum = 0;

	for (unsigned i = 0; i < f.size() - 1; i++) {
		sum += f[i];
	}

	f.back() = sum;
	return f;
}

// Feed all bytes, return the result of the last one.
template <typename Container>
Result feed(Parser &parser, const Container &bytes, float &distance_m)
{
	Result r = Result::Incomplete;

	for (uint8_t b : bytes) {
		r = parser.parse(b, distance_m);
	}

	return r;
}

} // namespace

TEST(BenewakeParser, GoldenFrameFromDatasheet)
{
	// TF02-Pro datasheet: 480 cm, strength 80, temperature 0x0B1A, checksum 0x08 (sum 0x208)
	const std::array<uint8_t, 9> frame{0x59, 0x59, 0xE0, 0x01, 0x50, 0x00, 0x1A, 0x0B, 0x08};
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	ASSERT_EQ(feed(parser, frame, d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 4.8f);
}

TEST(BenewakeParser, DistanceUsesBothBytes)
{
	Parser parser{benewake::UNFILTERED_LIMITS};
	float d{0.f};
	ASSERT_EQ(feed(parser, make_frame(0x1234, 100), d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 0x1234 * 0.01f);
}

TEST(BenewakeParser, OnlyLastByteCompletesFrame)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	const auto frame = make_frame(300, 100);

	for (unsigned i = 0; i < frame.size() - 1; i++) {
		EXPECT_EQ(parser.parse(frame[i], d), Result::Incomplete);
	}

	EXPECT_EQ(parser.parse(frame.back(), d), Result::Measurement);
}

TEST(BenewakeParser, TF02ProRejectsWeakAndSaturatedSignal)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	EXPECT_EQ(feed(parser, make_frame(300, 59), d), Result::Rejected);
	EXPECT_EQ(feed(parser, make_frame(300, 60), d), Result::Measurement);
	EXPECT_EQ(feed(parser, make_frame(300, benewake::SATURATED_STRENGTH), d), Result::Rejected);
}

TEST(BenewakeParser, TF02ProRejectsNoTargetDistance)
{
	// The TF02-Pro reports 4500 cm when it has no valid target, even with a usable strength.
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	EXPECT_EQ(feed(parser, make_frame(4500, 1000), d), Result::Rejected);
	EXPECT_EQ(feed(parser, make_frame(4499, 1000), d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 44.99f);
}

TEST(BenewakeParser, TFminiStrengthThreshold)
{
	Parser parser{benewake::TFMINI_LIMITS};
	float d{0.f};
	EXPECT_EQ(feed(parser, make_frame(300, 99), d), Result::Rejected);
	EXPECT_EQ(feed(parser, make_frame(300, 100), d), Result::Measurement);
	EXPECT_EQ(feed(parser, make_frame(0xFFFF, 1000), d), Result::Rejected);
}

TEST(BenewakeParser, UnfilteredIgnoresStrength)
{
	Parser parser{benewake::UNFILTERED_LIMITS};
	float d{0.f};
	EXPECT_EQ(feed(parser, make_frame(5000, 0), d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 50.f);
	EXPECT_EQ(feed(parser, make_frame(0xFFFF, 0), d), Result::Rejected);
}

TEST(BenewakeParser, RejectedFrameDoesNotWriteDistance)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{1.23f};
	EXPECT_EQ(feed(parser, make_frame(300, 10), d), Result::Rejected);
	EXPECT_FLOAT_EQ(d, 1.23f);
}

TEST(BenewakeParser, SkipsGarbageBeforeHeader)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	std::vector<uint8_t> bytes{0x00, 0x13, 0x59, 0x42}; // a lone 0x59 followed by junk
	const auto frame = make_frame(250, 100);
	bytes.insert(bytes.end(), frame.begin(), frame.end());
	EXPECT_EQ(feed(parser, bytes, d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 2.5f);
}

TEST(BenewakeParser, BadChecksumIsReportedAndNextFrameStillParses)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	auto bad = make_frame(250, 100);
	bad.back() ^= 0xFF;
	EXPECT_EQ(feed(parser, bad, d), Result::BadChecksum);
	EXPECT_EQ(feed(parser, make_frame(400, 100), d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 4.0f);
}

TEST(BenewakeParser, ResynchronisesWhenFrameStartsInsideCorruptFrame)
{
	// Two bytes of a frame were lost, so the next frame starts inside the one being assembled.
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};
	const auto lost = make_frame(100, 100);
	const auto next = make_frame(777, 100);
	std::vector<uint8_t> bytes(lost.begin(), lost.begin() + 7);
	bytes.insert(bytes.end(), next.begin(), next.end());

	// The corrupt frame is dropped; the frame that began inside it must not be lost with it.
	ASSERT_EQ(feed(parser, bytes, d), Result::Measurement);
	EXPECT_FLOAT_EQ(d, 7.77f);
}

TEST(BenewakeParser, BackToBackFrames)
{
	Parser parser{benewake::TF02PRO_LIMITS};
	float d{0.f};

	for (uint16_t cm = 100; cm < 110; cm++) {
		ASSERT_EQ(feed(parser, make_frame(cm, 100), d), Result::Measurement);
		EXPECT_FLOAT_EQ(d, cm * 0.01f);
	}
}
