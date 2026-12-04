/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "tf02pro_parser.h"

using tf02pro::Measurement;
using tf02pro::Parser;
using Result = Parser::Result;

namespace
{

std::array<uint8_t, tf02pro::FRAME_SIZE> make_frame(uint16_t distance_cm, uint16_t strength, uint16_t temp = 0)
{
	std::array<uint8_t, tf02pro::FRAME_SIZE> f{0x59, 0x59,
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
Result feed(Parser &parser, const Container &bytes, Measurement &out)
{
	Result r = Result::Incomplete;

	for (uint8_t b : bytes) {
		r = parser.parse(b, out);
	}

	return r;
}

} // namespace

TEST(TF02ProParser, GoldenFrameFromDatasheet)
{
	// 480 cm, strength 80, temperature 0x0B1A, checksum 0x08 (sum 0x208)
	const std::array<uint8_t, 9> frame{0x59, 0x59, 0xE0, 0x01, 0x50, 0x00, 0x1A, 0x0B, 0x08};
	Parser parser;
	Measurement m;
	ASSERT_EQ(feed(parser, frame, m), Result::Measurement);
	EXPECT_FLOAT_EQ(m.distance_m, 4.8f);
	EXPECT_EQ(m.strength, 80);
}

TEST(TF02ProParser, DistanceUsesBothBytes)
{
	Parser parser;
	Measurement m;
	ASSERT_EQ(feed(parser, make_frame(0x1234, 100), m), Result::Measurement);
	EXPECT_FLOAT_EQ(m.distance_m, 0x1234 * 0.01f);
}

TEST(TF02ProParser, OnlyLastByteCompletesFrame)
{
	Parser parser;
	Measurement m;
	const auto frame = make_frame(300, 100);

	for (unsigned i = 0; i < frame.size() - 1; i++) {
		EXPECT_EQ(parser.parse(frame[i], m), Result::Incomplete);
	}

	EXPECT_EQ(parser.parse(frame.back(), m), Result::Measurement);
}

TEST(TF02ProParser, RejectsWeakAndSaturatedSignal)
{
	Parser parser;
	Measurement m;
	EXPECT_EQ(feed(parser, make_frame(300, tf02pro::MIN_STRENGTH - 1), m), Result::Rejected);
	EXPECT_EQ(feed(parser, make_frame(300, tf02pro::MIN_STRENGTH), m), Result::Measurement);
	EXPECT_EQ(feed(parser, make_frame(300, tf02pro::SATURATED_STRENGTH), m), Result::Rejected);
}

TEST(TF02ProParser, SkipsGarbageBeforeHeader)
{
	Parser parser;
	Measurement m;
	std::vector<uint8_t> bytes{0x00, 0x13, 0x59, 0x42}; // a lone 0x59 followed by junk
	const auto frame = make_frame(250, 100);
	bytes.insert(bytes.end(), frame.begin(), frame.end());
	EXPECT_EQ(feed(parser, bytes, m), Result::Measurement);
	EXPECT_FLOAT_EQ(m.distance_m, 2.5f);
}

TEST(TF02ProParser, BadChecksumIsReportedAndNextFrameStillParses)
{
	Parser parser;
	Measurement m;
	auto bad = make_frame(250, 100);
	bad.back() ^= 0xFF;
	EXPECT_EQ(feed(parser, bad, m), Result::BadChecksum);
	EXPECT_EQ(feed(parser, make_frame(400, 100), m), Result::Measurement);
	EXPECT_FLOAT_EQ(m.distance_m, 4.0f);
}

TEST(TF02ProParser, ResynchronisesWhenFrameStartsInsideCorruptFrame)
{
	// Two bytes of a frame were lost, so the next frame starts inside the one being assembled.
	Parser parser;
	Measurement m;
	const auto lost = make_frame(100, 100);
	const auto next = make_frame(777, 100);
	std::vector<uint8_t> bytes(lost.begin(), lost.begin() + 7);
	bytes.insert(bytes.end(), next.begin(), next.end());

	// The corrupt frame is dropped; the frame that began inside it must not be lost with it.
	ASSERT_EQ(feed(parser, bytes, m), Result::Measurement);
	EXPECT_FLOAT_EQ(m.distance_m, 7.77f);
}

TEST(TF02ProParser, BackToBackFrames)
{
	Parser parser;
	Measurement m;

	for (uint16_t cm = 100; cm < 110; cm++) {
		ASSERT_EQ(feed(parser, make_frame(cm, 100), m), Result::Measurement);
		EXPECT_FLOAT_EQ(m.distance_m, cm * 0.01f);
	}
}

TEST(TF02ProCommand, MatchesDatasheetFrames)
{
	uint8_t frame[tf02pro::FRAME_SIZE];

	// output unit: cm
	const uint8_t cm[] {0x01};
	ASSERT_EQ(tf02pro::make_command(0x05, cm, sizeof(cm), frame), 5u);
	EXPECT_EQ(frame[0], 0x5A); EXPECT_EQ(frame[1], 0x05); EXPECT_EQ(frame[2], 0x05);
	EXPECT_EQ(frame[3], 0x01); EXPECT_EQ(frame[4], 0x65);

	// frame rate: 250 Hz = 0x00FA, little-endian
	const uint8_t rate[] {0xFA, 0x00};
	ASSERT_EQ(tf02pro::make_command(0x03, rate, sizeof(rate), frame), 6u);
	const uint8_t expected[] {0x5A, 0x06, 0x03, 0xFA, 0x00, 0x5D};

	for (unsigned i = 0; i < sizeof(expected); i++) {
		EXPECT_EQ(frame[i], expected[i]);
	}
}
