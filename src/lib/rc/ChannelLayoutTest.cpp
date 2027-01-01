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

/**
 * @file ChannelLayoutTest.cpp
 *
 * CRSF and GHST pack their channels without gaps, lowest bits first: 16 channels of 11 bits, and 4 channels
 * of 12 bits in front of 4 channels of 8 bits. These tests find a wrong bit position in every channel.
 */

#include <gtest/gtest.h>

#include <utility>
#include <vector>

#include "common_rc.h"
#include "crsf.h"
#include "ghst.hpp"

namespace
{

constexpr unsigned kChannels = 16;
constexpr unsigned kMaxValue = 0x7FF; // both parsers work with 11 bits

/** A frame that is written one bit after the other. */
class Frame
{
public:
	explicit Frame(std::vector<uint8_t> header) : _bytes(std::move(header)) {}

	void append(unsigned value, unsigned width)
	{
		for (unsigned bit = 0; bit < width; bit++, _bits++) {
			if (_bits % 8 == 0) {
				_bytes.push_back(0);
			}

			_bytes.back() |= ((value >> bit) & 1) << (_bits % 8);
		}
	}

	/** The checksum covers everything but the first two bytes. */
	const std::vector<uint8_t> &finish()
	{
		_bytes.push_back(crc8_dvb_s2_buf(_bytes.data() + 2, _bytes.size() - 2));
		return _bytes;
	}

private:
	std::vector<uint8_t> _bytes;
	unsigned _bits{0};
};

/** 172 is 988 us, 1811 is 2012 us. */
double pulse_width(unsigned value)
{
	return 988. + (static_cast<double>(value) - 172.) * (2012. - 988.) / (1811. - 172.);
}

std::vector<uint16_t> parse_crsf(const std::vector<unsigned> &channels)
{
	Frame frame({0xC8, 24, 0x16}); // sync byte, length, type: RC channels

	for (unsigned channel : channels) {
		frame.append(channel, 11);
	}

	const std::vector<uint8_t> &bytes = frame.finish();
	std::vector<uint16_t> values(kChannels);
	uint16_t num_values = 0;
	EXPECT_TRUE(crsf_parse(0, bytes.data(), bytes.size(), values.data(), &num_values, values.size()));
	EXPECT_EQ(num_values, kChannels);
	return values;
}

/** The first four channels are in every frame, the other four depend on its type. */
std::vector<uint16_t> parse_ghst(ghstFrameType type, const std::vector<unsigned> &channels,
				 ghstLinkStatistics_t &link_stats)
{
	Frame frame({0x82, 12, static_cast<uint8_t>(type)}); // address of the flight controller, length, type

	for (unsigned i = 0; i < 4; i++) {
		frame.append(channels[i] << 1, 12);
	}

	for (unsigned i = 4; i < 8; i++) {
		frame.append(channels[i] >> 3, 8);
	}

	const std::vector<uint8_t> &bytes = frame.finish();
	std::vector<uint16_t> values(kChannels);
	uint16_t num_values = 0;
	EXPECT_TRUE(ghst_parse(0, bytes.data(), bytes.size(), values.data(), &link_stats, &num_values, values.size()));
	EXPECT_EQ(num_values, kChannels);
	return values;
}

} // namespace

TEST(ChannelLayoutTest, BitsAtEveryPosition)
{
	// GIVEN: a message in which neighbouring bytes differ
	uint8_t message[25];

	for (unsigned i = 0; i < sizeof(message); i++) {
		message[i] = i * 151 + 43;
	}

	for (unsigned width = 1; width <= 16; width++) {
		for (unsigned first_bit = 0; first_bit + width <= sizeof(message) * 8; first_bit++) {
			// WHEN: a value is extracted
			const unsigned value = rc_get_bits(message, first_bit, width);

			// THEN: it consists of exactly these bits
			unsigned expected = 0;

			for (unsigned bit = 0; bit < width; bit++) {
				expected |= ((message[(first_bit + bit) / 8] >> ((first_bit + bit) % 8)) & 1u) << bit;
			}

			ASSERT_EQ(value, expected) << width << " bits at bit " << first_bit;
		}
	}
}

TEST(ChannelLayoutTest, CrsfDifferentValues)
{
	// GIVEN: a different value in every channel
	std::vector<unsigned> channels;

	for (unsigned i = 0; i < kChannels; i++) {
		channels.push_back(172 + 109 * i);
	}

	// WHEN: the frame is parsed
	const std::vector<uint16_t> values = parse_crsf(channels);

	// THEN: every channel has its value
	for (unsigned i = 0; i < kChannels; i++) {
		EXPECT_NEAR(values[i], pulse_width(channels[i]), 1.) << "channel " << i;
	}
}

TEST(ChannelLayoutTest, CrsfChannelsDontOverlap)
{
	for (unsigned set = 0; set < kChannels; set++) {
		// GIVEN: all bits of one channel are set, and no other bit
		std::vector<unsigned> channels(kChannels, 0);
		channels[set] = kMaxValue;

		// WHEN: the frame is parsed
		const std::vector<uint16_t> values = parse_crsf(channels);

		// THEN: only that channel has a value
		for (unsigned i = 0; i < kChannels; i++) {
			EXPECT_NEAR(values[i], pulse_width(channels[i]), 1.) << "channel " << i << ", set: channel " << set;
		}
	}
}

TEST(ChannelLayoutTest, GhstDifferentValues)
{
	ghstLinkStatistics_t link_stats{};
	unsigned first = 4;

	for (ghstFrameType type : {ghstFrameType::frameType5to8, ghstFrameType::frameType9to12, ghstFrameType::frameType13to16}) {
		// GIVEN: a different value in each of the 8 channels of a frame, multiples of 8 because 8 bits have no finer steps
		std::vector<unsigned> channels;

		for (unsigned i = 0; i < 8; i++) {
			channels.push_back(176 + 8 * (first + 25 * i));
		}

		// WHEN: the frame is parsed
		const std::vector<uint16_t> values = parse_ghst(type, channels, link_stats);

		// THEN: channels 1 to 4 and the four that belong to the type have their values
		for (unsigned i = 0; i < 4; i++) {
			EXPECT_NEAR(values[i], pulse_width(channels[i]), 1.) << "channel " << i;
			EXPECT_NEAR(values[first + i], pulse_width(channels[4 + i]), 1.) << "channel " << first + i;
		}

		first += 4;
	}
}

TEST(ChannelLayoutTest, GhstChannelsDontOverlap)
{
	ghstLinkStatistics_t link_stats{};

	for (unsigned set = 0; set < 8; set++) {
		// GIVEN: all bits of one channel are set, and no other bit
		std::vector<unsigned> channels(8, 0);
		channels[set] = kMaxValue;

		// WHEN: the frame is parsed
		const std::vector<uint16_t> values = parse_ghst(ghstFrameType::frameType5to8, channels, link_stats);

		// THEN: only that channel has a value, an 8 bit channel without the 3 lowest bits
		for (unsigned i = 0; i < 8; i++) {
			const unsigned expected = i < 4 ? channels[i] : channels[i] & ~7u;
			EXPECT_NEAR(values[i], pulse_width(expected), 1.) << "channel " << i << ", set: channel " << set;
		}
	}
}

TEST(ChannelLayoutTest, GhstLinkStatistics)
{
	// GIVEN: a frame with a link quality of 97 % and a signal of -90 dBm, which the protocol sends as 90
	ghstLinkStatistics_t link_stats{};
	const std::vector<unsigned> payload{172, 992, 992, 992, 97 << 3, 90 << 3, 0, 0};

	// WHEN: the frame is parsed
	parse_ghst(ghstFrameType::frameTypeRssi, payload, link_stats);

	// THEN: the signal has its sign back
	EXPECT_EQ(link_stats.link_quality, 97);
	EXPECT_FLOAT_EQ(link_stats.rssi_dbm, -90.f);
}
