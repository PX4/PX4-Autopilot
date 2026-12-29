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
 * @file rc_fuzz_tests.cpp
 *
 * Feeds arbitrary data to the RC protocol parsers. Memory errors are found by AddressSanitizer,
 * which is enabled in fuzzing mode.
 */

#include <gtest/gtest.h>
#include <fuzztest/fuzztest.h>

#include <algorithm>
#include <cstdint>
#include <vector>

#include <uORB/topics/input_rc.h>

#include "common_rc.h"

uint16_t sumd_crc16(uint16_t crc, uint8_t value);

namespace
{

using Bytes = std::vector<uint8_t>;

enum class RcProtocol {
	Crsf,
	Ghst,
	Sbus,
	Dsm,
	St24,
	Sumd
};

constexpr uint16_t MAX_CHANNELS = input_rc_s::RC_INPUT_MAX_CHANNELS;

constexpr uint64_t FRAME_INTERVAL_US = 10000; // long enough for SBUS and DSM to detect a new frame
constexpr uint64_t CHUNK_INTERVAL_US = 100;

constexpr unsigned DSM_FORMAT_FRAMES = 15; // that the parser needs to detect the format

// A valid frame with 7 of num_channels channels, starting where the previous frame stopped
Bytes makeDsmFrame(bool is_11_bit, unsigned num_channels, unsigned frame_index)
{
	Bytes frame(2); // fades or RSSI, and system

	for (unsigned i = 0; i < DSM_FRAME_CHANNELS; ++i) {
		const unsigned channel = (frame_index * DSM_FRAME_CHANNELS + i) % num_channels;
		uint16_t value;

		if (!is_11_bit) {
			value = channel << 10;

		} else if (channel < 12) {
			value = channel << 11;

		} else { // X-Plus channels
			const unsigned index = channel - 12;
			value = ((index & 4) << 13) | (12 << 11) | ((index & 3) << 9);
		}

		frame.push_back(value >> 8);
		frame.push_back(value & 0xff);
	}

	return frame;
}

// Wrap the data in a frame with a valid checksum, which the fuzzer would rarely find.
// SBUS and DSM have no checksum. DSM frames are made by makeDsmFrame() instead.
Bytes makeFrame(RcProtocol protocol, const Bytes &data)
{
	Bytes frame;

	switch (protocol) {
	case RcProtocol::Crsf:
		if (!data.empty() && (data[0] & 1)) { // the only frame that the parser decodes
			constexpr size_t RC_CHANNELS_SIZE = 22;
			frame = {0xc8, RC_CHANNELS_SIZE + 2, 0x16};
			frame.insert(frame.end(), data.begin(), data.begin() + std::min(data.size(), RC_CHANNELS_SIZE));
			frame.resize(3 + RC_CHANNELS_SIZE);
			frame.push_back(crc8_dvb_s2_buf(frame.data() + 2, RC_CHANNELS_SIZE + 1));
			break;
		}

	// FALLTHROUGH
	case RcProtocol::Ghst: {
			constexpr uint8_t CRSF_ADDRESS_FC = 0xc8;
			constexpr uint8_t GHST_ADDRESS_FC = 0x82;
			const uint8_t length = std::min<size_t>(data.size(), 62); // type and payload
			frame = {protocol == RcProtocol::Crsf ? CRSF_ADDRESS_FC : GHST_ADDRESS_FC, static_cast<uint8_t>(length + 1)};
			frame.insert(frame.end(), data.begin(), data.begin() + length);
			frame.push_back(crc8_dvb_s2_buf(frame.data() + 2, length));
			break;
		}

	case RcProtocol::St24: {
			const uint8_t length = std::min<size_t>(data.size(), sizeof(ReceiverFcPacket::st24_data) + 1); // type and payload
			frame = {ST24_STX1, ST24_STX2, static_cast<uint8_t>(length + 1)};
			frame.insert(frame.end(), data.begin(), data.begin() + length);
			frame.push_back(st24_common_crc8(frame.data() + 2, length + 1));
			break;
		}

	case RcProtocol::Sumd: {
			const uint8_t channels = std::min<size_t>(data.size() / 2, SUMD_MAX_CHANNELS);
			const bool failsafe = !data.empty() && (data[0] & 1);
			frame = {SUMD_HEADER_ID, static_cast<uint8_t>(failsafe ? SUMD_ID_FAILSAFE : SUMD_ID_SUMD), channels};
			frame.insert(frame.end(), data.begin(), data.begin() + channels * 2);
			uint16_t crc = 0;

			for (const uint8_t byte : frame) {
				crc = sumd_crc16(crc, byte);
			}

			frame.push_back(crc >> 8);
			frame.push_back(crc & 0xff);
			break;
		}

	case RcProtocol::Sbus:
	case RcProtocol::Dsm:
		frame = data;
		break;
	}

	return frame;
}

void parse(RcProtocol protocol, uint64_t now, Bytes &data, uint16_t max_channels)
{
	// Exactly as large as the parser is told, so that ASan notices a write past the end
	std::vector<uint16_t> values(max_channels);
	uint16_t num_values = 0;
	unsigned frame_drops = 0;
	bool flag = false;
	bool failsafe = false;

	switch (protocol) {
	case RcProtocol::Crsf:
		crsf_parse(now, data.data(), data.size(), values.data(), &num_values, max_channels);
		break;

	case RcProtocol::Ghst: {
			ghstLinkStatistics_t link_stats{};
			ghst_parse(now, data.data(), data.size(), values.data(), &link_stats, &num_values, max_channels);
			break;
		}

	case RcProtocol::Sbus:
		sbus_parse(now, data.data(), data.size(), values.data(), &num_values, &failsafe, &flag, &frame_drops, max_channels);
		break;

	case RcProtocol::Dsm: {
			int8_t rssi = 0;
			dsm_parse(now, data.data(), data.size(), values.data(), &num_values, &flag, &frame_drops, &rssi, max_channels);
			break;
		}

	case RcProtocol::St24:
	case RcProtocol::Sumd: {
			uint8_t rssi = 0;
			uint8_t count = 0;

			for (const uint8_t byte : data) {
				if (protocol == RcProtocol::St24) {
					st24_decode(byte, &rssi, &count, &num_values, values.data(), max_channels);

				} else {
					sumd_decode(byte, &rssi, &count, &num_values, values.data(), max_channels, &failsafe);
				}
			}

			break;
		}
	}

	EXPECT_LE(num_values, max_channels);
}

void ParsesAnyData(RcProtocol protocol, bool add_framing, size_t chunk_size, const std::vector<Bytes> &frames)
{
	// A case can end mid-frame. Start the next one with fresh decoder state and a fresh clock.
	rc_decode_buf = {};
	crsf_reset();
	ghst_reset();
	sbus_reset();
	dsm_proto_init();
	st24_reset();
	sumd_reset();

	uint64_t now = FRAME_INTERVAL_US;

	const bool dsm_format_known = add_framing && (protocol == RcProtocol::Dsm);
	const uint8_t dsm_format = (frames.empty() || frames[0].empty()) ? 0 : frames[0][0];
	const bool dsm_is_11_bit = dsm_format & 1;
	const unsigned dsm_num_channels = DSM_FRAME_CHANNELS + (dsm_format >> 1) % (DSM_MAX_CHANNEL_COUNT - DSM_FRAME_CHANNELS + 1);
	unsigned dsm_frame_index = 0;

	if (dsm_format_known) {
		for (; dsm_frame_index < DSM_FORMAT_FRAMES; ++dsm_frame_index) {
			Bytes frame = makeDsmFrame(dsm_is_11_bit, dsm_num_channels, dsm_frame_index);
			now += FRAME_INTERVAL_US;
			parse(protocol, now, frame, MAX_CHANNELS);
		}
	}

	for (const Bytes &data : frames) {
		Bytes frame = add_framing ? makeFrame(protocol, data) : data;
		now += FRAME_INTERVAL_US;

		if (dsm_format_known) {
			// Change a valid frame, since the parser starts over after most invalid ones
			frame = makeDsmFrame(dsm_is_11_bit, dsm_num_channels, dsm_frame_index++);

			for (size_t i = 0; i < std::min(frame.size(), data.size()); ++i) {
				frame[i] ^= data[i];
			}
		}

		for (size_t start = 0; start < frame.size(); start += chunk_size) {
			const size_t end = std::min(start + chunk_size, frame.size());
			Bytes chunk(frame.begin() + start, frame.begin() + end); // own allocation, for ASan to notice a read past the end
			parse(protocol, now, chunk, MAX_CHANNELS);
			now += CHUNK_INTERVAL_US;
		}
	}
}

} // namespace

FUZZ_TEST(RcParserFuzzTest, ParsesAnyData)
.WithDomains(fuzztest::ElementOf({RcProtocol::Crsf, RcProtocol::Ghst, RcProtocol::Sbus, RcProtocol::Dsm, RcProtocol::St24, RcProtocol::Sumd}),
	     fuzztest::Arbitrary<bool>(),
	     fuzztest::InRange<size_t>(1, 64),
	     fuzztest::Arbitrary<std::vector<Bytes>>());
