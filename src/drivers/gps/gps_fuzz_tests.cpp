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
 * @file gps_fuzz_tests.cpp
 *
 * Feeds arbitrary data to the GPS protocol parsers, as it is or in messages of the types that they
 * handle. Memory errors are found by AddressSanitizer, which is enabled in fuzzing mode.
 *
 * Compiled with -fno-access-control: the UBX parser ignores most messages until the receiver is
 * configured, and RTCM parsing is only enabled by configure(), which needs a responding receiver.
 *
 * SBF is not covered here, since the septentrio driver has its own parser and fuzz tests.
 */

#include <gtest/gtest.h>
#include <fuzztest/fuzztest.h>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "devices/src/ashtech.h"
#include "devices/src/crc.h"
#include "devices/src/emlid_reach.h"
#include "devices/src/femtomes.h"
#include "devices/src/mtk.h"
#include "devices/src/nmea.h"
#include "devices/src/rtcm.h"
#include "devices/src/ubx.h"

namespace
{

using Bytes = std::vector<uint8_t>;

struct Message {
	bool known; // Use a message type that the parser handles, with the right length or number of fields
	uint16_t id; // Selects the type and the number of blocks if known, otherwise the ID for the protocols that have one
	Bytes data;
};

using OutputMode = GPSHelper::OutputMode;

enum class GpsProtocol {
	Ubx,
	Nmea,
	Unicore, // handled by the NMEA driver
	Ashtech,
	Femtomes,
	Mtk,
	EmlidReach
};

void append(Bytes &out, const Bytes &data)
{
	out.insert(out.end(), data.begin(), data.end());
}

void append(Bytes &out, const char *text)
{
	out.insert(out.end(), text, text + strlen(text));
}

void appendU16(Bytes &out, uint16_t value)
{
	out.push_back(value & 0xff);
	out.push_back(value >> 8);
}

// 8-bit Fletcher checksum of everything from start on
void appendFletcher(Bytes &out, size_t start)
{
	uint8_t a = 0;
	uint8_t b = 0;

	for (size_t i = start; i < out.size(); ++i) {
		a += out[i];
		b += a;
	}

	out.push_back(a);
	out.push_back(b);
}

struct KnownMessage {
	uint16_t id;
	size_t length;
	size_t repeated_length{0}; // for messages with a variable number of blocks
};

constexpr KnownMessage UBX_MESSAGES[] {
	{UBX_MSG_NAV_PVT, UBX_PAYLOAD_RX_NAV_PVT_SIZE_UBX7},
	{UBX_MSG_NAV_PVT, UBX_PAYLOAD_RX_NAV_PVT_SIZE_UBX8},
	{UBX_MSG_NAV_POSLLH, sizeof(ubx_payload_rx_nav_posllh_t)},
	{UBX_MSG_NAV_SOL, sizeof(ubx_payload_rx_nav_sol_t)},
	{UBX_MSG_NAV_STATUS, sizeof(ubx_payload_rx_nav_status_t)},
	{UBX_MSG_NAV_DOP, sizeof(ubx_payload_rx_nav_dop_t)},
	{UBX_MSG_NAV_RELPOSNED, sizeof(ubx_payload_rx_nav_relposned_t)},
	{UBX_MSG_NAV_DAHEADING, sizeof(ubx_payload_rx_nav_daheading_t)},
	{UBX_MSG_NAV_HPPOSLLH, sizeof(ubx_payload_rx_nav_hpposllh_t)},
	{UBX_MSG_NAV_TIMEUTC, sizeof(ubx_payload_rx_nav_timeutc_t)},
	{UBX_MSG_NAV_SAT, sizeof(ubx_payload_rx_nav_sat_part1_t), sizeof(ubx_payload_rx_nav_sat_part2_t)},
	{UBX_MSG_NAV_SVINFO, sizeof(ubx_payload_rx_nav_svinfo_part1_t), sizeof(ubx_payload_rx_nav_svinfo_part2_t)},
	{UBX_MSG_NAV_SVIN, sizeof(ubx_payload_rx_nav_svin_t)},
	{UBX_MSG_NAV_VELNED, sizeof(ubx_payload_rx_nav_velned_t)},
	{UBX_MSG_MON_VER, sizeof(ubx_payload_rx_mon_ver_part1_t), sizeof(ubx_payload_rx_mon_ver_part2_t)},
	{UBX_MSG_MON_HW, sizeof(ubx_payload_rx_mon_hw_ubx6_t)},
	{UBX_MSG_MON_HW, sizeof(ubx_payload_rx_mon_hw_ubx7_t)},
	{UBX_MSG_MON_RF, 4, sizeof(ubx_payload_rx_mon_rf_t::ubx_payload_rx_mon_rf_block_t)},
	{UBX_MSG_SEC_SIG, 4, 4},
	{UBX_MSG_RXM_RTCM, sizeof(ubx_payload_rx_rxm_rtcm_t)},
	{UBX_MSG_RXM_COR, sizeof(ubx_payload_rx_rxm_cor_t)},
	{UBX_MSG_ACK_ACK, sizeof(ubx_payload_rx_ack_ack_t)},
	{UBX_MSG_ACK_NAK, sizeof(ubx_payload_rx_ack_nak_t)},
	{UBX_MSG_INF_WARNING, 0, 1},
};

constexpr KnownMessage FEMTOMES_MESSAGES[] {
	{8001, sizeof(femto_uav_gps_t)}, // UAVGPS
	{8017, 200}, // UAVSTATUS, cut off to fit into the 256 bytes that the parser accepts
};

constexpr KnownMessage EMLID_REACH_MESSAGES[] {
	{1, sizeof(erb_version_t)},
	{2, sizeof(erb_geodic_position_t)},
	{3, sizeof(erb_navigation_status_t)},
	{4, sizeof(erb_dop_t)},
	{5, sizeof(erb_ned_velocity_t)},
};

struct KnownSentence {
	const char *start;
	size_t num_fields; // after start
};

constexpr KnownSentence NMEA_SENTENCES[] {
	{"GPZDA", 6}, {"GNGLL", 7}, {"GPGGA", 14}, {"GNGNS", 12}, {"GNRMC", 12}, {"GPGST", 8}, {"GPGSA", 17}, {"GPGSV", 19},
	{"GLGSV", 19}, {"GAGSV", 19}, {"GBGSV", 19}, {"BDGSV", 19}, {"GPVTG", 9},
};

constexpr KnownSentence ASHTECH_SENTENCES[] {
	{"GPZDA", 6}, {"GPGGA", 14}, {"GPGST", 8}, {"GPGSV", 19}, {"PASHR,POS", 17}, {"PASHR,NAK", 1}, {"PASHR,ACK", 1},
	{"PASHR,PRT", 2}, {"PASHR,RID,MB2", 1}, {"PASHR,RECEIPT", 3},
};

constexpr KnownSentence UNICORE_SENTENCES[] {
	{"UNIHEADINGA,89,GPS;SOL_COMPUTED", 17}, {"AGRICA,68,GPS;GNSS", 60},
};

// Repeat the data up to the given length, so that a short input can fill a long message
Bytes fill(const Bytes &data, size_t length)
{
	Bytes out(length);

	for (size_t i = 0; i < length && !data.empty(); ++i) {
		out[i] = data[i % data.size()];
	}

	return out;
}

// Every two bytes of the data select the content of one field
Bytes makeSentence(const KnownSentence &sentence, const Bytes &data)
{
	const Bytes values = fill(data, sentence.num_fields * 2);
	std::string out{sentence.start};

	for (size_t i = 0; i < values.size(); i += 2) {
		const unsigned value = values[i + 1];
		char field[24] {};

		switch (values[i] % 8) {
		case 0: // empty
			break;

		case 1:
			field[0] = 'A' + value % 26;
			break;

		case 2: // small number, the most likely one to be a valid count or index
		case 3:
			snprintf(field, sizeof(field), "%u", value);
			break;

		case 4: // large number, up to more than 32 bits
			snprintf(field, sizeof(field), "%u%08u", value, value * 65537);
			break;

		case 5:
			snprintf(field, sizeof(field), "-%u.%u", value, value);
			break;

		case 6: // latitude or longitude
			snprintf(field, sizeof(field), "%u.%05u", value * 71, value * 390);
			break;

		case 7: // time or date
			snprintf(field, sizeof(field), "%02u%02u%02u.%02u", value % 24, value % 60, value % 61, value % 100);
			break;
		}

		out += ',';
		out += field;
	}

	return Bytes(out.begin(), out.end());
}

template<typename T, size_t N>
const T &select(const T(&table)[N], uint16_t selector)
{
	return table[(selector >> 8) % N];
}

// Wrap the payload in a message with a valid checksum, which the fuzzer would rarely find
Bytes makeMessage(GpsProtocol protocol, uint16_t id, Bytes payload)
{
	Bytes out;
	char checksum_text[16] {};

	switch (protocol) {
	case GpsProtocol::Ubx:
		out = {0xb5, 0x62};
		appendU16(out, id);
		appendU16(out, payload.size());
		append(out, payload);
		appendFletcher(out, 2);
		break;

	case GpsProtocol::EmlidReach:
		out = {'E', 'R', static_cast<uint8_t>(id)};
		appendU16(out, payload.size());
		append(out, payload);
		appendFletcher(out, 2);
		break;

	case GpsProtocol::Mtk:
		payload = fill(payload, sizeof(gps_mtk_packet_t) - 2);
		out = {static_cast<uint8_t>((id & 1) ? MTK_SYNC1_V19 : MTK_SYNC1_V16), MTK_SYNC2};
		append(out, payload);
		appendFletcher(out, 2);
		break;

	case GpsProtocol::Femtomes: {
			femto_msg_header_t header{};
			header.preamble[0] = 0xaa;
			header.preamble[1] = 0x44;
			header.preamble[2] = 0x12;
			header.headerlength = sizeof(header);
			header.messageid = id;
			header.messagelength = payload.size();
			out.resize(sizeof(header));
			memcpy(out.data(), &header, sizeof(header));
			append(out, payload);
			const uint32_t crc = calculateCRC32(out.size(), out.data(), 0);
			appendU16(out, crc & 0xffff);
			appendU16(out, crc >> 16);
			break;
		}

	case GpsProtocol::Unicore:
		snprintf(checksum_text, sizeof(checksum_text), "*%08x\r\n",
			 static_cast<unsigned>(calculateCRC32(payload.size(), payload.data(), 0)));
		out = {'#'};
		append(out, payload);
		append(out, checksum_text);
		break;

	case GpsProtocol::Nmea:
	case GpsProtocol::Ashtech: {
			uint8_t checksum = 0;

			for (const uint8_t byte : payload) {
				checksum ^= byte;
			}

			snprintf(checksum_text, sizeof(checksum_text), "*%02X\r\n", checksum);
			out = {'$'};
			append(out, payload);
			append(out, checksum_text);
			break;
		}
	}

	return out;
}

Bytes makeKnownMessage(GpsProtocol protocol, uint16_t selector, const Bytes &data)
{
	const auto binary = [&](const KnownMessage & message) {
		const size_t num_blocks = selector & 0xff;
		return makeMessage(protocol, message.id, fill(data, message.length + num_blocks * message.repeated_length));
	};

	switch (protocol) {
	case GpsProtocol::Ubx:
		return binary(select(UBX_MESSAGES, selector));

	case GpsProtocol::EmlidReach:
		return binary(select(EMLID_REACH_MESSAGES, selector));

	case GpsProtocol::Femtomes:
		if (selector & 1) { // used in RTCM mode
			return makeMessage(GpsProtocol::Nmea, 0, makeSentence({"GPGGA", 14}, data));
		}

		return binary(select(FEMTOMES_MESSAGES, selector));

	case GpsProtocol::Nmea:
		return makeMessage(protocol, 0, makeSentence(select(NMEA_SENTENCES, selector), data));

	case GpsProtocol::Unicore:
		return makeMessage(protocol, 0, makeSentence(select(UNICORE_SENTENCES, selector), data));

	case GpsProtocol::Ashtech:
		return makeMessage(protocol, 0, makeSentence(select(ASHTECH_SENTENCES, selector), data));

	case GpsProtocol::Mtk: // only has one message
		return makeMessage(protocol, selector, data);
	}

	return {};
}

struct Receiver {
	const Bytes &data;
	size_t chunk_size;
	GPSHelper *driver{nullptr};
	size_t position{0};
};

int callback(GPSCallbackType type, void *buf, int length, void *user)
{
	Receiver &receiver = *static_cast<Receiver *>(user);

	switch (type) {
	case GPSCallbackType::readDeviceData: {
			const size_t count = std::min({static_cast<size_t>(length), receiver.chunk_size, receiver.data.size() - receiver.position});

			if (count == 0) {
				receiver.driver->abort(); // or it would wait for more data
				return -1;
			}

			memcpy(buf, receiver.data.data() + receiver.position, count);
			receiver.position += count;
			return count;
		}

	case GPSCallbackType::writeDeviceData:
		return length;

	case GPSCallbackType::gotRTCMMessage: {
			const uint8_t *message = static_cast<const uint8_t *>(buf);
			const Bytes copy(message, message + length); // for ASan to check the length
			return 0;
		}

	default:
		return 0;
	}
}

// Same as what configure() does
template<typename Driver>
std::unique_ptr<GPSHelper> withOutputMode(std::unique_ptr<Driver> driver, OutputMode output_mode)
{
	driver->_output_mode = output_mode;

	if (output_mode != OutputMode::GPS) {
		driver->_rtcm_parsing = new RTCMParsing(); // deleted by the driver
	}

	return driver;
}

std::unique_ptr<GPSHelper> makeDriver(GpsProtocol protocol, OutputMode output_mode, bool configured, bool use_nav_pvt, Receiver &receiver,
				      sensor_gnss_s &gnss, satellite_info_s &satellites)
{
	switch (protocol) {
	case GpsProtocol::Ubx: {
			auto driver = std::make_unique<GPSDriverUBX>(GPSHelper::Interface::UART, callback, &receiver, &gnss, &satellites,
					GPSDriverUBX::Settings{});
			driver->_configured = configured;
			driver->_use_nav_pvt = use_nav_pvt;
			return withOutputMode(std::move(driver), output_mode);
		}

	case GpsProtocol::Nmea:
	case GpsProtocol::Unicore:
		return withOutputMode(std::make_unique<GPSDriverNMEA>(callback, &receiver, &gnss, &satellites), output_mode);

	case GpsProtocol::Ashtech:
		return withOutputMode(std::make_unique<GPSDriverAshtech>(callback, &receiver, &gnss, &satellites), output_mode);

	case GpsProtocol::Femtomes:
		return withOutputMode(std::make_unique<GPSDriverFemto>(callback, &receiver, &gnss, &satellites), output_mode);

	case GpsProtocol::Mtk:
		return std::make_unique<GPSDriverMTK>(callback, &receiver, &gnss);

	case GpsProtocol::EmlidReach: {
			auto driver = std::make_unique<GPSDriverEmlidReach>(callback, &receiver, &gnss, &satellites);
			driver->_erb_decode_state = GPSDriverEmlidReach::ERB_State::init; // only initialized by configure()
			return driver;
		}
	}

	return nullptr;
}

class GpsParserFuzzTest
{
public:
	// The drivers log text they receive. Discard stdout, or fuzzing prints thousands of lines per second.
	// FuzzTest and ASan report to stderr.
	GpsParserFuzzTest()
	{
		fflush(stdout);
		_stdout_fd = dup(STDOUT_FILENO);
		const int null_fd = open("/dev/null", O_WRONLY);

		if (null_fd >= 0) {
			dup2(null_fd, STDOUT_FILENO);
			close(null_fd);
		}
	}

	~GpsParserFuzzTest()
	{
		fflush(stdout);

		if (_stdout_fd >= 0) {
			dup2(_stdout_fd, STDOUT_FILENO);
			close(_stdout_fd);
		}
	}

	void ParsesAnyData(GpsProtocol protocol, OutputMode output_mode, bool ubx_configured, bool ubx_use_nav_pvt, bool add_framing,
			   size_t chunk_size,
			   const std::vector<Message> &messages);

private:
	int _stdout_fd{-1};
};

void GpsParserFuzzTest::ParsesAnyData(GpsProtocol protocol, OutputMode output_mode, bool ubx_configured, bool ubx_use_nav_pvt,
				      bool add_framing, size_t chunk_size,
				      const std::vector<Message> &messages)
{
	Bytes data;

	for (const Message &message : messages) {
		if (!add_framing) {
			append(data, message.data);

		} else if (message.known) {
			append(data, makeKnownMessage(protocol, message.id, message.data));

		} else {
			append(data, makeMessage(protocol, message.id, message.data));
		}
	}

	Receiver receiver{data, chunk_size};
	// On the heap, for ASan to notice an access past the end
	const auto gnss = std::make_unique<sensor_gnss_s>();
	const auto satellites = std::make_unique<satellite_info_s>();
	const std::unique_ptr<GPSHelper> driver = makeDriver(protocol, output_mode, ubx_configured, ubx_use_nav_pvt, receiver, *gnss, *satellites);
	receiver.driver = driver.get();

	// UBX prints a warning when a read fails. Without a timeout it returns after each read instead.
	const unsigned timeout_ms = (protocol == GpsProtocol::Ubx) ? 0 : 1000;

	while (receiver.position < data.size()) {
		driver->receive(timeout_ms);
	}
}

} // namespace

FUZZ_TEST_F(GpsParserFuzzTest, ParsesAnyData)
.WithDomains(fuzztest::ElementOf({GpsProtocol::Ubx, GpsProtocol::Nmea, GpsProtocol::Unicore, GpsProtocol::Ashtech, GpsProtocol::Femtomes, GpsProtocol::Mtk, GpsProtocol::EmlidReach}),
	     fuzztest::ElementOf({OutputMode::GPS, OutputMode::GPSAndRTCM, OutputMode::RTCM}),
	     fuzztest::Arbitrary<bool>(),
	     fuzztest::Arbitrary<bool>(),
	     fuzztest::Arbitrary<bool>(),
	     fuzztest::InRange<size_t>(1, GPS_READ_BUFFER_SIZE),
	     fuzztest::Arbitrary<std::vector<Message>>());
