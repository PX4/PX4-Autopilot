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

// to run: make tests TESTFILTER=MavlinkComponentMetadata

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <crc32.h>
#include <mavlink.h>

#include "mavlink_stream.h"

// Capture the outgoing structs without starting a MAVLink task or opening a socket.
class Mavlink
{
public:
	mavlink_channel_t get_channel() const { return MAVLINK_COMM_0; }
};

MavlinkStream::MavlinkStream(Mavlink *mavlink) : _mavlink(mavlink) {}

static mavlink_component_metadata_t sent_metadata;
static mavlink_component_information_t sent_information;

static void mavlink_msg_component_metadata_send_struct(mavlink_channel_t, const mavlink_component_metadata_t *msg)
{
	sent_metadata = *msg;
}

static void mavlink_msg_component_information_send_struct(mavlink_channel_t,
		const mavlink_component_information_t *msg)
{
	sent_information = *msg;
}

#include "streams/COMPONENT_METADATA.hpp"
#include "streams/COMPONENT_INFORMATION.hpp"

// CRC32 of the file a ground station downloads from the URI, taken from the build directory.
static void expect_crc_of_file(const std::string &uri, uint32_t file_crc)
{
	const std::string prefix = "mftp://etc/extras/";
	ASSERT_EQ(uri.compare(0, prefix.size(), prefix), 0) << uri;

	const std::string path = std::string(COMPONENT_METADATA_DIR "/") + uri.substr(prefix.size());
	std::ifstream file(path, std::ios::binary);
	const std::vector<char> content{std::istreambuf_iterator<char>(file), {}};
	ASSERT_FALSE(content.empty()) << path;

	EXPECT_EQ(file_crc, crc32part(reinterpret_cast<const uint8_t *>(content.data()), content.size(), 0)) << path;
}

TEST(MavlinkComponentMetadataTest, MetadataCrcIsOfTheFileAtTheUri)
{
	Mavlink transport;
	const std::unique_ptr<MavlinkStream> stream{MavlinkStreamComponentMetadata::new_instance(&transport)};
	ASSERT_TRUE(stream->request_message());
	expect_crc_of_file(sent_metadata.uri, sent_metadata.file_crc);
}

TEST(MavlinkComponentMetadataTest, InformationCrcIsOfTheFileAtTheUri)
{
	Mavlink transport;
	const std::unique_ptr<MavlinkStream> stream{MavlinkStreamComponentInformation::new_instance(&transport)};
	ASSERT_TRUE(stream->request_message());
	expect_crc_of_file(sent_information.general_metadata_uri, sent_information.general_metadata_file_crc);
}
