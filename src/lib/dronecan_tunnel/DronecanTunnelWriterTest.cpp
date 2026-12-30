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

#include "DronecanTunnelWriter.hpp"

#include <uORB/Subscription.hpp>

#include <algorithm>
#include <vector>

// to run: make tests TESTFILTER=DronecanTunnelWriter

class DronecanTunnelWriterTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// a subscription made after the first publication starts at the latest message, so subscribe up front
		_pub.advertise();
		ASSERT_TRUE(_sub.subscribe());

		// drop what earlier tests left in the queue
		dronecan_tunnel_s msg;

		while (_sub.update(&msg)) {}
	}

	// everything published since SetUp(), checking that only the last message is short
	std::vector<uint8_t> receive(uint8_t protocol, uint8_t channel_id, unsigned *messages)
	{
		std::vector<uint8_t> bytes;
		dronecan_tunnel_s msg;
		*messages = 0;
		bool short_seen = false;

		while (_sub.update(&msg)) {
			EXPECT_FALSE(short_seen);
			EXPECT_EQ(msg.protocol, protocol);
			EXPECT_EQ(msg.channel_id, channel_id);
			EXPECT_GT(msg.len, 0);
			EXPECT_LE(msg.len, DronecanTunnelWriter::kChunkSize);
			short_seen = msg.len < DronecanTunnelWriter::kChunkSize;
			bytes.insert(bytes.end(), msg.data, msg.data + msg.len);
			(*messages)++;
		}

		return bytes;
	}

	static std::vector<uint8_t> pattern(size_t len)
	{
		std::vector<uint8_t> bytes(len);

		for (size_t i = 0; i < len; i++) {
			bytes[i] = static_cast<uint8_t>(i * 7 + 3);
		}

		return bytes;
	}

	uORB::Publication<dronecan_tunnel_s> _pub{ORB_ID(dronecan_tunnel_tx)};
	uORB::Subscription _sub{ORB_ID(dronecan_tunnel_tx)};
};

TEST_F(DronecanTunnelWriterTest, FullChunksGoOutOnWrite)
{
	DronecanTunnelWriter writer(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 1);
	const std::vector<uint8_t> in = pattern(3 * DronecanTunnelWriter::kChunkSize);
	writer.write(in.data(), in.size());

	unsigned messages = 0;
	EXPECT_EQ(receive(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 1, &messages), in);
	EXPECT_EQ(messages, 3u);
}

TEST_F(DronecanTunnelWriterTest, RemainderWaitsForFlush)
{
	DronecanTunnelWriter writer(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 0);
	const std::vector<uint8_t> in = pattern(DronecanTunnelWriter::kChunkSize + 10);
	writer.write(in.data(), in.size());

	unsigned messages = 0;
	EXPECT_EQ(receive(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 0, &messages).size(), DronecanTunnelWriter::kChunkSize);
	EXPECT_EQ(messages, 1u);

	writer.flush();
	const std::vector<uint8_t> rest = receive(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 0, &messages);
	EXPECT_EQ(messages, 1u);
	EXPECT_EQ(rest, std::vector<uint8_t>(in.begin() + DronecanTunnelWriter::kChunkSize, in.end()));

	// nothing pending, nothing sent
	writer.flush();
	EXPECT_FALSE(_sub.updated());
}

TEST_F(DronecanTunnelWriterTest, OddWritesKeepTheStreamIntact)
{
	DronecanTunnelWriter writer(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 0);
	const std::vector<uint8_t> in = pattern(1000);
	const size_t sizes[] = {1, 7, 58, 59, 60, 118, 3, 200};
	size_t pos = 0;

	for (size_t i = 0; pos < in.size(); i++) {
		const size_t n = std::min(sizes[i % (sizeof(sizes) / sizeof(sizes[0]))], in.size() - pos);
		writer.write(&in[pos], n);
		pos += n;
	}

	writer.flush();

	unsigned messages = 0;
	EXPECT_EQ(receive(dronecan_tunnel_s::PROTOCOL_GPS_GENERIC, 0, &messages), in);
	EXPECT_EQ(messages, (in.size() + DronecanTunnelWriter::kChunkSize - 1) / DronecanTunnelWriter::kChunkSize);
}
