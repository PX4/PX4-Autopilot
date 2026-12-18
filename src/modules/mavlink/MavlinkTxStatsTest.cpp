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

#include "MavlinkTxStats.hpp"

#include <gtest/gtest.h>

TEST(MavlinkTxStats, CountsCompleteV1AndV2Frames)
{
	MavlinkTxStats stats(100);
	uint8_t frame[MAVLINK_MAX_PACKET_LEN] {};
	mavlink_message_t message{};
	message.magic = MAVLINK_STX_MAVLINK1;
	message.msgid = MAVLINK_MSG_ID_HEARTBEAT;
	message.len = MAVLINK_MSG_ID_HEARTBEAT_LEN;

	unsigned header_size = mavlink_header_to_send_buffer(frame, &message);
	const unsigned v1_size = header_size + message.len + MAVLINK_NUM_CHECKSUM_BYTES;
	stats.record(frame, v1_size);

	message.magic = MAVLINK_STX;
	header_size = mavlink_header_to_send_buffer(frame, &message);
	const unsigned v2_size = header_size + message.len + MAVLINK_NUM_CHECKSUM_BYTES;
	stats.record(frame, v2_size);
	stats.record(frame, v2_size - 1);

	stats.update(1000100);
	ASSERT_EQ(stats.latest().count, 1u);
	EXPECT_EQ(stats.latest().rows[0].id, MAVLINK_MSG_ID_HEARTBEAT);
	EXPECT_EQ(stats.latest().rows[0].counts.frames, 2u);
	EXPECT_EQ(stats.latest().rows[0].counts.bytes, v1_size + v2_size);
	EXPECT_EQ(stats.latest().start, 100u);
	EXPECT_EQ(stats.latest().duration, 1000000u);

	stats.update(2000100);
	EXPECT_EQ(stats.latest().start, 1000100u);
	EXPECT_EQ(stats.latest().rows[0].counts.frames, 0u);
	EXPECT_EQ(stats.latest().rows[0].counts.bytes, 0u);
}

TEST(MavlinkTxStats, CountsExtendedSignedFramesAndPreservesWideMessageIds)
{
	MavlinkTxStats stats(0);
	uint8_t frame[MAVLINK_MAX_PACKET_LEN] {};
	mavlink_message_t message{};
	message.magic = MAVLINK_STX;
	message.incompat_flags = MAVLINK_IFLAG_SYSID32 | MAVLINK_IFLAG_TARGET32 | MAVLINK_IFLAG_SIGNED;
	message.sysid = 0x12345678;
	message.target_sysid = 0x87654321;
	message.msgid = 0x123456;
	message.len = 3;

	const unsigned header_size = mavlink_header_to_send_buffer(frame, &message);
	ASSERT_GT(header_size, MAVLINK_NUM_HEADER_BYTES);

	const unsigned frame_size = header_size + message.len + MAVLINK_NUM_CHECKSUM_BYTES + MAVLINK_SIGNATURE_BLOCK_LEN;
	stats.record(frame, frame_size);
	stats.record(frame, frame_size - 1);
	stats.record(frame, MAVLINK_NUM_NON_PAYLOAD_BYTES);
	stats.update(1001234);

	ASSERT_EQ(stats.latest().count, 1u);
	EXPECT_EQ(stats.latest().rows[0].id, 0x123456u);
	EXPECT_EQ(stats.latest().rows[0].counts.frames, 1u);
	EXPECT_EQ(stats.latest().rows[0].counts.bytes, frame_size);
	EXPECT_EQ(stats.latest().duration, 1001234u);
}

TEST(MavlinkTxStats, FullTableCountsExtraIdsInOther)
{
	MavlinkTxStats stats(0);
	uint8_t frame[MAVLINK_MAX_PACKET_LEN] {};
	mavlink_message_t message{};
	message.magic = MAVLINK_STX;

	for (unsigned id = 0; id <= MavlinkTxStats::MAX_IDS; ++id) {
		message.msgid = id;
		const unsigned header_size = mavlink_header_to_send_buffer(frame, &message);
		stats.record(frame, header_size + MAVLINK_NUM_CHECKSUM_BYTES);
	}

	stats.update(1000000);
	EXPECT_EQ(stats.latest().count, MavlinkTxStats::MAX_IDS);
	EXPECT_EQ(stats.latest().other.frames, 1u);
	EXPECT_EQ(stats.latest().other.bytes, MAVLINK_NUM_NON_PAYLOAD_BYTES);
}
