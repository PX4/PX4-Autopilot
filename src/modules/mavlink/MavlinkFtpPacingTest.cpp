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

#include "mavlink_ftp_pacing.h"

#include <drivers/drv_hrt.h>
#include <gtest/gtest.h>

using namespace time_literals;

namespace
{
constexpr unsigned packet = 118; // One full SiK packet, including MAVLink framing.
constexpr float datarate = 2000.f;
constexpr float share = 0.5f;
constexpr hrt_abstime start = 1_s;
constexpr hrt_abstime previous_report = start - 900_ms;

TEST(MavlinkFtpPacing, ClusteredTelemetry)
{
	MavlinkFtpPacing pacing{packet};
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, previous_report));

	// One FTP reply and three telemetry packets cost 472 bytes. The first
	// 120 ms pay for 240 bytes, leaving 232 bytes outstanding, over one packet.
	ASSERT_TRUE(pacing.try_send(start + 120_ms, 4 * packet, packet, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 240_ms, 5 * packet, packet, datarate, share, previous_report));

	// Both reserved replies went out on time. The six packets already
	// sent cost 708 bytes, so borrowing at 300 ms (600 bytes) is too early.
	ASSERT_FALSE(pacing.try_send(start + 300_ms, 6 * packet, packet, datarate, share, previous_report));
	EXPECT_TRUE(pacing.try_send(start + 355_ms, 6 * packet, packet, datarate, share, previous_report));
}

TEST(MavlinkFtpPacing, SpareBandwidthRequiresPermission)
{
	MavlinkFtpPacing pacing{packet};
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, previous_report));
	EXPECT_FALSE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, 0));
	EXPECT_TRUE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, previous_report));

	// A long pause cannot fund back-to-back replies.
	ASSERT_TRUE(pacing.try_send(start + 1000_ms, 2 * packet, packet, datarate, share, start));
	EXPECT_FALSE(pacing.try_send(start + 1001_ms, 3 * packet, packet, datarate, share, start));
}

TEST(MavlinkFtpPacing, CounterWrap)
{
	MavlinkFtpPacing pacing{packet};
	// One FTP reply and 60 telemetry bytes across a counter wrap.
	ASSERT_TRUE(pacing.try_send(start, 0u - packet, packet, datarate, share, previous_report));
	EXPECT_FALSE(pacing.try_send(start + 60_ms, 60, packet, datarate, share, previous_report));
	EXPECT_TRUE(pacing.try_send(start + 90_ms, 60, packet, datarate, share, previous_report));
}

TEST(MavlinkFtpPacing, CapacityDropsBetweenReports)
{
	MavlinkFtpPacing pacing{packet};
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, start));

	// The radio slows to the reserved rate just after reporting spare capacity.
	// Polling the same report must not make the whole allowance available
	// before one second has passed.
	unsigned sent = packet;

	for (unsigned ms = 10; ms < 1000; ms += 10) {
		if (pacing.try_send(start + ms * 1_ms, sent, packet, datarate, share, start)) {
			sent += packet;
		}

		// At 1000 B/s the radio drains one byte per millisecond.
		const unsigned allowance = packet * ms / 1000;
		ASSERT_LE(sent, packet + ms + allowance) << ms;
	}

	// With a 10 ms poll interval, stock sends nine packets in this window.
	EXPECT_GT(sent, 9 * packet);
}

TEST(MavlinkFtpPacing, BorrowOnlyTheShortfall)
{
	MavlinkFtpPacing pacing{packet};
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, previous_report));

	// Two 60 ms intervals borrow 58 bytes each, leaving two of 118 bytes.
	ASSERT_TRUE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 120_ms, 2 * packet, packet, datarate, share, previous_report));
	EXPECT_FALSE(pacing.try_send(start + 180_ms, 3 * packet, packet, datarate, share, previous_report));
	EXPECT_FALSE(pacing.try_send(start + 235_ms, 3 * packet, packet, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 236_ms, 3 * packet, packet, datarate, share, previous_report));

	// Spending the allowance never delays a reserved reply.
	EXPECT_FALSE(pacing.try_send(start + 353_ms, 4 * packet, packet, datarate, share, previous_report));
	EXPECT_TRUE(pacing.try_send(start + 354_ms, 4 * packet, packet, datarate, share, previous_report));
}

TEST(MavlinkFtpPacing, FreshReportReplacesAllowance)
{
	MavlinkFtpPacing pacing{packet};
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, previous_report));

	// A new report starts at zero. The previous report had enough left
	// to cover another 58 bytes, but 20 ms of new feedback only earns 2.36.
	const hrt_abstime report = start + 100_ms;
	EXPECT_FALSE(pacing.try_send(start + 120_ms, 2 * packet, packet, datarate, share, report));

	// At 70 ms the allowance covers an 8-byte shortfall. At 170 ms it
	// covers 20 bytes in total, including the 8 already spent.
	ASSERT_TRUE(pacing.try_send(start + 170_ms, 2 * packet, packet, datarate, share, report));
	EXPECT_FALSE(pacing.try_send(start + 270_ms, 3 * packet, packet, datarate, share, 0));
	EXPECT_FALSE(pacing.try_send(start + 270_ms, 3 * packet, packet, datarate, share, report));
	EXPECT_TRUE(pacing.try_send(start + 276_ms, 3 * packet, packet, datarate, share, report));
}

TEST(MavlinkFtpPacing, HalfAllowanceAtHalfASecond)
{
	// After 59 ms the link can send a full packet, but the reserved
	// share covers only 59 bytes. The other 59 need half a second.
	for (const hrt_abstime age : {499_ms, 500_ms}) {
		MavlinkFtpPacing pacing{packet};
		const hrt_abstime report = start + 59_ms - age;
		ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, report));
		EXPECT_EQ(pacing.try_send(start + 59_ms, packet, packet, datarate, share, report), age == 500_ms);
	}
}

TEST(MavlinkFtpPacing, ShortRepliesShareTheSameByteLimit)
{
	MavlinkFtpPacing pacing{packet};
	constexpr unsigned small = 80;

	// Each 40 ms interval borrows 40 bytes. The third early reply must
	// wait two more milliseconds to fit the remaining 38 bytes.
	ASSERT_TRUE(pacing.try_send(start, 0, small, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 40_ms, small, small, datarate, share, previous_report));
	ASSERT_TRUE(pacing.try_send(start + 80_ms, 2 * small, small, datarate, share, previous_report));
	EXPECT_FALSE(pacing.try_send(start + 120_ms, 3 * small, small, datarate, share, previous_report));
	EXPECT_TRUE(pacing.try_send(start + 122_ms, 3 * small, small, datarate, share, previous_report));
}
} // namespace
