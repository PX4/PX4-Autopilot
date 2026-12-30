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

TEST(MavlinkFtpPacing, ClusteredTelemetry)
{
	MavlinkFtpPacing pacing;
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, true));

	// One FTP reply and three telemetry packets cost 472 bytes. The first
	// 120 ms pay for 240 bytes, leaving 232 bytes outstanding, over one packet.
	ASSERT_TRUE(pacing.try_send(start + 120_ms, 4 * packet, packet, datarate, share, true));
	ASSERT_TRUE(pacing.try_send(start + 240_ms, 5 * packet, packet, datarate, share, true));

	// Both reserved replies went out on time. The six packets already
	// sent cost 708 bytes, so borrowing at 300 ms (600 bytes) is too early.
	ASSERT_FALSE(pacing.try_send(start + 300_ms, 6 * packet, packet, datarate, share, true));
	EXPECT_TRUE(pacing.try_send(start + 355_ms, 6 * packet, packet, datarate, share, true));
}

TEST(MavlinkFtpPacing, SpareBandwidthRequiresPermission)
{
	MavlinkFtpPacing pacing;
	ASSERT_TRUE(pacing.try_send(start, 0, packet, datarate, share, true));
	EXPECT_FALSE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, false));
	EXPECT_TRUE(pacing.try_send(start + 60_ms, packet, packet, datarate, share, true));

	// A long pause cannot fund back-to-back replies.
	ASSERT_TRUE(pacing.try_send(start + 1000_ms, 2 * packet, packet, datarate, share, true));
	EXPECT_FALSE(pacing.try_send(start + 1001_ms, 3 * packet, packet, datarate, share, true));
}

TEST(MavlinkFtpPacing, CounterWrap)
{
	MavlinkFtpPacing pacing;
	// One FTP reply and 60 telemetry bytes across a counter wrap.
	ASSERT_TRUE(pacing.try_send(start, 0u - packet, packet, datarate, share, true));
	EXPECT_FALSE(pacing.try_send(start + 60_ms, 60, packet, datarate, share, true));
	EXPECT_TRUE(pacing.try_send(start + 90_ms, 60, packet, datarate, share, true));
}
} // namespace
