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

#include <memory>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mavlink_main.h"

static void capture_efi_status(const mavlink_efi_status_t *)
{
}

#define mavlink_msg_efi_status_send_struct(channel, msg) capture_efi_status(msg)
#include "streams/EFI_STATUS.hpp"
#undef mavlink_msg_efi_status_send_struct

TEST(MavlinkEfiStatusTest, GetSizeUsesPayloadLengthWhenAdvertised)
{
	std::unique_ptr<MavlinkStream> stream{MavlinkStreamEfiStatus::new_instance(nullptr)};
	ASSERT_NE(stream, nullptr);

	EXPECT_EQ(stream->get_id(), MAVLINK_MSG_ID_EFI_STATUS);
	EXPECT_EQ(stream->get_size(), 0U);

	uORB::Publication<internal_combustion_engine_status_s> efi_pub{ORB_ID(internal_combustion_engine_status)};
	internal_combustion_engine_status_s status{};
	status.timestamp = hrt_absolute_time();
	ASSERT_TRUE(efi_pub.publish(status));

	EXPECT_EQ(stream->get_size(), static_cast<unsigned>(MAVLINK_MSG_ID_EFI_STATUS_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES));
}
