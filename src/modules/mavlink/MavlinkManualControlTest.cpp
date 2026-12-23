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

#include <cmath>
#include <cstdint>

#include <uORB/Subscription.hpp>
#include <uORB/topics/manual_control_setpoint.h>

#include "mavlink_main.h"
#include "mavlink_mission.h"
#include "mavlink_receiver.h"

class MavlinkManualControlTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		// Skip the one-time dataman load in the constructor: no dataman runs here.
		MavlinkMissionManager::_dataman_init = true;

		// Normally created by Mavlink::start(); the Mavlink constructor needs it.
		if (!Mavlink::_event_buffer) {
			Mavlink::_event_buffer = new events::EventBuffer();
			ASSERT_EQ(Mavlink::_event_buffer->init(), 0);
		}

		_mavlink = new Mavlink();
	}

	static void TearDownTestSuite()
	{
		delete _mavlink;
		_mavlink = nullptr;
		delete Mavlink::_event_buffer;
		Mavlink::_event_buffer = nullptr;
	}

	void SetUp() override
	{
		// Drain any leftover publication from a previous test.
		manual_control_setpoint_s dummy{};
		_manual_control_input_sub.update(&dummy);
	}

	bool sendManualControl(const mavlink_manual_control_t &mc, manual_control_setpoint_s &out)
	{
		mavlink_message_t msg{};
		mavlink_msg_manual_control_encode(255, 190, &msg, &mc);
		_mavlink->_receiver.handle_message_manual_control(&msg);
		return _manual_control_input_sub.update(&out);
	}

	static mavlink_manual_control_t makeValidNeutral()
	{
		mavlink_manual_control_t mc{};
		mc.target = 0;
		mc.x = 0;    // neutral pitch
		mc.y = 0;    // neutral roll
		mc.z = 500;  // mid-stick throttle (0.0 in [-1, 1])
		mc.r = 0;    // neutral yaw
		return mc;
	}

	static Mavlink *_mavlink;
	uORB::Subscription _manual_control_input_sub{ORB_ID(manual_control_input)};
};

Mavlink *MavlinkManualControlTest::_mavlink = nullptr;

TEST_F(MavlinkManualControlTest, ValidNeutralInput)
{
	const mavlink_manual_control_t mc = makeValidNeutral();
	manual_control_setpoint_s out{};
	ASSERT_TRUE(sendManualControl(mc, out));

	EXPECT_TRUE(out.valid);
	EXPECT_FLOAT_EQ(out.pitch, 0.f);
	EXPECT_FLOAT_EQ(out.roll, 0.f);
	EXPECT_FLOAT_EQ(out.throttle, 0.f);
	EXPECT_FLOAT_EQ(out.yaw, 0.f);
	EXPECT_TRUE(std::isnan(out.flaps));
	EXPECT_TRUE(std::isnan(out.aux1));
	EXPECT_TRUE(std::isnan(out.aux2));
	EXPECT_TRUE(std::isnan(out.aux3));
	EXPECT_TRUE(std::isnan(out.aux4));
	EXPECT_TRUE(std::isnan(out.aux5));
	EXPECT_TRUE(std::isnan(out.aux6));
}

TEST_F(MavlinkManualControlTest, UnavailablePrimaryAxesAreNanAndInvalid)
{
	// Each primary axis marked unavailable with INT16_MAX must be NaN and mark the setpoint invalid.
	{
		mavlink_manual_control_t mc = makeValidNeutral();
		mc.x = INT16_MAX;
		manual_control_setpoint_s out{};
		ASSERT_TRUE(sendManualControl(mc, out));
		EXPECT_FALSE(out.valid);
		EXPECT_TRUE(std::isnan(out.pitch));
		EXPECT_FLOAT_EQ(out.roll, 0.f);
		EXPECT_FLOAT_EQ(out.throttle, 0.f);
		EXPECT_FLOAT_EQ(out.yaw, 0.f);
	}

	{
		mavlink_manual_control_t mc = makeValidNeutral();
		mc.y = INT16_MAX;
		manual_control_setpoint_s out{};
		ASSERT_TRUE(sendManualControl(mc, out));
		EXPECT_FALSE(out.valid);
		EXPECT_FLOAT_EQ(out.pitch, 0.f);
		EXPECT_TRUE(std::isnan(out.roll));
		EXPECT_FLOAT_EQ(out.throttle, 0.f);
		EXPECT_FLOAT_EQ(out.yaw, 0.f);
	}

	{
		mavlink_manual_control_t mc = makeValidNeutral();
		mc.z = INT16_MAX;
		manual_control_setpoint_s out{};
		ASSERT_TRUE(sendManualControl(mc, out));
		EXPECT_FALSE(out.valid);
		EXPECT_FLOAT_EQ(out.pitch, 0.f);
		EXPECT_FLOAT_EQ(out.roll, 0.f);
		EXPECT_TRUE(std::isnan(out.throttle));
		EXPECT_FLOAT_EQ(out.yaw, 0.f);
	}

	{
		mavlink_manual_control_t mc = makeValidNeutral();
		mc.r = INT16_MAX;
		manual_control_setpoint_s out{};
		ASSERT_TRUE(sendManualControl(mc, out));
		EXPECT_FALSE(out.valid);
		EXPECT_FLOAT_EQ(out.pitch, 0.f);
		EXPECT_FLOAT_EQ(out.roll, 0.f);
		EXPECT_FLOAT_EQ(out.throttle, 0.f);
		EXPECT_TRUE(std::isnan(out.yaw));
	}

	{
		mavlink_manual_control_t mc{};
		mc.target = 0;
		mc.x = INT16_MAX;
		mc.y = INT16_MAX;
		mc.z = INT16_MAX;
		mc.r = INT16_MAX;
		manual_control_setpoint_s out{};
		ASSERT_TRUE(sendManualControl(mc, out));
		EXPECT_FALSE(out.valid);
		EXPECT_TRUE(std::isnan(out.pitch));
		EXPECT_TRUE(std::isnan(out.roll));
		EXPECT_TRUE(std::isnan(out.throttle));
		EXPECT_TRUE(std::isnan(out.yaw));
	}
}

TEST_F(MavlinkManualControlTest, OutOfRangePrimaryAxesAreNanAndInvalid)
{
	mavlink_manual_control_t mc = makeValidNeutral();
	mc.z = -1; // below backwards-compatible [0, 1000] range
	manual_control_setpoint_s out{};
	ASSERT_TRUE(sendManualControl(mc, out));
	EXPECT_FALSE(out.valid);
	EXPECT_TRUE(std::isnan(out.throttle));
}

TEST_F(MavlinkManualControlTest, EnabledAuxExtensionsAreScaledAndDisabledAreNan)
{
	mavlink_manual_control_t mc = makeValidNeutral();
	mc.enabled_extensions = (1u << 2) | (1u << 4); // aux1 and aux3 enabled
	mc.aux1 = 500;
	mc.aux2 = 500;       // disabled -> must be NaN
	mc.aux3 = -1000;
	mc.aux4 = INT16_MAX; // disabled -> must be NaN

	manual_control_setpoint_s out{};
	ASSERT_TRUE(sendManualControl(mc, out));

	EXPECT_TRUE(out.valid);
	EXPECT_FLOAT_EQ(out.aux1, 0.5f);
	EXPECT_TRUE(std::isnan(out.aux2));
	EXPECT_FLOAT_EQ(out.aux3, -1.0f);
	EXPECT_TRUE(std::isnan(out.aux4));
	EXPECT_TRUE(std::isnan(out.aux5));
	EXPECT_TRUE(std::isnan(out.aux6));
}
