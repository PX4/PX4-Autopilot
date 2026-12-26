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
 * The main thread of a Mavlink instance drops the acknowledgement of a command if the receiver has not
 * seen the component that sent the command, and it can take the acknowledgement once it is published.
 */

#include <gtest/gtest.h>

#include <unistd.h>

#include <atomic>

#include <px4_platform_common/time.h>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/vehicle_command_ack.h>

#include "mavlink_main.h"
#include "mavlink_mission.h"

static constexpr uint32_t GCS_SYSTEM = 255;
static constexpr uint8_t GCS_COMPONENT = MAV_COMP_ID_MISSIONPLANNER;

// uORB calls this in the thread that publishes. So it sees what the main thread can see at the earliest.
class AckCallback : public uORB::SubscriptionCallback
{
public:
	explicit AckCallback(MavlinkReceiver &receiver) :
		uORB::SubscriptionCallback(ORB_ID(vehicle_command_ack)), _receiver(receiver) {}

	~AckCallback() override { unregisterCallback(); }

	void call(unsigned generation) override
	{
		sender_seen = _receiver.component_was_seen(GCS_SYSTEM, GCS_COMPONENT);
		published = true;
	}

	std::atomic<bool> published{false};
	std::atomic<bool> sender_seen{false};

private:
	MavlinkReceiver &_receiver;
};

class MavlinkReceiverTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// Skip loading the mission: no dataman runs here
		MavlinkMissionManager::_dataman_init = true;

		// Normally created by Mavlink::start(), the constructor needs it
		Mavlink::_event_buffer = new events::EventBuffer();
		ASSERT_EQ(Mavlink::_event_buffer->init(), 0);

		_mavlink = new Mavlink();
		ASSERT_TRUE(_mavlink->set_instance_id());

		// A pipe in place of the serial port
		ASSERT_EQ(pipe(_port), 0);
		_mavlink->_uart_fd = _port[0];
	}

	void TearDown() override
	{
		close(_port[0]);
		close(_port[1]);
		delete _mavlink;
		delete Mavlink::_event_buffer;
		Mavlink::_event_buffer = nullptr;
	}

	MavlinkReceiver &receiver() { return _mavlink->_receiver; }

	void send(const mavlink_message_t &message)
	{
		uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
		const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
		ASSERT_EQ(write(_port[1], buffer, length), length);
	}

	Mavlink *_mavlink{nullptr};
	int _port[2] {-1, -1};
};

TEST_F(MavlinkReceiverTest, SenderIsKnownWhenItsFirstCommandIsAcknowledged)
{
	// GIVEN: a receiver that has not seen any component yet
	AckCallback ack{receiver()};
	ASSERT_TRUE(ack.registerCallback());
	receiver().start();

	// WHEN: the first message of a ground station is a command
	mavlink_command_long_t command{};
	command.command = MAV_CMD_REQUEST_MESSAGE;
	command.param1 = MAVLINK_MSG_ID_COMMAND_ACK; // there is no stream for it, so PX4 denies this at once
	mavlink_message_t message;
	mavlink_msg_command_long_encode_chan(GCS_SYSTEM, GCS_COMPONENT, MAVLINK_COMM_1, &message, &command);
	send(message);

	for (int ms = 0; ms < 5000 && !ack.published; ++ms) {
		system_usleep(1000);
	}

	receiver().stop();

	// THEN: the ground station is known when the acknowledgement is published
	ASSERT_TRUE(ack.published);
	EXPECT_TRUE(ack.sender_seen);
}
