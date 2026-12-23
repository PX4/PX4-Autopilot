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

#include <cstring>
#include <memory>
#include <type_traits>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mavlink_main.h"
#include "mavlink_mission.h"

namespace
{

mavlink_message_t sent_message{};
bool message_sent = false;

// Follow MavlinkAltitudeTest: capture the real stream's message at the transport
// boundary, then encode it to compare MAVLink payload bytes as well as names.
void capture(const mavlink_named_value_float_t *msg)
{
	mavlink_msg_named_value_float_encode(1, 1, &sent_message, msg);
	message_sent = true;
}

void capture(const mavlink_debug_vect_t *msg)
{
	mavlink_msg_debug_vect_encode(1, 1, &sent_message, msg);
	message_sent = true;
}

void capture(const mavlink_debug_float_array_t *msg)
{
	mavlink_msg_debug_float_array_encode(1, 1, &sent_message, msg);
	message_sent = true;
}

} // namespace

#define mavlink_msg_named_value_float_send_struct(channel, msg) capture(msg)
#define mavlink_msg_debug_vect_send_struct(channel, msg) capture(msg)
#define mavlink_msg_debug_float_array_send_struct(channel, msg) capture(msg)
// The module library also instantiates these classes. Give the capture variants
// distinct names so their vtables cannot bind to the transport implementations.
#define MavlinkStreamNamedValueFloat CapturedNamedValueFloat
#define MavlinkStreamDebugVect CapturedDebugVect
#define MavlinkStreamDebugFloatArray CapturedDebugFloatArray
#include "streams/NAMED_VALUE_FLOAT.hpp"
#include "streams/DEBUG_VECT.hpp"
#include "streams/DEBUG_FLOAT_ARRAY.hpp"
#undef mavlink_msg_named_value_float_send_struct
#undef mavlink_msg_debug_vect_send_struct
#undef mavlink_msg_debug_float_array_send_struct
#undef MavlinkStreamNamedValueFloat
#undef MavlinkStreamDebugVect
#undef MavlinkStreamDebugFloatArray

class MavlinkDebugNamesTest : public ::testing::TestWithParam<uint32_t>
{
protected:
	static constexpr size_t NAME_SIZE = sizeof(debug_vect_s::name);

	static void SetUpTestSuite()
	{
		// Match MavlinkMissionManagerTest's setup: no dataman or transport runs.
		MavlinkMissionManager::_dataman_init = true;
		Mavlink::_event_buffer = new events::EventBuffer();
		ASSERT_EQ(Mavlink::_event_buffer->init(), 0);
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
		switch (GetParam()) {
		case MAVLINK_MSG_ID_NAMED_VALUE_FLOAT:
			_stream.reset(CapturedNamedValueFloat::new_instance(nullptr));
			break;

		case MAVLINK_MSG_ID_DEBUG_VECT:
			_stream.reset(CapturedDebugVect::new_instance(nullptr));
			break;

		case MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY:
			_stream.reset(CapturedDebugFloatArray::new_instance(nullptr));
			break;
		}
	}

	bool send(const char (&name)[NAME_SIZE])
	{
		// Keep all non-name payload fields equal across calls, including time.
		debug_key_value_s key{};
		debug_vect_s vect{};
		debug_array_s array{};
		key.timestamp = vect.timestamp = array.timestamp = 1000000;
		key.value = vect.x = array.data[0] = 1.25f;
		array.id = 7;
		memcpy(key.key, name, NAME_SIZE);
		memcpy(vect.name, name, NAME_SIZE);
		memcpy(array.name, name, NAME_SIZE);
		bool published = false;

		switch (GetParam()) {
		case MAVLINK_MSG_ID_NAMED_VALUE_FLOAT:
			published = _key_pub.publish(key);
			break;

		case MAVLINK_MSG_ID_DEBUG_VECT:
			published = _vect_pub.publish(vect);
			break;

		case MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY:
			published = _array_pub.publish(array);
			break;
		}

		message_sent = false;
		return published && _stream->request_message() && message_sent;
	}

	void expectSentName(const char (&name)[NAME_SIZE])
	{
		char actual[NAME_SIZE] {};
		mavlink_named_value_float_t key{};
		mavlink_debug_vect_t vect{};
		mavlink_debug_float_array_t array{};
		ASSERT_EQ(sent_message.msgid, GetParam());
		// Decode restores trailing zero bytes omitted by MAVLink 2. Raw field
		// getters would read beyond msg.len into the encoded packet's checksum.

		switch (GetParam()) {
		case MAVLINK_MSG_ID_NAMED_VALUE_FLOAT:
			mavlink_msg_named_value_float_decode(&sent_message, &key);
			memcpy(actual, key.name, NAME_SIZE);
			break;

		case MAVLINK_MSG_ID_DEBUG_VECT:
			mavlink_msg_debug_vect_decode(&sent_message, &vect);
			memcpy(actual, vect.name, NAME_SIZE);
			break;

		case MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY:
			mavlink_msg_debug_float_array_decode(&sent_message, &array);
			memcpy(actual, array.name, NAME_SIZE);
			break;
		}

		EXPECT_EQ(memcmp(actual, name, NAME_SIZE), 0);
	}

	template<typename T>
	void expectReceivedName(const orb_metadata *topic, const char (&name)[NAME_SIZE])
	{
		uORB::Subscription sub{topic};
		T previous{};
		sub.copy(&previous); // Consume the sender's publication before dispatch.
		_mavlink->_receiver.handle_message(&sent_message);
		T value{};
		ASSERT_TRUE(sub.update(&value));

		if constexpr(std::is_same_v<T, debug_key_value_s>) {
			EXPECT_EQ(memcmp(value.key, name, NAME_SIZE), 0);
			EXPECT_FLOAT_EQ(value.value, 1.25f);

		} else {
			EXPECT_EQ(memcmp(value.name, name, NAME_SIZE), 0);

			if constexpr(std::is_same_v<T, debug_vect_s>) {
				EXPECT_FLOAT_EQ(value.x, 1.25f);

			} else {
				EXPECT_EQ(value.id, 7);
				EXPECT_FLOAT_EQ(value.data[0], 1.25f);
			}
		}
	}

	void receive(const char (&name)[NAME_SIZE])
	{
		switch (GetParam()) {
		case MAVLINK_MSG_ID_NAMED_VALUE_FLOAT:
			expectReceivedName<debug_key_value_s>(ORB_ID(debug_key_value), name);
			break;

		case MAVLINK_MSG_ID_DEBUG_VECT:
			expectReceivedName<debug_vect_s>(ORB_ID(debug_vect), name);
			break;

		case MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY:
			expectReceivedName<debug_array_s>(ORB_ID(debug_array), name);
			break;
		}
	}

	static Mavlink *_mavlink;
	std::unique_ptr<MavlinkStream> _stream;
	uORB::Publication<debug_key_value_s> _key_pub{ORB_ID(debug_key_value)};
	uORB::Publication<debug_vect_s> _vect_pub{ORB_ID(debug_vect)};
	uORB::Publication<debug_array_s> _array_pub{ORB_ID(debug_array)};
};

Mavlink *MavlinkDebugNamesTest::_mavlink = nullptr;

TEST_P(MavlinkDebugNamesTest, FullWidthNameSurvivesSendAndReceive)
{
	const char name[NAME_SIZE] = {'S', 'E', 'N', 'S', 'O', 'R', 'X', 'Y', 'Z', '0'};
	ASSERT_TRUE(send(name));
	expectSentName(name);
	receive(name);
}

TEST_P(MavlinkDebugNamesTest, TenthCharacterDistinguishesPayloads)
{
	char name[NAME_SIZE] = {'S', 'E', 'N', 'S', 'O', 'R', 'X', 'Y', 'Z', '0'};
	ASSERT_TRUE(send(name));
	const mavlink_message_t first = sent_message;
	name[NAME_SIZE - 1] = '1';
	ASSERT_TRUE(send(name));
	expectSentName(name);
	ASSERT_EQ(first.len, sent_message.len);
	EXPECT_NE(memcmp(_MAV_PAYLOAD(&first), _MAV_PAYLOAD(&sent_message), first.len), 0);
	// Both collision candidates also remain distinct on the incoming path.
	receive(name);
	sent_message = first;
	name[NAME_SIZE - 1] = '0';
	receive(name);
}

TEST_P(MavlinkDebugNamesTest, ShortNamesIncludingNineCharactersPlusNulAreUnchanged)
{
	for (size_t length = 0; length < NAME_SIZE; ++length) {
		SCOPED_TRACE(length);
		char name[NAME_SIZE] {};
		memcpy(name, "SENSORXYZ", length);
		ASSERT_TRUE(send(name));
		expectSentName(name);
		receive(name);
	}
}

INSTANTIATE_TEST_SUITE_P(DebugStreams, MavlinkDebugNamesTest,
			 ::testing::Values(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT,
					 MAVLINK_MSG_ID_DEBUG_VECT, MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY));

TEST_P(MavlinkDebugNamesTest, NamedValueIntReceivePreservesFullWidthName)
{
	const char name[NAME_SIZE] = {'S', 'E', 'N', 'S', 'O', 'R', 'X', 'Y', 'Z', '1'};
	mavlink_named_value_int_t msg{};
	memcpy(msg.name, name, sizeof(msg.name));
	msg.value = 42;
	mavlink_msg_named_value_int_encode(1, 1, &sent_message, &msg);
	uORB::Subscription sub{ORB_ID(debug_key_value)};
	debug_key_value_s previous{};
	sub.copy(&previous);
	_mavlink->_receiver.handle_message(&sent_message);
	debug_key_value_s value{};
	ASSERT_TRUE(sub.update(&value));
	EXPECT_EQ(memcmp(value.key, name, NAME_SIZE), 0);
	EXPECT_FLOAT_EQ(value.value, 42.f);
}
