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
#include <vector>

#include "vehicle_command_srv.h"

#include <uORB/ucdr/vehicle_command.h>
#include <uORB/ucdr/vehicle_command_ack.h>

// The generated decoder currently always succeeds. Substitute only its return
// path to exercise the service's failure handling; successful decoding is real.
static bool fail_deserialization = false;

static bool test_deserialize_vehicle_command(ucdrBuffer &buffer, vehicle_command_s &command, int64_t offset)
{
	if (fail_deserialization) {
		fail_deserialization = false;
		return false;
	}

	return ucdr_deserialize_vehicle_command(buffer, command, offset);
}

#define ucdr_deserialize_vehicle_command test_deserialize_vehicle_command
#include "vehicle_command_srv.cpp"
#undef ucdr_deserialize_vehicle_command

namespace
{

hrt_abstime test_time = 1000000;

struct Reply {
	SampleIdentity identity{};
	vehicle_command_ack_s ack{};
};

std::vector<Reply> replies;
unsigned reply_failures_remaining = 0;

} // namespace

extern "C" hrt_abstime __wrap_hrt_absolute_time()
{
	return test_time;
}

extern "C" uint16_t __wrap_uxr_buffer_create_replier_bin(uxrSession *, uxrStreamId, uxrObjectId, uxrObjectId,
		const char *, const char *, const char *, const char *, const char *, uxrQoS_t, uint8_t)
{
	return 1;
}

extern "C" bool __wrap_uxr_run_session_until_all_status(uxrSession *, int, const uint16_t *, uint8_t *, size_t)
{
	return true;
}

extern "C" uint16_t __wrap_uxr_buffer_request_data(uxrSession *, uxrStreamId, uxrObjectId, uxrStreamId,
		const uxrDeliveryControl *const)
{
	return 1;
}

extern "C" uint16_t __wrap_uxr_buffer_reply(uxrSession *, uxrStreamId, uxrObjectId, SampleIdentity *identity,
		uint8_t *buffer, size_t size)
{
	if (reply_failures_remaining > 0) {
		--reply_failures_remaining;
		return UXR_INVALID_REQUEST_ID;
	}

	Reply reply{};
	reply.identity = *identity;
	ucdrBuffer ucdr_buffer;
	ucdr_init_buffer(&ucdr_buffer, buffer, size);
	EXPECT_TRUE(ucdr_deserialize_vehicle_command_ack(ucdr_buffer, reply.ack));
	replies.push_back(reply);
	return 1;
}

// The adapter allows the same regression tests to run on the original
// implementation, where the dispatcher stores the identity after the call.
template<typename T>
auto dispatch(T &service, ucdrBuffer *buffer, const SampleIdentity &identity, size_t length,
	      int) -> decltype(service.process_request(buffer, 0, &identity, length), void())
{
	service.process_request(buffer, 0, &identity, length);
}

template<typename T>
auto dispatch(T &service, ucdrBuffer *buffer, const SampleIdentity &identity, size_t, long) -> decltype(service.sample_id_ = identity,
		service.process_request(buffer, 0), void())
{
	service.process_request(buffer, 0);
	service.sample_id_ = identity;
}

template<typename T>
auto drain_old_acks(T &service, int) -> decltype(service.is_reply_pending_ = true, void())
{
	service.is_reply_pending_ = true;
	service.process_reply();
	service.is_reply_pending_ = false;
}

template<typename T>
void drain_old_acks(T &service, long)
{
	service.process_reply();
}

struct RemainingFragment {
	uint8_t *data;
	size_t size;
};

static bool next_fragment(ucdrBuffer *buffer, void *args)
{
	auto &fragment = *static_cast<RemainingFragment *>(args);

	if (fragment.data == nullptr) {
		return true;
	}

	buffer->init = fragment.data;
	buffer->iterator = fragment.data;
	buffer->final = fragment.data + fragment.size;
	fragment.data = nullptr;
	return false;
}

class VehicleCommandSrvTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		test_time += 100000000;
		replies.clear();
		fail_deserialization = false;
		reply_failures_remaining = 0;
		_ack_pub.advertise();
		_command_advertiser.advertise();
		_command_sub.subscribe();
		_service = std::make_unique<VehicleCommandSrv>(&_session, uxrStreamId{}, uxrStreamId{}, uxrObjectId{}, nullptr, 0);
		drain_old_acks(*_service, 0);

		vehicle_command_s unused{};

		while (_command_sub.update(&unused)) {}
	}

	void request(uint32_t command, uint32_t system, uint16_t component, uint32_t identity,
		     size_t input_size = ucdr_topic_size_vehicle_command())
	{
		vehicle_command_s msg{};
		msg.command = command;
		msg.source_system = system;
		msg.source_component = component;
		msg.from_external = true;
		uint8_t data[ucdr_topic_size_vehicle_command()] {};
		ucdrBuffer buffer;
		ucdr_init_buffer(&buffer, data, sizeof(data));
		ASSERT_TRUE(ucdr_serialize_vehicle_command(&msg, buffer));
		ucdr_init_buffer(&buffer, data, input_size);
		SampleIdentity sample{};
		sample.sequence_number.low = identity;
		sample.writer_guid.entityId.entityKey[0] = static_cast<uint8_t>(identity);
		dispatch(*_service, &buffer, sample, input_size, 0);
	}

	void fragmented_request(uint32_t command, uint32_t system, uint16_t component, uint32_t identity)
	{
		vehicle_command_s msg{};
		msg.command = command;
		msg.source_system = system;
		msg.source_component = component;
		uint8_t data[ucdr_topic_size_vehicle_command()] {};
		ucdrBuffer buffer;
		ucdr_init_buffer(&buffer, data, sizeof(data));
		ASSERT_TRUE(ucdr_serialize_vehicle_command(&msg, buffer));
		constexpr size_t first_fragment_size = sizeof(data) / 2;
		ucdr_init_buffer(&buffer, data, first_fragment_size);
		RemainingFragment fragment{data + first_fragment_size, sizeof(data) - first_fragment_size};
		ucdr_set_on_full_buffer_callback(&buffer, next_fragment, &fragment);
		SampleIdentity sample{};
		sample.sequence_number.low = identity;
		sample.writer_guid.entityId.entityKey[0] = static_cast<uint8_t>(identity);
		dispatch(*_service, &buffer, sample, sizeof(data), 0);
	}

	void ack(uint32_t command, uint32_t system, uint16_t component, uint8_t result,
		 hrt_abstime timestamp = 0)
	{
		vehicle_command_ack_s msg{};
		msg.timestamp = timestamp ? timestamp : ++test_time;
		msg.command = command;
		msg.target_system = system;
		msg.target_component = component;
		msg.result = result;
		ASSERT_TRUE(_ack_pub.publish(msg));
	}

	void check_reply(size_t index, uint32_t identity, uint32_t command, uint32_t system, uint16_t component,
			 uint8_t result)
	{
		ASSERT_LT(index, replies.size());
		EXPECT_EQ(replies[index].identity.sequence_number.low, identity);
		EXPECT_EQ(replies[index].identity.writer_guid.entityId.entityKey[0], static_cast<uint8_t>(identity));
		EXPECT_EQ(replies[index].ack.command, command);
		EXPECT_EQ(replies[index].ack.target_system, system);
		EXPECT_EQ(replies[index].ack.target_component, component);
		EXPECT_EQ(replies[index].ack.result, result);
	}

	void two_requests(bool reverse, bool same_command)
	{
		const uint32_t second_command = same_command ? 100 : 200;
		request(100, 11, 21, 1);
		request(second_command, 12, 22, 2);

		if (reverse) {
			ack(second_command, 12, 22, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
			ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);

		} else {
			ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
			ack(second_command, 12, 22, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
		}

		_service->process_reply();
		ASSERT_EQ(replies.size(), 2u);

		if (reverse) {
			check_reply(0, 2, second_command, 12, 22, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
			check_reply(1, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);

		} else {
			check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
			check_reply(1, 2, second_command, 12, 22, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
		}
	}

	uxrSession _session{};
	uORB::Publication<vehicle_command_ack_s> _ack_pub{ORB_ID(vehicle_command_ack)};
	uORB::Publication<vehicle_command_s> _command_advertiser{ORB_ID(vehicle_command)};
	uORB::Subscription _command_sub{ORB_ID(vehicle_command)};
	std::unique_ptr<VehicleCommandSrv> _service;
};

TEST_F(VehicleCommandSrvTest, DifferentCommandsInOrder)
{
	two_requests(false, false);
}

TEST_F(VehicleCommandSrvTest, DifferentCommandsOutOfOrder)
{
	two_requests(true, false);
}

TEST_F(VehicleCommandSrvTest, SameCommandDifferentCallersInOrder)
{
	two_requests(false, true);
}

TEST_F(VehicleCommandSrvTest, SameCommandDifferentCallersOutOfOrder)
{
	two_requests(true, true);
}

TEST_F(VehicleCommandSrvTest, FailedDeserializationKeepsExistingIdentity)
{
	request(100, 11, 21, 1);
	fail_deserialization = true;
	request(200, 12, 22, 2);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, TruncatedRequestDoesNotPublishOrReplaceExistingRequest)
{
	request(100, 11, 21, 1);
	request(200, 12, 22, 2, ucdr_topic_size_vehicle_command() - 1);

	vehicle_command_s command{};
	ASSERT_TRUE(_command_sub.update(&command));
	EXPECT_EQ(command.command, 100u);
	EXPECT_FALSE(_command_sub.update(&command));

	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	ack(200, 12, 22, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, FragmentedRequestIsDeserialized)
{
	fragmented_request(100, 11, 21, 1);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, FullQueueRejectsOnlyNewRequest)
{
	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH; ++i) {
		request(100 + i, 11 + i, 21 + i, 1 + i);
	}

	request(999, 99, 99, 99);
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 99, 999, 99, 99, vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED);

	vehicle_command_s command{};
	unsigned published = 0;

	while (_command_sub.update(&command)) {
		EXPECT_NE(command.command, 999u);
		++published;
	}

	EXPECT_EQ(published, vehicle_command_ack_s::ORB_QUEUE_LENGTH);

	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH; ++i) {
		ack(100 + i, 11 + i, 21 + i, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	}

	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u + vehicle_command_ack_s::ORB_QUEUE_LENGTH);

	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH; ++i) {
		check_reply(1 + i, 1 + i, 100 + i, 11 + i, 21 + i, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	}
}

TEST_F(VehicleCommandSrvTest, TimedOutEntriesFreeCapacity)
{
	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH; ++i) {
		request(100 + i, 11 + i, 21 + i, 1 + i);
	}

	request(888, 88, 88, 88);
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 88, 888, 88, 88, vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED);
	test_time += 6000000;
	request(999, 99, 99, 99);
	ASSERT_EQ(replies.size(), 1u);
	ack(999, 99, 99, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 2u);
	check_reply(1, 99, 999, 99, 99, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, EqualTimestampAndZeroSourceAreAccepted)
{
	request(100, 0, 0, 1);
	ack(100, 0, 0, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED, test_time - 1);
	_service->process_reply();
	EXPECT_TRUE(replies.empty());
	ack(100, 0, 0, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED, test_time);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 0, 0, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, FifoIsPreservedAfterSlotReuse)
{
	request(100, 11, 21, 1);
	request(100, 11, 21, 2);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	request(100, 11, 21, 3);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_FAILED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 3u);
	check_reply(1, 2, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED);
	check_reply(2, 3, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_FAILED);
}

TEST_F(VehicleCommandSrvTest, QueuedAckWithEqualTimestampDoesNotMatchNewRequest)
{
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED, test_time);
	request(100, 11, 21, 1);
	_service->process_reply();
	EXPECT_TRUE(replies.empty());
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, RetriesAckWhenReliableStreamIsFull)
{
	request(100, 11, 21, 1);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	reply_failures_remaining = 2;
	_service->process_reply();
	EXPECT_TRUE(replies.empty());
	test_time += 6000000;
	_service->process_reply();
	EXPECT_TRUE(replies.empty());
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
}

TEST_F(VehicleCommandSrvTest, FirstInProgressAckCompletesOneShotReply)
{
	request(100, 11, 21, 1);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS);
	ack(100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
	_service->process_reply();
	ASSERT_EQ(replies.size(), 1u);
	check_reply(0, 1, 100, 11, 21, vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS);
}
