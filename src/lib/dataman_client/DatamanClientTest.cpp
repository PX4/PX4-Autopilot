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

#include <atomic>
#include <thread>

#include <px4_platform_common/time.h>

#include "DatamanClient.hpp"
#include <dataman/DatamanRequestHistory.hpp>

/** Takes the place of dataman. It has one item to write, and each item that it reads contains its own index */
class FakeDataman
{
public:
	FakeDataman()
	{
		// A new subscription can still see the last request of the preceding test.
		dataman_request_s previous{};
		_request_sub.update(&previous);
	}

	/** @return how many requests have arrived */
	int answer_requests()
	{
		int count = 0;
		dataman_request_s request{};

		while (_request_sub.update(&request)) {
			dataman_response_s response{};
			count++;

			if (drop_request.exchange(false)) {
				continue;
			}

			if (!_history.prepare(request, response)) {
				_response_pub.publish(repeat_previous_reply ? _previous_reply : response);
				continue;
			}

			response.status = dataman_response_s::STATUS_SUCCESS;
			memcpy(response.data, &request.index, sizeof(request.index));

			if (request.request_type == DM_GET_ID) {
				response.client_id = ++_clients;
				memcpy(response.data, &request.timestamp, sizeof(request.timestamp));

			} else if (request.request_type == DM_WRITE) {
				writes++;
				uint32_t value;
				memcpy(&value, request.data, sizeof(value));
				system_usleep(slow_write_us.exchange(0));
				stored = value;

			} else if (request.request_type == DM_CLEAR) {
				clears++;
				stored = 0;

			} else {
				if (request.item == DM_KEY_MISSION_STATE) {
					const uint32_t value = stored.load();
					memcpy(response.data, &value, sizeof(value));
				}

				reads++;

				if (reads_to_lose > 0) {
					reads_to_lose--;
					continue;
				}
			}

			response.timestamp = hrt_absolute_time();
			_history.remember(request, response);

			if (request.request_type == DM_READ) {
				_prefetch = response;
			}

			if (drop_reply.exchange(false)) {
				continue;
			}

			if (repeat_previous_reply) {
				_response_pub.publish(_previous_reply);

			} else {
				_previous_reply = response;
				_response_pub.publish(response);

				if (request.request_type == DM_WRITE && replay_prefetch) {
					_response_pub.publish(_prefetch);
				}
			}
		}

		return count;
	}

	/** As if another client had asked for something */
	void answer_somebody_else()
	{
		dataman_response_s response{};
		response.client_id = 1000;
		_response_pub.publish(response);
	}

	std::atomic<uint32_t> slow_write_us{0}; ///< how long the next write takes
	std::atomic<int> reads{0};
	std::atomic<int> writes{0};
	std::atomic<int> clears{0};
	std::atomic<bool> repeat_previous_reply{false};
	std::atomic<bool> replay_prefetch{false};
	std::atomic<bool> drop_request{false};
	std::atomic<bool> drop_reply{false};
	std::atomic<int> reads_to_lose{0};
	std::atomic<uint32_t> stored{0};

private:
	uORB::Subscription _request_sub{ORB_ID(dataman_request)};
	uORB::Publication<dataman_response_s> _response_pub{ORB_ID(dataman_response)};
	uint16_t _clients{0};
	DatamanRequestHistory _history;
	dataman_response_s _previous_reply{};
	dataman_response_s _prefetch{};
};

/** Lets it run in a thread of its own */
class FakeDatamanThread : public FakeDataman
{
public:
	~FakeDatamanThread()
	{
		_should_exit = true;
		_thread.join();
	}

	std::atomic<bool> others_are_busy{false};

private:
	std::atomic<bool> _should_exit{false};
	std::thread _thread{[this]()
		{
			while (!_should_exit) {
				answer_requests();

				if (others_are_busy) { answer_somebody_else(); }

				system_usleep(5000);
			}
		}};
};

// The clients ask for their IDs synchronously. Stop the server thread once they have them so the
// test can decide exactly when the server runs.
template<size_t N>
class Clients
{
public:
	explicit Clients(FakeDataman &dataman) :
		_server([this, &dataman]()
	{
		while (!_ready) {
			dataman.answer_requests();
			system_usleep(100);
		}
	})
	{
		_ready = true;
		_server.join();
	}

	DatamanClient &operator[](size_t index) {return _clients[index];}

private:
	std::atomic<bool> _ready{false};
	std::thread _server;
	DatamanClient _clients[N];
};

TEST(DatamanClientTest, ClientsInOneThreadGetTheirAnswersTogether)
{
	// GIVEN: five clients that belong to one thread, as in the navigator
	FakeDataman dataman;
	Clients<5> clients(dataman);

	// WHEN: all of them ask before dataman runs, and dataman answers before the thread goes on
	uint32_t items[5] {};

	for (uint32_t i = 0; i < 5; i++) {
		EXPECT_TRUE(clients[i].readAsync(DM_KEY_WAYPOINTS_OFFBOARD_0, 10 + i, reinterpret_cast<uint8_t *>(&items[i]), sizeof(items[i])));
	}

	EXPECT_EQ(dataman.answer_requests(), 5);

	// THEN: each of them has its item in the next cycle, and nobody has to ask again
	for (uint32_t i = 0; i < 5; i++) {
		clients[i].update();
		bool success = false;
		EXPECT_TRUE(clients[i].lastOperationCompleted(success)) << "client " << i;
		EXPECT_TRUE(success) << "client " << i;
		EXPECT_EQ(items[i], 10 + i);
	}

	EXPECT_EQ(dataman.answer_requests(), 0);
}

TEST(DatamanClientTest, ASlowWriteDoesNotUndoALaterOne)
{
	// GIVEN: two clients and a write slower than the 1 s retry interval
	FakeDatamanThread dataman;
	DatamanClient first;
	DatamanClient second;
	uint32_t old_mission = 1;
	uint32_t new_mission = 2;
	dataman.slow_write_us = 1200000;

	// WHEN: the second client writes a new mission while the first write is still in progress
	std::thread first_thread([&]() {
		EXPECT_TRUE(first.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&old_mission), sizeof(old_mission)));
	});
	const hrt_abstime start = hrt_absolute_time();

	while (dataman.writes == 0 && hrt_elapsed_time(&start) < 500_ms) {
		system_usleep(1000);
	}

	EXPECT_EQ(dataman.writes, 1);
	// Only the first client crosses the former retry interval before the write finishes.
	system_usleep(500000);
	EXPECT_TRUE(second.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&new_mission), sizeof(new_mission)));
	first_thread.join();

	// Wait for the server to process anything queued behind the second write.
	uint32_t item = 0;
	ASSERT_TRUE(second.readSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&item), sizeof(item)));

	// THEN: the newer one stays, because the first client has not written its own again
	EXPECT_EQ(dataman.stored, new_mission);
	EXPECT_EQ(dataman.writes, 2);
}

TEST(DatamanClientTest, ADelayedReplyDoesNotConfirmTheNextWrite)
{
	// GIVEN: a completed mission write
	FakeDatamanThread dataman;
	DatamanClient client;
	uint32_t mission = 1;
	ASSERT_TRUE(client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission), sizeof(mission)));

	// WHEN: the next write gets only the previous acknowledgement
	dataman.repeat_previous_reply = true;
	mission = 2;
	const hrt_abstime start = hrt_absolute_time();
	const bool success = client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission), sizeof(mission), 100_ms);

	// THEN: it times out without queuing another copy
	EXPECT_FALSE(success);
	EXPECT_LT(hrt_elapsed_time(&start), 500_ms);
	EXPECT_EQ(dataman.writes, 2);
	EXPECT_EQ(dataman.stored, mission);
}

TEST(DatamanClientTest, ADelayedReplyDoesNotConfirmTheNextClear)
{
	// GIVEN: a completed clear
	FakeDatamanThread dataman;
	DatamanClient client;
	ASSERT_TRUE(client.clearSync(DM_KEY_MISSION_STATE));

	// WHEN: only the first acknowledgement is delivered for a second clear
	dataman.repeat_previous_reply = true;
	ASSERT_TRUE(client.clearAsync(DM_KEY_MISSION_STATE));
	bool success = false;
	bool done = false;
	const hrt_abstime start = hrt_absolute_time();

	while (!done && hrt_elapsed_time(&start) < 6_s) {
		client.update();
		done = client.lastOperationCompleted(success);
		system_usleep(5000);
	}

	// THEN: the missing reply ends in failure and the clear is not sent again
	EXPECT_TRUE(done);
	EXPECT_FALSE(success);
	EXPECT_EQ(dataman.clears, 2);
}

TEST(DatamanClientTest, AClientAsksAgainWhileOthersGetAnswers)
{
	// GIVEN: a client whose next request gets lost, while dataman answers others every 5 ms
	FakeDatamanThread dataman;
	DatamanClient client;
	dataman.reads_to_lose = 1;
	dataman.others_are_busy = true;

	// WHEN: it reads an item
	uint32_t item = 0;
	const hrt_abstime start = hrt_absolute_time();
	const bool success = client.readSync(DM_KEY_WAYPOINTS_OFFBOARD_0, 7, reinterpret_cast<uint8_t *>(&item), sizeof(item));

	// THEN: it asks again soon, but not all the time, and does not wait until dataman is silent, or until its own limit of 5 s
	EXPECT_TRUE(success);
	EXPECT_EQ(item, 7u);
	EXPECT_LT(hrt_elapsed_time(&start), 1000000u);
	system_usleep(50000);
	EXPECT_LT(dataman.reads, 5);
}

TEST(DatamanClientTest, LostRequestAndLostAcknowledgementCostOnlyOneWrite)
{
	// GIVEN: the server misses the first request and the caller misses the first reply
	FakeDatamanThread dataman;
	DatamanClient client;
	dataman.drop_request = true;
	dataman.drop_reply = true;

	// WHEN: the client retries its write
	uint32_t mission = 42;
	ASSERT_TRUE(client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission), sizeof(mission)));

	// THEN: the server has written exactly once
	EXPECT_EQ(dataman.writes, 1);
	EXPECT_EQ(dataman.stored, mission);
}

TEST(DatamanClientTest, AReadCanCompleteDuringASynchronousWrite)
{
	// GIVEN: a pending cache read on the same subscription
	FakeDatamanThread dataman;
	DatamanClient client;
	uint32_t read = 0;
	ASSERT_TRUE(client.readAsync(DM_KEY_WAYPOINTS_OFFBOARD_0, 12, reinterpret_cast<uint8_t *>(&read), sizeof(read)));

	// WHEN: a synchronous write consumes both replies
	uint32_t mission = 42;
	ASSERT_TRUE(client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission), sizeof(mission)));

	// THEN: neither reply is lost, and neither operation needs repeating
	bool success = false;
	ASSERT_TRUE(client.lastOperationCompleted(success));
	EXPECT_TRUE(success);
	EXPECT_EQ(read, 12u);
	EXPECT_EQ(dataman.reads, 1);
	EXPECT_EQ(dataman.writes, 1);
}

TEST(DatamanClientTest, RetryingAClearDoesNotRemoveANewerMission)
{
	// GIVEN: a clear succeeds but its acknowledgement is lost
	FakeDataman dataman;
	Clients<2> clients(dataman);
	dataman.drop_reply = true;
	ASSERT_TRUE(clients[0].clearAsync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	ASSERT_EQ(dataman.answer_requests(), 1);

	// WHEN: a new waypoint arrives before the first client retries the clear
	uint32_t waypoint = 7;
	ASSERT_TRUE(clients[1].writeAsync(DM_KEY_WAYPOINTS_OFFBOARD_0, 2, reinterpret_cast<uint8_t *>(&waypoint), sizeof(waypoint)));
	ASSERT_EQ(dataman.answer_requests(), 1);
	system_usleep(1100000);
	clients[0].update();
	ASSERT_EQ(dataman.answer_requests(), 1);
	clients[0].update();

	// THEN: the old clear is acknowledged without erasing that waypoint
	bool success = false;
	ASSERT_TRUE(clients[0].lastOperationCompleted(success));
	EXPECT_TRUE(success);
	EXPECT_EQ(dataman.clears, 1);
	EXPECT_EQ(dataman.stored, waypoint);
}

TEST(DatamanClientTest, MoreWritersThanQueueSlots)
{
	// GIVEN: two clients more than fit in the queue, each writing its own index
	constexpr unsigned count = dataman_request_s::ORB_QUEUE_LENGTH + 2;
	FakeDataman dataman;
	Clients<count> clients(dataman);

	// WHEN: the first two requests are overwritten before the server runs
	for (uint32_t i = 0; i < count; i++) {
		uint32_t value = i + 1;
		ASSERT_TRUE(clients[i].writeAsync(DM_KEY_WAYPOINTS_OFFBOARD_0, i, reinterpret_cast<uint8_t *>(&value), sizeof(value)));
	}

	ASSERT_EQ(dataman.answer_requests(), dataman_request_s::ORB_QUEUE_LENGTH);
	system_usleep(1100000);

	for (unsigned i = 0; i < count; i++) {
		clients[i].update();
	}

	ASSERT_EQ(dataman.answer_requests(), 2);

	// THEN: both retries used the copied data, and all ten writes completed exactly once
	for (unsigned i = 0; i < count; i++) {
		clients[i].update();
		bool success = false;
		ASSERT_TRUE(clients[i].lastOperationCompleted(success)) << i;
		EXPECT_TRUE(success) << i;
	}

	EXPECT_EQ(dataman.writes, count);
	EXPECT_EQ(dataman.stored, 2u);
}

TEST(DatamanClientTest, ReusedIdRequiresAnIdenticalRequest)
{
	// GIVEN: a completed write
	DatamanRequestHistory history;
	dataman_request_s original{};
	original.timestamp = 10;
	original.request_type = DM_WRITE;
	original.request_id[0] = 1;
	original.client_id = 1;
	original.item = DM_KEY_MISSION_STATE;
	original.data_length = 1;
	dataman_response_s response{};
	ASSERT_TRUE(history.prepare(original, response));
	response.timestamp = 20;
	response.status = dataman_response_s::STATUS_SUCCESS;
	history.remember(original, response);

	// WHEN: the client repeats it with a different payload, size, index or operation
	for (unsigned i = 0; i < 5; i++) {
		dataman_request_s retry = original;

		switch (i) {
		case 0: retry.data[0]++; break;

		case 1: retry.data_length++; break;

		case 2: retry.index++; break;

		case 3: retry.item++; break;

		case 4: retry.request_type = DM_CLEAR; break;
		}

		retry.request_type |= dataman_request_s::RETRY;

		// THEN: the server neither acknowledges nor executes it
		EXPECT_FALSE(history.prepare(retry, response));
		EXPECT_EQ(response.status, dataman_response_s::STATUS_FAILURE_UNCERTAIN);
	}
}

TEST(DatamanClientTest, OldRequestsCannotResurrectAClearedMission)
{
	// GIVEN: a lost write followed by a clear
	DatamanRequestHistory history;
	dataman_request_s clear{};
	clear.timestamp = 10;
	clear.request_type = DM_CLEAR;
	clear.client_id = 2;
	clear.request_id[0] = 99;
	clear.item = DM_KEY_WAYPOINTS_OFFBOARD_0;
	dataman_response_s response{};
	ASSERT_TRUE(history.prepare(clear, response));
	response.timestamp = 20;
	response.status = dataman_response_s::STATUS_SUCCESS;
	history.remember(clear, response);

	// WHEN: the write reaches the server for the first time on retry
	dataman_request_s late{};
	late.timestamp = 5;
	late.client_id = 3;
	late.request_id[0] = 41;
	late.request_type = DM_WRITE | dataman_request_s::RETRY;
	late.item = clear.item;
	late.index = 42;
	late.data_length = 1;

	// THEN: a clear covers every index
	EXPECT_FALSE(history.prepare(late, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_FAILURE_UNCERTAIN);

	// Even after enough operations to evict the clear, the old request is unsafe. A fresh request still works.
	for (uint8_t i = 1; i <= 32; i++) {
		clear.request_id[0] = i;
		ASSERT_TRUE(history.prepare(clear, response));
		response.timestamp = 20 + i;
		response.status = dataman_response_s::STATUS_SUCCESS;
		history.remember(clear, response);
	}

	late.request_type |= dataman_request_s::RETRY;
	EXPECT_FALSE(history.prepare(late, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_FAILURE_UNCERTAIN);
	EXPECT_TRUE(history.prepare(late, response));

	// A fresh backend cannot confirm a write made to the old one.
	history.reset(100);
	clear.request_type |= dataman_request_s::RETRY;
	EXPECT_FALSE(history.prepare(clear, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_FAILURE_UNCERTAIN);
}

TEST(DatamanClientTest, ClientIdsAreDistinctWithFrozenTime)
{
	// GIVEN: two requesters at the same simulated time and with the same process-local request counter
	DatamanRequestHistory history;
	dataman_request_s request{};
	request.request_type = DM_GET_ID;
	request.request_id[0] = 1;
	dataman_response_s response{};

	for (unsigned process = 1; process <= 2; process++) {
		request.index = process;
		ASSERT_TRUE(history.prepare(request, response));
		response.client_id = 100 + process;
		response.status = dataman_response_s::STATUS_SUCCESS;
		history.remember(request, response);
	}

	// WHEN: both repeat their requests after losing the replies
	for (unsigned process = 1; process <= 2; process++) {
		request.index = process;
		request.request_type = DM_GET_ID | dataman_request_s::RETRY;

		// THEN: no new client ID is allocated and each gets its own back
		EXPECT_FALSE(history.prepare(request, response));
		EXPECT_EQ(response.client_id, 100 + process);
		EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	}
}

TEST(DatamanClientTest, SynchronousResultSupersedesAPrefetch)
{
	for (const bool write : {true, false}) {
		// GIVEN: the cache has requested a mission, then storage changes before update() sees the reply
		FakeDatamanThread dataman;
		DatamanCache cache("cache test", 2);
		dataman.stored = 12;
		ASSERT_TRUE(cache.load(DM_KEY_MISSION_STATE, 0));
		cache.update();
		const hrt_abstime start = hrt_absolute_time();

		while (!dataman.reads && hrt_elapsed_time(&start) < 1_s) {
			system_usleep(1000);
		}

		ASSERT_EQ(dataman.reads, 1);

		// WHEN: a synchronous write or read of the same item completes
		uint8_t value[sizeof(mission_s)] {};

		if (write) {
			dataman.replay_prefetch = true;
			value[0] = 25;
			ASSERT_TRUE(cache.writeWait(DM_KEY_MISSION_STATE, 0, value, sizeof(value)));

		} else {
			dataman.stored = 25;
			ASSERT_TRUE(cache.loadWait(DM_KEY_MISSION_STATE, 0, value, sizeof(value), 1_s));
			EXPECT_EQ(value[0], 25);
		}

		// THEN: the old reply cannot overwrite the confirmed value or block the next prefetch
		cache.update();
		EXPECT_FALSE(cache.isLoading());
		ASSERT_TRUE(cache.load(DM_KEY_WAYPOINTS_OFFBOARD_0, 9));
		const hrt_abstime next = hrt_absolute_time();

		while (cache.isLoading() && hrt_elapsed_time(&next) < 1_s) {
			cache.update();
			system_usleep(1000);
		}

		EXPECT_FALSE(cache.isLoading());
		ASSERT_TRUE(cache.loadWait(DM_KEY_WAYPOINTS_OFFBOARD_0, 9, value, 1));
		EXPECT_EQ(value[0], 9);
		ASSERT_TRUE(cache.loadWait(DM_KEY_MISSION_STATE, 0, value, sizeof(value)));
		EXPECT_EQ(value[0], 25);
	}
}

TEST(DatamanClientTest, UntaggedWritesAreNotDuplicates)
{
	// GIVEN: a writer without a request token and a clock that stands still
	DatamanRequestHistory history;
	dataman_request_s write{};
	write.client_id = 7;
	write.request_type = DM_WRITE;
	write.item = DM_KEY_MISSION_STATE;
	write.data_length = 1;

	// WHEN: the writer submits a different mission at the same simulated time
	for (uint8_t value : {1, 2}) {
		write.data[0] = value;
		dataman_response_s response{};

		// THEN: both writes must reach storage
		ASSERT_TRUE(history.prepare(write, response));
		response.status = dataman_response_s::STATUS_SUCCESS;
		history.remember(write, response);
	}
}

TEST(DatamanClientTest, ShorterRecordCannotExposeThePreviousTail)
{
	// GIVEN: a slot containing a longer mission state
	FakeDatamanThread dataman;
	DatamanCache cache("short record test", 1);
	uint8_t value[sizeof(mission_s)] {};
	ASSERT_TRUE(cache.load(DM_KEY_MISSION_STATE, 0));
	memset(value, 0xaa, sizeof(value));
	ASSERT_TRUE(cache.writeWait(DM_KEY_MISSION_STATE, 0, value, sizeof(value)));

	// WHEN: a shorter record replaces it
	value[0] = 42;
	ASSERT_TRUE(cache.writeWait(DM_KEY_MISSION_STATE, 0, value, 1));

	// THEN: a full read sees the new value and no bytes belonging to the old one
	ASSERT_TRUE(cache.loadWait(DM_KEY_MISSION_STATE, 0, value, sizeof(value)));
	EXPECT_EQ(value[0], 42);

	for (size_t i = 1; i < sizeof(value); i++) {
		EXPECT_EQ(value[i], 0);
	}
}

TEST(DatamanClientTest, UncertainWriteDoesNotSkipNextCacheSlot)
{
	// GIVEN: two queued prefetches, with the first response pending
	FakeDatamanThread dataman;
	DatamanCache cache("cache wrap", 2);
	constexpr dm_item_t item = DM_KEY_WAYPOINTS_OFFBOARD_0;
	ASSERT_TRUE(cache.load(item, 1));
	ASSERT_TRUE(cache.load(item, 2));
	cache.update();

	// WHEN: an earlier acknowledgement is the only reply to a write to that first slot
	const hrt_abstime first = hrt_absolute_time();

	while (!dataman.reads && hrt_elapsed_time(&first) < 1_s) {
		system_usleep(1000);
	}

	ASSERT_EQ(dataman.reads, 1);
	dataman.repeat_previous_reply = true;
	uint32_t value = 42;
	EXPECT_FALSE(cache.writeWait(item, 1, reinterpret_cast<uint8_t *>(&value), sizeof(value), 100_ms));
	dataman.repeat_previous_reply = false;
	EXPECT_FALSE(cache.loadWait(item, 1, reinterpret_cast<uint8_t *>(&value), sizeof(value)));

	// THEN: the error is consumed once. The second and third loads finish even as the ring wraps.
	for (uint32_t index : {2u, 3u}) {
		const hrt_abstime start = hrt_absolute_time();

		while (cache.isLoading() && hrt_elapsed_time(&start) < 1_s) {
			cache.update();
			system_usleep(1000);
		}

		ASSERT_FALSE(cache.isLoading());
		ASSERT_TRUE(cache.loadWait(item, index, reinterpret_cast<uint8_t *>(&value), sizeof(value)));
		EXPECT_EQ(value, index);

		if (index == 2) {
			ASSERT_TRUE(cache.load(item, 3));
		}
	}
}

TEST(DatamanClientTest, EmptyWritesDoNotEraseTheRecord)
{
	// GIVEN: a nonempty record in storage and in the cache
	FakeDatamanThread dataman;
	DatamanCache cache("empty write", 1);
	uint32_t value = 25;
	auto *bytes = reinterpret_cast<uint8_t *>(&value);
	ASSERT_TRUE(cache.load(DM_KEY_MISSION_STATE, 0));
	ASSERT_TRUE(cache.writeWait(DM_KEY_MISSION_STATE, 0, bytes, sizeof(value)));

	// WHEN: a caller passes a zero length, including through the raw request topic
	EXPECT_FALSE(cache.writeWait(DM_KEY_MISSION_STATE, 0, bytes, 0));
	EXPECT_FALSE(cache.client().writeSync(DM_KEY_MISSION_STATE, 0, bytes, 0));
	EXPECT_FALSE(cache.client().writeAsync(DM_KEY_MISSION_STATE, 0, bytes, 0));
	DatamanRequestHistory history;
	dataman_request_s request{};
	request.request_type = DM_WRITE;
	request.item = DM_KEY_MISSION_STATE;
	dataman_response_s reply{};

	// THEN: the service refuses the request before it can set the stored length to zero
	EXPECT_FALSE(history.prepare(request, reply));
	EXPECT_EQ(reply.status, dataman_response_s::STATUS_FAILURE_WRITE_FAILED);
	EXPECT_EQ(dataman.writes, 1);
	EXPECT_EQ(dataman.stored, 25u);
	value = 0;
	ASSERT_TRUE(cache.loadWait(DM_KEY_MISSION_STATE, 0, bytes, sizeof(value)));
	EXPECT_EQ(value, 25u);
}
