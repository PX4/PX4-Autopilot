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
 * @file DatamanRepeatedWriteTest.cpp
 *
 * Under lockstep a client sends a write again when 100 ms of simulated time have passed without an answer,
 * which at high speed is before the first one is through fsync(). The server answers such a repeat again and
 * does not do it again. These tests run the server with its RAM backend and play the client's part.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <thread>

#include <stdio.h>
#include <string.h>

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/time.h>

#include <dataman/dataman.h>
#include <lib/perf/perf_counter.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/dataman_request.h>
#include <uORB/topics/dataman_response.h>

extern "C" int dataman_main(int argc, char *argv[]);

namespace
{

constexpr int WAIT_MAX_MS = 2000; // host time after which the server has failed to answer

void read_write_count(const char *counter_line, void *user)
{
	unsigned long long events = 0;

	if (sscanf(counter_line, "dataman: write: %llu events", &events) == 1) {
		*static_cast<int *>(user) = static_cast<int>(events);
	}
}

// The number of writes that the server has done, from its performance counter.
int writes_done()
{
	int count = -1;
	perf_iterate_all(read_write_count, &count);
	return count;
}

class DatamanRepeatedWriteTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		// a performance counter does not count what starts at time zero
		const timespec now{1, 0};
		px4_clock_settime(CLOCK_MONOTONIC, &now);

		char name[] = "dataman";
		char start[] = "start";
		char ram[] = "-r";
		char *argv[] = {name, start, ram};
		ASSERT_EQ(dataman_main(3, argv), 0);
	}

	static void TearDownTestSuite()
	{
		// The server looks at its stop flag when its wait for a request ends, after a second of simulated time.
		std::atomic<bool> stopped{false};
		std::thread clock([&stopped]() {
			for (int seconds = 2; !stopped; seconds++) {
				const timespec now{seconds, 0};
				px4_clock_settime(CLOCK_MONOTONIC, &now);
				system_usleep(1000);
			}
		});

		char name[] = "dataman";
		char stop[] = "stop";
		char *argv[] = {name, stop};
		dataman_main(2, argv);

		stopped = true;
		clock.join();
	}

	void SetUp() override
	{
		// an answer from an earlier test is not an answer to this one
		dataman_response_s response;
		_response_sub.update(&response);
	}

	dataman_request_s writeRequest(uint8_t value) const
	{
		dataman_request_s request{};
		request.timestamp = 1234; // simulated time can stand still between two requests
		request.client_id = 7;
		request.request_type = DM_WRITE;
		request.item = DM_KEY_MISSION_STATE;
		request.index = 0;
		request.data_length = 8;
		memset(request.data, value, request.data_length);
		return request;
	}

	// Sends the request and waits for the server's answer to it.
	bool send(const dataman_request_s &request, dataman_response_s &response)
	{
		_request_pub.publish(request);

		for (int i = 0; i < WAIT_MAX_MS; i++) {
			if (_response_sub.update(&response)) {
				return (response.client_id == request.client_id) && (response.request_type == request.request_type)
				       && (response.item == request.item) && (response.index == request.index);
			}

			system_usleep(1000);
		}

		return false;
	}

	uORB::Publication<dataman_request_s> _request_pub{ORB_ID(dataman_request)};
	uORB::Subscription _response_sub{ORB_ID(dataman_response)};
};

TEST_F(DatamanRepeatedWriteTest, RepeatedWriteIsAnsweredAndNotDoneAgain)
{
	const dataman_request_s request = writeRequest(0x11);
	dataman_response_s response{};
	const int writes_before = writes_done();
	ASSERT_GE(writes_before, 0);

	ASSERT_TRUE(send(request, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	EXPECT_EQ(writes_done(), writes_before + 1);

	// what the client does when simulated time has run on without an answer
	ASSERT_TRUE(send(request, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	ASSERT_TRUE(send(request, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	EXPECT_EQ(writes_done(), writes_before + 1);
}

TEST_F(DatamanRepeatedWriteTest, WriteOfOtherDataAtTheSameTimeIsDone)
{
	dataman_response_s response{};
	const int writes_before = writes_done();

	ASSERT_TRUE(send(writeRequest(0x22), response));
	ASSERT_TRUE(send(writeRequest(0x33), response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	EXPECT_EQ(writes_done(), writes_before + 2);

	dataman_request_s read = writeRequest(0);
	read.request_type = DM_READ;
	ASSERT_TRUE(send(read, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);

	for (unsigned i = 0; i < read.data_length; i++) {
		EXPECT_EQ(response.data[i], 0x33);
	}
}

TEST_F(DatamanRepeatedWriteTest, SameWriteAfterAnotherRequestIsDoneAgain)
{
	const dataman_request_s request = writeRequest(0x44);
	dataman_response_s response{};
	const int writes_before = writes_done();

	ASSERT_TRUE(send(request, response));

	dataman_request_s read = request;
	read.request_type = DM_READ;
	ASSERT_TRUE(send(read, response));

	ASSERT_TRUE(send(request, response));
	EXPECT_EQ(response.status, dataman_response_s::STATUS_SUCCESS);
	EXPECT_EQ(writes_done(), writes_before + 2);
}

} // namespace
