/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file DatamanInTheBootTest.cpp
 *
 * Modules that need dataman in the boot of a PX4 that a program steps. The test stands in for dataman. Time stands still, so nothing that waits
 * for a time to pass goes on.
 */

#include <gtest/gtest.h>

#include <dataman_client/DatamanClient.hpp>
#include <drivers/drv_hrt.h>

#include <stdlib.h>
#include <thread>

extern "C" int mavlink_main(int argc, char *argv[]);

class DatamanInTheBootTest : public ::testing::Test
{
protected:
	DatamanInTheBootTest()
	{
		setenv("PX4_SIM_FD", "0", 1);
		hrt_init();
		EXPECT_TRUE(px4_lockstep_has_program());
	}

	/** Wait for a request, at most 10 s. @return whether there is one */
	bool receive()
	{
		for (int i = 0; i < 100000; i++) {
			if (_requests.update(&request)) { return true; }

			system_usleep(100);
		}

		return false;
	}

	/** Do what the last request asks for, with items that are empty */
	void answer()
	{
		dataman_response_s response{};
		response.client_id = request.client_id;
		response.request_type = request.request_type;
		response.item = request.item;
		response.index = request.index;

		if (request.request_type == DM_GET_ID) {
			response.client_id = ++_clients;
			memcpy(response.data, &request.timestamp, sizeof(request.timestamp));
		}

		_answers.publish(response);
	}

	void answer_somebody_else()
	{
		dataman_response_s response{};
		response.client_id = 7;
		response.request_type = DM_READ;
		_answers.publish(response);
	}

	dataman_request_s request{};

private:
	uORB::Subscription _requests{ORB_ID(dataman_request)};
	uORB::Publication<dataman_response_s> _answers{ORB_ID(dataman_response)};
	uint16_t _clients{0};
};

TEST_F(DatamanInTheBootTest, AClientAsksAgainWhenAnotherOneGetsAnAnswer)
{
	// GIVEN: a module that waits for its first answer
	std::thread module([]() { DatamanClient client; });
	EXPECT_TRUE(receive());

	// WHEN: dataman answers somebody else. Each topic holds one message, so the request or its answer may be lost
	answer_somebody_else();

	// THEN: the module asks once more
	EXPECT_TRUE(receive());
	EXPECT_EQ(request.request_type, DM_GET_ID);

	// WHEN: the answer is for the module
	answer();

	// THEN: it goes on
	module.join();
}

TEST_F(DatamanInTheBootTest, MavlinkHasStartedWhenItsCommandReturns)
{
	const auto start_mavlink = [this]() {
		std::thread([this]() {
			for (int wait = 300000; receive(); wait = 0) {
				system_usleep(wait);
				answer();
			}
		}).detach();
		char command[] = "mavlink", start[] = "start", udp[] = "-x", port[] = "-u", number[] = "18999";
		char *arguments[] {command, start, udp, port, number, nullptr};
		return mavlink_main(5, arguments);
	};

	// GIVEN: a computer that is so busy that dataman needs 300 ms for its first answer
	// WHEN: the startup script starts a link
	// THEN: the command waits for it, so that the `mavlink stream` behind it finds the link
	EXPECT_EXIT(_exit(start_mavlink()), ::testing::ExitedWithCode(0), "");
}
