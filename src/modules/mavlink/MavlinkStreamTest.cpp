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
 * Tests for the scheduling of MAVLink streams, in particular of streams that are due but have nothing to send.
 */

#include <gtest/gtest.h>

#include "mavlink_main.h"

using namespace time_literals;

class FakeStream : public MavlinkStream
{
public:
	explicit FakeStream(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	const char *get_name() const override { return "FAKE"; }
	uint16_t get_id() override { return 0; }
	unsigned get_size() override { return 0; }

	bool has_data{false};
	int attempts{0};
	int sent{0};

private:
	bool send() override
	{
		attempts++;

		if (!has_data) {
			return false;
		}

		sent++;
		return true;
	}
};

class MavlinkStreamTest : public ::testing::Test
{
protected:
	// The tests share one instance: a new one waits 1 s for dataman, which does not run here.
	static void SetUpTestSuite()
	{
		// Normally created by Mavlink::start(); the Mavlink constructor needs it.
		if (Mavlink::_event_buffer == nullptr) {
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

	static constexpr hrt_abstime LOOP_INTERVAL{1_ms};

	// Run the stream like the main loop of the module does, which skips update() if it would do nothing
	void run(hrt_abstime duration)
	{
		for (const hrt_abstime end = _now + duration; _now < end; _now += LOOP_INTERVAL) {
			if (_stream.needs_update(_now)) {
				_stream.update(_now);
			}
		}
	}

	static Mavlink *_mavlink;
	FakeStream _stream{_mavlink};
	hrt_abstime _now{hrt_absolute_time()};
};

Mavlink *MavlinkStreamTest::_mavlink = nullptr;

TEST_F(MavlinkStreamTest, NothingToSendIsNotRetriedOnEveryLoop)
{
	// GIVEN: a 1 Hz stream that is due but has nothing to send
	_stream.set_interval(1_s);
	run(1100_ms);
	_stream.attempts = 0;

	// WHEN: the module runs for one second
	run(1_s);

	// THEN: it tries every 20 ms instead of on each of the 1000 loops
	EXPECT_NEAR(_stream.attempts, 50, 1);
}

TEST_F(MavlinkStreamTest, SendsSoonAfterDataArrives)
{
	const struct {
		int interval;
		hrt_abstime max_delay;
	} cases[] = {{1_s, 20_ms}, {200_ms, 20_ms}, {100_ms, 10_ms}, {20_ms, 2_ms}, {4_ms, 1_ms}};

	for (const auto &test_case : cases) {
		// GIVEN: a stream that has been waiting for data
		_stream.has_data = false;
		_stream.set_interval(test_case.interval);
		run(3 * test_case.interval);
		_stream.sent = 0;

		// WHEN: data arrives
		_stream.has_data = true;
		run(test_case.max_delay + LOOP_INTERVAL);

		// THEN: it is sent within a tenth of the interval, and 20 ms at most
		EXPECT_GE(_stream.sent, 1) << "interval " << test_case.interval;
	}
}

TEST_F(MavlinkStreamTest, KeepsUpWithDataAtTheStreamRate)
{
	for (const int interval : {4_ms, 10_ms, 20_ms, 100_ms, 200_ms}) {
		// GIVEN: a topic published at the rate of the stream
		_stream.has_data = false;
		_stream.set_interval(interval);
		run(2 * interval);
		_stream.sent = 0;

		// WHEN: each sample can be sent once
		static constexpr int SAMPLES = 50;

		for (int i = 0; i < SAMPLES; i++) {
			const int sent_before = _stream.sent;
			_stream.has_data = true;

			for (int elapsed = 0; elapsed < interval; elapsed += LOOP_INTERVAL) {
				run(LOOP_INTERVAL);

				if (_stream.sent != sent_before) {
					_stream.has_data = false;
				}
			}
		}

		// THEN: no sample is lost
		EXPECT_GE(_stream.sent, SAMPLES - 1) << "interval " << interval;
	}
}

TEST_F(MavlinkStreamTest, UnlimitedRateTriesOnEveryLoop)
{
	// GIVEN: a stream without rate limit, for example for camera triggers
	_stream.set_interval(-1);

	// WHEN: it has nothing to send
	run(100_ms);

	// THEN: it is not delayed
	EXPECT_NEAR(_stream.attempts, 100, 1);
}

TEST_F(MavlinkStreamTest, ChangingIntervalCancelsPendingRetry)
{
	// A failed attempt at 1 Hz schedules the next retry 20 ms later.
	_stream.set_interval(1_s);
	_now += 1_s;
	run(LOOP_INTERVAL);
	ASSERT_EQ(_stream.attempts, 1);

	// Restoring unlimited rate should send the new data on the very next loop.
	_stream.set_interval(-1);
	_stream.has_data = true;
	run(LOOP_INTERVAL);
	EXPECT_EQ(_stream.sent, 1);
}

TEST_F(MavlinkStreamTest, ResetLastSentTriesImmediately)
{
	// GIVEN: a stream that waits for its next attempt
	_stream.set_interval(1_s);
	run(1100_ms);
	_stream.attempts = 0;

	// WHEN: a message has to be sent immediately
	_stream.reset_last_sent();
	run(10_ms);

	// THEN: it tries on every loop
	EXPECT_EQ(_stream.attempts, 10);
}
