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
 * The logger and its writer thread wait for the disk, not for simulated time: in lockstep the time
 * stands still until the logger is done with the current step.
 */

#include <gtest/gtest.h>

#include <stdlib.h>
#include <unistd.h>

#include <atomic>
#include <thread>

#include <px4_platform_common/time.h>

#include "log_writer_file.h"

using namespace px4::logger;

class LogWriterFileTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// GIVEN: simulated time that stands still, and a log that must not lose any data
		set_time(1);
		ASSERT_EQ(_writer.thread_start(), 0);
		_writer.set_need_reliable_transfer(true);
	}

	void TearDown() override
	{
		// If a thread waits for the time, it needs the time to go on
		std::atomic<bool> stopped{false};
		std::thread clock([&stopped]() {
			for (int seconds = 2; !stopped; ++seconds) {
				set_time(seconds);
				system_usleep(1000);
			}
		});

		if (_logger.joinable()) {
			_logger.join();
		}

		system_usleep(20000); // the writer thread goes idle
		_writer.thread_stop();
		stopped = true;
		clock.join();
	}

	static void set_time(int seconds)
	{
		const timespec now{seconds, 0};
		px4_clock_settime(CLOCK_MONOTONIC, &now);
	}

	// Write a lot more than the buffer can hold and return whether that ends
	bool write_messages()
	{
		_logger = std::thread([this]() {
			uint8_t message[MESSAGE_SIZE] {};

			for (int i = 0; i < NUM_MESSAGES; ++i) {
				_writer.lock();
				_writer.write_message(LogType::Full, message, sizeof(message));
				_writer.unlock();
			}

			_done = true;
		});

		for (int ms = 0; ms < 5000 && !_done; ++ms) {
			system_usleep(1000);
		}

		return _done;
	}

	static constexpr size_t MESSAGE_SIZE = 250;
	static constexpr int NUM_MESSAGES = 200;

	LogWriterFile _writer{4096};
	std::thread _logger;
	std::atomic<bool> _done{false};
};

TEST_F(LogWriterFileTest, FullBuffer)
{
	// WHEN: the messages do not fit into the buffer
	char filename[] = "/tmp/px4_log_writer_file_test_XXXXXX";
	const int fd = mkstemp(filename);
	ASSERT_NE(fd, -1);
	ASSERT_TRUE(_writer.start_log(LogType::Full, filename));

	// THEN: all of them get into the file
	EXPECT_TRUE(write_messages());
	_writer.stop_log(LogType::Full);
	off_t size = 0;

	for (int ms = 0; ms < 2000 && size < (off_t)(MESSAGE_SIZE * NUM_MESSAGES); ++ms) {
		system_usleep(1000);
		size = lseek(fd, 0, SEEK_END);
	}

	EXPECT_EQ(size, (off_t)(MESSAGE_SIZE * NUM_MESSAGES));
	close(fd);
	unlink(filename);
}

TEST_F(LogWriterFileTest, FullDisk)
{
	if (access("/dev/full", W_OK) != 0) {
		GTEST_SKIP() << "no /dev/full";
	}

	// WHEN: the file can not be written
	ASSERT_TRUE(_writer.start_log(LogType::Full, "/dev/full"));

	// THEN: the logger gives up on it
	EXPECT_TRUE(write_messages());
	EXPECT_TRUE(_writer.had_write_error());
}
