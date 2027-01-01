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

#include "mavlink_log_handler.h"

#define LOG_DIR PX4_STORAGEDIR "/log"

class MavlinkLogHandlerTest : public ::testing::Test
{
protected:
	bool accepts(const char *path) { return MavlinkLogHandler::is_in_log_dir(path); }
};

TEST_F(MavlinkLogHandlerTest, AcceptsLogs)
{
	// GIVEN: logs with the names that the logger makes, with and without the time, of a replay and encrypted
	for (const char *path : {
		     LOG_DIR "/2026-12-25/13_45_12.ulg", LOG_DIR "/2026-12-25/13_45_12_replayed.ulg",
		     LOG_DIR "/2026-12-25/13_45_12.ulge", LOG_DIR "/sess001/log100.ulg", LOG_DIR "/sess1000/log999.ulg"
	     }) {
		// WHEN: the path is checked
		// THEN: it is accepted
		EXPECT_TRUE(accepts(path)) << path;
	}
}

TEST_F(MavlinkLogHandlerTest, RefusesOtherDirectories)
{
	// GIVEN: paths outside of the log directory
	for (const char *path : {
		     "/file.ulg", PX4_STORAGEDIR "/file.ulg", PX4_STORAGEDIR "/logs/sess001/log100.ulg", LOG_DIR
	     }) {
		// WHEN: the path is checked
		// THEN: it is refused
		EXPECT_FALSE(accepts(path)) << path;
	}
}

TEST_F(MavlinkLogHandlerTest, RefusesParentDirectories)
{
	// GIVEN: paths that leave the log directory again
	for (const char *path : {
		     LOG_DIR "/../file.ulg", LOG_DIR "/sess001/../../file.ulg", LOG_DIR "/sess001/.."
	     }) {
		// WHEN: the path is checked
		// THEN: it is refused
		EXPECT_FALSE(accepts(path)) << path;
	}
}

TEST_F(MavlinkLogHandlerTest, RefusesRelativeAndEmptyPaths)
{
	// GIVEN: paths that do not start with the log directory
	for (const char *path : {"log/sess001/log100.ulg", "sess001/log100.ulg", "log100.ulg", "../file.ulg", ""}) {
		// WHEN: the path is checked
		// THEN: it is refused
		EXPECT_FALSE(accepts(path)) << path;
	}
}
