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
 * Unit tests of the VehicleIMU accel/gyro window helpers.
 */

#include <gtest/gtest.h>

#include "VehicleIMU.hpp"

using sensors::VehicleIMU;

TEST(VehicleIMUTiming, AccelCaughtUpLargeTimestamps)
{
	// ~28 h after boot: a float sum of absolute timestamps would only resolve ~8 ms here
	const hrt_abstime t = 100'000'000'000ULL;
	// accel interval 1250 us, timestamp jitter margin 200 us
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t, t, 1250.f));
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t - 1049, t, 1250.f));
	EXPECT_FALSE(VehicleIMU::AccelCaughtUp(t - 1050, t, 1250.f)); // the next accel sample may still fall in the window
	EXPECT_FALSE(VehicleIMU::AccelCaughtUp(t - 1250, t, 1250.f)); // shared FIFO: same-timestamp accel not published yet
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t + 5000, t, 1250.f)); // accel ahead of the gyro
}
