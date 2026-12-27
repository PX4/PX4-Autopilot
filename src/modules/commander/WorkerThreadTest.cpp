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
 * @file WorkerThreadTest.cpp
 *
 * The background tasks of commander in a flight that repeats (PX4_SIM_REPEAT=1), in which one thread runs at a time
 */

#include <gtest/gtest.h>

#include "worker_thread.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/time.h>

#include <cstdlib>

// Before main(), which uses semaphores already
static const int repeat_is_set = setenv("PX4_SIM_REPEAT", "1", 1) + setenv("PX4_SIM_PORT", "1", 1);

TEST(WorkerThread, WaitsForItsTurn)
{
	ASSERT_EQ(repeat_is_set, 0);
	px4_lockstep_enter();
	{
		// GIVEN: commander, which has its turn
		WorkerThread worker;

		// WHEN: it starts a task
		worker.startTask(WorkerThread::Request::ParamLoadDefault);
		system_usleep(50000);

		// THEN: that runs when commander waits
		EXPECT_FALSE(worker.hasResult());
		px4_lockstep_wait_for_components();
		EXPECT_TRUE(worker.hasResult());

		// WHEN: commander ends right behind the start of another one
		worker.getResultAndReset();
		worker.startTask(WorkerThread::Request::ParamLoadDefault);
	}

	// THEN: it has waited for the end of the task
	px4_lockstep_leave();
}
