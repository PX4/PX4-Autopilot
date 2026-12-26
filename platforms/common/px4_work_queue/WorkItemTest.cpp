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

#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>

class SlowWorkItem : public px4::WorkItem
{
public:
	SlowWorkItem() : WorkItem("slow", px4::wq_configurations::lp_default) {}

	using WorkItem::Deinit;

	std::atomic<bool> running{false};

private:
	void Run() override
	{
		running = true;
		system_usleep(20000);
	}
};

// In lockstep, simulated time stands still until all work queues are done with a step.
TEST(WorkItemTest, CreateAndDeinitWhileTimeStandsStill)
{
	px4::WorkQueueManagerStart();

	// GIVEN: simulated time that stands still
	timespec now{1, 0};
	px4_clock_settime(CLOCK_MONOTONIC, &now);

	// WHEN: a thread creates a work item on a new queue, and takes it off again while it runs
	std::atomic<bool> done{false};
	std::thread thread([&done]() {
		SlowWorkItem item;
		item.ScheduleNow();

		while (!item.running) {
			system_usleep(100);
		}

		item.Deinit();
		done = true;
	});

	// THEN: this does not wait for the time
	for (int ms = 0; ms < 2000 && !done; ++ms) {
		system_usleep(1000);
	}

	EXPECT_TRUE(done);

	// If it does, it needs the time to go on, and so does WorkQueueManagerStop()
	std::atomic<bool> joined{false};
	std::thread clock([&]() {
		while (!joined) {
			now.tv_sec++;
			px4_clock_settime(CLOCK_MONOTONIC, &now);
			system_usleep(1000);
		}
	});

	thread.join();
	px4::WorkQueueManagerStop();
	joined = true;
	clock.join();
}
