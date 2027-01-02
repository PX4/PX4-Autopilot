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
 * @file lockstep_repeat_test.cpp
 *
 * PX4_SIM_REPEAT=1 with PX4's own tasks, semaphores, sleeps and work queues. See lockstep_turns_test.cpp for the scheduler itself.
 */

#include "../../../px4_daemon/pxh.h"

#include <drivers/drv_hrt.h>
#include <gtest/gtest.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/sem.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionBlocking.hpp>
#include <uORB/topics/log_message.h>

#include <atomic>
#include <cstdlib>
#include <functional>
#include <string>
#include <thread>

extern std::function<void(apps_map_type &apps)> stub_init_app_map_callback;

// Before main(), which uses semaphores already
static const int repeat_is_set = setenv("PX4_SIM_REPEAT", "1", 1) + setenv("PX4_SIM_PORT", "1", 1);

namespace
{

std::string order;
hrt_abstime now{0};
std::atomic<bool> stop_clock{false};
px4_sem_t semaphore;

px4_task_t start(const char *name, px4_main_t entry)
{
	return px4_task_spawn_cmd(name, SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 4000, entry, nullptr);
}

void step(hrt_abstime time)
{
	timespec ts;
	abstime_to_ts(&ts, time);
	px4_clock_settime(CLOCK_MONOTONIC, &ts);
	px4_lockstep_wait_for_components();
	now = time;
}

/** Steps until stop_clock is set */
int clock_main(int, char *[])
{
	while (!stop_clock) { step(now + 1000); }

	return 0;
}

class Letter : public px4::WorkItem
{
public:
	Letter() : WorkItem("letter", px4::wq_configurations::test1) {}
	~Letter() override { Deinit(); }

private:
	void Run() override
	{
		order += 'a';
		px4_usleep(10000);
		order += 'b';
	}
};

} // namespace

TEST(LockstepRepeat, TasksSleepsAndSemaphores)
{
	ASSERT_EQ(repeat_is_set, 0);
	px4_sem_init(&semaphore, 0, 0);

	// GIVEN: a command of the startup script that starts two tasks, one of which sleeps
	px4_lockstep_enter();
	const px4_task_t waits = start("waits", [](int, char *[]) { px4_sem_wait(&semaphore); order += 'd'; return 0; });
	const px4_task_t sleeps = start("sleeps", [](int, char *[]) {
		px4_usleep(100);
		order += 'a';
		px4_usleep(100);
		order += 'b';
		px4_usleep(1000);
		px4_sem_post(&semaphore);
		order += 'c';
		return 0;
	});
	EXPECT_EQ(order, "");
	px4_usleep(1);
	EXPECT_EQ(order, "");

	// WHEN: the command gives its turn away once more while time stands still
	px4_usleep(1);

	// THEN: the first sleep is over
	EXPECT_EQ(order, "a");

	// WHEN: the simulation starts
	step(4000);

	// THEN: so is the second one, and from now on time counts
	EXPECT_EQ(order, "ab");
	step(4900);
	EXPECT_EQ(order, "ab");

	// WHEN: the time of the third one comes, and the task wakes the other one
	step(5000);

	// THEN: that one runs when the first one is done
	EXPECT_EQ(order, "abcd");
	EXPECT_EQ(px4_task_join(waits), 0);
	EXPECT_EQ(px4_task_join(sleeps), 0);
	px4_lockstep_leave();
	px4_sem_destroy(&semaphore);
}

TEST(LockstepRepeat, ThreadThatTakesNoPart)
{
	// GIVEN: a thread that PX4 has not created
	px4_lockstep_enter();
	EXPECT_TRUE(px4_lockstep_takes_part());
	step(now + 4000);
	std::atomic<bool> is_done{false};
	std::thread thread([&is_done]() {
		EXPECT_FALSE(px4_lockstep_takes_part());
		px4_usleep(10000);
		is_done = true;
	});

	// WHEN: this one goes from step to step
	while (!is_done) { step(now + 1000); }

	// THEN: the simulated sleep of the other one ends, although nobody has given it a turn
	thread.join();
	px4_lockstep_leave();
}

TEST(LockstepRepeat, CommandsTakePart)
{
	// GIVEN: a command that says whether it takes part
	stub_init_app_map_callback = [](apps_map_type & apps) { apps["ask"] = [](int, char *[]) { return px4_lockstep_takes_part() ? 1 : 0; }; };

	// WHEN: a thread that takes none runs it, as the one of the startup script does
	const int answer = px4_daemon::Pxh::process_line("ask", true);

	// THEN: the thread takes part as long as the command runs
	EXPECT_EQ(answer, 1);
	EXPECT_FALSE(px4_lockstep_takes_part());
}

TEST(LockstepRepeat, WorkQueues)
{
	// GIVEN: time goes on whenever nobody has something to do
	order.clear();
	px4_lockstep_enter();
	step(now + 1000);
	const px4_task_t clock = start("clock", clock_main);
	ASSERT_EQ(px4::WorkQueueManagerStart(), 0); // it can sleep in simulated time

	// WHEN: a work item on a new queue runs, and is deleted while it sleeps in the middle of its work
	Letter *const letter = new Letter();
	letter->ScheduleNow();
	px4_usleep(1000);
	EXPECT_EQ(order, "a");
	delete letter;

	// THEN: that has waited for the end of the work
	EXPECT_EQ(order, "ab");
	EXPECT_EQ(px4::WorkQueueManagerStop(), 0);
	stop_clock = true;
	EXPECT_EQ(px4_task_join(clock), 0);
	px4_lockstep_leave();
}

TEST(LockstepRepeat, TextsFromOutsideAreNotPublished)
{
	// GIVEN: a program that reads PX4's texts
	px4_log_initialize();
	uORB::Subscription texts{ORB_ID(log_message)};
	log_message_s text{};
	EXPECT_TRUE(texts.update(&text));

	// WHEN: a thread that takes no part says something
	PX4_INFO("from outside");

	// THEN: it is not published
	EXPECT_FALSE(texts.update(&text));

	// WHEN: the thread takes part
	px4_lockstep_enter();
	PX4_INFO("from inside");
	px4_lockstep_leave();

	// THEN: it is
	EXPECT_TRUE(texts.update(&text));
}

TEST(LockstepRepeat, BlockingSubscription)
{
	// GIVEN: a task that waits for a topic
	order.clear();
	px4_lockstep_enter();
	const px4_task_t reader = start("reader", [](int, char *[]) {
		uORB::SubscriptionBlocking<log_message_s> texts{ORB_ID(log_message)};
		log_message_s text;

		while (texts.update(&text)) {} // older ones

		order += texts.updateBlocking(text) ? 'b' : '!';
		return 0;
	});
	step(now + 1000);
	EXPECT_EQ(order, "");

	// WHEN: somebody publishes it
	PX4_INFO("new");
	order += 'a';
	step(now + 1000);

	// THEN: it wakes up when that one is done
	EXPECT_EQ(order, "ab");
	EXPECT_EQ(px4_task_join(reader), 0);
	px4_lockstep_leave();
}
