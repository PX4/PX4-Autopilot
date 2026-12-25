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

#include <px4_platform_common/module.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>

// A module whose task needs some time until it has created the object
class SlowModule : public ModuleBase
{
public:
	static ModuleBase::Descriptor desc;
	static useconds_t startup_time;
	static px4::atomic_bool hold; ///< keeps the task from creating the object
	static px4::atomic_bool finish;
	static px4::atomic_bool finished;

	static int task_spawn(int argc, char *argv[])
	{
		desc.task_id = px4_task_spawn_cmd("slow_module", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 2000,
						  (px4_main_t)&run_trampoline, (char *const *)argv);
		return desc.task_id < 0 ? -1 : 0;
	}

	static int custom_command(int argc, char *argv[]) { return desc.object.load() ? 0 : 1; }
	static int print_usage(const char *reason = nullptr) { return 0; }

	static ModuleBase *instantiate(int argc, char *argv[])
	{
		px4_usleep(startup_time);

		while (hold.load()) {
			px4_usleep(1000);
		}

		return new SlowModule();
	}

	static int run_trampoline(int argc, char *argv[])
	{
		return ModuleBase::run_trampoline_impl(desc, instantiate, argc, argv);
	}

	void run() override
	{
		while (!should_exit() && !finish.load()) {
			px4_usleep(1000);
		}

		finished.store(true);
	}
};

ModuleBase::Descriptor SlowModule::desc{task_spawn, custom_command, print_usage};
useconds_t SlowModule::startup_time{0};
px4::atomic_bool SlowModule::hold{false};
px4::atomic_bool SlowModule::finish{false};
px4::atomic_bool SlowModule::finished{false};

class ModuleBaseTest : public ::testing::Test
{
protected:
	static int command(const char *name)
	{
		char *argv[] = {const_cast<char *>("slow_module"), const_cast<char *>(name), nullptr};
		return ModuleBase::main(SlowModule::desc, 2, argv);
	}

	void start(useconds_t startup_time, bool hold = false)
	{
		SlowModule::startup_time = startup_time;
		SlowModule::hold.store(hold);
		SlowModule::finish.store(false);
		SlowModule::finished.store(false);
		ASSERT_EQ(command("start"), 0);
		_task = SlowModule::desc.task_id;
		ASSERT_EQ(SlowModule::desc.object.load(), nullptr);
	}

	void TearDown() override
	{
		SlowModule::finish.store(true);
		SlowModule::hold.store(false);
		px4_task_join(_task);
	}

	px4_task_t _task{-1};
};

TEST_F(ModuleBaseTest, StopRightAfterStart)
{
	// GIVEN: a module that has just been started, without an object yet
	start(50000);

	// WHEN: it is stopped
	EXPECT_EQ(command("stop"), 0);

	// THEN: its task has ended
	EXPECT_TRUE(SlowModule::finished.load());
	EXPECT_FALSE(ModuleBase::is_running(SlowModule::desc));
}

TEST_F(ModuleBaseTest, CommandRightAfterStart)
{
	// GIVEN: a module that has just been started, without an object yet
	start(50000);

	// WHEN: it gets another command
	// THEN: the command finds the object
	EXPECT_EQ(command("on"), 0);
}

TEST_F(ModuleBaseTest, StatusRightAfterStart)
{
	// GIVEN: a module that has just been started, without an object yet
	start(50000);

	// WHEN: we ask for its status
	// THEN: it runs
	EXPECT_EQ(command("status"), 0);
}

TEST_F(ModuleBaseTest, CommandWhileStartTakesTooLong)
{
	// GIVEN: a module that needs more time for its start than a command waits
	start(0, true);

	// WHEN: it gets another command
	// THEN: the command fails and does not run without the object
	EXPECT_EQ(command("on"), -1);
	EXPECT_TRUE(ModuleBase::is_running(SlowModule::desc));
}

TEST_F(ModuleBaseTest, StopWhileStartTakesTooLong)
{
	// GIVEN: a module that needs more time for its start than a command waits
	start(0, true);

	// WHEN: it is stopped
	// THEN: the command fails, and the module does not look stopped
	EXPECT_EQ(command("stop"), -1);
	EXPECT_TRUE(ModuleBase::is_running(SlowModule::desc));

	// WHEN: it has started and is stopped again
	SlowModule::hold.store(false);
	EXPECT_EQ(command("stop"), 0);

	// THEN: its task has ended
	EXPECT_TRUE(SlowModule::finished.load());
	EXPECT_FALSE(ModuleBase::is_running(SlowModule::desc));
}
