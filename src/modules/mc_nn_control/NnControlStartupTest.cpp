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
 * @file NnControlStartupTest.cpp
 *
 * The observation check runs on every cycle from the first one, before any of the
 * three observation topics has necessarily published. The caches it reads start
 * empty, so that first check reports a missing position instead of reading whatever
 * the memory held.
 */

#include <gtest/gtest.h>
#include <cstring>
#include <memory>
#include <new>

#include "mc_nn_control.hpp"

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/register_ext_component_request.h>

// Pin nav_and_controllers for the process so detaching between tests does not tear down the queue.
class WorkQueueKeeper : public px4::ScheduledWorkItem
{
public:
	WorkQueueKeeper() : ScheduledWorkItem("wq_keeper", px4::wq_configurations::nav_and_controllers) {}

private:
	void Run() override {}
};

static std::unique_ptr<WorkQueueKeeper> work_queue_keeper;

class NnControlStartupTestPeer
{
public:
	static nn_control::ObservationFault checkObservations(MulticopterNeuralNetworkControl &module)
	{
		module.CheckObservations();
		return module._observation_fault;
	}

	static void registerNeuralFlightMode(MulticopterNeuralNetworkControl &module)
	{
		module.RegisterNeuralFlightMode();
	}
};

class NnControlStartupTestEnvironment : public ::testing::Environment
{
public:
	void TearDown() override
	{
		work_queue_keeper.reset();
		px4::WorkQueueManagerStop();
	}
};

static const auto *global_env = ::testing::AddGlobalTestEnvironment(new NnControlStartupTestEnvironment());

class NnControlStartupTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		static bool work_queue_started = false;

		if (!work_queue_started) {
			// The module is a scheduled work item, so its construction needs the work
			// queue manager, and the manager's timer lock needs hrt_init() first
			hrt_init();
			ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
			work_queue_started = true;
		}

		if (!work_queue_keeper) {
			const hrt_abstime wait_start = hrt_absolute_time();

			while (px4::WorkQueueFindOrCreate(px4::wq_configurations::nav_and_controllers) == nullptr) {
				ASSERT_LT(hrt_elapsed_time(&wait_start), 5_s);
				px4_usleep(10_ms);
			}

			work_queue_keeper = std::make_unique<WorkQueueKeeper>();
		}

		param_control_autosave(false);
	}

	void TearDown() override
	{
		const param_t param = param_find("MC_NN_MANL_CTRL");

		if (param != PARAM_INVALID) {
			param_reset_no_notification(param);
		}
	}

	void registerModeWithManualControl(int32_t manual_ctrl, register_ext_component_request_s &request)
	{
		const param_t param = param_find("MC_NN_MANL_CTRL");
		ASSERT_NE(param, PARAM_INVALID);
		ASSERT_EQ(param_set_no_notification(param, &manual_ctrl), 0);

		MulticopterNeuralNetworkControl module;
		uORB::Subscription register_request_sub{ORB_ID(register_ext_component_request)};

		while (register_request_sub.update(&request)) {
		}

		NnControlStartupTestPeer::registerNeuralFlightMode(module);
		ASSERT_TRUE(register_request_sub.update(&request));
	}
};

TEST_F(NnControlStartupTest, nothingPublishedIsReportedAsPositionInvalid)
{
	// The module as it is right after construction, before init() and before any of
	// the observation topics has published. Its storage is filled beforehand so the
	// outcome does not depend on what the stack happened to hold, which is how the
	// caches were read before they were initialised.
	alignas(MulticopterNeuralNetworkControl) static unsigned char storage[sizeof(MulticopterNeuralNetworkControl)];
	memset(storage, 0xff, sizeof(storage));
	MulticopterNeuralNetworkControl *module = new (storage) MulticopterNeuralNetworkControl();

	EXPECT_EQ(NnControlStartupTestPeer::checkObservations(*module), nn_control::ObservationFault::PositionInvalid);

	module->~MulticopterNeuralNetworkControl();
}

TEST_F(NnControlStartupTest, offboardModeRequestsOffboardSetpoints)
{
	register_ext_component_request_s request{};
	ASSERT_NO_FATAL_FAILURE(registerModeWithManualControl(0, request));
	EXPECT_TRUE(request.register_mode);
	EXPECT_TRUE(request.request_offboard_setpoints);
}

TEST_F(NnControlStartupTest, manualControlModeDoesNotRequestOffboardSetpoints)
{
	register_ext_component_request_s request{};
	ASSERT_NO_FATAL_FAILURE(registerModeWithManualControl(1, request));
	EXPECT_TRUE(request.register_mode);
	EXPECT_FALSE(request.request_offboard_setpoints);
}
