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
#include <new>

#include "mc_nn_control.hpp"

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <uORB/Publication.hpp>
#include <uORB/uORBManager.hpp>

class NnControlStartupTestPeer
{
public:
	static nn_control::ObservationFault checkObservations(MulticopterNeuralNetworkControl &module)
	{
		module.CheckObservations();
		return module._observation_fault;
	}

	static int prepareActiveMode(MulticopterNeuralNetworkControl &module, uint8_t mode_id)
	{
		module._sent_mode_registration = true;
		module._mode_id = mode_id;
		module._arming_check_id = 1;
		module._mapping_valid = true;
		module._param_mc_nn_manl_ctrl.set(0);
		return module.InitializeNetwork();
	}

	static void clearSchedule(MulticopterNeuralNetworkControl &module)
	{
		module.ScheduleClear();
	}

	static void runCycle(MulticopterNeuralNetworkControl &module)
	{
		module.Run();
	}

	static nn_control::ObservationFault observationFault(const MulticopterNeuralNetworkControl &module)
	{
		return module._observation_fault;
	}

	static trajectory_setpoint_s trajectorySetpoint(const MulticopterNeuralNetworkControl &module)
	{
		return module._trajectory_setpoint;
	}

	static float inputObservation(const MulticopterNeuralNetworkControl &module, int index)
	{
		return module._input_data[index];
	}
};

class NnControlStartupTestEnvironment : public ::testing::Environment
{
public:
	void TearDown() override
	{
		struct timespec zero_ts {};
		px4_clock_settime(CLOCK_MONOTONIC, &zero_ts);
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
			hrt_work_queue_init();
			ASSERT_TRUE(uORB::Manager::initialize());
			ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
			work_queue_started = true;
		}

		param_control_autosave(false);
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

TEST_F(NnControlStartupTest, verticalAndHorizontalEkfResetAdjustsTrajectorySetpoint)
{
	MulticopterNeuralNetworkControl module;

	if (hrt_absolute_time() == 0) {
		struct timespec ts {};
		ts.tv_sec = 1;
		px4_clock_settime(CLOCK_MONOTONIC, &ts);
	}

	constexpr uint8_t kNeuralModeId = 25;
	ASSERT_EQ(NnControlStartupTestPeer::prepareActiveMode(module, kNeuralModeId), PX4_OK);

	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_local_position_s> pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_attitude_s> att_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> rate_pub{ORB_ID(vehicle_angular_velocity)};

	auto publishObservations = [&](float x, float y, float z,
				       uint8_t xy_reset_counter, float delta_x, float delta_y,
	uint8_t z_reset_counter, float delta_z) {
		const hrt_abstime now = hrt_absolute_time();

		vehicle_local_position_s pos{};
		pos.timestamp = now;
		pos.timestamp_sample = now;
		pos.xy_valid = true;
		pos.z_valid = true;
		pos.v_xy_valid = true;
		pos.v_z_valid = true;
		pos.x = x;
		pos.y = y;
		pos.z = z;
		pos.xy_reset_counter = xy_reset_counter;
		pos.delta_xy[0] = delta_x;
		pos.delta_xy[1] = delta_y;
		pos.z_reset_counter = z_reset_counter;
		pos.delta_z = delta_z;
		pos_pub.publish(pos);

		vehicle_attitude_s att{};
		att.timestamp = now;
		att.timestamp_sample = now;
		att.q[0] = 1.f;
		att_pub.publish(att);

		vehicle_angular_velocity_s rate{};
		rate.timestamp = now;
		rate.timestamp_sample = now;
		rate_pub.publish(rate);
	};

	// Pre-entry observation with non-zero initial reset counters (must latch without shifting).
	publishObservations(1.f, 2.f, -0.05f, 1, 5.f, -3.f, 2, 18.f);
	NnControlStartupTestPeer::runCycle(module);

	// Enter Neural Control at (1, 2, -0.05).
	vehicle_status_s status{};
	status.timestamp = hrt_absolute_time();
	status.nav_state = kNeuralModeId;
	status_pub.publish(status);
	publishObservations(1.f, 2.f, -0.05f, 1, 5.f, -3.f, 2, 18.f);
	NnControlStartupTestPeer::runCycle(module);

	ASSERT_EQ(NnControlStartupTestPeer::observationFault(module), nn_control::ObservationFault::None);
	EXPECT_NEAR(NnControlStartupTestPeer::inputObservation(module, 2), 0.f, 1e-4f);

	// EKF resets vertical origin by +18 m and horizontal origin by (+4, -6) m.
	publishObservations(5.f, -4.f, 17.95f, 2, 4.f, -6.f, 3, 18.f);
	NnControlStartupTestPeer::runCycle(module);

	ASSERT_EQ(NnControlStartupTestPeer::observationFault(module), nn_control::ObservationFault::None);
	const trajectory_setpoint_s sp = NnControlStartupTestPeer::trajectorySetpoint(module);
	EXPECT_NEAR(sp.position[0], 5.f, 1e-4f);
	EXPECT_NEAR(sp.position[1], -4.f, 1e-4f);
	EXPECT_NEAR(sp.position[2], 17.95f, 1e-4f);
	EXPECT_NEAR(NnControlStartupTestPeer::inputObservation(module, 0), 0.f, 1e-4f);
	EXPECT_NEAR(NnControlStartupTestPeer::inputObservation(module, 1), 0.f, 1e-4f);
	EXPECT_NEAR(NnControlStartupTestPeer::inputObservation(module, 2), 0.f, 1e-4f);

	NnControlStartupTestPeer::clearSchedule(module);
}
