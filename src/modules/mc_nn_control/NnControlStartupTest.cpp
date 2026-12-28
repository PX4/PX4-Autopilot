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

TEST_F(NnControlStartupTest, reenteringNeuralControlWithoutManualCtrlResetsStaleSetpoint)
{
	MulticopterNeuralNetworkControl module;

	if (hrt_absolute_time() == 0) {
		struct timespec ts {};
		ts.tv_sec = 1;
		px4_clock_settime(CLOCK_MONOTONIC, &ts);
	}

	constexpr uint8_t kNeuralModeId = 25;
	constexpr uint8_t kOtherModeId = 2;
	ASSERT_EQ(NnControlStartupTestPeer::prepareActiveMode(module, kNeuralModeId), PX4_OK);

	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_local_position_s> pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_attitude_s> att_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> rate_pub{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<trajectory_setpoint_s> sp_pub{ORB_ID(trajectory_setpoint)};

	auto publishValidObservations = [&](float x, float y, float z) {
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

	auto publishMode = [&](uint8_t nav_state) {
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.nav_state = nav_state;
		status_pub.publish(status);
	};

	// First entry into Neural Control at (1, 2, -3) with no external setpoint.
	publishValidObservations(1.f, 2.f, -3.f);
	publishMode(kNeuralModeId);
	NnControlStartupTestPeer::runCycle(module);

	ASSERT_EQ(NnControlStartupTestPeer::observationFault(module), nn_control::ObservationFault::None);
	trajectory_setpoint_s sp = NnControlStartupTestPeer::trajectorySetpoint(module);
	EXPECT_FLOAT_EQ(sp.position[0], 1.f);
	EXPECT_FLOAT_EQ(sp.position[1], 2.f);
	EXPECT_FLOAT_EQ(sp.position[2], -3.f);

	// Leave Neural Control, move to (10, 20, -5), and publish a velocity-only (NaN position) setpoint.
	publishMode(kOtherModeId);
	publishValidObservations(10.f, 20.f, -5.f);
	NnControlStartupTestPeer::runCycle(module);

	trajectory_setpoint_s nan_sp{};
	nan_sp.timestamp = hrt_absolute_time();
	nan_sp.position[0] = NAN;
	nan_sp.position[1] = NAN;
	nan_sp.position[2] = NAN;
	nan_sp.yaw = NAN;
	sp_pub.publish(nan_sp);

	// Re-enter Neural Control at (12, 22, -6): must hold current position, not stale (1, 2, -3).
	publishValidObservations(12.f, 22.f, -6.f);
	publishMode(kNeuralModeId);
	NnControlStartupTestPeer::runCycle(module);

	ASSERT_EQ(NnControlStartupTestPeer::observationFault(module), nn_control::ObservationFault::None);
	sp = NnControlStartupTestPeer::trajectorySetpoint(module);
	EXPECT_FLOAT_EQ(sp.position[0], 12.f);
	EXPECT_FLOAT_EQ(sp.position[1], 22.f);
	EXPECT_FLOAT_EQ(sp.position[2], -6.f);

	// Leave again and re-enter with a fresh finite external setpoint (30, 40, -8): must use it.
	publishMode(kOtherModeId);
	publishValidObservations(15.f, 25.f, -7.f);
	NnControlStartupTestPeer::runCycle(module);

	trajectory_setpoint_s finite_sp{};
	finite_sp.timestamp = hrt_absolute_time();
	finite_sp.position[0] = 30.f;
	finite_sp.position[1] = 40.f;
	finite_sp.position[2] = -8.f;
	finite_sp.yaw = 0.f;
	sp_pub.publish(finite_sp);

	publishValidObservations(16.f, 26.f, -7.f);
	publishMode(kNeuralModeId);
	NnControlStartupTestPeer::runCycle(module);

	ASSERT_EQ(NnControlStartupTestPeer::observationFault(module), nn_control::ObservationFault::None);
	sp = NnControlStartupTestPeer::trajectorySetpoint(module);
	EXPECT_FLOAT_EQ(sp.position[0], 30.f);
	EXPECT_FLOAT_EQ(sp.position[1], 40.f);
	EXPECT_FLOAT_EQ(sp.position[2], -8.f);

	NnControlStartupTestPeer::clearSchedule(module);
}
