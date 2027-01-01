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
 * @file MulticopterPositionControlTest.cpp
 *
 * An estimator reset steps the local position estimate and publishes the delta.
 * The setpoint has to move by the same delta, otherwise the controller reads the
 * step as tracking error and flies the vehicle to correct for something that
 * never moved.
 */

#include <gtest/gtest.h>

#include "MulticopterPositionControl.hpp"

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>

#include <memory>

#include <matrix/math.hpp>
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_constraints.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>

using namespace time_literals;

// PX4 destroys a work queue when its last WorkItem detaches, so one keeper item pins
// the queue for the whole process. It has to go before the manager stops, otherwise it
// outlives its queue holding a dangling pointer.
class WorkQueueKeeper : public px4::ScheduledWorkItem
{
public:
	WorkQueueKeeper() : ScheduledWorkItem("wq_keeper", px4::wq_configurations::nav_and_controllers) {}

private:
	void Run() override {}
};

static std::unique_ptr<WorkQueueKeeper> work_queue_keeper;

class MulticopterPositionControlTestEnvironment : public ::testing::Environment
{
public:
	void SetUp() override { setvbuf(stdout, nullptr, _IONBF, 0); }
	void TearDown() override
	{
		work_queue_keeper.reset();
		px4::WorkQueueManagerStop();
	}
};

static const auto *global_env = ::testing::AddGlobalTestEnvironment(new MulticopterPositionControlTestEnvironment());

class MulticopterPositionControlTestPeer
{
public:
	static void adjustSetpointForEKFResets(MulticopterPositionControl &controller,
					       const vehicle_local_position_s &vehicle_local_position,
					       trajectory_setpoint_s &setpoint)
	{
		trajectory_setpoint_s unused_fallback{};
		controller.adjustSetpointForEKFResets(vehicle_local_position, setpoint, unused_fallback);
	}

	static void adjustSetpointForEKFResets(MulticopterPositionControl &controller,
					       const vehicle_local_position_s &vehicle_local_position,
					       trajectory_setpoint_s &setpoint,
					       trajectory_setpoint_s &fallback_setpoint)
	{
		controller.adjustSetpointForEKFResets(vehicle_local_position, setpoint, fallback_setpoint);
	}

	static void setVelocityFilterState(MulticopterPositionControl &controller, const matrix::Vector2f &xy, float z)
	{
		controller._vel_xy_lp_filter.reset(xy);
		controller._vel_z_lp_filter.reset(z);
	}

	static matrix::Vector2f velocityFilterStateXy(const MulticopterPositionControl &controller)
	{
		return controller._vel_xy_lp_filter.getState();
	}

	static float velocityFilterStateZ(const MulticopterPositionControl &controller)
	{
		return controller._vel_z_lp_filter.getState();
	}

	// One control cycle driven from the test thread. Run() re-arms itself on the work
	// queue, so the schedule is cleared again to keep the cycle in the test's hands.
	static void runOnce(MulticopterPositionControl &controller)
	{
		controller.Run();
		controller.ScheduleClear();
	}

	static const trajectory_setpoint_s &lastValidSetpoint(const MulticopterPositionControl &controller)
	{
		return controller._last_valid_setpoint;
	}

	// The controller only falls back to the stored setpoint while it is younger than 200 ms of
	// wall clock, and it only moves a setpoint that is older than the local position sample of
	// the cycle. A test that drives two cycles in a row is about neither, so it restamps the
	// stored setpoint to sit inside both windows however long the runner takes between them.
	static void restampLastValidSetpointBefore(MulticopterPositionControl &controller, hrt_abstime sample_timestamp)
	{
		controller._last_valid_setpoint.timestamp = sample_timestamp - 1_ms;
	}
};

class MulticopterPositionControlTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// the controller attaches to the work queue at construction
		static bool wq_manager_started = false;

		if (!wq_manager_started) {
			// Run() re-arms a timer callout every cycle. The callout worker takes the timer
			// lock twice, and without hrt_init() that lock is not recursive, so the worker
			// deadlocks on Linux the first time a callout comes due and the process never exits.
			hrt_init();
			hrt_work_queue_init();
			ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
			wq_manager_started = true;
		}

		if (!work_queue_keeper) {
			const hrt_abstime wait_start = hrt_absolute_time();

			while (px4::WorkQueueFindOrCreate(px4::wq_configurations::nav_and_controllers) == nullptr) {
				ASSERT_LT(hrt_elapsed_time(&wait_start), 5_s);
				px4_usleep(10_ms);
			}

			work_queue_keeper = std::make_unique<WorkQueueKeeper>();
		}

		_controller = new MulticopterPositionControl();
		ASSERT_NE(_controller, nullptr);
	}

	void TearDown() override
	{
		delete _controller;
		_controller = nullptr;
	}

protected:
	// A local position sample that is newer than the setpoint, which is what the
	// adjustment requires before it will touch anything.
	vehicle_local_position_s makeLocalPosition() const
	{
		vehicle_local_position_s local_position{};
		local_position.timestamp = hrt_absolute_time();
		return local_position;
	}

	// A valid in-flight estimate for driving Run(). The limits are left unset so the
	// controller's own parameters apply.
	vehicle_local_position_s makeFlyingLocalPosition() const
	{
		vehicle_local_position_s local_position{};
		local_position.timestamp = hrt_absolute_time();
		local_position.timestamp_sample = local_position.timestamp;
		local_position.xy_valid = true;
		local_position.z_valid = true;
		local_position.v_xy_valid = true;
		local_position.v_z_valid = true;
		local_position.x = 10.f;
		local_position.y = 20.f;
		local_position.z = -30.f;
		local_position.vxy_max = NAN;
		local_position.vz_max = NAN;
		local_position.hagl_min = NAN;
		return local_position;
	}

	trajectory_setpoint_s makeSetpoint() const
	{
		trajectory_setpoint_s setpoint{};
		setpoint.timestamp = hrt_absolute_time() - 100_ms;
		setpoint.position[0] = 10.f;
		setpoint.position[1] = 20.f;
		setpoint.position[2] = -30.f;
		setpoint.velocity[0] = 1.f;
		setpoint.velocity[1] = 2.f;
		setpoint.velocity[2] = 3.f;
		setpoint.yaw = 0.5f;
		return setpoint;
	}

	MulticopterPositionControl *_controller{nullptr};
};

TEST_F(MulticopterPositionControlTest, NoResetLeavesTheSetpointAlone)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	trajectory_setpoint_s setpoint = makeSetpoint();
	const trajectory_setpoint_s original = setpoint;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[0], original.position[0]);
	EXPECT_FLOAT_EQ(setpoint.position[1], original.position[1]);
	EXPECT_FLOAT_EQ(setpoint.position[2], original.position[2]);
	EXPECT_FLOAT_EQ(setpoint.yaw, original.yaw);
}

TEST_F(MulticopterPositionControlTest, VerticalResetShiftsTheSetpointByTheSameDelta)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s setpoint = makeSetpoint();
	const float expected = setpoint.position[2] + local_position.delta_z;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[2], expected);
	// only the axis that was reset moves
	EXPECT_FLOAT_EQ(setpoint.position[0], 10.f);
	EXPECT_FLOAT_EQ(setpoint.position[1], 20.f);
}

TEST_F(MulticopterPositionControlTest, HorizontalResetShiftsTheSetpointByTheSameDelta)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.xy_reset_counter = 1;
	local_position.delta_xy[0] = 2.5f;
	local_position.delta_xy[1] = -3.5f;

	trajectory_setpoint_s setpoint = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[0], 12.5f);
	EXPECT_FLOAT_EQ(setpoint.position[1], 16.5f);
	EXPECT_FLOAT_EQ(setpoint.position[2], -30.f);
}

TEST_F(MulticopterPositionControlTest, VelocityResetShiftsTheVelocitySetpoint)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.vxy_reset_counter = 1;
	local_position.delta_vxy[0] = 0.5f;
	local_position.delta_vxy[1] = -0.25f;
	local_position.vz_reset_counter = 1;
	local_position.delta_vz = 0.75f;

	trajectory_setpoint_s setpoint = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.velocity[0], 1.5f);
	EXPECT_FLOAT_EQ(setpoint.velocity[1], 1.75f);
	EXPECT_FLOAT_EQ(setpoint.velocity[2], 3.75f);
}

// Without the latch the setpoint would move by another delta on every cycle.
TEST_F(MulticopterPositionControlTest, SameResetIsNotAppliedTwice)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s setpoint = makeSetpoint();
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);
	const float after_first = setpoint.position[2];

	local_position.timestamp = hrt_absolute_time();
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[2], after_first);
}

// A setpoint newer than the estimate sample was produced in the post-reset frame.
TEST_F(MulticopterPositionControlTest, SetpointNewerThanTheEstimateIsNotShifted)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.timestamp = local_position.timestamp + 100_ms;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[2], -30.f);
}

// Otherwise the next real setpoint would be shifted by a reset that predates it.
TEST_F(MulticopterPositionControlTest, UnsetSetpointIsNotShiftedAndStillLatchesTheCounter)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s empty{};
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, empty);
	EXPECT_FLOAT_EQ(empty.position[2], 0.f);

	trajectory_setpoint_s setpoint = makeSetpoint();
	local_position.timestamp = hrt_absolute_time();
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[2], -30.f);
}

TEST_F(MulticopterPositionControlTest, HeadingResetShiftsYawAndWraps)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.heading_reset_counter = 1;
	local_position.delta_heading = 3.f;

	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.yaw = 3.f;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	// 3 + 3 is outside +-pi, so it wraps to 6 - 2*pi rather than staying at 6
	EXPECT_NEAR(setpoint.yaw, -0.283185307f, 1e-6f);
}

// The guard is a strict less-than: a setpoint stamped with the sample does not predate it.
TEST_F(MulticopterPositionControlTest, SetpointStampedWithTheEstimateIsNotShifted)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.timestamp = local_position.timestamp;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.position[2], -30.f);
}

// Otherwise the next setpoint would be shifted by a reset that happened before it existed.
TEST_F(MulticopterPositionControlTest, SkippedShiftStillLatchesTheCounter)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s newer = makeSetpoint();
	newer.timestamp = local_position.timestamp + 100_ms;
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, newer);
	EXPECT_FLOAT_EQ(newer.position[2], -30.f);

	trajectory_setpoint_s older = makeSetpoint();
	local_position.timestamp = hrt_absolute_time();
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, older);

	EXPECT_FLOAT_EQ(older.position[2], -30.f);
}

// A switch to another estimator instance changes all five counters in one sample.
TEST_F(MulticopterPositionControlTest, AllCountersChangingInOneSampleShiftEveryAxis)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.vxy_reset_counter = 1;
	local_position.delta_vxy[0] = 0.25f;
	local_position.delta_vxy[1] = -0.5f;
	local_position.vz_reset_counter = 1;
	local_position.delta_vz = 0.75f;
	local_position.xy_reset_counter = 1;
	local_position.delta_xy[0] = 2.5f;
	local_position.delta_xy[1] = -3.5f;
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;
	local_position.heading_reset_counter = 1;
	local_position.delta_heading = 0.25f;

	trajectory_setpoint_s setpoint = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	EXPECT_FLOAT_EQ(setpoint.velocity[0], 1.25f);
	EXPECT_FLOAT_EQ(setpoint.velocity[1], 1.5f);
	EXPECT_FLOAT_EQ(setpoint.velocity[2], 3.75f);
	EXPECT_FLOAT_EQ(setpoint.position[0], 12.5f);
	EXPECT_FLOAT_EQ(setpoint.position[1], 16.5f);
	EXPECT_FLOAT_EQ(setpoint.position[2], -31.5f);
	EXPECT_FLOAT_EQ(setpoint.yaw, 0.75f);
}

// If the filter state stayed behind, the filtered velocity would carry a step the vehicle never flew.
TEST_F(MulticopterPositionControlTest, VelocityResetCarriesTheVelocityFilterState)
{
	MulticopterPositionControlTestPeer::setVelocityFilterState(*_controller, matrix::Vector2f(4.f, -2.f), 1.f);

	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.vxy_reset_counter = 1;
	local_position.delta_vxy[0] = 0.5f;
	local_position.delta_vxy[1] = -1.5f;
	local_position.vz_reset_counter = 1;
	local_position.delta_vz = 0.25f;

	trajectory_setpoint_s setpoint = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	const matrix::Vector2f filter_xy = MulticopterPositionControlTestPeer::velocityFilterStateXy(*_controller);
	EXPECT_FLOAT_EQ(filter_xy(0), 4.5f);
	EXPECT_FLOAT_EQ(filter_xy(1), -3.5f);
	EXPECT_FLOAT_EQ(MulticopterPositionControlTestPeer::velocityFilterStateZ(*_controller), 1.25f);
}

// The timestamp guard decides whether a setpoint predates the reset, which says nothing
// about the measured velocity the filters track.
TEST_F(MulticopterPositionControlTest, FilterStateIsCarriedEvenWhenTheSetpointShiftIsSkipped)
{
	MulticopterPositionControlTestPeer::setVelocityFilterState(*_controller, matrix::Vector2f(4.f, -2.f), 1.f);

	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.vxy_reset_counter = 1;
	local_position.delta_vxy[0] = 0.5f;
	local_position.delta_vxy[1] = -1.5f;
	local_position.vz_reset_counter = 1;
	local_position.delta_vz = 0.25f;

	// newer than the estimate, so the guard rejects the setpoint shift
	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.timestamp = local_position.timestamp + 100_ms;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, setpoint);

	// the setpoint is untouched
	EXPECT_FLOAT_EQ(setpoint.velocity[0], 1.f);
	EXPECT_FLOAT_EQ(setpoint.velocity[2], 3.f);

	// but the filters still moved with the estimate
	const matrix::Vector2f filter_xy = MulticopterPositionControlTestPeer::velocityFilterStateXy(*_controller);
	EXPECT_FLOAT_EQ(filter_xy(0), 4.5f);
	EXPECT_FLOAT_EQ(filter_xy(1), -3.5f);
	EXPECT_FLOAT_EQ(MulticopterPositionControlTestPeer::velocityFilterStateZ(*_controller), 1.25f);
}

// The counters are latched once per reset, so a fallback not shifted in this call is never shifted.
TEST_F(MulticopterPositionControlTest, FallbackSetpointIsShiftedInTheSameCycleAsTheCurrentOne)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;
	local_position.xy_reset_counter = 1;
	local_position.delta_xy[0] = 2.5f;
	local_position.delta_xy[1] = -3.5f;

	trajectory_setpoint_s current = makeSetpoint();
	trajectory_setpoint_s last_valid = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, current, last_valid);

	EXPECT_FLOAT_EQ(current.position[2], -31.5f);
	EXPECT_FLOAT_EQ(last_valid.position[2], -31.5f);
	EXPECT_FLOAT_EQ(last_valid.position[0], 12.5f);
	EXPECT_FLOAT_EQ(last_valid.position[1], 16.5f);
}

TEST_F(MulticopterPositionControlTest, FallbackSetpointIsNotShiftedTwice)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s current = makeSetpoint();
	trajectory_setpoint_s last_valid = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, current, last_valid);
	EXPECT_FLOAT_EQ(last_valid.position[2], -31.5f);

	local_position.timestamp = hrt_absolute_time();
	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, current, last_valid);

	EXPECT_FLOAT_EQ(last_valid.position[2], -31.5f);
}

// The two setpoints carry different timestamps, so each needs its own guard decision.
TEST_F(MulticopterPositionControlTest, FallbackSetpointHonoursItsOwnTimestampGuard)
{
	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;

	trajectory_setpoint_s current = makeSetpoint();
	trajectory_setpoint_s last_valid = makeSetpoint();
	last_valid.timestamp = local_position.timestamp + 100_ms;

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, current, last_valid);

	EXPECT_FLOAT_EQ(current.position[2], -31.5f);
	EXPECT_FLOAT_EQ(last_valid.position[2], -30.f);
}

TEST_F(MulticopterPositionControlTest, VelocityFilterMovesOnceWhenBothSetpointsAreAdjusted)
{
	MulticopterPositionControlTestPeer::setVelocityFilterState(*_controller, matrix::Vector2f(4.f, -2.f), 1.f);

	vehicle_local_position_s local_position = makeLocalPosition();
	local_position.vxy_reset_counter = 1;
	local_position.delta_vxy[0] = 0.5f;
	local_position.delta_vxy[1] = -1.5f;
	local_position.vz_reset_counter = 1;
	local_position.delta_vz = 0.25f;

	trajectory_setpoint_s current = makeSetpoint();
	trajectory_setpoint_s last_valid = makeSetpoint();

	MulticopterPositionControlTestPeer::adjustSetpointForEKFResets(*_controller, local_position, current, last_valid);

	const matrix::Vector2f filter_xy = MulticopterPositionControlTestPeer::velocityFilterStateXy(*_controller);
	EXPECT_FLOAT_EQ(filter_xy(0), 4.5f);
	EXPECT_FLOAT_EQ(filter_xy(1), -3.5f);
	EXPECT_FLOAT_EQ(MulticopterPositionControlTestPeer::velocityFilterStateZ(*_controller), 1.25f);
}

// The cases above pass the helper their own fallback; this one checks the fallback Run() stores and flies.
TEST_F(MulticopterPositionControlTest, RunMovesTheStoredFallbackWithAResetAndFliesIt)
{
	uORB::Publication<vehicle_control_mode_s> control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_land_detected_s> land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_local_position_s> local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<trajectory_setpoint_s> setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription local_position_setpoint_sub{ORB_ID(vehicle_local_position_setpoint)};

	// skip the takeoff ramp, the fallback path only runs once the controller is in flight
	param_control_autosave(false);
	const param_t throw_param = param_find("COM_THROW_EN");
	ASSERT_NE(throw_param, PARAM_INVALID);
	int32_t throw_enabled = 1;
	ASSERT_EQ(param_set(throw_param, &throw_enabled), PX4_OK);

	vehicle_control_mode_s control_mode{};
	control_mode.timestamp = hrt_absolute_time() - 10_ms;
	control_mode.flag_armed = true;
	control_mode.flag_multicopter_position_control_enabled = true;
	control_mode_pub.publish(control_mode);

	vehicle_land_detected_s land_detected{};
	land_detected.timestamp = control_mode.timestamp;
	land_detected_pub.publish(land_detected);

	// GIVEN: one cycle with a usable setpoint, which the controller stores as its fallback
	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.timestamp = hrt_absolute_time() - 1_ms;
	setpoint_pub.publish(setpoint);
	local_position_pub.publish(makeFlyingLocalPosition());
	MulticopterPositionControlTestPeer::runOnce(*_controller);

	const trajectory_setpoint_s &fallback = MulticopterPositionControlTestPeer::lastValidSetpoint(*_controller);
	ASSERT_FLOAT_EQ(fallback.position[0], 10.f);
	ASSERT_FLOAT_EQ(fallback.position[1], 20.f);
	ASSERT_FLOAT_EQ(fallback.position[2], -30.f);

	// WHEN: the estimate resets and the setpoint of the same cycle is unusable
	vehicle_local_position_s local_position = makeFlyingLocalPosition();
	MulticopterPositionControlTestPeer::restampLastValidSetpointBefore(*_controller, local_position.timestamp);

	trajectory_setpoint_s unusable = PositionControl::empty_trajectory_setpoint;
	unusable.timestamp = local_position.timestamp - 1_ms;
	setpoint_pub.publish(unusable);

	local_position.xy_reset_counter = 1;
	local_position.delta_xy[0] = 2.5f;
	local_position.delta_xy[1] = -3.5f;
	local_position.z_reset_counter = 1;
	local_position.delta_z = -1.5f;
	local_position_pub.publish(local_position);
	MulticopterPositionControlTestPeer::runOnce(*_controller);

	// THEN: the stored fallback moved by the reset
	EXPECT_FLOAT_EQ(fallback.position[0], 12.5f);
	EXPECT_FLOAT_EQ(fallback.position[1], 16.5f);
	EXPECT_FLOAT_EQ(fallback.position[2], -31.5f);

	// and the controller flew the moved fallback rather than the unusable setpoint
	vehicle_local_position_setpoint_s flown{};
	ASSERT_TRUE(local_position_setpoint_sub.update(&flown));
	EXPECT_FLOAT_EQ(flown.x, 12.5f);
	EXPECT_FLOAT_EQ(flown.y, 16.5f);
	EXPECT_FLOAT_EQ(flown.z, -31.5f);

	int32_t throw_disabled = 0;
	param_set(throw_param, &throw_disabled);
}

// Arming in a mode without altitude control must not skip spoolup while landed, otherwise
// switching to an altitude-controlled takeoff right after arming starts the ramp immediately.
TEST_F(MulticopterPositionControlTest, SpoolupIsHonoredWhenTakeoffFollowsArmingInManual)
{
	uORB::Publication<vehicle_control_mode_s> control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_land_detected_s> land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_local_position_s> local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<trajectory_setpoint_s> setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<vehicle_constraints_s> constraints_pub{ORB_ID(vehicle_constraints)};
	uORB::Subscription takeoff_status_sub{ORB_ID(takeoff_status)};

	// a throw launch skips the takeoff handling on purpose
	param_control_autosave(false);
	const param_t throw_param = param_find("COM_THROW_EN");
	ASSERT_NE(throw_param, PARAM_INVALID);
	int32_t throw_disabled = 0;
	ASSERT_EQ(param_set(throw_param, &throw_disabled), PX4_OK);

	float spoolup_time_s = 0.f;
	ASSERT_EQ(param_get(param_find("COM_SPOOLUP_TIME"), &spoolup_time_s), PX4_OK);
	ASSERT_GT(spoolup_time_s, 0.5f);
	const hrt_abstime spoolup_time = static_cast<hrt_abstime>(spoolup_time_s * 1e6f);

	// The takeoff handling runs on the estimate's sample time, so the cycles below are placed
	// on that clock relative to arming rather than on how long the runner takes between them.
	const hrt_abstime armed_at = hrt_absolute_time();

	const auto run_cycle = [&](hrt_abstime sample_time) {
		vehicle_local_position_s local_position = makeFlyingLocalPosition();
		local_position.timestamp = sample_time;
		local_position.timestamp_sample = sample_time;
		local_position.z = 0.f;
		local_position_pub.publish(local_position);
		MulticopterPositionControlTestPeer::runOnce(*_controller);

		takeoff_status_s takeoff_status{};
		takeoff_status_sub.copy(&takeoff_status);
		return takeoff_status.takeoff_state;
	};

	vehicle_land_detected_s land_detected{};
	land_detected.timestamp = armed_at;
	land_detected.landed = true;
	land_detected_pub.publish(land_detected);

	// GIVEN: armed on the ground in a mode without altitude control
	vehicle_control_mode_s control_mode{};
	control_mode.timestamp = armed_at;
	control_mode.flag_armed = true;
	control_mode_pub.publish(control_mode);

	EXPECT_EQ(run_cycle(armed_at), takeoff_status_s::TAKEOFF_STATE_SPOOLUP);

	// WHEN: takeoff is requested in an altitude-controlled mode before spoolup has elapsed
	const hrt_abstime takeoff_requested_at = armed_at + spoolup_time / 2;

	control_mode.timestamp = takeoff_requested_at;
	control_mode.flag_multicopter_position_control_enabled = true;
	control_mode.flag_control_position_enabled = true;
	control_mode.flag_control_velocity_enabled = true;
	control_mode.flag_control_altitude_enabled = true;
	control_mode.flag_control_climb_rate_enabled = true;
	control_mode_pub.publish(control_mode);

	vehicle_constraints_s constraints{};
	constraints.timestamp = takeoff_requested_at;
	constraints.speed_up = 1.f;
	constraints.speed_down = 1.f;
	constraints.want_takeoff = true;
	constraints_pub.publish(constraints);

	trajectory_setpoint_s setpoint = PositionControl::empty_trajectory_setpoint;
	setpoint.timestamp = takeoff_requested_at;
	setpoint.position[0] = 10.f;
	setpoint.position[1] = 20.f;
	setpoint.position[2] = -2.f;
	setpoint_pub.publish(setpoint);

	// THEN: the vehicle keeps spooling up until the deadline
	EXPECT_EQ(run_cycle(takeoff_requested_at), takeoff_status_s::TAKEOFF_STATE_SPOOLUP);
	EXPECT_EQ(run_cycle(armed_at + spoolup_time - 1_ms), takeoff_status_s::TAKEOFF_STATE_SPOOLUP);

	// and only then starts the takeoff ramp
	EXPECT_EQ(run_cycle(armed_at + spoolup_time), takeoff_status_s::TAKEOFF_STATE_RAMPUP);
}

// A throw usually comes soon after arming, so once the land detector reports the vehicle
// airborne the takeoff handling goes to flight without waiting out the spoolup.
TEST_F(MulticopterPositionControlTest, ThrowLaunchFliesOnceAirborneBeforeSpoolupEnds)
{
	uORB::Publication<vehicle_control_mode_s> control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_land_detected_s> land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_local_position_s> local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<trajectory_setpoint_s> setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Subscription takeoff_status_sub{ORB_ID(takeoff_status)};

	param_control_autosave(false);
	const param_t throw_param = param_find("COM_THROW_EN");
	ASSERT_NE(throw_param, PARAM_INVALID);
	int32_t throw_enabled = 1;
	ASSERT_EQ(param_set(throw_param, &throw_enabled), PX4_OK);

	const hrt_abstime armed_at = hrt_absolute_time();

	const auto run_cycle = [&](hrt_abstime sample_time) {
		vehicle_local_position_s local_position = makeFlyingLocalPosition();
		local_position.timestamp = sample_time;
		local_position.timestamp_sample = sample_time;
		local_position_pub.publish(local_position);
		MulticopterPositionControlTestPeer::runOnce(*_controller);

		takeoff_status_s takeoff_status{};
		takeoff_status_sub.copy(&takeoff_status);
		return takeoff_status.takeoff_state;
	};

	vehicle_control_mode_s control_mode{};
	control_mode.timestamp = armed_at;
	control_mode.flag_armed = true;
	control_mode.flag_multicopter_position_control_enabled = true;
	control_mode.flag_control_position_enabled = true;
	control_mode.flag_control_velocity_enabled = true;
	control_mode.flag_control_altitude_enabled = true;
	control_mode.flag_control_climb_rate_enabled = true;
	control_mode_pub.publish(control_mode);

	trajectory_setpoint_s setpoint = makeSetpoint();
	setpoint.timestamp = armed_at;
	setpoint_pub.publish(setpoint);

	// GIVEN: armed for a throw launch, held still so the land detector reports landed
	vehicle_land_detected_s land_detected{};
	land_detected.timestamp = armed_at;
	land_detected.landed = true;
	land_detected_pub.publish(land_detected);

	// THEN: no thrust until the throw
	EXPECT_EQ(run_cycle(armed_at), takeoff_status_s::TAKEOFF_STATE_SPOOLUP);

	// WHEN: thrown, the land detector reports airborne
	land_detected.timestamp = armed_at + 100_ms;
	land_detected.landed = false;
	land_detected_pub.publish(land_detected);

	// THEN: straight to flight, well within the spoolup time
	EXPECT_EQ(run_cycle(armed_at + 100_ms), takeoff_status_s::TAKEOFF_STATE_FLIGHT);

	int32_t throw_disabled = 0;
	param_set(throw_param, &throw_disabled);
}

// Lifting off in Acro before the spoolup time passed and then switching to an altitude-controlled
// mode with a centered stick must keep flying. Holding the state in spoolup would replace the
// setpoint with the no-thrust command, and with want_takeoff false it would stay there after the
// spoolup time passed too.
TEST_F(MulticopterPositionControlTest, AcroLiftoffBeforeSpoolupKeepsFlyingInAltitudeControl)
{
	uORB::Publication<vehicle_control_mode_s> control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_land_detected_s> land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_local_position_s> local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<trajectory_setpoint_s> setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<vehicle_constraints_s> constraints_pub{ORB_ID(vehicle_constraints)};
	uORB::Subscription takeoff_status_sub{ORB_ID(takeoff_status)};

	param_control_autosave(false);
	const param_t throw_param = param_find("COM_THROW_EN");
	ASSERT_NE(throw_param, PARAM_INVALID);
	int32_t throw_disabled = 0;
	ASSERT_EQ(param_set(throw_param, &throw_disabled), PX4_OK);

	float spoolup_time_s = 0.f;
	ASSERT_EQ(param_get(param_find("COM_SPOOLUP_TIME"), &spoolup_time_s), PX4_OK);
	ASSERT_GT(spoolup_time_s, 0.5f);
	const hrt_abstime spoolup_time = static_cast<hrt_abstime>(spoolup_time_s * 1e6f);

	const hrt_abstime armed_at = hrt_absolute_time();

	const auto run_cycle = [&](hrt_abstime sample_time) {
		vehicle_local_position_s local_position = makeFlyingLocalPosition();
		local_position.timestamp = sample_time;
		local_position.timestamp_sample = sample_time;
		local_position_pub.publish(local_position);
		MulticopterPositionControlTestPeer::runOnce(*_controller);

		takeoff_status_s takeoff_status{};
		takeoff_status_sub.copy(&takeoff_status);
		return takeoff_status.takeoff_state;
	};

	// GIVEN: armed on the ground in Acro
	vehicle_land_detected_s land_detected{};
	land_detected.timestamp = armed_at;
	land_detected.landed = true;
	land_detected_pub.publish(land_detected);

	vehicle_control_mode_s control_mode{};
	control_mode.timestamp = armed_at;
	control_mode.flag_armed = true;
	control_mode.flag_control_rates_enabled = true;
	control_mode_pub.publish(control_mode);

	EXPECT_EQ(run_cycle(armed_at), takeoff_status_s::TAKEOFF_STATE_SPOOLUP);

	// WHEN: it lifts off before the spoolup time passed
	const hrt_abstime liftoff_at = armed_at + spoolup_time / 4;
	land_detected.timestamp = liftoff_at;
	land_detected.landed = false;
	land_detected_pub.publish(land_detected);

	EXPECT_EQ(run_cycle(liftoff_at), takeoff_status_s::TAKEOFF_STATE_FLIGHT);

	// AND: switches to an altitude-controlled mode with a centered stick, still within the spoolup time
	const hrt_abstime switch_at = armed_at + spoolup_time / 2;

	control_mode.timestamp = switch_at;
	control_mode.flag_multicopter_position_control_enabled = true;
	control_mode.flag_control_altitude_enabled = true;
	control_mode.flag_control_climb_rate_enabled = true;
	control_mode.flag_control_attitude_enabled = true;
	control_mode_pub.publish(control_mode);

	vehicle_constraints_s constraints{};
	constraints.timestamp = switch_at;
	constraints.speed_up = 1.f;
	constraints.speed_down = 1.f;
	constraints.want_takeoff = false;
	constraints_pub.publish(constraints);

	trajectory_setpoint_s setpoint = PositionControl::empty_trajectory_setpoint;
	setpoint.timestamp = switch_at;
	setpoint.velocity[2] = 0.f;
	setpoint_pub.publish(setpoint);

	// THEN: it keeps flying, also after the spoolup time passed
	EXPECT_EQ(run_cycle(switch_at), takeoff_status_s::TAKEOFF_STATE_FLIGHT);
	EXPECT_EQ(run_cycle(armed_at + spoolup_time + 100_ms), takeoff_status_s::TAKEOFF_STATE_FLIGHT);
}
