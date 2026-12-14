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
 * Functional test for the EKF2 instance selector, replaying the failure
 * pattern from https://github.com/PX4/PX4-Autopilot/issues/27013.
 *
 * to run: make tests TESTFILTER=EKF2Selector
 */

#include <gtest/gtest.h>

#include "EKF2Selector.hpp"
#include "EKF2SensorSelection.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/estimator_status.h>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/sensors_status.h>
#include <uORB/topics/sensors_status_imu.h>

using namespace time_literals;

// filter_fault_flags bit 10: bad vertical accelerometer data
static constexpr uint32_t kFaultBadAccVertical = (1u << 10);

static constexpr uint32_t kAccelDeviceIdBase = 1000;
static constexpr uint32_t kGyroDeviceIdBase = 2000;
static constexpr uint32_t kMagDeviceIdBase = 3000;

// The test steps the selector itself on simulated time. No work queue is
// started, so neither its scheduling nor its uORB callbacks run it.
class EKF2SelectorTestable : public EKF2Selector
{
public:
	using EKF2Selector::Update;
};

class EKF2SelectorTest : public ::testing::Test
{
public:
	// what one estimator instance publishes each cycle
	struct Status {
		bool publish;
		float test_ratio;
		uint32_t fault_flags;
	};

	static constexpr Status kGood{true, 0.1f, 0};
	static constexpr Status kWarned{true, 2.f, 0}; // nominally healthy, failing test ratio
	static constexpr Status kFaulted{true, 0.1f, kFaultBadAccVertical};
	static constexpr Status kSilent{false, 0.f, 0};

	// test ratios closer to each other than EKF2_SEL_ERR_RED
	static constexpr Status kSlightlyWorse{true, 0.3f, 0};
	static constexpr Status kSlightlyBetter{true, 0.2f, 0};

	static constexpr hrt_abstime kStep{10_ms}; // the selector's update period

	// shared across tests: a fresh PublicationMulti per test would advertise
	// new uORB instances while the selector watches 0..N
	static void SetUpTestSuite()
	{
		for (auto &pub : _status_pub) {
			ASSERT_TRUE(pub.advertise());
		}
	}

	void SetUp() override
	{
		settleBaseline();
	}

	void publishStatus(int instance, const Status &s)
	{
		if (!s.publish) {
			return;
		}

		estimator_status_s status{};
		status.timestamp_sample = _now;
		status.accel_device_id = kAccelDeviceIdBase + _imu_index[instance];
		status.gyro_device_id = kGyroDeviceIdBase + _imu_index[instance];
		status.mag_device_id = kMagDeviceIdBase + _mag_index[instance];
		status.vel_test_ratio = s.test_ratio;
		status.pos_test_ratio = s.test_ratio;
		status.hgt_test_ratio = s.test_ratio;
		status.filter_fault_flags = s.fault_flags;
		status.timestamp = _now;
		(instance >= 2 ? _extra_pub[instance - 2] : _status_pub[instance]).publish(status);
	}

	// one selector cycle: advance the clock, publish, run the selector
	void step(const Status &s0, const Status &s1, const Status &s2 = kSilent, const Status &s3 = kSilent)
	{
		_now += kStep;
		publishStatus(0, s0);
		publishStatus(1, s1);
		publishStatus(2, s2);
		publishStatus(3, s3);
		_imu_status.timestamp = _now;
		_imu_status_pub.publish(_imu_status);
#if defined(CONFIG_EKF2_MAGNETOMETER)
		_mag_status.timestamp = _now;
		_mag_status_pub.publish(_mag_status);
#endif // CONFIG_EKF2_MAGNETOMETER
		_selector.Update(_now);
	}

	// the first two IMUs are the ones the two instances use
	void setImuCount(uint8_t imu_count)
	{
		for (uint8_t i = 0; i < imu_count; i++) {
			_imu_status.accel_device_ids[i] = kAccelDeviceIdBase + i;
			_imu_status.gyro_device_ids[i] = kGyroDeviceIdBase + i;
			_imu_status.accel_health[i] = sensors_status_imu_s::HEALTH_OK;
			_imu_status.gyro_health[i] = sensors_status_imu_s::HEALTH_OK;
		}
	}

	// lowest relative test ratio of instance 1 while it does slightly better than the primary
	float lowestRelativeTestRatioOfSlightlyBetterInstance()
	{
		const hrt_abstime start = _now;
		float lowest = INFINITY;

		// longer than the 1 s status period, to see a status even when nothing changes
		while (_now < start + 1500_ms) {
			step(kSlightlyWorse, kSlightlyBetter);

			const estimator_selector_status_s status = selectorStatus();

			if (status.timestamp > start) {
				lowest = fminf(lowest, status.relative_test_ratio[1]);
			}
		}

		return lowest;
	}

	void runFor(hrt_abstime duration, const Status &s0, const Status &s1)
	{
		const hrt_abstime start = _now;

		while (_now < start + duration) {
			step(s0, s1);
		}
	}

	// step until the selector picks the instance or the timeout passes,
	// returns the simulated time it took
	hrt_abstime runUntilPrimary(uint8_t instance, hrt_abstime timeout, const Status &s0, const Status &s1)
	{
		const hrt_abstime start = _now;

		while ((_now < start + timeout) && (primaryInstance() != instance)) {
			step(s0, s1);
		}

		return _now - start;
	}

	// a fresh selector picks instance 0 and both pass the 1 s health hysteresis
	void settleBaseline()
	{
		const hrt_abstime start = _now;

		runFor(1500_ms, kGood, kGood);

		const estimator_selector_status_s status = selectorStatus();
		ASSERT_GT(status.timestamp, start) << "no status from this test's selector";
		ASSERT_EQ(status.primary_instance, 0);
		ASSERT_EQ(status.instances_available, 2);
		ASSERT_TRUE(status.healthy[0]);
		ASSERT_TRUE(status.healthy[1]);
	}

	// peg instance 0's test ratio until the selector switches to instance 1
	void degradeUntilSwitched()
	{
		runUntilPrimary(1, 15_s, kWarned, kGood);
		ASSERT_EQ(primaryInstance(), 1) << "selector never switched away from the degraded primary";
	}

	estimator_selector_status_s selectorStatus()
	{
		estimator_selector_status_s status{};
		_selector_status_sub.copy(&status);
		return status;
	}

	uint8_t primaryInstance() { return selectorStatus().primary_instance; }
	uint32_t instanceChangedCount() { return selectorStatus().instance_changed_count; }

	// Starts well after boot: the selector treats a never selected instance as
	// last selected at time 0 and holds it off for 10 s after that. The clock
	// keeps running across tests so that no sample left on uORB by an earlier
	// test is in the future of a later one.
	static hrt_abstime _now;
	static uORB::PublicationMulti<estimator_status_s> _status_pub[2];

	uint8_t _imu_index[4] {0, 1, 2, 3};
	uint8_t _mag_index[4] {0, 0, 0, 0};
	// Per-test publishers so two-instance tests never see stale extra instances on uORB.
	uORB::PublicationMulti<estimator_status_s> _extra_pub[2] {{ORB_ID(estimator_status)}, {ORB_ID(estimator_status)}};
	EKF2SelectorTestable _selector;
	uORB::Subscription _selector_status_sub{ORB_ID(estimator_selector_status)};

	// published every cycle, so that a selector never starts on the sample of an earlier test
	sensors_status_imu_s _imu_status{};
	uORB::Publication<sensors_status_imu_s> _imu_status_pub{ORB_ID(sensors_status_imu)};
#if defined(CONFIG_EKF2_MAGNETOMETER)
	sensors_status_s _mag_status {};
	uORB::Publication<sensors_status_s> _mag_status_pub{ORB_ID(sensors_status_mag)};
#endif // CONFIG_EKF2_MAGNETOMETER
};

hrt_abstime EKF2SelectorTest::_now{100_s};
uORB::PublicationMulti<estimator_status_s> EKF2SelectorTest::_status_pub[2] {
	{ORB_ID(estimator_status)},
	{ORB_ID(estimator_status)},
};

// two healthy instances: no churn
TEST_F(EKF2SelectorTest, staysOnHealthyInstance)
{
	const uint32_t switches = instanceChangedCount();

	runFor(5_s, kGood, kGood);

	EXPECT_EQ(primaryInstance(), 0);
	EXPECT_EQ(instanceChangedCount(), switches);
}

// a hard fault on the primary fails over immediately to a clean alternative
TEST_F(EKF2SelectorTest, cleanFallbackIsImmediate)
{
	const hrt_abstime switched_after = runUntilPrimary(1, 5_s, kFaulted, kGood);

	EXPECT_EQ(primaryInstance(), 1);
	EXPECT_LT(switched_after, 1_s); // immediate, not the warned-fallback delay
}

// the switch-away half of b7efd4f947 still works
TEST_F(EKF2SelectorTest, switchesAwayFromDegradedPrimary)
{
	ASSERT_NO_FATAL_FAILURE(degradeUntilSwitched());
}

// the issue 27013 pattern: brief faults on the primary must not bounce the
// selector to a nominally healthy instance with a pegged test ratio
TEST_F(EKF2SelectorTest, noFallbackToSustainedWarnedInstance)
{
	ASSERT_NO_FATAL_FAILURE(degradeUntilSwitched());
	const uint32_t switches_before = instanceChangedCount();

	// clear windows exceed the 1 s healthy hysteresis, so these are three
	// separate faults, not one long unhealthy episode
	for (int cycle = 0; cycle < 3; cycle++) {
		runFor(800_ms, kWarned, kFaulted); // faulted primary, diverged alternative
		runFor(1600_ms, kWarned, kGood);   // fault clears, primary re-heals
	}

	EXPECT_EQ(primaryInstance(), 1);
	EXPECT_EQ(instanceChangedCount(), switches_before); // no whipsaw
}

// a timed out primary falls back to the warned instance without delay
TEST_F(EKF2SelectorTest, timedOutPrimaryFallsBackImmediately)
{
	ASSERT_NO_FATAL_FAILURE(degradeUntilSwitched());

	// primary goes silent, only the warned instance 0 keeps publishing
	const hrt_abstime switched_after = runUntilPrimary(0, 3_s, kWarned, kSilent);

	EXPECT_EQ(primaryInstance(), 0);
	EXPECT_LT(switched_after, 1_s); // well within the 5 s warned-fallback delay
}

// a persistently faulted primary still falls back to the warned instance
TEST_F(EKF2SelectorTest, sustainedFaultFallsBackEventually)
{
	ASSERT_NO_FATAL_FAILURE(degradeUntilSwitched());

	runFor(7_s, kWarned, kFaulted);

	EXPECT_EQ(primaryInstance(), 0);
}

// an advantage below EKF2_SEL_ERR_RED does not count towards a switch
TEST_F(EKF2SelectorTest, smallAdvantageIgnoredWithoutImuFault)
{
	setImuCount(2);

	EXPECT_FLOAT_EQ(lowestRelativeTestRatioOfSlightlyBetterInstance(), 0.f);
}

// two gyros disagree: nothing tells which instance to leave, so any advantage counts
TEST_F(EKF2SelectorTest, smallAdvantageCountsWithUnattributedGyroFault)
{
	setImuCount(2);
	_imu_status.gyro_health[0] = sensors_status_imu_s::HEALTH_DISAGREEMENT;
	_imu_status.gyro_health[1] = sensors_status_imu_s::HEALTH_DISAGREEMENT;

	EXPECT_LT(lowestRelativeTestRatioOfSlightlyBetterInstance(), -0.5f);
}

TEST_F(EKF2SelectorTest, smallAdvantageCountsWithUnattributedAccelFault)
{
	setImuCount(2);
	_imu_status.accel_health[0] = sensors_status_imu_s::HEALTH_DISAGREEMENT;
	_imu_status.accel_health[1] = sensors_status_imu_s::HEALTH_DISAGREEMENT;

	EXPECT_LT(lowestRelativeTestRatioOfSlightlyBetterInstance(), -0.5f);
}

// the faulty gyro is known and neither instance uses it: no reason to leave the primary
TEST_F(EKF2SelectorTest, smallAdvantageIgnoredWithFaultOnUnusedGyro)
{
	setImuCount(3);
	_imu_status.gyro_health[2] = sensors_status_imu_s::HEALTH_INCONSISTENT;

	EXPECT_FLOAT_EQ(lowestRelativeTestRatioOfSlightlyBetterInstance(), 0.f);

	const estimator_selector_status_s status = selectorStatus();
	EXPECT_TRUE(status.healthy[0]);
	EXPECT_TRUE(status.healthy[1]);
	EXPECT_EQ(status.primary_instance, 0);
}

// the faulty gyro is known and the primary uses it: switch away without delay
TEST_F(EKF2SelectorTest, faultOnPrimaryGyroSwitchesAway)
{
	setImuCount(3);
	_imu_status.gyro_health[0] = sensors_status_imu_s::HEALTH_INCONSISTENT;

	const hrt_abstime switched_after = runUntilPrimary(1, 3_s, kGood, kGood);

	EXPECT_EQ(primaryInstance(), 1);
	EXPECT_LT(switched_after, 100_ms);
}

TEST_F(EKF2SelectorTest, faultOnPrimaryAccelSwitchesAway)
{
	setImuCount(3);
	_imu_status.accel_health[0] = sensors_status_imu_s::HEALTH_INCONSISTENT;

	const hrt_abstime switched_after = runUntilPrimary(1, 3_s, kGood, kGood);

	EXPECT_EQ(primaryInstance(), 1);
	EXPECT_LT(switched_after, 100_ms);
}

TEST(EKF2SensorSelection, ranksPhysicalSlotsBeforeApplyingLimits)
{
	const uint8_t imu_priority[4] {50, 40, 90, 0};
	const uint8_t mag_priority[4] {50, 0, 100, 75};
	const bool none_created[4][4] {};
	const auto plan = ekf2::planMultiPairs<4, 4, 9>(none_created, 0b0111, 0b1111,
			  imu_priority, mag_priority, 2, 2, 9);
	ASSERT_EQ(plan.count, 4u);
	EXPECT_EQ(plan.pairs[0].imu, 2);
	EXPECT_EQ(plan.pairs[0].mag, 2);
	EXPECT_EQ(plan.pairs[1].imu, 0);
	EXPECT_EQ(plan.pairs[1].mag, 2);
	EXPECT_EQ(plan.pairs[2].imu, 2);
	EXPECT_EQ(plan.pairs[2].mag, 3);
	EXPECT_EQ(plan.pairs[3].imu, 0);
	EXPECT_EQ(plan.pairs[3].mag, 3);

	// Single-MAG / no-MAG virtual dimension (mag_limit == 1) allocates one instance per selected IMU.
	const uint8_t zero_mag[4] {};
	const auto no_mag = ekf2::planMultiPairs<4, 4, 9>(none_created, 0b0111, 0,
			    imu_priority, zero_mag, 2, 1, 9);
	ASSERT_EQ(no_mag.count, 2u);
	EXPECT_EQ(no_mag.pairs[0].imu, 2);
	EXPECT_EQ(no_mag.pairs[0].mag, 0);
	EXPECT_EQ(no_mag.pairs[1].imu, 0);
	EXPECT_EQ(no_mag.pairs[1].mag, 0);

	// Tight cap (2) preserves IMU diversity first.
	const auto capped = ekf2::planMultiPairs<4, 4, 9>(none_created, 0b0111, 0b1111,
			    imu_priority, mag_priority, 2, 2, 2);
	ASSERT_EQ(capped.count, 2u);
	EXPECT_EQ(capped.pairs[0].imu, 2);
	EXPECT_EQ(capped.pairs[0].mag, 2);
	EXPECT_EQ(capped.pairs[1].imu, 0);
	EXPECT_EQ(capped.pairs[1].mag, 2);
}

TEST(EKF2SensorSelection, multiMagSelectionAndMaglessFallback)
{
	const uint8_t imu_prio[4] {50, 40, 90, 0};
	const uint8_t mag_prio[4] {0, 50, 90, 0};
	bool created[4][4] {};

	// Active external MAG 1/2 with disabled M0 allocate all 4/4 pairs on M2 and M1.
	const auto active_2x2 = ekf2::planMultiPairs<4, 4, 9>(created, 0b0111, 0b0110, imu_prio, mag_prio, 2, 2, 4);
	ASSERT_EQ(active_2x2.count, 4u);
	EXPECT_EQ(active_2x2.pairs[0].imu, 2);
	EXPECT_EQ(active_2x2.pairs[0].mag, 2);
	EXPECT_EQ(active_2x2.pairs[1].imu, 0);
	EXPECT_EQ(active_2x2.pairs[1].mag, 2);
	EXPECT_EQ(active_2x2.pairs[2].imu, 2);
	EXPECT_EQ(active_2x2.pairs[2].mag, 1);
	EXPECT_EQ(active_2x2.pairs[3].imu, 0);
	EXPECT_EQ(active_2x2.pairs[3].mag, 1);

	// Single IMU + multi-MAG with disabled M0 allocates both external MAGs (2/2).
	const auto active_1x2 = ekf2::planMultiPairs<4, 4, 9>(created, 0b0001, 0b0110, imu_prio, mag_prio, 1, 2, 2);
	ASSERT_EQ(active_1x2.count, 2u);
	EXPECT_EQ(active_1x2.pairs[0].imu, 0);
	EXPECT_EQ(active_1x2.pairs[0].mag, 2);
	EXPECT_EQ(active_1x2.pairs[1].imu, 0);
	EXPECT_EQ(active_1x2.pairs[1].mag, 1);

	// With no active MAG (e.g. CAL_MAG0_PRIO=0), fall back immediately to mag=0 with full multi-IMU redundancy.
	const auto fallback = ekf2::planMultiPairs<4, 4, 9>(created, 0b0111, 0, imu_prio, mag_prio, 2, 2, 4);
	ASSERT_EQ(fallback.count, 2u);
	EXPECT_EQ(fallback.pairs[0].imu, 2);
	EXPECT_EQ(fallback.pairs[0].mag, 0);
	EXPECT_EQ(fallback.pairs[1].imu, 0);
	EXPECT_EQ(fallback.pairs[1].mag, 0);

	// After magless fallback, a later-arriving external MAG still receives remaining slots.
	created[2][0] = true;
	created[0][0] = true;
	const auto late_mag = ekf2::planMultiPairs<4, 4, 9>(created, 0b0111, 0b0100, imu_prio, mag_prio, 2, 2, 4);
	ASSERT_EQ(late_mag.count, 2u);
	EXPECT_EQ(late_mag.pairs[0].imu, 2);
	EXPECT_EQ(late_mag.pairs[0].mag, 2);
	EXPECT_EQ(late_mag.pairs[1].imu, 0);
	EXPECT_EQ(late_mag.pairs[1].mag, 2);

	// Committed MAG quota already full (committed_mags = 0b0110, mag_limit = 2): an uncommitted
	// MAG 3 or transient available_mags == 0 must not fall back to disabled MAG 0 or exceed mag_limit.
	bool committed_full[4][4] {};
	committed_full[0][1] = true;
	committed_full[0][2] = true;
	EXPECT_EQ((ekf2::planMultiPairs<4, 4, 9>(committed_full, 0b0011, 0b1000, imu_prio, mag_prio, 2, 2, 4).count),
		  0u);
	EXPECT_EQ((ekf2::planMultiPairs<4, 4, 9>(committed_full, 0b0011, 0, imu_prio, mag_prio, 2, 2, 4).count), 0u);

	// A previously allocated IMU that stops publishing receives no new pairs.
	bool one_created[4][4] {};
	one_created[2][0] = true;
	const uint8_t imu_i2_off[4] {50, 40, 0, 0};
	const uint8_t mag_01[4] {50, 90, 0, 0};
	const auto i2_off = ekf2::planMultiPairs<4, 4, 9>(one_created, 0b0011, 0b0011, imu_i2_off, mag_01, 2, 2, 9);
	ASSERT_EQ(i2_off.count, 2u);
	EXPECT_EQ(i2_off.pairs[0].imu, 0);
	EXPECT_EQ(i2_off.pairs[0].mag, 1);
	EXPECT_EQ(i2_off.pairs[1].imu, 0);
	EXPECT_EQ(i2_off.pairs[1].mag, 0);

#if defined(CONFIG_EKF2_MAGNETOMETER)
	// Multi-MAG cold-start wait: wait when sensor_mag exists and status is not ready or enabled MAG is missing,
	// but do not wait when no driver exists or status reports all MAGs disabled (lockstep-safe).
	sensors_status_s mag_st{};
	uint32_t avail_mags[4] {};
	// Staged fallback (0,0) then late MAG1+MAG2: distinct mags bound in created[][] stays <= mag_limit (2).
	bool staged[4][4] {};
	staged[0][0] = true;
	const auto staged_plan = ekf2::planMultiPairs<4, 4, 9>(staged, 0b0011, 0b0110, imu_prio, mag_prio, 2, 2, 4);
	ASSERT_EQ(staged_plan.count, 2u);
	EXPECT_EQ(staged_plan.pairs[0].imu, 1);
	EXPECT_EQ(staged_plan.pairs[0].mag, 2);
	EXPECT_EQ(staged_plan.pairs[1].imu, 0);
	EXPECT_EQ(staged_plan.pairs[1].mag, 2);

	EXPECT_FALSE(ekf2::waitingForMagPriorityStatus(mag_st, 50_ms, avail_mags, false, 50_ms));
	EXPECT_TRUE(ekf2::waitingForMagPriorityStatus(mag_st, 50_ms, avail_mags, true, 50_ms));
	EXPECT_FALSE(ekf2::waitingForMagPriorityStatus(mag_st, 600_ms, avail_mags, true, 500_ms));
	mag_st.timestamp = 50_ms;
	mag_st.device_ids[0] = 3001;
	mag_st.enabled[0] = false;
	mag_st.priority[0] = 0;
	EXPECT_FALSE(ekf2::waitingForMagPriorityStatus(mag_st, 60_ms, avail_mags, true, 60_ms));
	mag_st.device_ids[1] = 3002;
	mag_st.enabled[1] = true;
	mag_st.priority[1] = 90;
	EXPECT_TRUE(ekf2::waitingForMagPriorityStatus(mag_st, 60_ms, avail_mags, true, 60_ms));
	avail_mags[1] = 3002;
	EXPECT_FALSE(ekf2::waitingForMagPriorityStatus(mag_st, 60_ms, avail_mags, true, 60_ms));
#endif // CONFIG_EKF2_MAGNETOMETER
}

TEST(EKF2SensorSelection, startupWaitAvoidsColdStartRace)
{
	sensors_status_imu_s status{};
	uint32_t avail_ids[4] {10, 11, 0, 0};

	// No sensors_status_imu yet: wait within the startup grace window, proceed once elapsed.
	EXPECT_TRUE(ekf2::waitingForImuPriorityStatus(status, 50_ms, avail_ids, 50_ms));
	EXPECT_FALSE(ekf2::waitingForImuPriorityStatus(status, 600_ms, avail_ids, 500_ms));

	// Initial empty sensors_status_imu (timestamp set, no IMUs populated yet): still wait.
	status.timestamp = 50_ms;
	EXPECT_TRUE(ekf2::waitingForImuPriorityStatus(status, 60_ms, avail_ids, 60_ms));

	// Status reports enabled higher-priority slot 2 not yet present: wait until it publishes.
	status.accel_device_ids[0] = 10;
	status.accel_priority[0] = 50;
	status.gyro_device_ids[0] = 20;
	status.gyro_priority[0] = 50;
	status.accel_device_ids[2] = 12;
	status.accel_priority[2] = 90;
	status.gyro_device_ids[2] = 22;
	status.gyro_priority[2] = 90;
	EXPECT_TRUE(ekf2::waitingForImuPriorityStatus(status, 60_ms, avail_ids, 60_ms));

	// Slot 2 publishes, but slot 1 is still unlisted in status: wait for status to include slot 1.
	avail_ids[2] = 12;
	EXPECT_TRUE(ekf2::waitingForImuPriorityStatus(status, 60_ms, avail_ids, 60_ms));

	status.accel_device_ids[1] = 11;
	status.accel_priority[1] = 40;
	status.gyro_device_ids[1] = 21;
	status.gyro_priority[1] = 40;
	EXPECT_FALSE(ekf2::waitingForImuPriorityStatus(status, 60_ms, avail_ids, 60_ms));
}

TEST(EKF2SensorSelection, rejectsStaleAndDisabledSamples)
{
	sensors_status_imu_s imu_status{};
	imu_status.timestamp = 20_s;
	imu_status.accel_device_ids[1] = 11;
	imu_status.gyro_device_ids[1] = 21;
	imu_status.accel_priority[1] = 90;
	imu_status.gyro_priority[1] = 30;

	uint8_t prio = 0;
	// Active IMU ranks by weaker sensor.
	EXPECT_TRUE(ekf2::imuSampleUsable(imu_status, 20_s, 20_s - 4_ms, 11, 21, prio));
	EXPECT_EQ(prio, 30);

	// Stale sample (> 500 ms) is rejected; HIL-rate sample (400 ms) is accepted.
	EXPECT_FALSE(ekf2::imuSampleUsable(imu_status, 20_s, 1_s, 10, 20, prio));
	EXPECT_TRUE(ekf2::imuSampleUsable(imu_status, 20_s, 20_s - 400_ms, 11, 21, prio));
	EXPECT_EQ(prio, 30);

	// Fresh unlisted sample is accepted at priority 0 without cross-thread timestamp ordering races.
	EXPECT_TRUE(ekf2::imuSampleUsable(imu_status, 20_s + 5_ms, 20_s - 1, 12, 22, prio));
	EXPECT_EQ(prio, 0);

	// Missing status table falls back to accepting fresh samples in physical slot order.
	const sensors_status_imu_s empty_status{};
	EXPECT_TRUE(ekf2::imuSampleUsable(empty_status, 20_s, 20_s - 4_ms, 10, 20, prio));
	EXPECT_EQ(prio, 0);

#if defined(CONFIG_EKF2_MAGNETOMETER)
	sensors_status_s mag_status {};
	mag_status.timestamp = 20_s;
	mag_status.device_ids[0] = 3001;
	mag_status.priority[0] = 50;
	mag_status.enabled[0] = true;
	mag_status.healthy[0] = true;
	mag_status.device_ids[1] = 3002;
	mag_status.priority[1] = 100;
	mag_status.enabled[1] = false;
	mag_status.healthy[1] = true;

	EXPECT_TRUE(ekf2::magSampleUsable(mag_status, 20_s, 20_s - 20_ms, 3001, prio));
	EXPECT_EQ(prio, 50);
	EXPECT_FALSE(ekf2::magSampleUsable(mag_status, 20_s, 20_s - 20_ms, 3002, prio));
	EXPECT_FALSE(ekf2::magSampleUsable(mag_status, 20_s, 1_s, 3001, prio));
#endif // CONFIG_EKF2_MAGNETOMETER
}

class EKF2PriorityTest : public EKF2SelectorTest
{
public:
	void SetUp() override
	{
		// Leave the first cycle to the test.
		setImuCount(3);
		_imu_status.accel_priority[0] = _imu_status.gyro_priority[0] = 40;
		_imu_status.accel_priority[1] = _imu_status.gyro_priority[1] = 60;
		_imu_status.accel_priority[2] = _imu_status.gyro_priority[2] = 90;
	}
};

TEST_F(EKF2PriorityTest, initialPreferenceDoesNotOverrideManualSelection)
{
	runFor(1500_ms, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 1);
	_selector.RequestInstance(0);
	step(kGood, kGood);
	ASSERT_EQ(primaryInstance(), 0);
	const uint32_t switches = instanceChangedCount();
	runFor(12_s, kGood, kGood);
	EXPECT_EQ(instanceChangedCount(), switches);
}

TEST_F(EKF2PriorityTest, initialPreferenceAppliesWhenAllInstancesStartWithWarning)
{
	// Cold start before GNSS lock leaves test ratios invalid (clamped to 1.0 -> warning).
	static constexpr Status kColdStart{true, 0.f, 0};
	step(kColdStart, kColdStart, kColdStart);
	EXPECT_EQ(primaryInstance(), 2);
}

TEST_F(EKF2PriorityTest, initialPreferenceAvoidsHealthFaultyImu)
{
	_imu_status.accel_health[2] = sensors_status_imu_s::HEALTH_FAULTY;
	step(kGood, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 1);
}

TEST_F(EKF2PriorityTest, partialPriorityDoesNotBlockHigherPriorityCandidate)
{
	_imu_status.accel_priority[0] = 0;
	_imu_status.gyro_priority[0] = 0;
	step(kGood, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 2);
}

#if defined(CONFIG_EKF2_MAGNETOMETER)
TEST_F(EKF2PriorityTest, magPriorityBreaksEqualImuPriority)
{
	_imu_index[0] = 2;
	_imu_index[1] = 2;
	_mag_index[0] = 0;
	_mag_index[1] = 1;
	_mag_status.device_ids[0] = kMagDeviceIdBase + 0;
	_mag_status.priority[0] = 50;
	_mag_status.enabled[0] = true;
	_mag_status.healthy[0] = true;
	_mag_status.device_ids[1] = kMagDeviceIdBase + 1;
	_mag_status.priority[1] = 100;
	_mag_status.enabled[1] = true;
	_mag_status.healthy[1] = true;

	step(kGood, kGood);
	EXPECT_EQ(primaryInstance(), 1);
}
#endif // CONFIG_EKF2_MAGNETOMETER

TEST_F(EKF2PriorityTest, preferredPrimaryTimesOutWithoutExtraDelay)
{
	runFor(1500_ms, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 1);
	EXPECT_EQ(runUntilPrimary(0, 1_s, kGood, kSilent), 60_ms);
	runFor(2_s, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 0);
}

TEST_F(EKF2PriorityTest, preferredPrimaryCanStillBeOutscored)
{
	runFor(1500_ms, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 1);
	EXPECT_LT(runUntilPrimary(0, 2_s, kGood, kWarned), 2_s);
}

TEST_F(EKF2PriorityTest, priorityBreaksOnlyEqualFallbackScores)
{
	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);
	step(kGood, kGood, kFaulted);
	EXPECT_EQ(primaryInstance(), 1);

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	step(kGood, kFaulted, kSlightlyWorse);
	EXPECT_EQ(primaryInstance(), 0);
}

TEST_F(EKF2PriorityTest, fallbackRejectsExtremeFloatMaxScore)
{
	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);
	static constexpr Status kOverflow{true, FLT_MAX, 0};
	step(kFaulted, kOverflow, kFaulted);
	EXPECT_EQ(primaryInstance(), 2);

	// Single-axis hgt_test_ratio == FLT_MAX produces a finite combined_test_ratio == FLT_MAX:
	// must also be rejected rather than selected on fallback.
	_now += kStep;
	publishStatus(0, kFaulted);
	publishStatus(2, kFaulted);
	estimator_status_s finite_max{};
	finite_max.timestamp_sample = _now;
	finite_max.timestamp = _now;
	finite_max.accel_device_id = kAccelDeviceIdBase + _imu_index[1];
	finite_max.gyro_device_id = kGyroDeviceIdBase + _imu_index[1];
	finite_max.mag_device_id = kMagDeviceIdBase + _mag_index[1];
	finite_max.vel_test_ratio = 0.1f;
	finite_max.pos_test_ratio = 0.1f;
	finite_max.hgt_test_ratio = FLT_MAX;
	_status_pub[1].publish(finite_max);
	_imu_status.timestamp = _now;
	_imu_status_pub.publish(_imu_status);
	_selector.Update(_now);
	EXPECT_EQ(primaryInstance(), 2);
}

TEST_F(EKF2PriorityTest, holdoffCandidateCannotBorrowEligibilityOrBlockEligibleAlternate)
{
	// Case A: instance 2 is in 10 s holdoff with lower relative error (-1.0) than eligible instance 1 (-0.75).
	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);
	_selector.RequestInstance(0);
	step(kGood, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 0);

	for (int i = 0; i < 100; ++i) {
		step(kWarned, kWarned, kWarned);
	}

	step(kWarned, Status{true, 1.25f, 0}, kGood);
	EXPECT_EQ(primaryInstance(), 1);
}

TEST_F(EKF2PriorityTest, holdoffCandidateInLowerIndexCannotBlockHigherIndexEligibleAlternate)
{
	// Case B: instance 1 is initially selected (prio 100), then in 10 s holdoff with -1.0 while instance 2 has -0.75.
	_imu_status.accel_priority[1] = _imu_status.gyro_priority[1] = 100;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 1);
	_selector.RequestInstance(0);
	step(kGood, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 0);

	for (int i = 0; i < 100; ++i) {
		step(kWarned, kWarned, kWarned);
	}

	step(kWarned, kGood, Status{true, 1.25f, 0});
	EXPECT_EQ(primaryInstance(), 2);
}

TEST_F(EKF2PriorityTest, tiedFallbackAndAlternateDeprioritizeHealthFaultyImu)
{
	// Gyro HEALTH_FAULTY on high-priority instance 2: startup picks 1; when 1 faults with 0/2 tied, healthy 0 beats faulty 2.
	_imu_status.gyro_health[2] = sensors_status_imu_s::HEALTH_FAULTY;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 1);
	step(kGood, kFaulted, kGood);
	EXPECT_EQ(primaryInstance(), 0);

	// When only the HEALTH_FAULTY instance remains healthy to EKF2Selector, emergency fallback still works.
	step(kFaulted, kFaulted, kGood);
	EXPECT_EQ(primaryInstance(), 2);

	// Expired status (> 1 s) stops treating HEALTH_FAULTY as active.
	EXPECT_FALSE(ekf2::imuStatusFaulty(_imu_status, _imu_status.timestamp + ekf2::kSensorStatusTimeout + 1,
					   kAccelDeviceIdBase + 2, kGyroDeviceIdBase + 2));
}

TEST_F(EKF2PriorityTest, tiedFallbackDeprioritizesHealthFaultyAccelRegardlessOfSlotOrder)
{
	// Reverse slot order: low-index instance 0 has highest priority (100) but accel HEALTH_FAULTY.
	_imu_status.accel_priority[0] = _imu_status.gyro_priority[0] = 100;
	_imu_status.accel_health[0] = sensors_status_imu_s::HEALTH_FAULTY;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);
	step(kGood, kGood, kFaulted);
	EXPECT_EQ(primaryInstance(), 1);
}

TEST_F(EKF2PriorityTest, tiedRelativeErrorAlternateDeprioritizesHealthFaultyImu)
{
	// Primary 2 runs past 10 s holdoff for alternates 0 (prio 40) and 1 (prio 60).
	for (int i = 0; i < 1200; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);

	// Mark higher-priority alternate 1 as gyro HEALTH_FAULTY; when 2 warns and 0/1 tie on relative error, select healthy 0.
	_imu_status.gyro_health[1] = sensors_status_imu_s::HEALTH_FAULTY;

	for (int i = 0; i < 150 && primaryInstance() == 2; ++i) {
		step(kGood, kGood, kWarned);
	}

	EXPECT_EQ(primaryInstance(), 0);
}

TEST_F(EKF2PriorityTest, tiedSaturatedAlternatePrefersHigherPriorityAfterHoldoff)
{
	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 2);
	_selector.RequestInstance(0);
	step(kGood, kGood, kGood);
	ASSERT_EQ(primaryInstance(), 0);

	// Advance past 10 s holdoff for both instance 1 (prio 60) and instance 2 (prio 90).
	for (int i = 0; i < 1100; ++i) {
		step(kGood, kGood, kGood);
	}

	for (int i = 0; i < 150 && primaryInstance() == 0; ++i) {
		step(kWarned, kGood, kGood);
	}

	EXPECT_EQ(primaryInstance(), 2);
}

TEST_F(EKF2PriorityTest, alternateHoldoffRespectsExactTenSecondBoundary)
{
	// Instance 1 is selected on the very first step at t0.
	step(kGood, kGood);
	ASSERT_EQ(primaryInstance(), 1);
	const hrt_abstime t_selected_1 = selectorStatus().last_instance_change;

	// Let both pass 1 s health hysteresis, then manually select 0.
	runFor(1500_ms, kGood, kGood);
	_selector.RequestInstance(0);
	step(kGood, kGood);
	ASSERT_EQ(primaryInstance(), 0);

	// Keep 0 healthy until 1.2 s before t_selected_1 + 10 s, then keep 0 and 1 equal-warned for > 1 s.
	while (_now + 1200_ms < t_selected_1 + 10_s) {
		step(kGood, kGood);
	}

	while (_now + kStep < t_selected_1 + 10_s) {
		step(kWarned, kWarned);
	}

	// Exactly at t_selected_1 + 10_s: now - time_last_selected == 10_s (strict > fails -> must stay on 0).
	_now = t_selected_1 + 10_s;
	publishStatus(0, kWarned);
	publishStatus(1, kGood);
	_imu_status.timestamp = _now;
	_imu_status_pub.publish(_imu_status);
	_selector.Update(_now);
	EXPECT_EQ(primaryInstance(), 0);

	// At t_selected_1 + 10_s + 1 us: strict > succeeds -> switches to 1.
	_now = t_selected_1 + 10_s + 1;
	publishStatus(0, kWarned);
	publishStatus(1, kGood);
	_imu_status.timestamp = _now;
	_imu_status_pub.publish(_imu_status);
	_selector.Update(_now);
	EXPECT_EQ(primaryInstance(), 1);
}

TEST_F(EKF2PriorityTest, startsWithoutImuStatus)
{
	// Avoid device IDs with status reports left on uORB by earlier tests.
	_imu_index[0] = 3;
	_imu_index[1] = 4;
	_mag_index[0] = 3;
	_mag_index[1] = 4;
	_now += 2_s;
	publishStatus(0, kGood);
	publishStatus(1, kGood);
	ASSERT_TRUE(_selector.Update(_now));
	ASSERT_EQ(selectorStatus().timestamp, _now);
	EXPECT_EQ(primaryInstance(), 0);
}

#if defined(CONFIG_EKF2_MAGNETOMETER)
TEST_F(EKF2PriorityTest, tiedFallbackDeprioritizesUnhealthyMag)
{
	// Instance 1 and 2 share IMU 0; lower-slot instance 1 has higher MAG priority (100) but unhealthy MAG,
	// so tied fallback must pick higher-slot instance 2 (healthy MAG, priority 60) instead of slot-index order.
	_imu_index[0] = 1;
	_imu_index[1] = 0;
	_imu_index[2] = 0;
	_mag_index[0] = 0;
	_mag_index[1] = 1;
	_mag_index[2] = 2;
	_imu_status.accel_priority[0] = _imu_status.gyro_priority[0] = 50;
	_imu_status.accel_priority[1] = _imu_status.gyro_priority[1] = 90;

	_mag_status.device_ids[0] = kMagDeviceIdBase + 0;
	_mag_status.priority[0] = 50;
	_mag_status.enabled[0] = true;
	_mag_status.healthy[0] = true;
	_mag_status.device_ids[1] = kMagDeviceIdBase + 1;
	_mag_status.priority[1] = 100;
	_mag_status.enabled[1] = true;
	_mag_status.healthy[1] = false;
	_mag_status.device_ids[2] = kMagDeviceIdBase + 2;
	_mag_status.priority[2] = 60;
	_mag_status.enabled[2] = true;
	_mag_status.healthy[2] = true;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 0);

	step(kFaulted, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 2);
}
#endif // CONFIG_EKF2_MAGNETOMETER

TEST_F(EKF2PriorityTest, equalPrioritiesKeepFirstInstance)
{
	_imu_status.accel_priority[1] = 40;
	runFor(1500_ms, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 0);
}

TEST_F(EKF2PriorityTest, initialPriorityCannotPromoteFaultedInstance)
{
	step(kGood, kFaulted);
	ASSERT_EQ(selectorStatus().timestamp, _now);
	EXPECT_EQ(primaryInstance(), 0);
}

TEST_F(EKF2PriorityTest, tiedFallbackDifferentImuNotMaskedBySameImuSibling)
{
	// Instance 0 (primary, IMU 0 prio 90), 1 (IMU 1 prio 50), 2 (same IMU 0 prio 90), 3 (IMU 2 prio 70).
	// On tied fallback, same-IMU sibling 2 must not mask higher-priority different-IMU candidate 3.
	_imu_index[0] = 0;
	_imu_index[1] = 1;
	_imu_index[2] = 0;
	_imu_index[3] = 2;
	_imu_status.accel_priority[0] = _imu_status.gyro_priority[0] = 90;
	_imu_status.accel_priority[1] = _imu_status.gyro_priority[1] = 50;
	_imu_status.accel_priority[2] = _imu_status.gyro_priority[2] = 70;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 0);
	step(kFaulted, kGood, kGood, kGood);
	EXPECT_EQ(primaryInstance(), 3);
}

TEST_F(EKF2PriorityTest, lowerScoreSameImuSiblingDoesNotMaskBetterDifferentImuCandidate)
{
	// Primary 0 (IMU 0 prio 90), 1 (IMU 1 prio 50, ratio 0.30), 2 (same IMU 0 prio 90, ratio 0.20),
	// 3 (IMU 2 prio 70, ratio 0.25). Same-IMU 2 must not prevent different-IMU 3 from beating 1.
	_imu_index[0] = 0;
	_imu_index[1] = 1;
	_imu_index[2] = 0;
	_imu_index[3] = 2;
	_imu_status.accel_priority[0] = _imu_status.gyro_priority[0] = 90;
	_imu_status.accel_priority[1] = _imu_status.gyro_priority[1] = 50;
	_imu_status.accel_priority[2] = _imu_status.gyro_priority[2] = 70;

	for (int i = 0; i < 150; ++i) {
		step(kGood, kGood, kGood, kGood);
	}

	ASSERT_EQ(primaryInstance(), 0);
	step(kFaulted, Status{true, 0.30f, 0}, Status{true, 0.20f, 0}, Status{true, 0.25f, 0});
	EXPECT_EQ(primaryInstance(), 3);
}
