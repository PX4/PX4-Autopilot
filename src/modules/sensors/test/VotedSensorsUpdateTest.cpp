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
 * Test for VotedSensorsUpdate
 */

#include <gtest/gtest.h>

#include "../voted_sensors_update.h"

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/time.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/mavlink_log.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/sensors_status_imu.h>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/vehicle_imu_status.h>
#include <uORB/uORBManager.hpp>

using namespace time_literals;

namespace sensors
{

// reaches the private state the tests assert on
class VotedSensorsUpdateTestPeer
{
public:
	static unsigned accelFailoverCount(VotedSensorsUpdate &voter) { return voter._accel.voter.failover_count(); }
	static unsigned gyroFailoverCount(VotedSensorsUpdate &voter) { return voter._gyro.voter.failover_count(); }
	static int32_t accelPriority(const VotedSensorsUpdate &voter, int index) { return voter._accel.priority[index]; }
	static int32_t gyroPriority(const VotedSensorsUpdate &voter, int index) { return voter._gyro.priority[index]; }
	static uint8_t accelVoterPriority(VotedSensorsUpdate &voter, int index) { return voter._accel.voter.get_sensor_priority(index); }
	static uint8_t gyroVoterPriority(VotedSensorsUpdate &voter, int index) { return voter._gyro.voter.get_sensor_priority(index); }
	static int32_t defaultPriority() { return VotedSensorsUpdate::DEFAULT_PRIORITY; }
	static void setTimeout(VotedSensorsUpdate &voter, uint32_t timeout_us)
	{
		voter._accel.voter.set_timeout(timeout_us);
		voter._gyro.voter.set_timeout(timeout_us);
	}
};

} // namespace sensors

using sensors::VotedSensorsUpdate;
using Peer = sensors::VotedSensorsUpdateTestPeer;

// VotedSensorsUpdate borrows its vehicle_imu subscriptions from the sensors module, which owns
// them as callback subscriptions on its own work item. This stands in for that owner.
class ImuSubscriptionOwner : public px4::ScheduledWorkItem
{
public:
	ImuSubscriptionOwner() : ScheduledWorkItem("voted_sensors_update_test", px4::wq_configurations::nav_and_controllers) {}

	uORB::SubscriptionCallbackWorkItem subs[sensors::MAX_SENSOR_COUNT] {
		{this, ORB_ID(vehicle_imu), 0}, {this, ORB_ID(vehicle_imu), 1},
		{this, ORB_ID(vehicle_imu), 2}, {this, ORB_ID(vehicle_imu), 3}
	};

private:
	void Run() override {}
};

class VotedSensorsUpdateTest : public ::testing::Test
{
public:
	static constexpr int kImuCount = 4;

	// IMU i publishes on instance i of every topic and is calibrated in slots CAL_ACCi and CAL_GYROi.
	// No test ever publishes IMU 2. uORB keeps the last sample of an instance for the rest of the
	// process, and the boot test needs an instance the voter has never seen a sample from.
	static constexpr uint32_t kAccelIds[kImuCount] {0x2a3b01, 0x2a3b02, 0x2a3b03, 0x2a3b04};
	static constexpr uint32_t kGyroIds[kImuCount] {0x2c3d01, 0x2c3d02, 0x2c3d03, 0x2c3d04};

	static constexpr uint32_t kSampleDtUs = 10000;

	// the voter times a sensor out after 40 ms and the test thread publishes every 10 ms, so a
	// scheduler stall on a loaded runner would read as a sensor timeout. Every scenario leaves a
	// sensor silent for 300 ms or more, so a longer timeout changes nothing they test.
	static constexpr uint32_t kVoterTimeoutUs = 200000;

	// uORB nodes outlive a manager restart, so the suite brings the manager up once and keeps its topics
	static void SetUpTestSuite()
	{
		// the gtest harness does not bring up the hrt: the callback subscriptions schedule through it,
		// and without hrt_init() the callout lock is not recursive, so the worker deadlocks on
		// its own nested lock on Linux the first time a callout is due
		hrt_init();
		hrt_work_queue_init();
		uORB::Manager::initialize();

		// the voter counts its validators from the sensor_accel and sensor_gyro instances and
		// reads its data from the vehicle_imu instances, and all of them have to line up by index
		for (int i = 0; i < kImuCount; i++) {
			ASSERT_TRUE(_sensor_accel_pubs[i].advertise());
			ASSERT_EQ(_sensor_accel_pubs[i].get_instance(), i);
			ASSERT_TRUE(_sensor_gyro_pubs[i].advertise());
			ASSERT_EQ(_sensor_gyro_pubs[i].get_instance(), i);
			ASSERT_TRUE(_vehicle_imu_pubs[i].advertise());
			ASSERT_EQ(_vehicle_imu_pubs[i].get_instance(), i);
			ASSERT_TRUE(_vehicle_imu_status_pubs[i].advertise());
			ASSERT_EQ(_vehicle_imu_status_pubs[i].get_instance(), i);
		}
	}

	// every test starts with every IMU disabled and enables the ones it uses
	void SetUp() override
	{
		setParam("SENS_IMU_MODE", 1);

		for (int i = 0; i < kImuCount; i++) {
			setPriority(i, 0, 0);
		}

		drainLogs();
	}

	static void setParam(const char *name, int32_t value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set_no_notification(handle, &value), 0) << name;
	}

	static void setPriority(int imu, int32_t accel_priority, int32_t gyro_priority)
	{
		char name[20] {};
		snprintf(name, sizeof(name), "CAL_ACC%d_ID", imu);
		setParam(name, static_cast<int32_t>(kAccelIds[imu]));
		snprintf(name, sizeof(name), "CAL_ACC%d_PRIO", imu);
		setParam(name, accel_priority);
		snprintf(name, sizeof(name), "CAL_GYRO%d_ID", imu);
		setParam(name, static_cast<int32_t>(kGyroIds[imu]));
		snprintf(name, sizeof(name), "CAL_GYRO%d_PRIO", imu);
		setParam(name, gyro_priority);
	}

	// what VehicleIMU publishes for an enabled IMU: one integrated sample and its status. A
	// real sensor never repeats a value exactly, and the voter flags one that does as stale,
	// so every sample carries a little deterministic noise.
	static void publishImu(int imu, float accel_z, float gyro_x = 0.f)
	{
		static uint32_t sample_count = 0;
		const float noise = 1e-3f * static_cast<float>(sample_count++ % 7);
		accel_z += noise;
		gyro_x += noise;

		vehicle_imu_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.accel_device_id = kAccelIds[imu];
		status.gyro_device_id = kGyroIds[imu];
		_vehicle_imu_status_pubs[imu].publish(status);

		vehicle_imu_s sample{};
		sample.timestamp_sample = hrt_absolute_time();
		sample.timestamp = sample.timestamp_sample;
		sample.accel_device_id = kAccelIds[imu];
		sample.gyro_device_id = kGyroIds[imu];
		sample.delta_velocity_dt = kSampleDtUs;
		sample.delta_angle_dt = kSampleDtUs;
		sample.delta_velocity[2] = accel_z * 1e-6f * kSampleDtUs;
		sample.delta_angle[0] = gyro_x * 1e-6f * kSampleDtUs;
		_vehicle_imu_pubs[imu].publish(sample);
	}

	// what an IMU looks like at boot, when VehicleIMU has advertised it but not published yet. uORB keeps
	// the last sample from an earlier test, so it is overwritten with an empty one, and the empty one is
	// taken off the voter's subscription so that the voter never polls it.
	static void resetToUnpublished(ImuSubscriptionOwner &owner, int imu)
	{
		_vehicle_imu_pubs[imu].publish(vehicle_imu_s{});
		vehicle_imu_s sample;
		owner.subs[imu].update(&sample);
	}

	// run the voter at the rate the sensors module polls it, feeding it the given samples
	template<typename Feed>
	static sensor_combined_s pollFor(VotedSensorsUpdate &voter, hrt_abstime duration, Feed feed, bool armed = false)
	{
		const hrt_abstime start = hrt_absolute_time();
		sensor_combined_s raw{};

		do {
			feed();
			voter.sensorsPoll(raw, armed);
			px4_usleep(10_ms);
		} while (hrt_absolute_time() < start + duration);

		return raw;
	}

	// the voter reads the calibration priorities against the device ids it has seen, so it
	// needs one sample from every enabled IMU before the priorities can take effect
	template<typename Feed>
	static void start(VotedSensorsUpdate &voter, Feed feed)
	{
		Peer::setTimeout(voter, kVoterTimeoutUs);
		feed();
		voter.parametersUpdate();
		pollFor(voter, 300_ms, feed);
	}

	bool readSelection(sensor_selection_s &selection) { return _sensor_selection_sub.copy(&selection); }

	bool readStatus(sensors_status_imu_s &status) { return _sensors_status_imu_sub.copy(&status); }

	// consumes every mavlink_log message published since the last call and returns them joined
	std::string drainLogs()
	{
		std::string logs;
		mavlink_log_s log;

		while (_mavlink_log_sub.update(&log)) {
			logs += log.text;
			logs += "; ";
		}

		return logs;
	}

	static uORB::PublicationMulti<sensor_accel_s> _sensor_accel_pubs[kImuCount];
	static uORB::PublicationMulti<sensor_gyro_s> _sensor_gyro_pubs[kImuCount];
	static uORB::PublicationMulti<vehicle_imu_s> _vehicle_imu_pubs[kImuCount];
	static uORB::PublicationMulti<vehicle_imu_status_s> _vehicle_imu_status_pubs[kImuCount];

	uORB::Subscription _sensor_selection_sub{ORB_ID(sensor_selection)};
	uORB::Subscription _sensors_status_imu_sub{ORB_ID(sensors_status_imu)};
	uORB::Subscription _mavlink_log_sub{ORB_ID(mavlink_log)};
};

constexpr uint32_t VotedSensorsUpdateTest::kAccelIds[];
constexpr uint32_t VotedSensorsUpdateTest::kGyroIds[];
uORB::PublicationMulti<sensor_accel_s> VotedSensorsUpdateTest::_sensor_accel_pubs[kImuCount] {
	{ORB_ID(sensor_accel)}, {ORB_ID(sensor_accel)}, {ORB_ID(sensor_accel)}, {ORB_ID(sensor_accel)}
};
uORB::PublicationMulti<sensor_gyro_s> VotedSensorsUpdateTest::_sensor_gyro_pubs[kImuCount] {
	{ORB_ID(sensor_gyro)}, {ORB_ID(sensor_gyro)}, {ORB_ID(sensor_gyro)}, {ORB_ID(sensor_gyro)}
};
uORB::PublicationMulti<vehicle_imu_s> VotedSensorsUpdateTest::_vehicle_imu_pubs[kImuCount] {
	{ORB_ID(vehicle_imu)}, {ORB_ID(vehicle_imu)}, {ORB_ID(vehicle_imu)}, {ORB_ID(vehicle_imu)}
};
uORB::PublicationMulti<vehicle_imu_status_s> VotedSensorsUpdateTest::_vehicle_imu_status_pubs[kImuCount] {
	{ORB_ID(vehicle_imu_status)}, {ORB_ID(vehicle_imu_status)}, {ORB_ID(vehicle_imu_status)}, {ORB_ID(vehicle_imu_status)}
};

TEST_F(VotedSensorsUpdateTest, DisablingTheSelectedImuHandsOverWithoutAFailover)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);
	ASSERT_EQ(selection.gyro_device_id, kGyroIds[0]);
	ASSERT_EQ(Peer::accelFailoverCount(voter), 0u);
	ASSERT_EQ(Peer::gyroFailoverCount(voter), 0u);
	drainLogs();

	// the operator disables IMU 0 while it is selected, and VehicleIMU stops publishing it
	setPriority(0, 0, 0);
	voter.parametersUpdate();

	pollFor(voter, 600_ms, [&]() { publishImu(1, 9.8f); });

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u) << "leaving a disabled IMU is not a failure";
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "") << "a deliberate disable must not raise a sensor failure";

	// well past the voter timeout the IMU has stayed disabled rather than coming back at priority 1
	EXPECT_EQ(Peer::accelPriority(voter, 0), 0);
	EXPECT_EQ(Peer::gyroPriority(voter, 0), 0);
	EXPECT_EQ(Peer::accelVoterPriority(voter, 0), 0);
	EXPECT_EQ(Peer::gyroVoterPriority(voter, 0), 0);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_id_primary, kAccelIds[1]);
	EXPECT_EQ(status.gyro_device_id_primary, kGyroIds[1]);
	EXPECT_EQ(status.accel_device_ids[0], 0u) << "a disabled IMU is not reported as an enabled one";
	EXPECT_EQ(status.gyro_device_ids[0], 0u);
	EXPECT_EQ(status.accel_device_ids[1], kAccelIds[1]);
	EXPECT_EQ(status.accel_priority[1], 50);
}

TEST_F(VotedSensorsUpdateTest, ADisabledImuStaysOutOfTheConsistencyCheck)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	setPriority(0, 0, 0);
	voter.parametersUpdate();

	// IMU 0 is frozen at its last sample while IMU 1 sees the vehicle move. Compared against the
	// frozen sample, the live one would look inconsistent and fail the preflight check.
	float accel_z = 9.8f;
	pollFor(voter, 600_ms, [&]() {
		accel_z += 0.05f;
		publishImu(1, accel_z);
	});

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[0], 0u);
	EXPECT_LT(status.accel_inconsistency_m_s_s[1], 0.01f) << "the only enabled IMU is its own reference";
	EXPECT_LT(status.accel_inconsistency_m_s_s[0], 0.01f);
}

TEST_F(VotedSensorsUpdateTest, StatusReportsTheHealthOfEachImu)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_health[0], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.gyro_health[0], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.accel_health[1], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.gyro_health[1], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.accel_health[3], sensors_status_imu_s::HEALTH_ABSENT);
	EXPECT_EQ(status.gyro_health[3], sensors_status_imu_s::HEALTH_ABSENT);

	// IMU 0 goes silent for longer than the voter timeout
	pollFor(voter, 3 * kVoterTimeoutUs, [&]() {
		publishImu(1, 9.8f);
	});

	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_health[0], sensors_status_imu_s::HEALTH_FAULTY);
	EXPECT_EQ(status.gyro_health[0], sensors_status_imu_s::HEALTH_FAULTY);
	EXPECT_EQ(status.accel_health[1], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.gyro_health[1], sensors_status_imu_s::HEALTH_OK);
}

// the test polls at 100 Hz, so the default SENS_IMU_INC_ANG is reached well within the 2 s it runs
TEST_F(VotedSensorsUpdateTest, AGyroOffsetOnOneOfThreeImusIsReportedInconsistent)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);
	setPriority(3, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
		publishImu(3, 9.8f);
	});

	const float gyro_offset = 1.f; // rad/s, far above SENS_IMU_INC_RAT

	pollFor(voter, 2_s, [&]() {
		publishImu(0, 9.8f, gyro_offset);
		publishImu(1, 9.8f);
		publishImu(3, 9.8f);
	});

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.gyro_health[0], sensors_status_imu_s::HEALTH_INCONSISTENT);
	EXPECT_EQ(status.gyro_health[1], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.gyro_health[2], sensors_status_imu_s::HEALTH_ABSENT);
	EXPECT_EQ(status.gyro_health[3], sensors_status_imu_s::HEALTH_OK);
	EXPECT_GT(status.gyro_accumulated_error_rad[0], status.gyro_accumulated_error_rad[1]);
	EXPECT_TRUE(std::isnan(status.gyro_accumulated_error_rad[2]));

	EXPECT_EQ(status.accel_health[0], sensors_status_imu_s::HEALTH_OK);
	EXPECT_FLOAT_EQ(status.accel_accumulated_error_m_s[0], 0.f);

	// the voter reports the gyro and keeps it selected
	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[0]);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
}

TEST_F(VotedSensorsUpdateTest, TwoImusThatDisagreeAreBothReported)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	const float accel_offset = 10.f; // m/s^2, far above SENS_IMU_INC_ACC

	pollFor(voter, 2_s, [&]() {
		publishImu(0, 9.8f + accel_offset);
		publishImu(1, 9.8f);
	});

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_health[0], sensors_status_imu_s::HEALTH_DISAGREEMENT);
	EXPECT_EQ(status.accel_health[1], sensors_status_imu_s::HEALTH_DISAGREEMENT);
	EXPECT_EQ(status.gyro_health[0], sensors_status_imu_s::HEALTH_OK);
	EXPECT_EQ(status.gyro_health[1], sensors_status_imu_s::HEALTH_OK);
}

TEST_F(VotedSensorsUpdateTest, DisablingOnlyTheAccelerometerSilencesTheImuWithoutAFailover)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	drainLogs();

	// only the accelerometer of IMU 0 is disabled, but VehicleIMU stops the whole IMU, so the
	// gyro of IMU 0 goes silent with its priority untouched
	setPriority(0, 0, 75);
	voter.parametersUpdate();

	pollFor(voter, 600_ms, [&]() { publishImu(1, 9.8f); });

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u) << "the silent gyro belongs to a disabled IMU";
	EXPECT_EQ(drainLogs(), "");

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[0], 0u);
	EXPECT_EQ(status.gyro_device_ids[0], 0u) << "the gyro of a disabled IMU is not an enabled sensor";
	EXPECT_EQ(status.gyro_device_ids[1], kGyroIds[1]);
}

TEST_F(VotedSensorsUpdateTest, ReEnablingAnImuMakesItSelectableAgain)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);

	// IMU 1 is disabled while IMU 0 stays selected, so nothing else changes in the voter.
	// VehicleIMU runs a cycle behind and publishes one more sample of it.
	setPriority(1, 0, 0);
	voter.parametersUpdate();
	publishImu(1, 9.8f);

	pollFor(voter, 300_ms, [&]() { publishImu(0, 9.8f); });

	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);
	ASSERT_EQ(Peer::accelFailoverCount(voter), 0u);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	ASSERT_EQ(status.accel_device_ids[1], 0u);

	// enabled again above IMU 0. VehicleIMU takes up to a second to notice and resume publishing,
	// and the vehicle moves in the meantime.
	setPriority(1, 90, 90);
	voter.parametersUpdate();
	drainLogs();

	float accel_z = 9.8f;
	pollFor(voter, 300_ms, [&]() {
		accel_z += 0.05f;
		publishImu(0, accel_z);
	});

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[0]) << "nothing current from IMU 1 yet";

	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[1], 0u) << "without fresh data the IMU is not back in the status";
	EXPECT_LT(status.accel_inconsistency_m_s_s[0], 0.01f) << "the live IMU is not compared against the frozen sample";

	// VehicleIMU resumes publishing it
	pollFor(voter, 600_ms, [&]() {
		publishImu(0, accel_z);
		publishImu(1, accel_z);
	});

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u) << "preferring a higher priority is not a failure";
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
	EXPECT_EQ(Peer::accelPriority(voter, 1), 90);
	EXPECT_EQ(Peer::accelVoterPriority(voter, 1), 90);

	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[0], kAccelIds[0]);
	EXPECT_EQ(status.accel_device_ids[1], kAccelIds[1]);
	EXPECT_LT(status.accel_inconsistency_m_s_s[1], 0.01f);
}

TEST_F(VotedSensorsUpdateTest, AnImuDisabledAtBootIsNeverSelected)
{
	// IMU 2 is disabled before the voter ever sees it and never publishes, so the voter has no
	// sample to read its priority from and it stays at the default. IMU 3 sits after it.
	setPriority(0, 75, 75);
	setPriority(3, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(3, 9.8f);
	});

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);
	ASSERT_EQ(Peer::accelFailoverCount(voter), 0u);
	ASSERT_EQ(Peer::accelPriority(voter, 2), Peer::defaultPriority()) << "never published, so its priority was never read";

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[2], 0u);
	EXPECT_EQ(status.accel_device_ids[3], kAccelIds[3]);

	// IMU 0 really fails, so the voter has to hand over to IMU 3 past the disabled one
	pollFor(voter, 600_ms, [&]() { publishImu(3, 9.8f); });

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[3]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[3]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 1u) << "a sensor that stopped is a real failure";
	EXPECT_NE(drainLogs(), "") << "a real failure is reported";
}

TEST_F(VotedSensorsUpdateTest, ThePreferredImuIsSelectedFromBoot)
{
	setPriority(0, 25, 25);
	setPriority(1, 50, 50);
	setPriority(3, 100, 100);

	ImuSubscriptionOwner owner;

	for (int imu : {0, 1, 3}) {
		resetToUnpublished(owner, imu);
	}

	// the sensors module reads the parameters before any VehicleIMU publishes, and nothing reads
	// them again unless a parameter changes
	VotedSensorsUpdate voter(false, owner.subs);
	Peer::setTimeout(voter, kVoterTimeoutUs);
	voter.parametersUpdate();

	pollFor(voter, 300_ms, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
		publishImu(3, 9.8f);
	});

	EXPECT_EQ(Peer::accelPriority(voter, 0), 25);
	EXPECT_EQ(Peer::accelPriority(voter, 1), 50);
	EXPECT_EQ(Peer::accelPriority(voter, 3), 100);
	EXPECT_EQ(Peer::gyroPriority(voter, 0), 25);
	EXPECT_EQ(Peer::gyroPriority(voter, 1), 50);
	EXPECT_EQ(Peer::gyroPriority(voter, 3), 100);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[3]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[3]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
}

TEST_F(VotedSensorsUpdateTest, APreferredImuThatStartsLateTakesOverWithoutAFailover)
{
	setPriority(0, 25, 25);
	setPriority(1, 50, 50);
	setPriority(3, 100, 100);

	ImuSubscriptionOwner owner;

	for (int imu : {0, 1, 3}) {
		resetToUnpublished(owner, imu);
	}

	VotedSensorsUpdate voter(false, owner.subs);
	Peer::setTimeout(voter, kVoterTimeoutUs);
	voter.parametersUpdate();

	// the least preferred IMU publishes first, so it is the only one to select
	pollFor(voter, 100_ms, [&]() { publishImu(0, 9.8f); });

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.gyro_device_id, kGyroIds[0]);

	pollFor(voter, 300_ms, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
		publishImu(3, 9.8f);
	});

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[3]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[3]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u) << "moving to a preferred IMU is not a failure";
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
}

TEST_F(VotedSensorsUpdateTest, DisablingAnImuWhileArmedHandsOverWithoutAFailover)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	});

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);
	drainLogs();

	// the operator disables IMU 0 in flight. VehicleIMU stops publishing it all the same, so the
	// voter has to follow while armed.
	setPriority(0, 0, 0);
	voter.parametersUpdate(true);

	pollFor(voter, 600_ms, [&]() { publishImu(1, 9.8f); }, true);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u) << "a disable in flight is not a failure";
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
	EXPECT_EQ(Peer::accelPriority(voter, 0), 0);
	EXPECT_EQ(Peer::accelVoterPriority(voter, 0), 0);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_id_primary, kAccelIds[1]);
	EXPECT_EQ(status.accel_device_ids[0], 0u) << "the IMU disabled in flight is gone from the status";
	EXPECT_EQ(status.gyro_device_ids[0], 0u);
}

TEST_F(VotedSensorsUpdateTest, APriorityChangeWhileArmedWaitsForDisarm)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	auto feed = [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	};

	start(voter, feed);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);

	// IMU 1 is put above IMU 0 in flight, which is not the moment to change the selection
	setPriority(1, 90, 90);
	voter.parametersUpdate(true);
	pollFor(voter, 300_ms, feed, true);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[0]) << "a priority change in flight waits for disarm";
	EXPECT_EQ(Peer::accelPriority(voter, 1), 50);
	EXPECT_EQ(Peer::gyroPriority(voter, 1), 50);

	// disarmed, the change is read and the higher priority wins without a failover
	voter.parametersUpdate();
	pollFor(voter, 300_ms, feed);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelPriority(voter, 1), 90);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
}

TEST_F(VotedSensorsUpdateTest, ReEnablingAnImuWhileArmedWaitsForDisarm)
{
	setPriority(0, 75, 75);
	setPriority(1, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	auto feed = [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	};

	start(voter, feed);

	setPriority(0, 0, 0);
	voter.parametersUpdate(true);
	pollFor(voter, 300_ms, [&]() { publishImu(1, 9.8f); }, true);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[1]);

	// enabled again in flight. VehicleIMU resumes publishing it, but a sensor joins the vote on the ground.
	setPriority(0, 75, 75);
	voter.parametersUpdate(true);
	pollFor(voter, 300_ms, feed, true);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]) << "an IMU enabled in flight stays out until disarm";

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[0], 0u);

	// disarmed, it comes back at its priority
	voter.parametersUpdate();
	pollFor(voter, 300_ms, feed);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[0]);
	EXPECT_EQ(Peer::accelPriority(voter, 0), 75);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");

	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[0], kAccelIds[0]);
}

TEST_F(VotedSensorsUpdateTest, AnImuDisabledAtBootAndEnabledInFlightWaitsForDisarm)
{
	setPriority(0, 75, 75);

	ImuSubscriptionOwner owner;
	resetToUnpublished(owner, 1);

	VotedSensorsUpdate voter(false, owner.subs);
	start(voter, [&]() { publishImu(0, 9.8f); });

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);

	// enabled in flight above IMU 0. It has never published, so the voter has not seen it disabled
	// and its first sample arrives while armed.
	setPriority(1, 90, 90);
	voter.parametersUpdate(true);

	auto feed = [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	};

	pollFor(voter, 300_ms, feed, true);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[0]) << "an IMU enabled in flight stays out until disarm";
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[0]);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[1], 0u);

	// disarmed, the parameter change deferred in flight is read and it comes in at its priority
	voter.parametersUpdate();
	pollFor(voter, 300_ms, feed);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelPriority(voter, 1), 90);
	EXPECT_EQ(Peer::gyroPriority(voter, 1), 90);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
}

TEST_F(VotedSensorsUpdateTest, AnImuThatFirstPublishesInFlightJoinsAtItsPriorityOnceDisarmed)
{
	setPriority(0, 75, 75);

	ImuSubscriptionOwner owner;
	resetToUnpublished(owner, 1);

	VotedSensorsUpdate voter(false, owner.subs);
	start(voter, [&]() { publishImu(0, 9.8f); });

	// enabled on the ground, but VehicleIMU looks at a disabled IMU's calibration only once a second,
	// so the vehicle can arm before the IMU publishes
	setPriority(1, 90, 90);
	voter.parametersUpdate();
	pollFor(voter, 100_ms, [&]() { publishImu(0, 9.8f); });

	auto feed = [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f);
	};

	pollFor(voter, 300_ms, feed, true);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[0]) << "an IMU that first publishes in flight stays out until disarm";
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[0]);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_ids[1], 0u);

	// disarmed with no parameter change to read, so its priority comes from its next sample
	pollFor(voter, 300_ms, feed);

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_EQ(Peer::accelPriority(voter, 1), 90);
	EXPECT_EQ(Peer::gyroPriority(voter, 1), 90);
	EXPECT_EQ(Peer::accelFailoverCount(voter), 0u);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
	EXPECT_EQ(drainLogs(), "");
}

TEST_F(VotedSensorsUpdateTest, AnImuJoinsInFlightWhileNoneIsSelected)
{
	setPriority(0, 75, 75);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);
	Peer::setTimeout(voter, kVoterTimeoutUs);

	// the sensors module started while armed, so there is no selection yet to hold an IMU back for
	pollFor(voter, 300_ms, [&]() { publishImu(0, 9.8f); }, true);

	sensors_status_imu_s status{};
	ASSERT_TRUE(readStatus(status));
	EXPECT_EQ(status.accel_device_id_primary, kAccelIds[0]);
	EXPECT_EQ(status.gyro_device_id_primary, kGyroIds[0]);
	EXPECT_EQ(Peer::accelPriority(voter, 0), 75);
}

TEST_F(VotedSensorsUpdateTest, ImuMode2KeepsTheSelectedImuForTheEstimator)
{
	setParam("SENS_IMU_MODE", 2);
	setPriority(0, 75, 75);
	setPriority(1, 60, 60);
	setPriority(3, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	// the primary gyro reads 1 rad/s off, the two others agree: only the rate controller outvotes it
	auto feed = [&]() {
		publishImu(0, 9.8f, 1.f);
		publishImu(1, 9.8f);
		publishImu(3, 9.8f);
	};

	start(voter, feed);
	const sensor_combined_s raw = pollFor(voter, 300_ms, feed);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[0]);
	EXPECT_NEAR(raw.gyro_rad[0], 1.f, 0.01f) << "EKF2 gets the selected IMU, not the median";
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);
}

class EkfImuModeTest : public VotedSensorsUpdateTest, public ::testing::WithParamInterface<int32_t> {};

#if defined(CONFIG_EKF2_MULTI_INSTANCE)
TEST_P(EkfImuModeTest, FollowsTheEkfSelector)
{
	setParam("SENS_IMU_MODE", GetParam());
	setPriority(0, 75, 75);
	setPriority(1, 60, 60);
	setPriority(3, 50, 50);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	// IMU 1 reads 0.5 rad/s so that the output shows which IMU is used
	auto feed = [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f, 0.5f);
		publishImu(3, 9.8f);
	};

	start(voter, feed);

	// the EKF2 selector picks IMU 1 although the voter ranks IMU 0 first
	sensor_selection_s ekf_selection{};
	ekf_selection.timestamp = hrt_absolute_time();
	ekf_selection.accel_device_id = kAccelIds[1];
	ekf_selection.gyro_device_id = kGyroIds[1];
	uORB::Publication<sensor_selection_s> ekf_selection_pub{ORB_ID(sensor_selection)};
	ekf_selection_pub.publish(ekf_selection);

	const sensor_combined_s raw = pollFor(voter, 300_ms, feed);

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.timestamp, ekf_selection.timestamp) << "only the EKF2 selector publishes the selection";
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_NEAR(raw.gyro_rad[0], 0.5f, 0.01f);
	EXPECT_EQ(Peer::gyroFailoverCount(voter), 0u);

	// A timeout alone must not override the selector's choice.
	const auto after_timeout = pollFor(voter, 300_ms, [&]() { publishImu(0, 9.8f); });
	EXPECT_EQ(after_timeout.timestamp, raw.timestamp);
	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.timestamp, ekf_selection.timestamp);
}
#else
TEST_P(EkfImuModeTest, VotesForTheBackupWhenThePrimaryTimesOut)
{
	setParam("SENS_IMU_MODE", GetParam());
	setPriority(0, 75, 75);
	setPriority(1, 60, 60);

	ImuSubscriptionOwner owner;
	VotedSensorsUpdate voter(false, owner.subs);

	start(voter, [&]() {
		publishImu(0, 9.8f);
		publishImu(1, 9.8f, 0.5f);
	});

	sensor_selection_s selection{};
	ASSERT_TRUE(readSelection(selection));
	ASSERT_EQ(selection.accel_device_id, kAccelIds[0]);
	ASSERT_EQ(selection.gyro_device_id, kGyroIds[0]);

	const auto raw = pollFor(voter, 300_ms, [&]() { publishImu(1, 9.8f, 0.5f); });

	ASSERT_TRUE(readSelection(selection));
	EXPECT_EQ(selection.accel_device_id, kAccelIds[1]);
	EXPECT_EQ(selection.gyro_device_id, kGyroIds[1]);
	EXPECT_NEAR(raw.gyro_rad[0], 0.5f, 0.01f);
}
#endif

INSTANTIATE_TEST_SUITE_P(SelectorModes, EkfImuModeTest, ::testing::Values(0, 3));
