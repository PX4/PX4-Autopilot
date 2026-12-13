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

#include "checks/distanceSensorChecks.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/param.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/vehicle_distance_sensor.h>

/* EVENT
 * @skip-file
 */

class DistanceSensorChecksTest : public ::testing::Test
{
public:
	static void SetUpTestSuite()
	{
		_raw0_pub = new uORB::PublicationMulti<distance_sensor_s> {ORB_ID(distance_sensor)};
		_raw1_pub = new uORB::PublicationMulti<distance_sensor_s> {ORB_ID(distance_sensor)};
		distance_sensor_s init{};
		_raw0_pub->publish(init);
		_raw1_pub->publish(init);
	}

	static void TearDownTestSuite()
	{
		delete _raw0_pub;
		delete _raw1_pub;
		_raw0_pub = nullptr;
		_raw1_pub = nullptr;
	}

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset(param_find("SYS_HAS_NUM_DIST"));
		distance_sensor_s empty{};
		empty.orientation = distance_sensor_s::ROTATION_FORWARD_FACING;
		_raw0_pub->publish(empty);
		_raw1_pub->publish(empty);
	}

	void setRequiredSensors(int32_t count)
	{
		param_set(param_find("SYS_HAS_NUM_DIST"), &count);
	}

	void publishRawDistance(int instance, uint32_t device_id, uint8_t orientation,
				uint8_t mode = distance_sensor_s::MODE_ENABLED)
	{
		distance_sensor_s raw{};
		raw.timestamp = hrt_absolute_time();
		raw.device_id = device_id;
		raw.min_distance = 0.2f;
		raw.max_distance = 50.f;
		raw.current_distance = 1.5f;
		raw.orientation = orientation;
		raw.mode = mode;
		(instance == 0 ? _raw0_pub : _raw1_pub)->publish(raw);
	}

	void publishSelectedDistance(uint8_t state,
				     uint8_t source = vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR,
				     uint32_t device_id = 101)
	{
		vehicle_distance_sensor_s vds{};
		vds.timestamp = hrt_absolute_time();
		vds.timestamp_sample = vds.timestamp;
		vds.device_id = device_id;
		vds.source = source;
		vds.state = state;
		vds.distance = (state == vehicle_distance_sensor_s::STATE_VALID) ? 1.5f : 0.f;
		_vds_pub.publish(vds);
	}

	void runCheck()
	{
		vehicle_status_s status{};
		_check.updateParams();
		Context context{status};
		_failsafe_flags = {};
		Report reporter{_failsafe_flags, 0};
		_check.checkAndReport(context, reporter);
		_health_error = (reporter.healthResults().error & health_component_t::distance_sensor) != 0;
		_can_arm = reporter.armingCheckResults().can_arm == NavModes::All;
	}

	static uORB::PublicationMulti<distance_sensor_s> *_raw0_pub;
	static uORB::PublicationMulti<distance_sensor_s> *_raw1_pub;
	uORB::Publication<vehicle_distance_sensor_s> _vds_pub{ORB_ID(vehicle_distance_sensor)};
	DistanceSensorChecks _check{};
	failsafe_flags_s _failsafe_flags{};
	bool _health_error{false};
	bool _can_arm{true};
};

uORB::PublicationMulti<distance_sensor_s> *DistanceSensorChecksTest::_raw0_pub{nullptr};
uORB::PublicationMulti<distance_sensor_s> *DistanceSensorChecksTest::_raw1_pub{nullptr};

TEST_F(DistanceSensorChecksTest, ValidAndTooClosePassAndQueueDrainsToLatest)
{
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING);
	// Queue multiple failing messages followed by VALID: check must drain to latest VALID.
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_BAD_QUALITY,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_VALID,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);

	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_TOO_CLOSE,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, MandatoryDownwardNoReturnAndBadQualityFail)
{
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_TRUE(_health_error);
	EXPECT_FALSE(_can_arm);

	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_BAD_QUALITY,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_TRUE(_health_error);
	EXPECT_FALSE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, OptionalDownwardFailureDoesNotBlockMandatoryForwardSensor)
{
	// SYS_HAS_NUM_DIST=1: instance 0 (forward, healthy) is mandatory; instance 1 (downward, NO_RETURN) is optional.
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_FORWARD_FACING);
	publishRawDistance(1, 202, distance_sensor_s::ROTATION_DOWNWARD_FACING);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 202);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, DisabledForwardZeroIdDoesNotExemptMandatoryDownwardSensor)
{
	// Both sensors have device_id=0: disabled forward sensor must not exempt enabled mandatory downward sensor.
	setRequiredSensors(2);
	publishRawDistance(0, 0, distance_sensor_s::ROTATION_FORWARD_FACING, distance_sensor_s::MODE_DISABLED);
	publishRawDistance(1, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 0);
	runCheck();
	EXPECT_TRUE(_health_error);
	EXPECT_FALSE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, OpticalFlowRangeAndDisabledMandatorySensorAreExempt)
{
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_OPTICAL_FLOW, 202);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);

	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_DISABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, ZeroIdOptionalDownwardDoesNotBlameMandatoryNonZeroId)
{
	// SYS_HAS_NUM_DIST=1: instance 0 mandatory downward ID=101 (healthy), instance 1 optional downward ID=0 (NO_RETURN).
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishRawDistance(1, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 0);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, DuplicateIdAmbiguousOptionalAndMandatoryDoesNotEscalate)
{
	// Both downward sensors share device_id=101: mandatory instance 0 and optional instance 1.
	// Ambiguous ownership must not falsely escalate an optional failure onto the mandatory check.
	setRequiredSensors(1);
	publishRawDistance(0, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishRawDistance(1, 101, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 101);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}

TEST_F(DistanceSensorChecksTest, DoubleZeroDownwardEscalatesOnlyWhenAllCandidatesShouldEscalate)
{
	// Both downward sensors are mandatory and enabled with device_id=0 -> unambiguous escalation.
	setRequiredSensors(2);
	publishRawDistance(0, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishRawDistance(1, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 0);
	runCheck();
	EXPECT_TRUE(_health_error);
	EXPECT_FALSE(_can_arm);

	// One of the two mandatory zero-ID downward sensors is disabled -> ambiguous ownership, do not escalate.
	publishRawDistance(0, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_ENABLED);
	publishRawDistance(1, 0, distance_sensor_s::ROTATION_DOWNWARD_FACING, distance_sensor_s::MODE_DISABLED);
	publishSelectedDistance(vehicle_distance_sensor_s::STATE_NO_RETURN,
				vehicle_distance_sensor_s::SOURCE_DISTANCE_SENSOR, 0);
	runCheck();
	EXPECT_FALSE(_health_error);
	EXPECT_TRUE(_can_arm);
}
