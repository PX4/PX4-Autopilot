/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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
 * Height fusion logic
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"
#include "test_helper/reset_logging_checker.h"


class EkfHeightFusionTest : public ::testing::Test
{
public:

	EkfHeightFusionTest(): ::testing::Test(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	// Setup the Ekf with synthetic measurements
	void SetUp() override
	{
		_ekf->init(0);
		_ekf_wrapper.disableBaroHeightFusion();
		_ekf_wrapper.disableRangeHeightFusion();
		_sensor_simulator.runSeconds(0.1);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);

		_sensor_simulator.startGps();

		_sensor_simulator._rng.setData(1.f, 100);
		_sensor_simulator._rng.setLimits(0.1f, 9.f);
		_sensor_simulator.startRangeFinder();

		_sensor_simulator.startExternalVision();

		_sensor_simulator.runSeconds(15);

		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);
	}

	// Use this method to clean up any memory, network etc. after each test
	void TearDown() override
	{
	}
};

TEST_F(EkfHeightFusionTest, noAiding)
{
	EXPECT_FALSE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());
}

TEST_F(EkfHeightFusionTest, baroRef)
{
	// GIVEN: baro reference with GPS and range height fusion
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_sensor_simulator.runSeconds(0.1);

	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	/* _ekf_wrapper.enableExternalVisionHeightFusion(); */ //TODO: this currently sets the reference to EV
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());

	// AND WHEN: the baro data increases
	const float baro_increment = 4.f;
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + baro_increment);
	_sensor_simulator.runSeconds(60);

	// THEN: the height estimate converges to the baro value
	// and the other height sources are getting their bias estimated
	EXPECT_NEAR(_ekf->getPosition()(2), -baro_increment, 0.1f);
	const BiasEstimator::status &baro_status = _ekf->getBaroBiasEstimatorStatus();
	/* EXPECT_EQ(status.bias, _sensor_simulator._baro.getData()); */ // This is the real bias, but the estimator isn't running so the status isn't updated
	EXPECT_EQ(baro_status.bias, 0.f);
	const BiasEstimator::status &gps_status = _ekf->getGpsHgtBiasEstimatorStatus();
	EXPECT_NEAR(gps_status.bias, _sensor_simulator._gps.getData().alt - _sensor_simulator._baro.getData(), 0.2f);

	const float terrain = _ekf->getTerrainVertPos();
	EXPECT_NEAR(terrain, -baro_increment, 1.2f);

	const BiasEstimator::status &ev_status = _ekf->getEvHgtBiasEstimatorStatus();
	EXPECT_EQ(ev_status.bias, 0.f);

	// BUT WHEN: the baro data jumps by a lot
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + 200.f);
	_sensor_simulator.runSeconds(10);

	// THEN: the baro is stopped and the GPS takes the role of the height reference
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_FALSE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());

	// AND WHEN: the gps height increases
	const float gps_increment = 1.f;
	_sensor_simulator._gps.stepHeightByMeters(gps_increment);
	_sensor_simulator.runSeconds(60);

	// THEN: the GPS bias stays constant
	EXPECT_EQ(gps_status.bias, _ekf->getGpsHgtBiasEstimatorStatus().bias);
	// the estimated height follows the GPS height
	EXPECT_NEAR(_ekf->getPosition()(2), -(baro_increment + gps_increment), 0.3f);
	// and the range finder bias is adjusted to follow the new reference
	const float terrain2 = _ekf->getTerrainVertPos();
	EXPECT_NEAR(terrain2, -(baro_increment + gps_increment), 1.3f);
}

TEST_F(EkfHeightFusionTest, gpsRef)
{
	// GIVEN: GPS reference, baro and range height fusion
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());

	const float baro_initial = _sensor_simulator._baro.getData();

	const BiasEstimator::status &baro_status_initial = _ekf->getBaroBiasEstimatorStatus();
	const float baro_rel_initial = baro_initial - _sensor_simulator._gps.getData().alt;
	EXPECT_NEAR(baro_status_initial.bias, baro_rel_initial, 0.6f);

	// AND WHEN: the baro data increases
	const float baro_increment = 5.f;
	_sensor_simulator._baro.setData(baro_initial + baro_increment);
	_sensor_simulator.runSeconds(100);

	// THEN: the height estimate is temporarily biased but then converges back to
	// the GPS height value and the baro gets its bias estimated
	EXPECT_NEAR(_ekf->getPosition()(2), 0.f, 1.f);
	const BiasEstimator::status &baro_status = _ekf->getBaroBiasEstimatorStatus();
	EXPECT_NEAR(baro_status.bias, baro_rel_initial + baro_increment, 1.3f);

	const float terrain = _ekf->getTerrainVertPos();
	EXPECT_NEAR(terrain, 0.f, 1.1f); // TODO: why?

	// BUT WHEN: the GPS jumps by a lot
	const float gps_step = 100.f;
	_sensor_simulator._gps.stepHeightByMeters(gps_step);
	_sensor_simulator.runSeconds(10);

	// THEN: the height is reset to the new GPS altitude and all the bias estimates are updated accordingly
	EXPECT_NEAR(_ekf->getPosition()(2), -gps_step, 1.f);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_NEAR(_ekf->getBaroBiasEstimatorStatus().bias, baro_rel_initial + baro_increment - gps_step, 0.2f);

	// and the innovations are close to zero
	EXPECT_NEAR(_ekf->aid_src_baro_hgt().innovation, 0.f, 0.2f);
	EXPECT_NEAR(_ekf->aid_src_rng_hgt().innovation, 0.f, 0.2f);
}

TEST_F(EkfHeightFusionTest, gpsHeightFusionStopsWhenGpsNotEnabled)
{
	// GIVEN: GPS reference with GPS height fusion active
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());

	// WHEN: GPS is no longer intended at runtime without a new GNSS sample
	_sensor_simulator.stopGps();
	_ekf_wrapper.setGpsEnabled(false);
	_sensor_simulator.runSeconds(0.1);

	// THEN: GPS height fusion stops and does not restart while GPS is disabled
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	_sensor_simulator.runSeconds(0.1);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());

	// AND WHEN: GPS is intended again
	_sensor_simulator.startGps();
	_ekf_wrapper.setGpsEnabled(true);
	_sensor_simulator.runSeconds(10);

	// THEN: GPS height fusion can restart
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
}

TEST_F(EkfHeightFusionTest, gpsHeightFusionContinuesThroughHorizontalStop)
{
	// GIVEN: GNSS height and horizontal fusion active
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.runSeconds(1);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: horizontal GNSS fusion stops while the GNSS checks keep passing
	_ekf_wrapper.disableGpsFusion();
	const uint64_t time_stopped = _sensor_simulator.getTime();
	_sensor_simulator.runSeconds(0.5);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());

	// THEN: height fusion continues while horizontal fusion is stopped
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_GT(_ekf->aid_src_gnss_hgt().time_last_fuse, time_stopped);
	_sensor_simulator.runSeconds(1.5);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
}

TEST_F(EkfHeightFusionTest, gpsRefNoAltFusion)
{
	// GIVEN: GNSS alt reference but not selected as an aiding source
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.disableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO); // Fallback to baro as GNSS alt is disabled
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());

	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());

	// THEN: the altitude estimate is initialised using GNSS altitude
	EXPECT_NEAR(_ekf->getLatLonAlt().altitude(), _sensor_simulator._gps.getData().alt, 1.f);
	// We cannot check the value of the bias estimate as the status is only updatad when the bias estimator is
	// active. Since the estimator had a baro fallback, the baro bias estimate is not actively updated.
	// EXPECT_NEAR(_ekf->getBaroBiasEstimatorStatus().bias, _sensor_simulator._baro.getData() - _sensor_simulator._gps.getData().alt, 0.2f);
}

TEST_F(EkfHeightFusionTest, gpsRefDeadReckoningStopRestart)
{
	// GIVEN: GNSS altitude as the configured height reference, dead-reckoning
	// GNSS mode, fusing both GNSS and baro height
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.setGnssDeadReckonMode();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(10);

	// THEN: GNSS is the reference and the baro bias is estimated against it
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());

	const float baro_rel = _sensor_simulator._baro.getData() - _sensor_simulator._gps.getData().alt;
	EXPECT_NEAR(_ekf->getBaroBiasEstimatorStatus().bias, baro_rel, 0.6f);

	// WHEN: GNSS height fusion stops (no more data)
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(10);

	// THEN: the reference falls back to baro (checkHeightSensorRefFallback) and,
	// since baro is now the reference, the baro bias estimator goes inactive
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());

	// WHEN: GNSS data comes back (consistent with the current estimate, so
	// fusion can start without a reset)
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(10);

	// THEN: GNSS height fusion restarts and, since it could start without a
	// reset, GNSS regains the height reference privilege
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);

	// AND: the baro bias estimator becomes active again and tracks the
	// baro-to-GNSS offset
	EXPECT_NEAR(_ekf->getBaroBiasEstimatorStatus().bias, baro_rel, 0.6f);
}

TEST_F(EkfHeightFusionTest, gpsRefDeadReckoningStopRestartInconsistent)
{
	// GIVEN: GNSS altitude as the configured height reference, dead-reckoning
	// GNSS mode, fusing both GNSS and baro height
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.setGnssDeadReckonMode();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(10);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());

	// WHEN: GNSS height fusion stops (no more data)
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(10);

	// THEN: the reference falls back to baro
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	const float frozen_baro_bias = _ekf->getBaroBiasEstimatorStatus().bias;

	// WHEN: GNSS data comes back but disagrees strongly with the (baro-defined)
	// estimate, so its innovation is rejected and fusion cannot start cleanly
	_sensor_simulator._gps.stepHeightByMeters(50.f);
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(10);

	// THEN: because a reset to GNSS is not allowed in dead-reckoning mode while
	// baro is still aiding, and the measurement cannot be fused without a reset,
	// GNSS height fusion does NOT restart and baro remains the reference
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);

	// AND: the baro bias estimator stays inactive, so its reported bias is frozen
	EXPECT_EQ(_ekf->getBaroBiasEstimatorStatus().bias, frozen_baro_bias);
}

TEST_F(EkfHeightFusionTest, baroRefFailOver)
{
	// GIVEN: baro reference with GPS and range height fusion
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	_sensor_simulator.runSeconds(0.1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);

	_sensor_simulator.stopBaro();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);

	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::RANGE);

	_sensor_simulator.stopRangeFinder();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::UNKNOWN);
}

TEST_F(EkfHeightFusionTest, gpsRefFailOver)
{
	// GIVEN: baro reference with GPS and range height fusion
	_sensor_simulator.startBaro();
	_sensor_simulator.startGps();
	_sensor_simulator.startRangeFinder();
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	// The GPS takes time to start, use baro at first
	_sensor_simulator.runSeconds(0.1);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);

	// Then switch to reference height source
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);

	// And switch to the fallback sources once the current reference fails
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);

	_sensor_simulator.stopBaro();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::RANGE);

	_sensor_simulator.stopRangeFinder();
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::UNKNOWN);
}

TEST_F(EkfHeightFusionTest, gpsRefAllHgtFailReset)
{
	// GIVEN: EKF that fuses GNSS (reference) and baro
	_sensor_simulator.startBaro();
	_sensor_simulator.startGps();
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();

	_sensor_simulator.runSeconds(11);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);

	const Vector3f previous_position = _ekf->getPosition();

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN:
	const float gnss_height_step = 10.f;
	_sensor_simulator._gps.stepHeightByMeters(gnss_height_step);

	const float baro_height_step = 5.f;
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + baro_height_step);
	_sensor_simulator.runSeconds(15);

	// THEN: then the fusion of both sensors starts to fail and the height is reset to the
	// reference sensor (GNSS)
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());

	const Vector3f new_position = _ekf->getPosition();
	EXPECT_NEAR(new_position(2), previous_position(2) - gnss_height_step, 0.2f);

	// Also check the reset counters to make sure the reset logic triggered
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(0));
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(1));
}

TEST_F(EkfHeightFusionTest, baroRefAllHgtFailReset)
{
	// GIVEN: EKF that fuses GNSS and baro (reference)
	_sensor_simulator.startBaro();
	_sensor_simulator.startGps();
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();

	_sensor_simulator.runSeconds(11);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);

	const Vector3f previous_position = _ekf->getPosition();

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN:
	const float gnss_height_step = 10.f;
	_sensor_simulator._gps.stepHeightByMeters(gnss_height_step);

	const float baro_height_step = 5.f;
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + baro_height_step);
	_sensor_simulator.runSeconds(20);

	// THEN: then the fusion of both sensors starts to fail and the height is reset to the
	// reference sensor (baro)
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());

	const Vector3f new_position = _ekf->getPosition();
	EXPECT_NEAR(new_position(2), previous_position(2) - baro_height_step, 0.2f);

	// Also check the reset counters to make sure the reset logic triggered
	reset_logging_checker.capturePostResetState();

	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(1));

	// The velocity does not reset as baro only provides height measurement
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(0));
}

TEST_F(EkfHeightFusionTest, rngRefOnlyHeightSource)
{
	// GIVEN: the range finder is the one and only height source.
	// Use RngCtrl::CONDITIONAL with RANGE as the configured height reference.
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingBaroHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());
	ASSERT_EQ(_ekf->getNumberOfActiveVerticalPositionAidingSources(), 1);
	ASSERT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::RANGE);

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();
	_ekf->clear_information_events();

	// WHEN: the range finder keeps delivering healthy data for much longer than
	// the height fusion timeout (hgt_fusion_timeout_max is 5s)
	_sensor_simulator.runSeconds(20);

	// THEN: fusing the range finder keeps the height fusion timeout alive, so no
	// height reset is requested and the estimate keeps running on the range finder
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(_ekf->aid_src_rng_hgt().fused); // the range finder is really still fusing height
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(0));
	// forward guard: vertical velocity aiding is active, so this cannot trip in this fixture
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(0));
	EXPECT_FALSE(_ekf->information_event_flags().reset_hgt_to_rng);
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
}

TEST_F(EkfHeightFusionTest, rngRefWithBaroControl)
{
	// GIVEN: the same conditional range height setup as rngRefOnlyHeightSource
	// but with the baro fusing height as well
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());
	ASSERT_EQ(_ekf->getNumberOfActiveVerticalPositionAidingSources(), 2);
	ASSERT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::RANGE);

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();
	_ekf->clear_information_events();

	// WHEN: both sensors keep delivering healthy data for much longer than the
	// height fusion timeout
	_sensor_simulator.runSeconds(20);

	// THEN: no height reset is requested
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(_ekf->aid_src_rng_hgt().fused); // the range finder is really still fusing height
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(0));
	// forward guard: vertical velocity aiding is active, so this cannot trip in this fixture
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(0));
	EXPECT_FALSE(_ekf->information_event_flags().reset_hgt_to_rng);
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
}

TEST_F(EkfHeightFusionTest, rngKeepsBaroFaultDetectionAlive)
{
	// GIVEN: baro as the configured height reference with the range finder also
	// fusing height in conditional mode
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());
	ASSERT_FALSE(_ekf->control_status_flags().baro_fault);

	const float altitude_before_fault = _ekf->getPosition()(2);

	// WHEN: the baro steps by 50m while the range finder keeps reporting a
	// constant and healthy distance to the ground
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + 50.f);
	_sensor_simulator.runSeconds(20);

	// THEN: the range finder counts as "some other height source still working",
	// so the baro is latched faulty instead of being restarted on the faulty
	// measurement, and the altitude stays on the range finder
	EXPECT_TRUE(_ekf->control_status_flags().baro_fault);
	EXPECT_FALSE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_NEAR(_ekf->getPosition()(2), altitude_before_fault, 1.f);
	EXPECT_NEAR(_ekf->getHagl(), 1.f, 0.1f);
}

TEST_F(EkfHeightFusionTest, rngTerrainOnlyIsNotAHeightSource)
{
	// GIVEN: baro as the height reference and the range finder in conditional mode, but
	// flying above the maximum height for conditional range aid. The range finder then
	// only updates the terrain state; all the other Kalman gains are zeroed, so it does
	// not observe the height state at all.
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf->getParamHandle()->ekf2_rng_a_hmax = 0.1f;
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingTerrainRngFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingRangeHeightFusion());
	ASSERT_TRUE(_ekf->aid_src_rng_hgt().fused); // the range finder is fusing, terrain only
	ASSERT_FALSE(_ekf->control_status_flags().baro_fault);

	// WHEN: the baro steps by 50m while the range finder keeps fusing terrain
	_sensor_simulator._baro.setData(_sensor_simulator._baro.getData() + 50.f);
	_sensor_simulator.runSeconds(20);

	// THEN: terrain-only range fusion does not count as a height fusion, so the baro is
	// the last remaining height source: it is reset to instead of being latched faulty
	EXPECT_FALSE(_ekf->control_status_flags().baro_fault);
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingRangeHeightFusion());
}

TEST_F(EkfHeightFusionTest, rngStopsWhenSamplesCannotBeFused)
{
	// GIVEN: GNSS as the configured height reference and conditional range aid running
	// close to the ground, which makes the range finder the active height reference
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
	ASSERT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::RANGE);
	ASSERT_TRUE(_ekf->isHeightAboveGroundEstimateValid());

	// WHEN: the range finder keeps sending at its usual rate but timestamps the samples
	// with a clock that runs slow, so they fall behind the fusion time horizon
	_sensor_simulator.stopRangeFinder();
	const uint64_t time_start = _sensor_simulator.getTime();

	for (int i = 0; i < 300; i++) {
		_sensor_simulator.runMicroseconds(33333);

		estimator::rangeSample sample{};
		sample.time_us = time_start + (_sensor_simulator.getTime() - time_start) / 2;
		sample.rng = 1.f;
		sample.quality = 100;
		_ekf->setRangeData(sample);
	}

	// THEN: none of these samples can be fused, so the range fusion stops and the
	// height reference goes back to GNSS instead of staying on a silent range finder
	EXPECT_FALSE(_ekf_wrapper.isIntendingRangeHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);
	EXPECT_FALSE(_ekf->isHeightAboveGroundEstimateValid());
}

TEST_F(EkfHeightFusionTest, changeEkfOriginAlt)
{
	_sensor_simulator.startBaro();
	_sensor_simulator.startGps();
	_sensor_simulator.startRangeFinder();
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(10);

	uint64_t origin_time;
	double lat;
	double lon;
	float alt;
	_ekf->getEkfGlobalOrigin(origin_time, lat, lon, alt);

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();
	const float baro_bias_prev = _ekf->getBaroBiasEstimatorStatus().bias;

	const float alt_increment = 4478.f;
	const float pos_z_prev = _ekf->getPosition()(2);
	const float hagl_prev = _ekf->getHagl();
	const uint8_t hagl_reset_count_prev = _ekf->get_hagl_reset_count();
	_ekf->setEkfGlobalOrigin(lat, lon, alt + alt_increment);

	// The local z jump must be reported so consumers (e.g. position controller) can shift their references.
	// HAGL and terrain altitude are independent of the origin and must not report a reset.
	float delta_z;
	uint8_t z_reset_counter;
	_ekf->get_posD_reset(&delta_z, &z_reset_counter);
	EXPECT_NEAR(delta_z, _ekf->getPosition()(2) - pos_z_prev, 0.01f);
	EXPECT_NEAR(_ekf->getHagl(), hagl_prev, 0.01f);
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_reset_count_prev);

	_sensor_simulator.runSeconds(10);

	// The origin moves up by some altitude, the current position (down) is then higher
	EXPECT_NEAR(_ekf->getPosition()(2), alt_increment, 1.f);

	reset_logging_checker.capturePostResetState();

	// An origin reset doesn't change the baro bias as it is relative to the height reference (GNSS)
	EXPECT_NEAR(_ekf->getBaroBiasEstimatorStatus().bias, baro_bias_prev, 0.3f);

	// Ground sits 1 m (simulated range) below the vehicle altitude.
	EXPECT_NEAR(_ekf->getTerrainVertPos(), alt_increment + 1.f, 0.5f);

	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(0));
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(1));
}

TEST_F(EkfHeightFusionTest, firstOriginAltWithLocalHeight)
{
	// GIVEN: range finder height reference and baro, so the local height is valid but the origin has no altitude
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf->isLocalVerticalPositionValid());
	ASSERT_FALSE(_ekf->isGlobalVerticalPositionValid());
	ASSERT_TRUE(_ekf->global_origin_valid());

	uint64_t origin_time;
	double lat;
	double lon;
	float alt;
	_ekf->getEkfGlobalOrigin(origin_time, lat, lon, alt);

	const float pos_z_prev = _ekf->getPosition()(2);
	const float hagl_prev = _ekf->getHagl();
	const uint8_t z_reset_count_prev = _ekf->get_posD_reset_count();
	const uint8_t hagl_reset_count_prev = _ekf->get_hagl_reset_count();

	// WHEN: the origin gets its first altitude
	_ekf->setEkfGlobalOrigin(lat, lon, 1500.f);

	// THEN: the altitude becomes valid, but neither the local height nor HAGL moves or reports a reset
	EXPECT_TRUE(_ekf->isGlobalVerticalPositionValid());
	EXPECT_NEAR(_ekf->getPosition()(2), pos_z_prev, 1e-3f);
	EXPECT_NEAR(_ekf->getHagl(), hagl_prev, 1e-3f);
	EXPECT_EQ(_ekf->get_posD_reset_count(), z_reset_count_prev);
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_reset_count_prev);

	// AND: the height sources keep agreeing with the moved altitude
	_sensor_simulator.runSeconds(2);
	EXPECT_NEAR(_ekf->getPosition()(2), pos_z_prev, 0.1f);
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingRangeHeightFusion());
}

TEST_F(EkfHeightFusionTest, firstExternalAltitudeWithLocalHeight)
{
	// GIVEN: range finder height reference and baro, so the local height is valid but the origin has no altitude
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf->isLocalVerticalPositionValid());
	ASSERT_FALSE(_ekf->isGlobalVerticalPositionValid());

	const LatLonAlt lla = _ekf->getLatLonAlt();
	const float pos_z_prev = _ekf->getPosition()(2);
	const float hagl_prev = _ekf->getHagl();
	const uint8_t z_reset_count_prev = _ekf->get_posD_reset_count();
	const uint8_t hagl_reset_count_prev = _ekf->get_hagl_reset_count();

	// WHEN: an external position estimate brings the first altitude
	_ekf->resetGlobalPosToExternalObservation(lla.latitude_deg(), lla.longitude_deg(), 1500.f, 1.f, 1.f, 0);

	// THEN: the origin takes the altitude change, so neither the local height nor HAGL moves or reports a reset
	EXPECT_TRUE(_ekf->isGlobalVerticalPositionValid());
	EXPECT_NEAR(_ekf->getLatLonAlt().altitude(), 1500.f, 0.1f);
	EXPECT_NEAR(_ekf->getPosition()(2), pos_z_prev, 1e-3f);
	EXPECT_NEAR(_ekf->getHagl(), hagl_prev, 1e-3f);
	EXPECT_EQ(_ekf->get_posD_reset_count(), z_reset_count_prev);
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_reset_count_prev);
}

TEST_F(EkfHeightFusionTest, firstOriginAltWithoutHeight)
{
	// GIVEN: no height source, so neither the local height nor the origin altitude is set
	ASSERT_FALSE(_ekf->isLocalVerticalPositionValid());
	ASSERT_TRUE(_ekf->global_origin_valid());

	uint64_t origin_time;
	double lat;
	double lon;
	float alt;
	_ekf->getEkfGlobalOrigin(origin_time, lat, lon, alt);

	const float pos_z_prev = _ekf->getPosition()(2);

	// WHEN: the origin gets its first altitude
	_ekf->setEkfGlobalOrigin(lat, lon, 1500.f);

	// THEN: the reported delta is the jump of the local height
	float delta_z;
	uint8_t z_reset_counter;
	_ekf->get_posD_reset(&delta_z, &z_reset_counter);
	EXPECT_NEAR(delta_z, _ekf->getPosition()(2) - pos_z_prev, 1e-3f);
}

TEST_F(EkfHeightFusionTest, firstExternalAltitudeWithoutHeight)
{
	// GIVEN: no height source, so neither the local height nor the origin altitude is set
	ASSERT_FALSE(_ekf->isLocalVerticalPositionValid());

	const LatLonAlt lla = _ekf->getLatLonAlt();
	const float pos_z_prev = _ekf->getPosition()(2);
	const float hagl_prev = _ekf->getHagl();
	const uint8_t hagl_reset_count_prev = _ekf->get_hagl_reset_count();

	// WHEN: an external position estimate brings the first altitude
	_ekf->resetGlobalPosToExternalObservation(lla.latitude_deg(), lla.longitude_deg(), 1500.f, 1.f, 1.f, 0);

	// THEN: the reported delta is the jump of the local height, and HAGL neither moves nor reports a reset
	float delta_z;
	uint8_t z_reset_counter;
	_ekf->get_posD_reset(&delta_z, &z_reset_counter);
	EXPECT_NEAR(delta_z, _ekf->getPosition()(2) - pos_z_prev, 1e-3f);
	EXPECT_NEAR(_ekf->getHagl(), hagl_prev, 1e-3f);
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_reset_count_prev);
}

TEST_F(EkfHeightFusionTest, gpsHeightNoiseCappedWhenOnlyHeightSource)
{
	// GIVEN: GNSS is the only height source and reports a vertical accuracy above EKF2_NOAID_NOISE
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	gnssSample gps = _sensor_simulator._gps.getData();
	gps.vacc = 30.f;
	_sensor_simulator._gps.setData(gps);
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf->control_status_flags().gps_hgt);
	ASSERT_EQ(_ekf->getNumberOfActiveVerticalPositionAidingSources(), 1);

	// THEN: the observation noise is capped at EKF2_NOAID_NOISE, the height has nothing else to rely on
	EXPECT_NEAR(sqrtf(_ekf->aid_src_gnss_hgt().observation_variance), _ekf->getParamHandle()->ekf2_noaid_noise, 0.5f);
}

TEST_F(EkfHeightFusionTest, gpsHeightNoiseNotCappedNextToAnotherHeightSource)
{
	// GIVEN: baro and GNSS height are both fused and GNSS reports a vertical accuracy above EKF2_NOAID_NOISE
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	gnssSample gps = _sensor_simulator._gps.getData();
	gps.vacc = 30.f;
	_sensor_simulator._gps.setData(gps);
	_sensor_simulator.runSeconds(2);

	ASSERT_TRUE(_ekf->control_status_flags().gps_hgt);
	ASSERT_EQ(_ekf->getNumberOfActiveVerticalPositionAidingSources(), 2);

	// THEN: the reported accuracy is used, the baro keeps the height constrained
	EXPECT_NEAR(sqrtf(_ekf->aid_src_gnss_hgt().observation_variance), 30.f, 0.5f);
}

TEST_F(EkfHeightFusionTest, gpsHeightStartsWithoutResetNextToAnotherHeightSource)
{
	// GIVEN: GNSS as the height reference with only the baro fused, and GNSS reporting a vertical
	// accuracy above EKF2_NOAID_NOISE with an altitude offset that is within that accuracy
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_sensor_simulator.runSeconds(1);

	ASSERT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());

	const float vacc = 30.f;
	ASSERT_GT(vacc, _ekf->getParamHandle()->ekf2_noaid_noise);

	gnssSample gps = _sensor_simulator._gps.getData();
	gps.vacc = vacc;
	_sensor_simulator._gps.setData(gps);
	_sensor_simulator._gps.stepHeightByMeters(60.f);
	_sensor_simulator.runSeconds(1);

	const float height_before = _ekf->getPosition()(2);
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: GNSS height fusion is enabled
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	// THEN: the start test uses the reported accuracy, GNSS height starts by fusion and the height is not reset
	reset_logging_checker.capturePostResetState();
	ASSERT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(0));
	EXPECT_NEAR(_ekf->getPosition()(2), height_before, 1.f);
}

TEST_F(EkfHeightFusionTest, rngRefFirstEntryPreservesExistingHeightDatum)
{
	// GIVEN: an existing altitude datum (origin 100 m, vehicle alt 108 m -> local z = -8 m) established
	// by baro without ever having enabled range height aiding, and terrain already converged to T = -106 m (HAGL = 2 m).
	_sensor_simulator.startBaro();
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableBaroHeightFusion();
	_sensor_simulator._baro.setData(108.f);
	_sensor_simulator.runSeconds(2.f);

	uint64_t origin_time;
	double lat;
	double lon;
	float alt;
	_ekf->getEkfGlobalOrigin(origin_time, lat, lon, alt);
	ASSERT_TRUE(_ekf->setEkfGlobalOrigin(lat, lon, 100.f));
	_sensor_simulator.runSeconds(1.f);

	// Converge range terrain without ever activating rng_hgt by keeping conditional max HAGL below d = 2 m.
	_ekf->getParamHandle()->ekf2_rng_a_hmax = 1.f;
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_terrain);
	ASSERT_FALSE(_ekf->control_status_flags().rng_hgt);
	ASSERT_NEAR(_ekf->getHagl(), 2.f, 0.1f);

	// Stop baro height aiding (raw baro + GNSS vel keep VerticalReference healthy).
	_ekf_wrapper.disableBaroHeightFusion();
	_sensor_simulator.runSeconds(0.5f);
	ASSERT_FALSE(_ekf->control_status_flags().baro_hgt);

	const float alt_before = static_cast<float>(_ekf->getLatLonAlt().altitude());
	const float z_before = _ekf->getPosition()(2);
	const float vz_before = _ekf->getVelocity()(2);
	const float terrain_before = _ekf->getTerrainVertPos();
	const uint8_t pos_d_resets_before = _ekf->get_posD_reset_count();
	const uint8_t hagl_resets_before = _ekf->get_hagl_reset_count();
	_ekf->clear_information_events();

	// WHEN: range height aiding is entered for the very first time as HGT_REF=RANGE, CTRL=ENABLED
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(2.f);

	// THEN: existing global/local altitude datum, vertical velocity, and terrain offset are preserved with zero resets
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
	EXPECT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
	EXPECT_NEAR(static_cast<float>(_ekf->getLatLonAlt().altitude()), alt_before, 0.3f);
	EXPECT_NEAR(_ekf->getPosition()(2), z_before, 0.3f);
	EXPECT_NEAR(_ekf->getVelocity()(2), vz_before, 0.2f);
	EXPECT_NEAR(_ekf->getTerrainVertPos(), terrain_before, 0.3f);
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.1f);
	EXPECT_EQ(_ekf->get_posD_reset_count(), pos_d_resets_before);
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_resets_before);
	EXPECT_FALSE(_ekf->information_event_flags().reset_hgt_to_rng);
}

TEST_F(EkfHeightFusionTest, rngRefInitialBootEstablishesDatum)
{
	// GIVEN: fresh fixture with no prior height datum (baro/gps/ev height never enabled, alt origin unset)
	ASSERT_FALSE(_ekf->isGlobalVerticalPositionValid());
	ASSERT_EQ(_ekf->getNumberOfActiveVerticalPositionAidingSources(), 0);

	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.f);
	_ekf->clear_information_events();

	// WHEN: range is enabled as primary height reference with CTRL=ENABLED
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.runSeconds(2.f);

	// THEN: initial height datum is established once from range with terrain at 0
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
	EXPECT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
	EXPECT_TRUE(_ekf->information_event_flags().reset_hgt_to_rng);
	EXPECT_NEAR(-_ekf->getPosition()(2), 2.f, 0.1f);
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.1f);
}
