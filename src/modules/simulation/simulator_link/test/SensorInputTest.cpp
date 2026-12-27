/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file SensorInputTest.cpp
 *
 * What becomes of the samples of a program: the same as of those of a driver, with every failure that `failure` can inject.
 */

#include "SensorInput.hpp"

#include <gtest/gtest.h>

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <lib/parameters/param.h>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/failure_injection.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_accel_fifo.h>
#include <uORB/topics/sensor_baro.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_gyro_fifo.h>
#include <uORB/topics/sensor_mag.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_status.h>

#include <memory>
#include <vector>

/** Moves the clock as a step does, and says which failure is active */
class SensorInputTest : public ::testing::Test
{
protected:
	SensorInputTest()
	{
		param_control_autosave(false);
		param_reset_all();
		step();
	}

	~SensorInputTest() override { fail(0, failure_injection_s::FAILURE_TYPE_OK); }

	static uint64_t step()
	{
		const uint64_t time = hrt_absolute_time() + 4000;
		timespec now;
		abstime_to_ts(&now, time);
		px4_clock_settime(CLOCK_MONOTONIC, &now);
		return time;
	}

	void fail(uint8_t unit, uint8_t type)
	{
		failure_injection_s failure{};
		failure.count = (type == failure_injection_s::FAILURE_TYPE_OK) ? 0 : 1;
		failure.unit[0] = unit;
		failure.instance_mask[0] = 0xffff;
		failure.failure_type[0] = type;
		_failure_pub.publish(failure);
	}

	/** A sensor of the program, and what PX4 gets of it */
	template<typename Sample>
	struct Sensor {
		explicit Sensor(const orb_metadata *topic) :
			input(SensorInput::make(topic)), subscription(topic, static_cast<uint8_t>(input->get_instance()))
		{
			Sample of_another_test;

			while (subscription.update(&of_another_test)) {}
		}

		/** Publish a sample in a new step. @return what arrives, empty if nothing does */
		std::vector<Sample> send(Sample sample)
		{
			sample.timestamp = step();
			input->publish(&sample);
			std::vector<Sample> received;

			if (subscription.update(&sample)) { received.push_back(sample); }

			return received;
		}

		std::unique_ptr<SensorInput> input;
		uORB::Subscription subscription;
	};

	/** Off, stuck and back again, for a value of a sample */
	template<typename Sample, typename Value>
	void test_failures(const orb_metadata *topic, uint8_t unit, float first, float second, Value value)
	{
		// GIVEN: a sensor that works
		Sensor<Sample> sensor{topic};
		Sample sample{};
		value(sample) = first;
		ASSERT_EQ(sensor.send(sample).size(), 1u);
		value(sample) = second;

		// WHEN: it is off
		fail(unit, failure_injection_s::FAILURE_TYPE_OFF);

		// THEN: nothing arrives
		EXPECT_TRUE(sensor.send(sample).empty());

		// WHEN: it is stuck
		fail(unit, failure_injection_s::FAILURE_TYPE_STUCK);
		std::vector<Sample> received = sensor.send(sample);

		// THEN: the last good value arrives, with the time of the step
		ASSERT_EQ(received.size(), 1u);
		EXPECT_FLOAT_EQ(value(received[0]), first);
		EXPECT_EQ(received[0].timestamp, hrt_absolute_time());

		// WHEN: it works again
		fail(unit, failure_injection_s::FAILURE_TYPE_OK);
		received = sensor.send(sample);

		// THEN: the new value arrives
		ASSERT_EQ(received.size(), 1u);
		EXPECT_FLOAT_EQ(value(received[0]), second);
	}

	/** An IMU that is faster than the steps: four raw samples of 1 ms in each */
	template<typename Fifo, typename Sample>
	void test_fifo(const orb_metadata *fifo_topic, const orb_metadata *topic, float scale)
	{
		// GIVEN: its samples
		Sensor<Fifo> sensor{fifo_topic};
		uORB::Subscription mean_sub{topic, static_cast<uint8_t>(sensor.input->get_instance())};
		Fifo raw{};
		raw.device_id = 1310988;
		raw.samples = 4;
		raw.dt = 1000.f;
		raw.scale = scale;

		for (int i = 0; i < 4; i++) {
			raw.x[i] = 100;
			raw.z[i] = -1000;
		}

		EXPECT_EQ(sensor.input->check(&raw), nullptr);

		// WHEN: they come in two steps
		sensor.send(raw);
		const std::vector<Fifo> received = sensor.send(raw);

		// THEN: PX4 gets them as they are, and their mean in SI units
		ASSERT_EQ(received.size(), 1u);
		EXPECT_EQ(received[0].samples, 4);
		EXPECT_EQ(received[0].z[3], -1000);
		EXPECT_FLOAT_EQ(received[0].scale, scale);
		Sample mean{};

		while (mean_sub.update(&mean)) {}

		EXPECT_NEAR(mean.x, 100.f * scale, 1e-4f);
		EXPECT_NEAR(mean.z, -1000.f * scale, 1e-4f);
		EXPECT_EQ(mean.samples, 4);
		EXPECT_EQ(mean.device_id, 1310988u);

		// WHEN: the program has forgotten something
		// THEN: PX4 says what
		for (const uint8_t samples : {0, 33, 255}) {
			raw.samples = samples;
			EXPECT_STREQ(sensor.input->check(&raw), "samples has to be 1 to 32");
		}

		raw.samples = 32;
		EXPECT_EQ(sensor.input->check(&raw), nullptr);

		for (const float wrong : {0.f, -1.f, NAN, INFINITY}) {
			raw.scale = wrong;
			EXPECT_STREQ(sensor.input->check(&raw), "scale has to be greater than 0");
			raw.scale = scale;
			raw.dt = wrong;
			EXPECT_STREQ(sensor.input->check(&raw), "dt has to be greater than 0");
			raw.dt = 1000.f;
		}
	}

	uORB::Publication<failure_injection_s> _failure_pub{ORB_ID(failure_injection)};
};

TEST_F(SensorInputTest, OtherTopicsAreNoSensors)
{
	EXPECT_EQ(SensorInput::make(ORB_ID(vehicle_status)), nullptr);
}

TEST_F(SensorInputTest, SensorsKeepTheOrderInWhichTheyAreMade)
{
	// GIVEN: two magnetometers
	Sensor<sensor_mag_s> first{ORB_ID(sensor_mag)}, second{ORB_ID(sensor_mag)};

	// WHEN: the second one is the first to publish
	const size_t received = second.send({}).size();

	// THEN: it is still the second one
	EXPECT_EQ(received, 1u);
	EXPECT_EQ(first.input->get_instance(), 0);
	EXPECT_EQ(second.input->get_instance(), 1);
}

TEST_F(SensorInputTest, AnAccelerometerSaturatesAt16G)
{
	// GIVEN: an accelerometer in a vehicle that hits something
	Sensor<sensor_accel_s> sensor{ORB_ID(sensor_accel)};
	sensor_accel_s sample{};
	sample.timestamp_sample = 1234;
	sample.device_id = 1310988;
	sample.temperature = 20.f;
	sample.error_count = 3;
	sample.x = 1.f;
	sample.y = 15.f * CONSTANTS_ONE_G;
	sample.z = -500.f * CONSTANTS_ONE_G;
	EXPECT_EQ(sensor.input->check(&sample), nullptr);

	// WHEN: there are 500 g on one axis
	const std::vector<sensor_accel_s> received = sensor.send(sample);

	// THEN: PX4 gets what a real one measures, and counts that axis as clipped
	ASSERT_EQ(received.size(), 1u);
	EXPECT_EQ(received[0].timestamp_sample, 1234u);
	EXPECT_EQ(received[0].timestamp, hrt_absolute_time());
	EXPECT_EQ(received[0].device_id, 1310988u);
	EXPECT_FLOAT_EQ(received[0].temperature, 20.f);
	EXPECT_EQ(received[0].error_count, 3u);
	EXPECT_FLOAT_EQ(received[0].x, 1.f);
	EXPECT_FLOAT_EQ(received[0].y, 15.f * CONSTANTS_ONE_G);
	EXPECT_FLOAT_EQ(received[0].z, -16.f * CONSTANTS_ONE_G);
	EXPECT_EQ(received[0].samples, 1);
	EXPECT_EQ(received[0].clip_counter[0], 0);
	EXPECT_EQ(received[0].clip_counter[1], 0);
	EXPECT_EQ(received[0].clip_counter[2], 1);
}

TEST_F(SensorInputTest, ABarometerKeepsWhatElseItSays)
{
	// GIVEN: a barometer that knows its temperature and has had errors
	Sensor<sensor_baro_s> sensor{ORB_ID(sensor_baro)};
	sensor_baro_s sample{};
	sample.timestamp_sample = 1234;
	sample.device_id = 6620172;
	sample.pressure = 101325.f;
	sample.temperature = 30.f;
	sample.error_count = 3;

	// WHEN: it has a sample
	const std::vector<sensor_baro_s> received = sensor.send(sample);

	// THEN: PX4 gets all of it
	ASSERT_EQ(received.size(), 1u);
	EXPECT_EQ(received[0].timestamp_sample, 1234u);
	EXPECT_EQ(received[0].device_id, 6620172u);
	EXPECT_FLOAT_EQ(received[0].pressure, 101325.f);
	EXPECT_FLOAT_EQ(received[0].temperature, 30.f);
	EXPECT_EQ(received[0].error_count, 3u);
}

TEST_F(SensorInputTest, AGyroscopeSaturatesAt2000DegreesPerSecond)
{
	// GIVEN: a gyroscope
	Sensor<sensor_gyro_s> sensor{ORB_ID(sensor_gyro)};
	sensor_gyro_s sample{};
	sample.x = math::radians(-1900.f);
	sample.y = math::radians(5000.f);

	// WHEN: the vehicle turns faster than it can measure
	const std::vector<sensor_gyro_s> received = sensor.send(sample);

	// THEN: PX4 gets what a real one measures, and counts that axis as clipped
	ASSERT_EQ(received.size(), 1u);
	EXPECT_FLOAT_EQ(received[0].x, sample.x);
	EXPECT_FLOAT_EQ(received[0].y, math::radians(2000.f));
	EXPECT_EQ(received[0].clip_counter[0], 0);
	EXPECT_EQ(received[0].clip_counter[1], 1);
}

TEST_F(SensorInputTest, AMagnetometerHasNoLimit)
{
	// GIVEN: a magnetometer next to a strong magnet
	Sensor<sensor_mag_s> sensor{ORB_ID(sensor_mag)};
	sensor_mag_s sample{};
	sample.y = -1000.f;

	// WHEN: it measures
	// THEN: PX4 gets the value as it is
	EXPECT_FLOAT_EQ(sensor.send(sample).at(0).y, -1000.f);
}

TEST_F(SensorInputTest, NamesTheAxisThatIsNotANumber)
{
	// GIVEN: a gyroscope
	Sensor<sensor_gyro_s> sensor{ORB_ID(sensor_gyro)};

	for (const float wrong : {NAN, INFINITY, -INFINITY}) {
		sensor_gyro_s x{}, y{}, z{};
		x.x = y.y = z.z = wrong;

		// WHEN: the model of the program has divided by zero
		// THEN: PX4 says where. A single one of these samples would end the flight
		EXPECT_STREQ(sensor.input->check(&x), "x is not a number");
		EXPECT_STREQ(sensor.input->check(&y), "y is not a number");
		EXPECT_STREQ(sensor.input->check(&z), "z is not a number");
	}
}

TEST_F(SensorInputTest, AFastAccelerometer)
{
	test_fifo<sensor_accel_fifo_s, sensor_accel_s>(ORB_ID(sensor_accel_fifo), ORB_ID(sensor_accel), CONSTANTS_ONE_G / 2048.f);
}

TEST_F(SensorInputTest, AFastGyroscope)
{
	test_fifo<sensor_gyro_fifo_s, sensor_gyro_s>(ORB_ID(sensor_gyro_fifo), ORB_ID(sensor_gyro), math::radians(2000.f / 32768.f));
}

TEST_F(SensorInputTest, TheAccelerometerFails)
{
	test_failures<sensor_accel_s>(ORB_ID(sensor_accel), failure_injection_s::FAILURE_UNIT_SENSOR_ACCEL, 1.f,
				      2.f, [](sensor_accel_s & sample) -> float & { return sample.x; });
}

TEST_F(SensorInputTest, TheGyroscopeFails)
{
	test_failures<sensor_gyro_s>(ORB_ID(sensor_gyro), failure_injection_s::FAILURE_UNIT_SENSOR_GYRO, 1.f,
				     2.f, [](sensor_gyro_s & sample) -> float & { return sample.y; });
}

TEST_F(SensorInputTest, TheMagnetometerFails)
{
	test_failures<sensor_mag_s>(ORB_ID(sensor_mag), failure_injection_s::FAILURE_UNIT_SENSOR_MAG, .1f,
				    .2f, [](sensor_mag_s & sample) -> float & { return sample.z; });
}

TEST_F(SensorInputTest, TheBarometerFails)
{
	test_failures<sensor_baro_s>(ORB_ID(sensor_baro), failure_injection_s::FAILURE_UNIT_SENSOR_BARO, 101325.f,
				     101300.f, [](sensor_baro_s & sample) -> float & { return sample.pressure; });
}

TEST_F(SensorInputTest, TheRangefinderFails)
{
	test_failures<distance_sensor_s>(ORB_ID(distance_sensor), failure_injection_s::FAILURE_UNIT_SENSOR_DISTANCE_SENSOR, 1.f,
					 2.f, [](distance_sensor_s & sample) -> float & { return sample.current_distance; });
}

TEST_F(SensorInputTest, GnssFails)
{
	test_failures<sensor_gnss_s>(ORB_ID(sensor_gnss), failure_injection_s::FAILURE_UNIT_SENSOR_GPS, 1.f,
				     2.f, [](sensor_gnss_s & sample) -> float & { return sample.vel_north; });
}

TEST_F(SensorInputTest, TheAirspeedSensorFails)
{
	test_failures<differential_pressure_s>(ORB_ID(differential_pressure), failure_injection_s::FAILURE_UNIT_SENSOR_AIRSPEED, 100.f,
					       200.f, [](differential_pressure_s & sample) -> float & { return sample.differential_pressure_pa; });
}

TEST_F(SensorInputTest, TheOdometryFails)
{
	test_failures<vehicle_odometry_s>(ORB_ID(vehicle_visual_odometry), failure_injection_s::FAILURE_UNIT_SENSOR_VIO, 1.f,
					  2.f, [](vehicle_odometry_s & sample) -> float & { return sample.position[0]; });
}

TEST_F(SensorInputTest, WrongValuesOfTheImuHaveTheBiasOfTheParameter)
{
	// GIVEN: an accelerometer and a gyroscope that are to be wrong by a known amount
	const float bias = 3.f;
	param_set_no_notification(param_find("SYS_FAIL_A_BIAS"), &bias);
	param_set_no_notification(param_find("SYS_FAIL_G_BIAS"), &bias);
	Sensor<sensor_accel_s> accel{ORB_ID(sensor_accel)};
	Sensor<sensor_gyro_s> gyro{ORB_ID(sensor_gyro)};
	sensor_accel_s accel_sample{};
	accel_sample.z = -10.f;
	sensor_gyro_s gyro_sample{};
	gyro_sample.z = 1.f;

	// WHEN: they are wrong
	// THEN: the bias is in the value
	fail(failure_injection_s::FAILURE_UNIT_SENSOR_ACCEL, failure_injection_s::FAILURE_TYPE_WRONG);
	EXPECT_FLOAT_EQ(accel.send(accel_sample).at(0).z, -7.f);
	fail(failure_injection_s::FAILURE_UNIT_SENSOR_GYRO, failure_injection_s::FAILURE_TYPE_WRONG);
	EXPECT_FLOAT_EQ(gyro.send(gyro_sample).at(0).z, 4.f);
}

TEST_F(SensorInputTest, WrongGnssHasTheFixOfTheParameter)
{
	// GIVEN: a receiver with a fix in three dimensions
	const int32_t fix_type = sensor_gnss_s::FIX_TYPE_NONE;
	param_set_no_notification(param_find("SYS_FAIL_GPS_WRG"), &fix_type);
	Sensor<sensor_gnss_s> sensor{ORB_ID(sensor_gnss)};
	sensor_gnss_s sample{};
	sample.fix_type = sensor_gnss_s::FIX_TYPE_3D;
	EXPECT_EQ(sensor.send(sample).at(0).fix_type, sample.fix_type);

	// WHEN: it is wrong
	fail(failure_injection_s::FAILURE_UNIT_SENSOR_GPS, failure_injection_s::FAILURE_TYPE_WRONG);

	// THEN: it has lost its fix
	EXPECT_EQ(sensor.send(sample).at(0).fix_type, fix_type);
}

TEST_F(SensorInputTest, WrongAirspeedFallsAsWithABlockedTube)
{
	// GIVEN: a pitot tube that has just been blocked
	Sensor<differential_pressure_s> sensor{ORB_ID(differential_pressure)};
	differential_pressure_s sample{};
	sample.differential_pressure_pa = 100.f;
	fail(failure_injection_s::FAILURE_UNIT_SENSOR_AIRSPEED, failure_injection_s::FAILURE_TYPE_WRONG);
	EXPECT_FLOAT_EQ(sensor.send(sample).at(0).differential_pressure_pa, 100.f);

	// WHEN: 15 s pass
	for (int i = 0; i < 15 * 250; i++) { step(); }

	// THEN: it shows half of the pressure. After 21 s it is at its lowest value, 30 %
	EXPECT_NEAR(sensor.send(sample).at(0).differential_pressure_pa, 50.f, .1f);
}

TEST_F(SensorInputTest, ARangefinderKeepsItsProperties)
{
	// GIVEN: a rangefinder of the program
	Sensor<distance_sensor_s> sensor{ORB_ID(distance_sensor)};
	distance_sensor_s sample{};
	sample.device_id = 10092548;
	sample.min_distance = .2f;
	sample.max_distance = 30.f;
	sample.current_distance = 5.f;
	sample.variance = .01f;
	sample.h_fov = .1f;
	sample.v_fov = .2f;
	sample.q[0] = 1.f;
	sample.signal_quality = 90;
	sample.type = distance_sensor_s::MAV_DISTANCE_SENSOR_ULTRASOUND;
	sample.orientation = distance_sensor_s::ROTATION_FORWARD_FACING;
	sample.mode = distance_sensor_s::MODE_ENABLED;

	// WHEN: it measures
	const distance_sensor_s received = sensor.send(sample).at(0);

	// THEN: PX4 knows all of it
	EXPECT_EQ(received.device_id, sample.device_id);
	EXPECT_FLOAT_EQ(received.min_distance, .2f);
	EXPECT_FLOAT_EQ(received.max_distance, 30.f);
	EXPECT_FLOAT_EQ(received.current_distance, 5.f);
	EXPECT_FLOAT_EQ(received.variance, .01f);
	EXPECT_FLOAT_EQ(received.h_fov, .1f);
	EXPECT_FLOAT_EQ(received.v_fov, .2f);
	EXPECT_FLOAT_EQ(received.q[0], 1.f);
	EXPECT_EQ(received.signal_quality, 90);
	EXPECT_EQ(received.type, sample.type);
	EXPECT_EQ(received.orientation, sample.orientation);
	EXPECT_EQ(received.mode, sample.mode);
}
