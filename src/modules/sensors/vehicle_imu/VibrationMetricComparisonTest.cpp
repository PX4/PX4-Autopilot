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
 * Temporary: frequency response of the old (VehicleIMU) and new (PX4Accelerometer) accel vibration metric.
 * Prints CSV lines "<frequency_hz>,<old>,<new>" with the metrics divided by the sine amplitude.
 */

#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>

#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/sensor_accel.h>

#include "VehicleIMU.hpp"

using matrix::Vector3f;

TEST(VibrationMetricComparison, frequencyResponse)
{
	static constexpr int RAW_RATE_HZ = 8000;
	static constexpr int FIFO_SAMPLES = 8; // sensor_accel at 1 kHz
	static constexpr int INTEGRATOR_MESSAGES = 5; // vehicle_imu at 200 Hz, default IMU_INTEG_RATE
	static constexpr int BATCHES = 10 * RAW_RATE_HZ / FIFO_SAMPLES; // 10 s
	static constexpr float RANGE = 16.f * CONSTANTS_ONE_G;
	static constexpr float SCALE = RANGE / 32768.f;
	static constexpr double AMPLITUDE = 10.0; // m/s^2
	static constexpr int N = 2000;

	PX4Accelerometer accel{1};
	accel.set_range(RANGE);
	accel.set_scale(SCALE);
	uORB::Subscription sensor_accel_sub{ORB_ID(sensor_accel), static_cast<uint8_t>(accel.get_instance())};

	// as configured by VehicleIMU for accel
	sensors::Integrator integrator;
	integrator.set_reset_interval(1e6f / RAW_RATE_HZ * FIFO_SAMPLES / 2);
	integrator.set_reset_samples(1);
	Vector3f acceleration_prev{};
	float metric_old = 0.f;

	hrt_abstime timestamp_sample = 1'000'000;
	long k = 0;

	printf("frequency_hz,old,new\n");

	for (int i = 0; i < N; i++) {
		const double frequency_hz = i * 4000.0 / N;
		double sum_old = 0.0;
		double sum_new = 0.0;
		int count_old = 0;
		int count_new = 0;

		for (int batch = 0; batch < BATCHES; batch++) {
			sensor_accel_fifo_s fifo{};
			fifo.dt = 1e6f / RAW_RATE_HZ;
			fifo.samples = FIFO_SAMPLES;

			for (int n = 0; n < FIFO_SAMPLES; n++, k++) {
				const double acceleration = AMPLITUDE * sin(2.0 * M_PI * frequency_hz * k / RAW_RATE_HZ);
				fifo.x[n] = static_cast<int16_t>(lround(acceleration / static_cast<double>(SCALE)));
				fifo.z[n] = static_cast<int16_t>(lroundf(CONSTANTS_ONE_G / SCALE));
			}

			timestamp_sample += 1'000'000 / RAW_RATE_HZ * FIFO_SAMPLES;
			fifo.timestamp_sample = timestamp_sample;
			accel.updateFIFO(fifo);

			sensor_accel_s report;
			ASSERT_TRUE(sensor_accel_sub.update(&report));

			const bool averaging = batch >= BATCHES / 2;

			if (averaging) {
				sum_new += static_cast<double>(report.vibration_metric);
				count_new++;
			}

			// as VehicleIMU::UpdateAccel() and Publish()
			integrator.put(Vector3f{report.x, report.y, report.z}, 1e-6f * fifo.dt * FIFO_SAMPLES);

			Vector3f delta_velocity;
			uint32_t delta_velocity_dt;

			if (((batch + 1) % INTEGRATOR_MESSAGES == 0) && integrator.reset(delta_velocity, delta_velocity_dt)) {
				metric_old = sensors::VehicleIMU::UpdateVibrationMetric(metric_old, delta_velocity / (1e-6f * delta_velocity_dt),
						acceleration_prev);

				if (averaging) {
					sum_old += static_cast<double>(metric_old);
					count_old++;
				}
			}
		}

		printf("%.4f,%.6f,%.6f\n", frequency_hz, sum_old / count_old / AMPLITUDE,
		       sum_new / count_new / AMPLITUDE);
	}
}
