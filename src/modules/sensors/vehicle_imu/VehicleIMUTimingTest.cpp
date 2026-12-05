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
 * Accel/gyro integration window timing of VehicleIMU over the IMU_GYRO_RATEMAX range.
 *
 * The FIFO read intervals follow the drivers' ConfigureSampleRate() arithmetic. The publication rule is the one of
 * VehicleIMU::Run(): the gyro window (N gyro reads) sets the timing, the accel is integrated until no further accel
 * sample can fall within the gyro window (VehicleIMU::AccelCaughtUp()).
 */

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <vector>

#include "VehicleIMU.hpp"

using sensors::VehicleIMU;

namespace
{

// driver ConfigureSampleRate(): FIFO read interval as a multiple of the sample period, closest to 1 / IMU_GYRO_RATEMAX
float fifoReadInterval(int rate_max_hz, float sample_dt_us)
{
	const float interval = fmaxf(roundf((1e6f / rate_max_hz) / sample_dt_us) * sample_dt_us, sample_dt_us);
	const int samples = fminf(interval / sample_dt_us, 32.f);
	return samples * sample_dt_us;
}

// VehicleIMU::UpdateIntegratorConfiguration(): number of gyro reads per integration window
int gyroIntegralSamples(float integration_interval_us, float gyro_interval_us)
{
	int n = std::max(1, (int)roundf(integration_interval_us / gyro_interval_us));

	if (n > sensor_gyro_s::ORB_QUEUE_LENGTH) {
		n = std::max(1, (int)roundf(integration_interval_us / gyro_interval_us / 2) * 2);
	}

	return n;
}

struct Result {
	double max_wait_us{0};      // publication time - end of gyro window
	double max_end_offset_us{0}; // |end of accel window - end of gyro window|
	double max_window_us{0};    // longest gyro window (excluding the first)
	int windows{0};
};

// Event simulation of VehicleIMU::Run() at every sample arrival over 2 s. gyro/accel reads arrive at multiples of their
// read interval (accel with a phase offset and a relative clock drift) and are queued until consumed, like the uORB
// queues. accel_reset_samples = 1 is the current rule, > 1 the previous fixed-sample rule. Like Run(), once the mean
// publication latency exceeds the gyro interval all queued gyro reads are consumed, merging them into the window.
Result simulate(float gyro_interval_us, float accel_interval_us, float accel_phase_us, double drift_ppm,
		int accel_reset_samples)
{
	const int gyro_samples = gyroIntegralSamples(5000.f, gyro_interval_us);
	const double gyro_period = static_cast<double>(gyro_interval_us);
	const double accel_period = static_cast<double>(accel_interval_us) * (1.0 + drift_ppm * 1e-6);

	Result r;
	std::deque<uint64_t> gyro_queue;
	std::deque<uint64_t> accel_queue;
	uint64_t gyro_last = 0;
	uint64_t accel_last = 0;
	int gyro_count = 0;
	int accel_count = 0;
	double window_start = 0;
	double latency_sum = 0;
	int publications = 0;

	double next_gyro = gyro_period;
	double next_accel = static_cast<double>(accel_phase_us) + accel_period;

	const auto accel_caught_up = [&]() {
		return (accel_count >= accel_reset_samples) && VehicleIMU::AccelCaughtUp(accel_last, gyro_last, accel_interval_us);
	};

	while (next_gyro < 2e6) {
		double now;

		// next arrival, accel first on equal timestamps (shared FIFO, both published before Run() executes)
		if (next_accel <= next_gyro) {
			now = next_accel;
			accel_queue.push_back(llround(now));
			next_accel += accel_period;

		} else {
			now = next_gyro;
			gyro_queue.push_back(llround(now));
			next_gyro += gyro_period;
		}

		// Run()
		const bool consume_all_gyro = (publications > 2) && (latency_sum / publications > gyro_period);

		while (((gyro_count < gyro_samples) || consume_all_gyro) && !gyro_queue.empty()) {
			gyro_last = gyro_queue.front();
			gyro_queue.pop_front();
			gyro_count++;
		}

		while (!accel_queue.empty() && !accel_caught_up()) {
			accel_last = accel_queue.front();
			accel_queue.pop_front();
			accel_count++;
		}

		if ((gyro_count >= gyro_samples) && accel_caught_up()) {
			r.max_wait_us = std::max(r.max_wait_us, now - (double)gyro_last);
			r.max_end_offset_us = std::max(r.max_end_offset_us, fabs((double)accel_last - (double)gyro_last));
			r.max_window_us = std::max(r.max_window_us, (double)gyro_last - window_start);
			window_start = gyro_last;
			latency_sum += now - (double)gyro_last;
			publications++;
			r.windows++;
			gyro_count = 0;
			accel_count = 0;
		}
	}

	return r;
}

} // namespace

TEST(VehicleIMUTiming, AccelCaughtUpLargeTimestamps)
{
	// ~28 h after boot: a float sum of absolute timestamps would only resolve ~8 ms here
	const hrt_abstime t = 100'000'000'000ULL;
	// accel interval 1250 us, timestamp jitter margin 200 us
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t, t, 1250.f));
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t - 1049, t, 1250.f));
	EXPECT_FALSE(VehicleIMU::AccelCaughtUp(t - 1050, t, 1250.f)); // the next accel sample may still fall in the window
	EXPECT_FALSE(VehicleIMU::AccelCaughtUp(t - 1250, t, 1250.f)); // shared FIFO: same-timestamp accel not published yet
	EXPECT_TRUE(VehicleIMU::AccelCaughtUp(t + 5000, t, 1250.f)); // accel ahead of the gyro
}

TEST(VehicleIMUTiming, AccelWaitDelay)
{
	const hrt_abstime t = 100'000'000'000ULL; // last accel sample
	const float interval = 1250.f;

	EXPECT_EQ(VehicleIMU::AccelWaitDelay(t, interval, t + 300), 1050u);  // due in 950 us, + 100 us slack
	EXPECT_EQ(VehicleIMU::AccelWaitDelay(t, interval, t + 1500), 100u);  // overdue: poll with the minimum delay
	EXPECT_EQ(VehicleIMU::AccelWaitDelay(t, interval, t + 2500), 0u);    // overdue by one interval: give up
	EXPECT_EQ(VehicleIMU::AccelWaitDelay(t, interval, t + 1'000'000), 0u);
}

TEST(VehicleIMUTiming, OldRuleStallsBmi088At800Hz)
{
	// BMI088 at IMU_GYRO_RATEMAX 800: gyro 3 x 500 us, accel 2 x 625 us -> 4.5 ms gyro window, 4 accel reads needed
	const float gyro_interval = fifoReadInterval(800, 500.f);
	const float accel_interval = fifoReadInterval(800, 625.f);
	ASSERT_FLOAT_EQ(gyro_interval, 1500.f);
	ASSERT_FLOAT_EQ(accel_interval, 1250.f);

	const int old_accel_samples = std::max(1, (int)roundf(gyroIntegralSamples(5000.f, gyro_interval) * gyro_interval / accel_interval));
	const Result old_rule = simulate(gyro_interval, accel_interval, 0.f, 0.0, old_accel_samples);
	const Result new_rule = simulate(gyro_interval, accel_interval, 0.f, 0.0, 1);

	EXPECT_GT(old_rule.max_wait_us, 2.0 * static_cast<double>(accel_interval)); // publication waits for the accel
	EXPECT_LE(new_rule.max_wait_us, static_cast<double>(accel_interval));

	// the latency catch-up then merges gyro windows (the 9 ms sensor_combined steps instead of 4.5 ms)
	EXPECT_GT(old_rule.max_window_us, 1.5 * 4500.0);
	EXPECT_LE(new_rule.max_window_us, 4500.0 + 1.0);
}

TEST(VehicleIMUTiming, WindowsAlignedAcrossRateMax)
{
	struct Imu {
		const char *name;
		float gyro_sample_dt_us;
		float accel_sample_dt_us;
	};

	const std::vector<Imu> imus{
		{"BMI088 (gyro 2000 Hz, accel 1600 Hz, separate FIFOs)", 500.f, 625.f},
		{"shared FIFO 8 kHz (ICM42688P)", 125.f, 125.f},
		{"shared FIFO 6.4 kHz (ICM45686)", 156.25f, 156.25f},
	};

	for (const Imu &imu : imus) {
		for (int rate_max = 250; rate_max <= 2000; rate_max += 1) {
			const float gyro_interval = fifoReadInterval(rate_max, imu.gyro_sample_dt_us);
			const float accel_interval = fifoReadInterval(rate_max, imu.accel_sample_dt_us);
			const int gyro_samples = gyroIntegralSamples(5000.f, gyro_interval);

			const int old_accel_samples = std::max(1, (int)roundf(gyro_samples * gyro_interval / accel_interval));
			// with at least 2 accel reads per window the accel can always be aligned to the gyro window end
			const bool multiple_accel_reads = (gyro_samples * gyro_interval) >= (2.f * accel_interval - 1.f);

			for (float phase = 0.f; phase < accel_interval; phase += accel_interval / 4.f) {
				for (double drift_ppm : {-300.0, 0.0, 300.0}) {
					const Result r = simulate(gyro_interval, accel_interval, phase, drift_ppm, 1);

					SCOPED_TRACE(testing::Message() << imu.name << " IMU_GYRO_RATEMAX " << rate_max << " gyro " << gyro_interval
						     << " us accel " << accel_interval << " us phase " << phase << " drift " << drift_ppm);

					ASSERT_GT(r.windows, 100);

					if (multiple_accel_reads) {
						// never waits longer than one accel read for the accel to catch up
						EXPECT_LE(r.max_wait_us, static_cast<double>(accel_interval) + 2.0); // + integer us timestamps
						// accel window ends within one accel read of the gyro window end
						EXPECT_LE(r.max_end_offset_us, static_cast<double>(accel_interval) + 2.0);
						// gyro windows never merge
						EXPECT_LE(r.max_window_us, gyro_samples * static_cast<double>(gyro_interval) + 1.0);

					} else {
						// a window holds a single accel read (IMU_GYRO_RATEMAX < ~440 Hz): the alignment is limited by the
						// read interval itself, and an accel slower than the gyro window can't close every window, so
						// windows may merge. The rule must not do worse than the previous fixed-sample rule.
						const Result old_rule = simulate(gyro_interval, accel_interval, phase, drift_ppm, old_accel_samples);
						EXPECT_LE(r.max_wait_us, old_rule.max_wait_us + 1.0);
						EXPECT_LE(r.max_end_offset_us, old_rule.max_end_offset_us + 1.0);
						EXPECT_LE(r.max_window_us, old_rule.max_window_us + 1.0);
					}
				}
			}
		}
	}
}
