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
#include <limits>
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

// Event simulation of VehicleIMU::Run() at every sample arrival. gyro/accel reads arrive at multiples of their read
// interval (accel with a phase offset and a relative clock drift) and are queued until consumed, like the uORB queues:
// gyro reads are consumed until the gyro window is complete, accel reads until the accel integrator is ready and has
// caught up with the gyro. accel_reset_samples = 1 is the current rule, > 1 the previous fixed-sample rule.
Result simulate(float gyro_interval_us, float accel_interval_us, float accel_phase_us, double drift_ppm,
		int accel_reset_samples, int shared_fifo_jitter_us = -1, double duration_us = 2e6)
{
	// shared_fifo_jitter_us >= 0: gyro and accel from one FIFO (identical timestamps, read interval jitter),
	// gyro published first like the InvenSense drivers
	const bool shared_fifo = shared_fifo_jitter_us >= 0;
	unsigned rand_state = 1;
	const int gyro_samples = gyroIntegralSamples(5000.f, gyro_interval_us);
	const double accel_period = static_cast<double>(accel_interval_us) * (1.0 + drift_ppm * 1e-6);

	Result r;
	std::deque<uint64_t> gyro_queue;
	std::deque<uint64_t> accel_queue;
	uint64_t gyro_last = 0;
	uint64_t accel_last = 0;
	int gyro_count = 0;
	int accel_count = 0;
	double window_start = 0;

	double next_gyro = static_cast<double>(gyro_interval_us);
	double next_accel = static_cast<double>(accel_phase_us) + accel_period;

	while (next_gyro < duration_us) {
		// next arrival
		double now = 0;

		if (shared_fifo && (next_accel <= next_gyro)) {
			// accel read of the same FIFO read as the previous gyro (published right after it)
			now = next_accel;
			accel_queue.push_back(llround(next_accel));
			// no further accel until the next gyro read re-arms it
			next_accel = std::numeric_limits<double>::infinity();

		} else if (shared_fifo) {
			now = next_gyro;
			gyro_queue.push_back(llround(next_gyro));
			next_accel = next_gyro;
			rand_state = rand_state * 1103515245u + 12345u;
			const int jitter = shared_fifo_jitter_us > 0 ? (int)((rand_state >> 16) % (2 * shared_fifo_jitter_us + 1)) -
					   shared_fifo_jitter_us : 0;
			next_gyro += static_cast<double>(gyro_interval_us) + jitter;

		} else if (next_accel <= next_gyro) {
			now = next_accel;
			accel_queue.push_back(llround(next_accel));
			next_accel += accel_period;

		} else {
			now = next_gyro;
			gyro_queue.push_back(llround(next_gyro));
			next_gyro += static_cast<double>(gyro_interval_us);
		}

		// Run()
		while (gyro_count < gyro_samples && !gyro_queue.empty()) {
			gyro_last = gyro_queue.front();
			gyro_queue.pop_front();
			gyro_count++;
		}

		const auto accel_ready = [&]() {
			return accel_count >= accel_reset_samples;
		};

		while (!accel_queue.empty() && (!accel_ready() || !VehicleIMU::AccelCaughtUp(accel_last, gyro_last, accel_interval_us))) {
			accel_last = accel_queue.front();
			accel_queue.pop_front();
			accel_count++;
		}

		if ((gyro_count >= gyro_samples) && accel_ready()
		    && VehicleIMU::AccelCaughtUp(accel_last, gyro_last, accel_interval_us)) {
			r.max_wait_us = std::max(r.max_wait_us, now - (double)gyro_last);
			r.max_end_offset_us = std::max(r.max_end_offset_us, fabs((double)accel_last - (double)gyro_last));
			r.max_window_us = std::max(r.max_window_us, (double)gyro_last - window_start);
			window_start = gyro_last;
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

TEST(VehicleIMUTiming, StoppedAccelStopsRescheduling)
{
	// The accel stops publishing after its sample at t while the gyro window waits for it. The gyro timestamp is
	// frozen meanwhile, so only now advances: rescheduling must end within about one accel interval.
	const hrt_abstime t = 100'000'000'000ULL;
	const float interval = 1250.f;

	hrt_abstime now = t + 500;
	int runs = 0;

	for (uint32_t delay = VehicleIMU::AccelWaitDelay(t, interval, now); (delay > 0) && (runs < 1000);
	     delay = VehicleIMU::AccelWaitDelay(t, interval, now)) {
		now += delay;
		runs++;
	}

	EXPECT_LE(runs, 1 + static_cast<int>(interval / VehicleIMU::ACCEL_WAIT_SLACK_US) + 1);
	EXPECT_LE(now, t + 2 * static_cast<hrt_abstime>(interval) + VehicleIMU::ACCEL_WAIT_SLACK_US);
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
}

TEST(VehicleIMUTiming, SharedFifoWindowsStayEqual)
{
	// InvenSense-like shared FIFO: the gyro is published just before the accel with the same timestamp. The accel
	// window must end exactly with the gyro window despite read jitter (no change to the existing behaviour).
	for (int rate_max = 250; rate_max <= 2000; rate_max += 1) {
		const float interval = fifoReadInterval(rate_max, 125.f); // 8 kHz
		const Result r = simulate(interval, interval, 0.f, 0.0, 1, 30);
		SCOPED_TRACE(testing::Message() << "IMU_GYRO_RATEMAX " << rate_max << " read interval " << interval);
		ASSERT_GT(r.windows, 100);
		EXPECT_LE(r.max_end_offset_us, 0.0);
		EXPECT_LE(r.max_wait_us, 0.0);
	}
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

					} else {
						// a window holds a single accel read (IMU_GYRO_RATEMAX < ~440 Hz): the alignment is limited by the
						// read interval itself, the rule must not do worse than the previous fixed-sample rule
						const Result old_rule = simulate(gyro_interval, accel_interval, phase, drift_ppm, old_accel_samples);
						EXPECT_LE(r.max_wait_us, old_rule.max_wait_us + 1.0);
						EXPECT_LE(r.max_end_offset_us, old_rule.max_end_offset_us + 1.0);
					}

					// gyro windows never merge (no stall doubling the window)
					EXPECT_LE(r.max_window_us, gyro_samples * static_cast<double>(gyro_interval) + 1.0);
				}
			}
		}
	}
}
