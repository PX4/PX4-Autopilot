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
#include "GyroFFT.hpp"

#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkItemSingleShot.hpp>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <uORB/uORBManager.hpp>

class GyroFFTTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		hrt_init();
		hrt_work_queue_init();
		uORB::Manager::initialize();
		ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
		param_control_autosave(false);
	}

	static void TearDownTestSuite() { px4::WorkQueueManagerStop(); }

	static void checkSpectrum(int32_t requested_length, int length)
	{
		SCOPED_TRACE(requested_length);
		const param_t param = param_find("IMU_GYRO_FFT_LEN");
		ASSERT_NE(param, PARAM_INVALID);
		ASSERT_EQ(param_set_no_notification(param, &requested_length), 0);

		GyroFFT gyro;
		ASSERT_TRUE(gyro.InitFFT());
		int32_t configured_length = 0;
		ASSERT_EQ(param_get(param, &configured_length), 0);
		ASSERT_EQ(configured_length, length);

		// Bin-centred tones in the default 30-150 Hz band at every supported length.
		constexpr int rate = 4096;
		constexpr float tones[] {48.f, 96.f, 144.f};
		gyro._gyro_sample_rate_hz = rate;
		uORB::Subscription sub{ORB_ID(sensor_gyro_fft)};
		sensor_gyro_fft_s result{};
		sub.copy(&result);
		int16_t samples[3] {};
		int16_t *input[] {&samples[0], &samples[1], &samples[2]};

		// Start with silence, then fill the overlap buffers and seven-sample medians on all axes.
		for (int n = 0; n < 6 * length; ++n) {
			if (n >= 2 * length) {
				for (int axis = 0; axis < 3; ++axis) {
					samples[axis] = static_cast<int16_t>(24000.f * sinf(2.f * M_PI_F * tones[axis] * n / rate));
				}
			}

			gyro._fft_updated = false;
			gyro.Update(1_s + n * 1_s / rate, input, 1);

			if (gyro._publish) {
				ASSERT_GE(n, 2 * length);
				gyro.Publish();
				gyro._publish = false;
			}
		}

		ASSERT_TRUE(sub.update(&result));
		EXPECT_FLOAT_EQ(result.resolution_hz, static_cast<float>(rate) / length);
		const float *frequencies[] {result.peak_frequencies_x, result.peak_frequencies_y, result.peak_frequencies_z};
		const float *snr[] {result.peak_snr_x, result.peak_snr_y, result.peak_snr_z};

		for (int axis = 0; axis < 3; ++axis) {
			SCOPED_TRACE(axis);
			// Slots track peaks across frames, not by magnitude.
			int peak = 0;

			while (peak < GyroFFT::MAX_NUM_PEAKS && !PX4_ISFINITE(frequencies[axis][peak])) {
				++peak;
			}

			ASSERT_LT(peak, GyroFFT::MAX_NUM_PEAKS);
			EXPECT_NEAR(frequencies[axis][peak], tones[axis], 0.1f);
			// The two adjacent bins of a Hann-windowed tone together carry about one peak magnitude.
			EXPECT_NEAR(snr[axis][peak], 10.f * log10f(length / 2.f - 2.f), 1.f);
		}
	}
};

TEST_F(GyroFFTTest, PublishesWindowedTonesAcrossOverlappingTransforms)
{
	// Keep the queue alive between consecutive module instances.
	px4::WorkItemSingleShot keeper(px4::wq_configurations::hp_default, nullptr, nullptr);

	for (int length : {256, 512, 1024}) {
		checkSpectrum(length, length);
	}

	// An invalid setting must correct the parameter and run a complete 256-point transform.
	checkSpectrum(2048, 256);
}
