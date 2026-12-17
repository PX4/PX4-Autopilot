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

	template<typename Generate>
	static void runSpectrum(int32_t requested_length, int length, int rate, float max_hz, Generate generate,
				sensor_gyro_fft_s &result)
	{
		const param_t param = param_find("IMU_GYRO_FFT_LEN");
		ASSERT_NE(param, PARAM_INVALID);
		ASSERT_EQ(param_set_no_notification(param, &requested_length), 0);

		GyroFFT gyro;
		ASSERT_TRUE(gyro.InitFFT());
		int32_t configured_length = 0;
		ASSERT_EQ(param_get(param, &configured_length), 0);
		ASSERT_EQ(configured_length, length);

		gyro._gyro_sample_rate_hz = rate;
		gyro._param_imu_gyro_fft_max.set(max_hz);
		uORB::Subscription sub{ORB_ID(sensor_gyro_fft)};
		sub.copy(&result);
		int16_t samples[3] {};
		int16_t *input[] {&samples[0], &samples[1], &samples[2]};

		// Start with silence, then fill the overlap buffers and seven-sample medians on all axes.
		for (int n = 0; n < 6 * length; ++n) {
			if (n >= 2 * length) {
				generate(n, samples);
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
	}

	static float peakSnr(const float *frequencies, const float *snr, float hz, float tolerance_hz)
	{
		// Slots track peaks across frames, not by magnitude.
		for (int i = 0; i < GyroFFT::MAX_NUM_PEAKS; ++i) {
			if (fabsf(frequencies[i] - hz) <= tolerance_hz) {
				EXPECT_TRUE(PX4_ISFINITE(snr[i]));
				return snr[i];
			}
		}

		ADD_FAILURE() << "Missing peak at " << hz << " Hz";
		return NAN;
	}

	static void checkSpectrum(int32_t requested_length, int length)
	{
		SCOPED_TRACE(requested_length);
		// Bin-centred tones in the default 30-150 Hz band at every supported length.
		constexpr int rate = 4096;
		constexpr float tones[] {48.f, 96.f, 144.f};
		sensor_gyro_fft_s result{};
		auto generate = [&](int n, int16_t samples[]) {
			for (int axis = 0; axis < 3; ++axis) {
				samples[axis] = static_cast<int16_t>(24000.f * sinf(2.f * M_PI_F * tones[axis] * n / rate));
			}
		};
		ASSERT_NO_FATAL_FAILURE(runSpectrum(requested_length, length, rate, 150.f, generate, result));
		const float *frequencies[] {result.peak_frequencies_x, result.peak_frequencies_y, result.peak_frequencies_z};
		const float *snr[] {result.peak_snr_x, result.peak_snr_y, result.peak_snr_z};

		for (int axis = 0; axis < 3; ++axis) {
			SCOPED_TRACE(axis);
			// The two adjacent bins of a Hann-windowed tone together carry about one peak magnitude.
			EXPECT_NEAR(peakSnr(frequencies[axis], snr[axis], tones[axis], 0.1f), 10.f * log10f(length / 2.f - 2.f), 1.f);
		}
	}

	static void checkMixedSpectrum(int length)
	{
		SCOPED_TRACE(length);
		constexpr int rate = 2000;
		const float bin_hz = static_cast<float>(rate) / length;
		const float off_bin = 125.f + 0.25f * bin_hz;
		sensor_gyro_fft_s result{};
		auto generate = [&](int n, int16_t samples[]) {
			const float phase = 2.f * M_PI_F * n / rate;
			samples[0] = static_cast<int16_t>(15000.f * sinf(125.f * phase) + 9000.f * sinf(250.f * phase));
			samples[1] = static_cast<int16_t>(24000.f * sinf(off_bin * phase));
			// Alternating the sign shifts a one-bin sinusoid to the last bin below Nyquist.
			samples[2] = static_cast<int16_t>((n % 2 ? -24000.f : 24000.f) * sinf(bin_hz * phase));
		};
		ASSERT_NO_FATAL_FAILURE(runSpectrum(length, length, rate, rate / 2.f, generate, result));

		constexpr float min_snr = 7.f; // Default IMU_GYRO_FFT_SNR.
		EXPECT_GT(peakSnr(result.peak_frequencies_x, result.peak_snr_x, 125.f, 0.05f * bin_hz), min_snr);
		EXPECT_GT(peakSnr(result.peak_frequencies_x, result.peak_snr_x, 250.f, 0.05f * bin_hz), min_snr);
		// A nearest-bin estimate alone would miss by 0.25 bins.
		EXPECT_GT(peakSnr(result.peak_frequencies_y, result.peak_snr_y, off_bin, 0.15f * bin_hz), min_snr);
		EXPECT_GT(peakSnr(result.peak_frequencies_z, result.peak_snr_z, rate / 2.f - bin_hz, 0.35f * bin_hz), min_snr);
	}
};

TEST_F(GyroFFTTest, PublishesWindowedTonesAcrossOverlappingTransforms)
{
	// Keep the queue alive between consecutive module instances.
	px4::WorkItemSingleShot keeper(px4::wq_configurations::hp_default, nullptr, nullptr);

	for (int length : {256, 512, 1024}) {
		checkSpectrum(length, length);
		checkMixedSpectrum(length);
	}

	// An invalid setting must correct the parameter and run a complete 256-point transform.
	checkSpectrum(2048, 256);
}
