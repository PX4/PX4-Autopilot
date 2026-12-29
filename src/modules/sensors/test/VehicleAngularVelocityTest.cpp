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
#include "../vehicle_angular_velocity/VehicleAngularVelocity.hpp"

#include <hrt_work.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <uORB/uORBManager.hpp>

namespace sensors
{

class VehicleAngularVelocityTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		hrt_init();
		hrt_work_queue_init();
		uORB::Manager::initialize();
		ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
	}

	static void TearDownTestSuite() { px4::WorkQueueManagerStop(); }

	template<typename T>
	static void setParam(const char *name, T value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set_no_notification(handle, &value), 0) << name;
	}

	static void checkGyroCascade()
	{
		setParam("IMU_GYRO_DNF_EN", 3);
		setParam("IMU_GYRO_DNF_HMC", 3);
		setParam("IMU_GYRO_DNF_BW", 15.f);
		setParam("IMU_GYRO_NF0_FRQ", 210.f);
		setParam("IMU_GYRO_NF0_BW", 20.f);
		setParam("IMU_GYRO_NF1_FRQ", 0.f);
		setParam("IMU_GYRO_CUTOFF", 0.f);

		VehicleAngularVelocity gyro;
		const hrt_abstime now = hrt_absolute_time();
		gyro._filter_sample_rate_hz = 2000.f;
		gyro.ParametersUpdate(true);
		gyro.ResetFilters(now);

		// Three harmonics each on ESCs 0 and 4 leave empty banks between them.
		uORB::Publication<esc_status_s> esc_pub{ORB_ID(esc_status)};
		esc_status_s esc{};
		esc.timestamp = now;
		esc.esc_count = 5;
		esc.esc[0].timestamp = esc.esc[4].timestamp = now;
		esc.esc[0].esc_rpm = 110 * 60;
		esc.esc[4].esc_rpm = 160 * 60;
		ASSERT_TRUE(esc_pub.publish(esc));

		uORB::Publication<sensor_gyro_fft_s> fft_pub{ORB_ID(sensor_gyro_fft)};
		sensor_gyro_fft_s fft{};
		fft.timestamp = now;
		fft.resolution_hz = 12.f;
		fft.peak_frequencies_x[0] = 180.f;
		fft.peak_frequencies_x[2] = 280.f;
		ASSERT_TRUE(fft_pub.publish(fft));
		gyro.UpdateDynamicNotchFFT(now);

		math::NotchFilter<float> reference[9];
		ASSERT_TRUE(reference[6].setParameters(2000.f, 280.f, 12.f));
		ASSERT_TRUE(reference[7].setParameters(2000.f, 180.f, 12.f));
		ASSERT_TRUE(reference[8].setParameters(2000.f, 210.f, 20.f));
		int sample = 0;

		for (int block = 0; block < 8; ++block) {
			if (block < 6) {
				// The gyro initializes at most one new ESC notch per axis per update.
				gyro.UpdateDynamicNotchEscRpm(now, true);
				// Updates and filtering both visit ESC then harmonic.
				const int harmonic = block % 3;
				const float frequency = (block < 3 ? 110.f : 160.f) * (1 + harmonic);
				ASSERT_TRUE(reference[block].setParameters(2000.f, frequency, 15.f));

			} else if (block == 7) {
				setParam("IMU_GYRO_DNF_EN", 0);
				gyro.ParametersUpdate(true);

				for (int i = 0; i < 8; ++i) {
					reference[i].disable();
				}
			}

			float data[16];
			float expected[16];

			for (int n = 0; n < 16; ++n) {
				data[n] = cosf(0.47f * sample++);
				expected[n] = data[n];

				for (auto &filter : reference) {
					if (filter.getNotchFreq() > 0.f) {
						expected[n] = filter.apply(expected[n]);
					}
				}
			}

			gyro.FilterAngularVelocity(0, data, 16);

			for (int axis = 1; axis < 3; ++axis) {
				float quiet[16] {};
				gyro.FilterAngularVelocity(axis, quiet, 16);

				for (float output : quiet) {
					ASSERT_FLOAT_EQ(output, 0.f);
				}
			}

			for (int n = 0; n < 16; ++n) {
				ASSERT_NEAR(data[n], expected[n], 1e-5f) << "block " << block << " sample " << n;
			}
		}
	}

	static void checkEscHarmonics()
	{
		setParam("IMU_GYRO_DNF_EN", 1);
		setParam("IMU_GYRO_DNF_HMC", 1);
		VehicleAngularVelocity gyro;
		gyro.ParametersUpdate(true);
		ASSERT_NE(gyro._esc_notch_banks, nullptr);
		EXPECT_EQ(gyro._esc_notch_banks->capacity(), 1);

		setParam("IMU_GYRO_DNF_HMC", 3);
		gyro.ParametersUpdate(true);
		auto *banks = gyro._esc_notch_banks;
		ASSERT_NE(banks, nullptr);
		ASSERT_EQ(banks->capacity(), 3);
		auto &last = (*banks)[VehicleAngularVelocity::MAX_NUM_ESCS - 1];
		ASSERT_TRUE(last.setParameters(2, 2000.f, 330.f, 15.f));

		for (int harmonics : {1, 3}) {
			setParam("IMU_GYRO_DNF_HMC", harmonics);
			gyro.ParametersUpdate(true);
			ASSERT_EQ(gyro._esc_notch_banks, banks);
			EXPECT_EQ(gyro._esc_rpm_harmonics, harmonics);
			EXPECT_FLOAT_EQ(last.getNotchFreq(2), 0.f);
		}
	}

	static void checkEscDropout()
	{
		constexpr int motors = 4;
		constexpr int harmonics = 3;
		constexpr int stages = motors * harmonics;
		constexpr int dropout = 20;
		constexpr int recovery = 26;

		setParam("IMU_GYRO_DNF_EN", 1);
		setParam("IMU_GYRO_DNF_HMC", harmonics);
		setParam("IMU_GYRO_DNF_BW", 15.f);
		setParam("IMU_GYRO_NF0_FRQ", 0.f);
		setParam("IMU_GYRO_NF1_FRQ", 0.f);
		setParam("IMU_GYRO_CUTOFF", 0.f);

		VehicleAngularVelocity gyro;
		gyro._filter_sample_rate_hz = 6400.f;
		gyro.ParametersUpdate(true);
		ASSERT_NE(gyro._esc_notch_banks, nullptr);
		hrt_abstime now = hrt_absolute_time() + 4_s;
		gyro.ResetFilters(now);

		uORB::Publication<esc_status_s> pub{ORB_ID(esc_status)};
		esc_status_s esc{};
		esc.esc_count = motors;
		math::NotchFilter<float> reference[3][stages];
		int sample = 0;

		for (int frame = 0; frame < 40; ++frame) {
			// Lose the second ESC long enough to remove its harmonics, then bring it back.
			now += frame == dropout ? 4_s : 20_ms;
			esc.timestamp = now;

			for (int motor = 0; motor < motors; ++motor) {
				if (motor != 1 || frame < dropout || frame >= recovery) {
					esc.esc[motor].timestamp = now;
					esc.esc[motor].esc_rpm = (110 + motor * 17 + frame) * 60;
				}
			}

			ASSERT_TRUE(pub.publish(esc));
			gyro.UpdateDynamicNotchEscRpm(now);
			const int count = frame % 2 ? 8 : 16;

			for (int axis = 0; axis < 3; ++axis) {
				for (int stage = 0; stage < stages; ++stage) {
					// Startup enables one stage per update, in filtering order: ESC then harmonic.
					const int motor = stage / harmonics;
					const int harmonic = stage % harmonics;
					// Remove highest harmonic first, re-enable lowest first, one per update.
					const bool lost = motor == 1 && frame >= dropout + harmonics - 1 - harmonic && frame < recovery + harmonic;

					if (stage > frame || lost) {
						reference[axis][stage].disable();

					} else {
						const float hz = (abs(esc.esc[motor].esc_rpm) / 60.f) * (harmonic + 1);
						ASSERT_TRUE(reference[axis][stage].setParameters(6400.f, hz, 15.f));
					}

					if (axis == 0) {
						ASSERT_FLOAT_EQ((*gyro._esc_notch_banks)[motor].getNotchFreq(harmonic),
								reference[axis][stage].getNotchFreq()) << frame << " stage " << stage;
					}
				}

				float data[16];
				float expected[16];

				for (int i = 0; i < count; ++i) {
					data[i] = sinf(0.11f * (axis + 1) * (sample + i));
					expected[i] = data[i];

					for (auto &filter : reference[axis]) {
						if (filter.getNotchFreq() > 0.f) {
							expected[i] = filter.apply(expected[i]);
						}
					}
				}

				gyro.FilterAngularVelocity(axis, data, count);

				for (int i = 0; i < count; ++i) {
					ASSERT_NEAR(data[i], expected[i], 5e-5f) << frame << " axis " << axis << " sample " << i;
				}
			}

			sample += count;
		}
	}

	static void checkSingleNotch()
	{
		setParam("IMU_GYRO_DNF_EN", 0);
		setParam("IMU_GYRO_NF0_FRQ", 0.f);
		setParam("IMU_GYRO_NF1_FRQ", 150.f);
		setParam("IMU_GYRO_NF1_BW", 20.f);
		setParam("IMU_GYRO_CUTOFF", 40.f);

		VehicleAngularVelocity gyro;
		gyro._filter_sample_rate_hz = 2000.f;
		gyro.ParametersUpdate(true);
		gyro.ResetFilters(hrt_absolute_time());

		math::NotchFilter<float> notch;
		ASSERT_TRUE(notch.setParameters(2000.f, 150.f, 20.f));
		math::LowPassFilter2p<float> lowpass(2000.f, 40.f);
		int sample = 0;

		for (int count : {1, 2, 3, 4, 7, 8, 15, 16, 32, 1, 16}) {
			float data[32];
			float expected[32];

			for (int i = 0; i < count; ++i) {
				data[i] = cosf(0.15f * sample++);
				expected[i] = lowpass.apply(notch.apply(data[i]));
			}

			const float last = gyro.FilterAngularVelocity(0, data, count);
			ASSERT_FLOAT_EQ(last, data[count - 1]);

			for (int i = 0; i < count; ++i) {
				ASSERT_NEAR(data[i], expected[i], 1e-5f) << "batch " << count << " sample " << i;
			}
		}
	}
};

TEST_F(VehicleAngularVelocityTest, EscThenFftThenStaticNotches)
{
	checkGyroCascade();
}

TEST_F(VehicleAngularVelocityTest, SingleStaticNotchThenLowPass)
{
	checkSingleNotch();
}

TEST_F(VehicleAngularVelocityTest, EscBanksGrowAndReuseClearedStorage)
{
	checkEscHarmonics();
}

TEST_F(VehicleAngularVelocityTest, EscRetuningDropoutAndRecoveryPreserveAxisHistories)
{
	checkEscDropout();
}

} // namespace sensors
