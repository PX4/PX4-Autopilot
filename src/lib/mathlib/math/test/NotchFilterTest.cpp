/****************************************************************************
 *
 *   Copyright (C) 2019 PX4 Development Team. All rights reserved.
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
 * Test code for the Notch filter
 * Run this test only using make tests TESTFILTER=NotchFilter
 */

#include <gtest/gtest.h>
#include <matrix/matrix/math.hpp>
#include <memory>

#include <lib/mathlib/math/filter/NotchFilter.hpp>
#include <lib/mathlib/math/filter/NotchFilterBank.hpp>

using namespace math;
using matrix::Vector3f;

class NotchFilterTest : public ::testing::Test
{
public:
	NotchFilter<float> _notch_float;
	NotchFilter<Vector3f> _notch_vector3f;
	const float _sample_freq = 1000.f;
	const float _notch_freq = 50.f;
	const float _bandwidth = 15.f;

	const float _epsilon_near = 1e-6f;
};

TEST_F(NotchFilterTest, simple)
{
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	EXPECT_EQ(_notch_float.getBandwidth(), _bandwidth);
	EXPECT_EQ(_notch_float.getNotchFreq(), _notch_freq);

	float a[3];
	float b[3];

	// a and b coefficients computed from an external python script
	const float b_expected[3] = {0.95496499f, -1.81645136f, 0.95496499f};
	const float a_expected[3] = {1.f, -1.81645136f, 0.90992999f};

	_notch_float.getCoefficients(a, b);

	for (int i = 0; i < 3; i++) {
		EXPECT_NEAR(a[i], a_expected[i], _epsilon_near);
		EXPECT_NEAR(b[i], b_expected[i], _epsilon_near);
	}
}

TEST(NotchFilterBankTest, matchesSequentialFiltersAcrossBlockSizesAndStageChanges)
{
	NotchFilterBank<8> bank;
	NotchFilter<float> reference[8];
	int sample = 0;

	auto tune = [&](int i, float frequency) {
		ASSERT_TRUE(bank.setParameters(i, 2000.f, frequency, 20.f));
		ASSERT_TRUE(reference[i].setParameters(2000.f, frequency, 20.f));
	};

	auto check = [&](int count) {
		float data[32];

		for (int n = 0; n < count; ++n) {
			data[n] = cosf(0.31f * sample) + 0.3f * sinf(0.87f * sample);
			++sample;
		}

		float expected[32];
		memcpy(expected, data, count * sizeof(float));
		bank.applyArray(data, count);

		for (int n = 0; n < count; ++n) {
			for (auto &filter : reference) {
				if (filter.getNotchFreq() > 0.f) {
					expected[n] = filter.apply(expected[n]);
				}
			}

			ASSERT_NEAR(data[n], expected[n], 1e-5f) << "sample " << sample - count + n;
		}
	};

	check(8);

	for (int i = 0; i < 8; ++i) {
		tune(i, 100.f + 60.f * i);
	}

	bank.applyArray(nullptr, 0);
	EXPECT_FALSE(bank.initialized(0));

	for (int count : {1, 4, 8, 16, 7, 9, 32, 1}) {
		check(count);
	}

	tune(2, 222.f);
	EXPECT_TRUE(bank.initialized(2));
	tune(5, 455.f);
	EXPECT_FALSE(bank.initialized(5));
	check(16);

	bank.disable(3);
	reference[3].disable();
	check(1);
	check(4);
	check(32);
	check(1);
	tune(3, 280.f);
	bank.reset(6);
	reference[6].reset();
	check(1);
	bank.reset(6);
	reference[6].reset();
	check(16);
	check(8);

	// Leave sparse stages with live history, then insert ahead of and between them.
	for (int i : {0, 2, 3, 5, 6}) {
		bank.disable(i);
		reference[i].disable();
	}

	check(3);
	check(4);
	check(7);
	check(8);
	bank.disable(1);
	reference[1].disable();
	check(4);
	tune(1, 160.f);
	check(4);
	tune(7, 522.f);
	tune(5, 400.f);
	tune(0, 100.f);
	bank.reset(4);
	reference[4].reset();
	check(16);
	check(1);
	check(4);
	check(32);

	ASSERT_FALSE(bank.setParameters(1, 2000.f, 1000.f, 20.f));
	reference[1].disable();
	bank.disable(1);
	tune(4, 342.f);
	check(8);
}

TEST(NotchFilterBankTest, sharedCoefficientsRetainIndependentHistoryAcrossRetuning)
{
	NotchFilterBank<4, 3> bank;
	NotchFilter<float> reference[3][4];
	int sample[3] {};

	auto tune = [&](int stage, float rate, float frequency, float bandwidth) {
		const bool valid = bank.setParameters(stage, rate, frequency, bandwidth);

		for (auto &axis : reference) {
			ASSERT_EQ(axis[stage].setParameters(rate, frequency, bandwidth), valid);
		}
	};

	auto check = [&](int axis, int count) {
		float data[32];
		float expected[32];

		for (int n = 0; n < count; ++n) {
			data[n] = 0.2f * axis + sinf(0.12f * (axis + 1) * sample[axis]++);
			expected[n] = data[n];

			for (auto &filter : reference[axis]) {
				if (filter.getNotchFreq() > 0.f) {
					expected[n] = filter.apply(expected[n]);
				}
			}
		}

		bank.applyArray(data, count, axis);

		for (int n = 0; n < count; ++n) {
			ASSERT_NEAR(data[n], expected[n], 1e-5f) << axis << " sample " << sample[axis] - count + n;
		}
	};

	tune(2, 6400.f, 145.f, 15.f);
	float untouched = 1.f;
	bank.applyArray(&untouched, 1, -1);
	bank.applyArray(&untouched, 1, 3);
	EXPECT_FLOAT_EQ(untouched, 1.f);
	check(2, 8);
	EXPECT_FALSE(bank.initialized(2));
	tune(2, 6400.f, 146.f, 15.f);
	check(2, 7);
	check(0, 1);
	check(1, 16);
	EXPECT_TRUE(bank.initialized(2));

	for (int frame = 0; frame < 300; ++frame) {
		if (frame == 75) {
			bank.reset(2);

			for (auto &axis : reference) {
				axis[2].reset();
			}
		}

		const float rate = frame < 150 ? 6400.f : 4000.f;
		tune(2, rate, 145.f + frame % 35, 15.f);
		tune(0, rate, frame % 17 == 0 ? 0.f : 320.f + frame % 4, 20.f);
		tune(3, rate, 520.f, frame % 23 == 0 ? 12.f : 10.f);

		for (int count : {1, 3, 4, 5, 7, 8, 9, 16, 32}) {
			for (int axis : {1, 0, 2}) {
				check(axis, count);
			}
		}
	}
}

TEST(NotchFilterBankTest, narrowNotchesAtFrequencyLimitsTrackScalarOverLongStreams)
{
	constexpr float rate = 8000.f;
	constexpr float nyquist = rate / 2.f;
	constexpr float minimum = rate * 0.001f;

	for (float frequency : {0.01f, nyquist - minimum, std::nextafter(nyquist, 0.f)}) {
		SCOPED_TRACE(frequency);
		NotchFilterBank<1> bank;
		NotchFilter<float> reference;
		ASSERT_TRUE(bank.setParameters(0, rate, frequency, 0.01f));
		ASSERT_TRUE(reference.setParameters(rate, frequency, 0.01f));
		int sample = 0;

		for (int cycle = 0; cycle < 4096; ++cycle) {
			// Alternate DC steps and a Nyquist input, then observe the zero-input tail.
			const float level = (cycle % 128 < 64) ? 0.5f : -0.5f;

			for (int count : {1, 3, 4, 7, 8, 9, 16, 32}) {
				float data[32] {};
				float expected[32];

				for (int i = 0; i < count; ++i) {
					if (cycle < 3072) {
						data[i] = level + (sample++ % 2 ? 0.5f : -0.5f);
					}

					expected[i] = reference.apply(data[i]);
				}

				bank.applyArray(data, count);

				for (int i = 0; i < count; ++i) {
					ASSERT_LT(fabsf(data[i]), 2.f) << cycle;
					ASSERT_NEAR(data[i], expected[i], 1e-5f) << cycle;
				}
			}
		}
	}
}

TEST(NotchFilterBankTest, fullCascadePreservesHistoryWhenFirstStageIsReinserted)
{
	constexpr int stages = UINT8_MAX;
	// An exact reciprocal keeps division and reciprocal multiplication equivalent across all 255 stages.
	constexpr float rate = 8192.f;
	auto bank = std::make_unique<NotchFilterBank<stages>>();
	auto reference = std::make_unique<NotchFilter<float>[]>(stages);

	auto tune = [&](int stage) {
		const float frequency = 32.f + 15.f * stage;
		ASSERT_TRUE(bank->setParameters(stage, rate, frequency, 8.f));
		ASSERT_TRUE(reference[stage].setParameters(rate, frequency, 8.f));
	};

	for (int stage = 0; stage < stages; ++stage) {
		tune(stage);
	}

	for (int block = 0; block < 128; ++block) {
		if (block == 32) {
			bank->disable(0);
			reference[0].disable();

		} else if (block == 64) {
			tune(0);
		}

		float data[32];
		float expected[32];

		for (int i = 0; i < 32; ++i) {
			data[i] = sinf(0.37f * (block * 32 + i));
			expected[i] = data[i];

			for (int stage = 0; stage < stages; ++stage) {
				expected[i] = reference[stage].apply(expected[i]);
			}
		}

		// Keep both odd-length blocks on the same continuous history.
		bank->applyArray(data, 29);
		bank->applyArray(data + 29, 3);

		for (int i = 0; i < 32; ++i) {
			ASSERT_NEAR(data[i], expected[i], 1e-5f) << block << " sample " << i;
		}
	}
}

TEST(NotchFilterBankTest, disablingAndInvalidTuningBypassOnlyAffectedStages)
{
	NotchFilterBank<3> bank;
	NotchFilter<float> reference;
	ASSERT_TRUE(reference.setParameters(1000.f, 100.f, 15.f));
	ASSERT_TRUE(bank.setParameters(0, 1000.f, 40.f, 15.f));
	ASSERT_TRUE(bank.setParameters(1, 1000.f, 100.f, 15.f));
	ASSERT_TRUE(bank.setParameters(2, 1000.f, 180.f, 15.f));
	ASSERT_FALSE(bank.setParameters(0, 1000.f, 500.f, 15.f));
	bank.disable(2);

	int sample_index = 0;

	for (int count : {1, 8, 31, 32, 1, 16}) {
		float data[32];
		float expected[32];

		for (int i = 0; i < count; ++i) {
			data[i] = cosf(0.3f * sample_index++);
			expected[i] = reference.apply(data[i]);
		}

		bank.applyArray(data, count);

		for (int i = 0; i < count; ++i) {
			EXPECT_NEAR(data[i], expected[i], 1e-5f);
		}
	}

	bank.disable(1);
	float sample = 42.f;
	bank.applyArray(&sample, 1);
	EXPECT_FLOAT_EQ(sample, 42.f);
}

TEST_F(NotchFilterTest, filteringLowSide)
{
	// Send a 25Hz sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 25.f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float phase_delay = 11.4f * M_PI_F / 180.f; // Given by simulation
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		float output_expected = sinf(omega * t - phase_delay);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 30) {
			EXPECT_NEAR(out, output_expected, 0.05f);
		}
	}
}

TEST_F(NotchFilterTest, filteringLowSideDF1)
{
	// Send a 25Hz sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 25.f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float phase_delay = 11.4f * M_PI_F / 180.f; // Given by simulation
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		float output_expected = sinf(omega * t - phase_delay);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 30) {
			EXPECT_NEAR(out, output_expected, 0.05f);
		}
	}
}

TEST_F(NotchFilterTest, filteringHighSide)
{
	// Send a 98 sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 98.4f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float phase_delay = 11.4f * M_PI_F / 180.f; // Given by simulation
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		float output_expected = sinf(omega * t + phase_delay);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 30) {
			EXPECT_NEAR(out, output_expected, 0.05f);
		}
	}
}

TEST_F(NotchFilterTest, filteringHighSideDF1)
{
	// Send a 98 sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 98.4f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float phase_delay = 11.4f * M_PI_F / 180.f; // Given by simulation
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		float output_expected = sinf(omega * t + phase_delay);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 30) {
			EXPECT_NEAR(out, output_expected, 0.05f);
		}
	}
}

TEST_F(NotchFilterTest, filterOnNotch)
{
	// Send a 50 sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 50.0f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 50) {
			EXPECT_NEAR(out, 0.f, 0.1f);
		}
	}
}

TEST_F(NotchFilterTest, filterOnNotchDF1)
{
	// Send a 50 sinusoidal signal into a 50Hz notch filter
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	const float signal_freq = 50.0f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 1000; i++) {
		float input = sinf(omega * t);
		out = _notch_float.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 50) {
			EXPECT_NEAR(out, 0.f, 0.1f);
		}
	}
}

TEST_F(NotchFilterTest, updateFilter)
{
	_notch_float.reset(0.0f);
	_notch_float.setParameters(_sample_freq, _notch_freq, _bandwidth);
	float new_notch_freq = 100.f;
	float new_bandwidth = 10.f;
	_notch_float.setParameters(_sample_freq, new_notch_freq, new_bandwidth);

	EXPECT_EQ(new_notch_freq, _notch_float.getNotchFreq());
	EXPECT_EQ(new_bandwidth, _notch_float.getBandwidth());

}

TEST_F(NotchFilterTest, filterVector3f)
{
	// Send three sinusoidal signals (25, 50 and 98.5Hz) into a 50Hz triple notch filter
	_notch_vector3f.setParameters(_sample_freq, _notch_freq, _bandwidth);

	const Vector3f signal_freq(25.f, 50.f, 98.4f);
	const Vector3f omega = 2.f * M_PI_F * signal_freq;
	const Vector3f phase_delay = Vector3f(-11.4f, 0.f, 11.4f) * M_PI_F / 180.f;

	float t = 0.f;
	float dt = 1.f / _sample_freq;
	Vector3f out{};

	for (int i = 0; i < 1000; i++) {
		const Vector3f input(sinf(omega(0) * t), sinf(omega(1) * t), sinf(omega(2) * t));
		const Vector3f arg = omega * t + phase_delay;
		const Vector3f output_expected(sinf(arg(0)), 0.f, sinf(arg(2)));
		out = _notch_vector3f.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 50) {
			EXPECT_NEAR(out(0), output_expected(0), 0.1f);
			EXPECT_NEAR(out(1), output_expected(1), 0.1f);
			EXPECT_NEAR(out(2), output_expected(2), 0.1f);
		}
	}
}

TEST_F(NotchFilterTest, filterVector3fDF1)
{
	// Send three sinusoidal signals (25, 50 and 98.5Hz) into a 50Hz triple notch filter
	_notch_vector3f.setParameters(_sample_freq, _notch_freq, _bandwidth);

	const Vector3f signal_freq(25.f, 50.f, 98.4f);
	const Vector3f omega = 2.f * M_PI_F * signal_freq;
	const Vector3f phase_delay = Vector3f(-11.4f, 0.f, 11.4f) * M_PI_F / 180.f;

	float t = 0.f;
	float dt = 1.f / _sample_freq;
	Vector3f out{};

	for (int i = 0; i < 1000; i++) {
		const Vector3f input(sinf(omega(0) * t), sinf(omega(1) * t), sinf(omega(2) * t));
		const Vector3f arg = omega * t + phase_delay;
		const Vector3f output_expected(sinf(arg(0)), 0.f, sinf(arg(2)));
		out = _notch_vector3f.apply(input);
		t = i * dt;

		// Let some time for the filter to settle
		if (i > 50) {
			EXPECT_NEAR(out(0), output_expected(0), 0.1f);
			EXPECT_NEAR(out(1), output_expected(1), 0.1f);
			EXPECT_NEAR(out(2), output_expected(2), 0.1f);
		}
	}
}

TEST_F(NotchFilterTest, disabled)
{
	const float zero_notch_freq = 0.f;
	_notch_float.setParameters(_sample_freq, zero_notch_freq, _bandwidth);

	float a[3];
	float b[3];

	// The filter should just be a static gain of 1
	const float b_expected[3] = {1.f, 0.f, 0.f};
	const float a_expected[3] = {1.f, 0.f, 0.f};

	_notch_float.getCoefficients(a, b);

	for (int i = 0; i < 3; i++) {
		EXPECT_EQ(a[i], a_expected[i]);
		EXPECT_EQ(b[i], b_expected[i]);
	}

	// Run the filter with a 1Hz sinusoid
	const float signal_freq = 1.0f;
	const float omega = 2.f * M_PI_F * signal_freq;
	float t = 0.f;
	float dt = 1.f / _sample_freq;
	float out = 0.f;

	for (int i = 0; i < 10; i++) {
		float input = sinf(omega * t);
		out = _notch_float.apply(input);
		t = i * dt;

		// The filter should not do anything to the input
		EXPECT_EQ(out, input);
	}
}

TEST_F(NotchFilterTest, setCoefficients)
{

	float a_new[2] = {1.f, 2.f};
	float b_new[3] = {1.f, 2.f, 3.f};
	float a[3];
	float b[3];

	_notch_float.setCoefficients(a_new, b_new);
	_notch_float.getCoefficients(a, b);

	for (int i = 0; i < 3; i++) {
		if (i >= 1) {EXPECT_EQ(a[i], a_new[i - 1]);} //a0 is not part of set function

		EXPECT_EQ(b[i], b_new[i]);
	}
}
