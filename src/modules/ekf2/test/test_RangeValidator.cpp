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
#include "EKF/aid_sources/range_finder/range_validator.hpp"

using estimator::RangeValidator;
using estimator::VerticalReference;

namespace
{
constexpr float kAccNoise = 0.35f;
constexpr float kBaroNoise = 2.0f;
constexpr float kGpsVelNoise = 0.3f;
constexpr float kTerrGrad = 0.5f;
constexpr float kGate = 1.0f;
constexpr uint64_t kDtUs = 20000; // 50 Hz
constexpr float kDtS = 0.02f;

void seedConsistentHover(VerticalReference &ref, RangeValidator &val, uint64_t &t,
			 float dist, float horz_speed = 0.f, uint8_t sel = 0)
{
	ref.reset();
	val.reset();

	for (int i = 0; i < 60; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		val.update(t, dist, 0.01f, ref, kAccNoise, horz_speed, kTerrGrad, kGate, sel);
	}
}
} // namespace

TEST(RangeValidatorTest, HoverTerrainStepConfirmsWithinHalfSecond)
{
	VerticalReference ref;
	RangeValidator val;
	uint64_t t = 1000000;

	seedConsistentHover(ref, val, t, 8.f);
	ASSERT_EQ(val.state(), RangeValidator::State::CONSISTENT);

	bool step_seen = false;
	RangeValidator::Result step_res{};
	uint64_t t_step_start = t + kDtUs;
	uint64_t t_confirmed = 0;

	for (int i = 0; i < 40; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		const auto res = val.update(t, 2.f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);

		if (res.step_confirmed) {
			step_seen = true;
			step_res = res;
			t_confirmed = t;
			break;
		}
	}

	ASSERT_TRUE(step_seen);
	EXPECT_GE(t_confirmed - t_step_start, 500000u);
	EXPECT_LE(t_confirmed - t_step_start, 700000u);
	EXPECT_NEAR(step_res.step_delta_terrain, -6.f, 0.05f);
	EXPECT_NEAR(step_res.step_dist_bottom, 2.f, 0.05f);
	EXPECT_EQ(val.state(), RangeValidator::State::CONSISTENT);
}

TEST(RangeValidatorTest, StuckReadingDuringClimbBecomesInconsistent)
{
	for (const float climb_mps : {1.f, 3.f}) {
		VerticalReference ref;
		RangeValidator val;
		uint64_t t = 1000000;

		seedConsistentHover(ref, val, t, 5.f);
		ASSERT_EQ(val.state(), RangeValidator::State::CONSISTENT);

		// Ramp up to steady climb while range stays stuck at 5 m.
		float z_true = 0.f;
		float v_down = 0.f;
		bool flagged = false;

		for (int i = 0; i < 100; i++) {
			t += kDtUs;
			const float target_v = -climb_mps;
			const float dv = (i == 0) ? target_v : 0.f;
			v_down += dv;
			z_true += v_down * kDtS;

			ref.predict(t, dv, kDtS, kAccNoise, true, false);
			ref.fuseBaro(t, -z_true, kBaroNoise, false, true, false);
			ref.fuseGnssVelDown(t, v_down, 0.1f, kGpsVelNoise);
			const auto res = val.update(t, 5.f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);

			if (res.state == RangeValidator::State::INCONSISTENT) {
				flagged = true;
				break;
			}
		}

		EXPECT_TRUE(flagged) << "stuck sensor missed during " << climb_mps << " m/s climb";
	}
}

TEST(RangeValidatorTest, CruiseOntoRoofConfirmsStepInsteadOfFog)
{
	VerticalReference ref;
	RangeValidator val;
	uint64_t t = 1000000;

	seedConsistentHover(ref, val, t, 10.f, 5.f);
	ASSERT_EQ(val.state(), RangeValidator::State::CONSISTENT);

	bool step_seen = false;
	RangeValidator::Result step_res{};

	for (int i = 0; i < 40; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		const auto res = val.update(t, 2.f, 0.01f, ref, kAccNoise, 5.f, kTerrGrad, kGate, 0);
		EXPECT_NE(res.state, RangeValidator::State::INCONSISTENT);

		if (res.step_confirmed) {
			step_seen = true;
			step_res = res;
			break;
		}
	}

	ASSERT_TRUE(step_seen);
	EXPECT_NEAR(step_res.step_delta_terrain, -8.f, 0.05f);
	EXPECT_NEAR(step_res.step_dist_bottom, 2.f, 0.05f);
	EXPECT_EQ(val.state(), RangeValidator::State::CONSISTENT);
}

TEST(RangeValidatorTest, OutOfRangeForElevenSecondsRecoversWithoutMotion)
{
	VerticalReference ref;
	RangeValidator val;
	uint64_t t = 1000000;

	seedConsistentHover(ref, val, t, 4.f);
	ASSERT_EQ(val.state(), RangeValidator::State::CONSISTENT);

	// 11 seconds of NO_RETURN above max range.
	for (int i = 0; i < 550; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		val.onInvalidSample(t);
	}

	EXPECT_EQ(val.state(), RangeValidator::State::RECOVERY);

	// Return into range at constant 6 m while hovering (zero vertical motion, zero variation).
	bool recovered = false;

	for (int i = 0; i < 40; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		const auto res = val.update(t, 6.f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);
		EXPECT_FALSE(res.step_confirmed);

		if (res.state == RangeValidator::State::CONSISTENT) {
			recovered = true;
			break;
		}
	}

	EXPECT_TRUE(recovered);
}

TEST(RangeValidatorTest, RejectsScatterAndInconsistentRangeAndIgnoresSingleSpike)
{
	VerticalReference ref;
	RangeValidator val;
	uint64_t t = 1000000;

	seedConsistentHover(ref, val, t, 3.3f);
	ASSERT_EQ(val.state(), RangeValidator::State::CONSISTENT);

	// Single spike enters STEP then immediately cancels on return to 3.3 m.
	t += kDtUs;
	ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
	auto res = val.update(t, 15.f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);
	EXPECT_EQ(res.state, RangeValidator::State::STEP);
	EXPECT_FALSE(res.step_confirmed);

	t += kDtUs;
	ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
	res = val.update(t, 3.3f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);
	EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT);
	EXPECT_FALSE(res.step_confirmed);

	// Inconsistent oscillating 3.3 m <-> 40 m for 6 s (#28905 negative case): never triggers step or stays consistent.
	bool saw_inconsistent = false;

	for (int i = 0; i < 300; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		const float noisy_d = ((i % 2) == 0) ? 40.f : 3.3f;
		res = val.update(t, noisy_d, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);
		EXPECT_FALSE(res.step_confirmed);

		if (res.state == RangeValidator::State::INCONSISTENT) {
			saw_inconsistent = true;
		}
	}

	EXPECT_TRUE(saw_inconsistent);
	EXPECT_NE(val.state(), RangeValidator::State::CONSISTENT);

	// Zero-vertical-speed recovery once clean 3.3 m readings resume.
	bool recovered = false;

	for (int i = 0; i < 40; i++) {
		t += kDtUs;
		ref.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref.fuseBaro(t, 0.f, kBaroNoise, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.1f, kGpsVelNoise);
		res = val.update(t, 3.3f, 0.01f, ref, kAccNoise, 0.f, kTerrGrad, kGate, 0);

		if (res.state == RangeValidator::State::CONSISTENT) {
			recovered = true;
			break;
		}
	}

	EXPECT_TRUE(recovered);
}

TEST(RangeValidatorTest, VerticalReferenceIgnoresBaroJumpAndStaysIndependentOfRange)
{
	VerticalReference ref_a;
	VerticalReference ref_b;
	RangeValidator val_a;
	RangeValidator val_b;
	uint64_t t = 1000000;

	seedConsistentHover(ref_a, val_a, t, 3.f);
	t = 1000000;
	seedConsistentHover(ref_b, val_b, t, 3.f);

	// Feed wildly different range values into val_a vs val_b, plus a +50 m baro spike.
	for (int i = 0; i < 50; i++) {
		t += kDtUs;
		ref_a.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref_b.predict(t, 0.f, kDtS, kAccNoise, true, false);
		ref_a.fuseBaro(t, 50.f, kBaroNoise, false, true, false);
		ref_b.fuseBaro(t, 50.f, kBaroNoise, false, true, false);

		val_a.update(t, 3.f, 0.01f, ref_a, kAccNoise, 0.f, kTerrGrad, kGate, 0);
		val_b.update(t, 30.f, 0.01f, ref_b, kAccNoise, 0.f, kTerrGrad, kGate, 0);
	}

	EXPECT_NEAR(ref_a.z(), 0.f, 1e-4f);
	EXPECT_NEAR(ref_a.v(), 0.f, 1e-4f);
	EXPECT_NEAR(ref_a.z(), ref_b.z(), 1e-6f);
	EXPECT_NEAR(ref_a.v(), ref_b.v(), 1e-6f);
}

TEST(RangeValidatorTest, AirborneImuOnlyWithoutExternalAidingDoesNotQualify)
{
	VerticalReference ref;
	RangeValidator validator;

	uint64_t t = 1'000'000;
	const float dt = 0.05f;

	// Airborne, not at rest, zero IMU dv, no baro and no GNSS updates: P_vv >= 9.
	for (int i = 0; i < 60; i++) {
		t += 50'000;
		ref.predict(t, 0.f, dt, 0.35f, true, false);
		const auto res = validator.update(t, 5.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		EXPECT_FALSE(res.ref_healthy);
		EXPECT_FALSE(res.allow_fusion);
		EXPECT_NE(res.state, RangeValidator::State::CONSISTENT);
		EXPECT_FALSE(res.step_confirmed);
	}
}

TEST(RangeValidatorTest, ReferenceResetWithin400msClearsValidatorHistory)
{
	VerticalReference ref;
	RangeValidator validator;

	uint64_t t = 1'000'000;

	// Establish healthy consistent state at z_ref = -5 m (climbed 5 m), d = 5 m => y = 0.
	for (int i = 0; i < 40; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
		validator.update(t, 5.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
	}

	ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

	// Trigger a 150 ms IMU predict gap (> 100 ms kMaxDtUs, < 400 ms kGapInvalidateUs)
	t += 150'000;
	ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
	const auto res = validator.update(t, 5.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
	EXPECT_EQ(res.state, RangeValidator::State::RECOVERY);
	EXPECT_FALSE(res.step_confirmed);
}

TEST(RangeValidatorTest, RecoveryWorksAcrossCommonSensorPeriods)
{
	const uint64_t periods_us[] = {200'000, 150'000, 120'000, 80'000, 50'000, 20'000};

	for (uint64_t period_us : periods_us) {
		VerticalReference ref;
		RangeValidator validator;

		uint64_t t = 1'000'000;

		// Warm up reference at 20 Hz with baro + GNSS
		for (int i = 0; i < 40; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
		}

		const uint64_t start_t = t;
		uint64_t next_rng = t;
		bool recovered = false;

		for (int step = 0; step < 150 && !recovered; step++) {
			t += 10'000;
			ref.predict(t, 0.f, 0.01f, 0.35f, true, false);

			if (step % 5 == 0) {
				ref.fuseBaro(t, 0.f, 2.f, false, true, false);
				ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
			}

			if (t >= next_rng) {
				next_rng += period_us;
				const auto res = validator.update(t, 4.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

				if (res.state == RangeValidator::State::CONSISTENT && res.allow_fusion) {
					recovered = true;
				}
			}
		}

		EXPECT_TRUE(recovered) << "Failed to recover at period_us=" << period_us
				       << " after " << ((t - start_t) / 1000) << " ms";
	}
}

TEST(RangeValidatorTest, AlternatingInvalidSamplesInterruptRecovery)
{
	VerticalReference ref;
	RangeValidator validator;

	uint64_t t = 1'000'000;

	for (int i = 0; i < 40; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
	}

	for (int i = 0; i < 60; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);

		if (i % 2 == 0) {
			const auto res = validator.update(t, 4.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
			EXPECT_NE(res.state, RangeValidator::State::CONSISTENT);
			EXPECT_FALSE(res.allow_fusion);

		} else {
			validator.onInvalidSample(t);
			EXPECT_FALSE(PX4_ISFINITE(validator.lastInnov()));
		}
	}
}

TEST(RangeValidatorTest, MovingWithVehicleGatesFusionImmediatelyAndValidSlopeIsAccepted)
{
	// Part A: valid 0.4 slope at 5 m/s (within terr_grad = 0.5) stays CONSISTENT
	{
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;

		for (int i = 0; i < 40; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
			validator.update(t, 2.f, 0.0256f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		// Fly at 5 m/s over a 0.4 terrain slope for 1.5 s (d ramps 2.0 -> 5.0 m at 2 m/s)
		for (int i = 1; i <= 30; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
			const float d = 2.f + 0.1f * static_cast<float>(i);
			const auto res = validator.update(t, d, 0.0256f, ref, 0.35f, 5.f, 0.5f, 1.f, 1);
			EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT);
			EXPECT_TRUE(res.allow_fusion);
		}
	}

	// Part B: first moving-with-vehicle suspicion immediately sets allow_fusion = false
	{
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;

		for (int i = 0; i < 40; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			ref.fuseGnssVelDown(t, 0.f, 0.05f, 0.1f);
			validator.update(t, 5.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		bool saw_gated_before_fault = false;
		bool saw_inconsistent = false;
		float z_true = 0.f;

		for (int i = 1; i <= 40; i++) {
			t += 50'000;
			const float dv = (i <= 2) ? -0.5f : 0.f; // climb at 1 m/s
			ref.predict(t, dv, 0.05f, 0.35f, true, false);
			z_true += ref.v() * 0.05f;
			ref.fuseBaro(t, -z_true, 2.f, false, true, false);
			ref.fuseGnssVelDown(t, -1.f, 0.05f, 0.1f);
			// Stuck range keeps reporting 5.0 m
			const auto res = validator.update(t, 5.f, 0.05f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

			if (res.state == RangeValidator::State::CONSISTENT && !res.allow_fusion) {
				saw_gated_before_fault = true;
			}

			if (res.state == RangeValidator::State::INCONSISTENT) {
				saw_inconsistent = true;
				break;
			}
		}

		EXPECT_TRUE(saw_gated_before_fault);
		EXPECT_TRUE(saw_inconsistent);
	}
}

TEST(RangeValidatorTest, IndoorBaroPressureStepInHoverDoesNotFalseTripStuck)
{
	for (float baro_step : {1.f, 2.f, 4.f, -2.f, -4.f}) {
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;

		// Warm up baro-only hover for 20 s (no GNSS)
		for (int i = 0; i < 400; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			validator.update(t, 5.f, 0.0725f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		// Baro jumps while vehicle hovers (dv_down == 0, range stays 5.0 m)
		for (int i = 0; i < 120; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, baro_step, 2.f, false, true, false);
			const auto res = validator.update(t, 5.f, 0.0725f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
			EXPECT_NE(res.state, RangeValidator::State::INCONSISTENT)
					<< "False stuck trip on baro_step=" << baro_step << " at i=" << i;
		}
	}
}

TEST(RangeValidatorTest, IndoorBaroStepLowAltitudeAndFaultSensitivity)
{
	// Low and medium altitudes with default model variance 0.1^2 + (0.05*d)^2 across +/-1, +/-2, +/-4 m baro steps
	// at both 20 Hz and 10 Hz must stay CONSISTENT with continuous fusion and zero false steps.
	for (uint64_t dt_us : {50'000ULL, 100'000ULL}) {
		const float dt_s = static_cast<float>(dt_us) * 1e-6f;

		for (float d_val : {1.f, 2.f, 5.f}) {
			const float meas_var = 0.01f + (0.05f * d_val) * (0.05f * d_val);

			for (float baro_step : {1.f, -1.f, 2.f, -2.f, 4.f, -4.f}) {
				VerticalReference ref;
				RangeValidator validator;
				uint64_t t = 1'000'000;

				for (int i = 0; i < 400; i++) {
					t += dt_us;
					ref.predict(t, 0.f, dt_s, 0.35f, true, false);
					ref.fuseBaro(t, 0.f, 2.f, false, true, false);
					validator.update(t, d_val, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
				}

				ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

				for (int i = 0; i < 120; i++) {
					t += dt_us;
					ref.predict(t, 0.f, dt_s, 0.35f, true, false);
					ref.fuseBaro(t, baro_step, 2.f, false, true, false);
					const auto res = validator.update(t, d_val, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
					EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT)
							<< "dt_us=" << dt_us << " d=" << d_val << " step=" << baro_step << " i=" << i;
					EXPECT_TRUE(res.allow_fusion)
							<< "dt_us=" << dt_us << " d=" << d_val << " step=" << baro_step << " i=" << i;
					EXPECT_FALSE(res.step_confirmed)
							<< "dt_us=" << dt_us << " d=" << d_val << " step=" << baro_step << " i=" << i;
				}
			}
		}
	}

	// Real scatter during a +4 m baro step must still be detected as INCONSISTENT without losing sensitivity.
	{
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;
		const float meas_var = 0.02f;

		for (int i = 0; i < 400; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			validator.update(t, 2.f, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		bool caught_scatter = false;

		for (int i = 0; i < 40; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 4.f, 2.f, false, true, false);
			const float d_noisy = 2.f + ((i % 2 == 0) ? 0.7f : -0.7f);
			const auto res = validator.update(t, d_noisy, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

			if (res.state == RangeValidator::State::INCONSISTENT) {
				caught_scatter = true;
				break;
			}
		}

		EXPECT_TRUE(caught_scatter);
	}

	// Real climb with stuck range at d=2 m must still trip INCONSISTENT.
	{
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;
		const float meas_var = 0.02f;

		for (int i = 0; i < 400; i++) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			validator.update(t, 2.f, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		bool caught_stuck = false;
		float alt = 0.f;

		for (int i = 0; i < 60; i++) {
			t += 50'000;
			const float dv = (i == 0) ? -1.f : 0.f;
			alt += 1.f * 0.05f;
			ref.predict(t, dv, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, alt, 2.f, false, true, false);
			const auto res = validator.update(t, 2.f, meas_var, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

			if (res.state == RangeValidator::State::INCONSISTENT) {
				caught_stuck = true;
				break;
			}
		}

		EXPECT_TRUE(caught_stuck);
	}

	// Steady hover with uncompensated residual accel bias (+0.3 m/s^2) and steady baro must stay CONSISTENT.
	{
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;

		for (int i = 0; i < 400; i++) {
			t += 50'000;
			ref.predict(t, 0.3f * 0.05f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			validator.update(t, 2.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		}

		ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		for (int i = 0; i < 80; i++) {
			t += 50'000;
			ref.predict(t, 0.3f * 0.05f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
			const auto res = validator.update(t, 2.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
			EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT);
			EXPECT_TRUE(res.allow_fusion);
		}
	}
}

TEST(RangeValidatorTest, FiveHzAlternatingJitterBoundary)
{
	// Documented 5 Hz single-gap spec boundary: exact 200 ms recovers, while 199/201 ms alternating jitter
	// exceeds kMaxStepGapUs (200 ms) on every 4-sample window and cannot confirm recovery.
	VerticalReference ref;
	RangeValidator validator;
	uint64_t t = 1'000'000;
	ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
	ref.fuseBaro(t, 0.f, 2.f, false, true, false);

	for (int i = 0; i < 10; i++) {
		const uint64_t step_us = (i % 2 == 0) ? 199'000ULL : 201'000ULL;

		for (int sub = 0; sub < 4; sub++) {
			const uint64_t sub_dt = (sub == 3) ? (step_us - 3 * 50'000ULL) : 50'000ULL;
			t += sub_dt;
			ref.predict(t, 0.f, static_cast<float>(sub_dt) * 1e-6f, 0.35f, true, false);
			ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		}

		const auto res = validator.update(t, 3.f, 0.04f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
		EXPECT_NE(res.state, RangeValidator::State::CONSISTENT);
	}
}


TEST(RangeValidatorTest, BaroOnlyHighAccNoiseStaysHealthyAndValidates)
{
	// High-vibration airframe tuning (EKF2_ACC_NOISE=1.0, default EKF2_BARO_NOISE=3.5, no GNSS,
	// as in PX4 #29687) has steady-state baro-only velocity std ~1.12 m/s and must remain healthy.
	VerticalReference ref;
	RangeValidator validator;
	uint64_t t = 1'000'000;
	ref.predict(t, 0.f, 0.05f, 1.0f, true, false);
	ref.fuseBaro(t, 0.f, 3.5f, false, true, false);

	RangeValidator::Result res{};

	for (int i = 0; i < 60; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 1.0f, true, false);
		ref.fuseBaro(t, 0.f, 3.5f, false, true, false);
		res = validator.update(t, 2.f, 0.02f, ref, 1.0f, 0.f, 0.5f, 1.f, 1);
	}

	EXPECT_TRUE(res.ref_healthy);
	EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT);
	EXPECT_TRUE(res.allow_fusion);

	// Loss of baro aiding without GNSS still flips ref_healthy false after kExtTimeoutUs (2 s).
	for (int i = 0; i < 50; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 1.0f, true, false);
		res = validator.update(t, 2.f, 0.02f, ref, 1.0f, 0.f, 0.5f, 1.f, 1);
	}

	EXPECT_FALSE(res.ref_healthy);
}

TEST(RangeValidatorTest, SingleDelayedBaroUpdateAfterOutageDoesNotDeclareHealthy)
{
	// Anchor baro at t=0, predict 2.0 s without baro so P_zv grows,
	// then deliver a single noisy baro reading. A single position reading cannot prove vertical velocity
	// observability even though P_vv drops below 4.0.
	VerticalReference ref;
	uint64_t t = 1'000'000;
	ref.predict(t, 0.f, 0.05f, 1.0f, true, false);
	ref.fuseBaro(t, 0.f, 3.5f, false, true, false); // anchor only

	for (int i = 0; i < 40; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 1.0f, true, false);
	}

	// Single delayed baro update after 2 s outage
	ref.fuseBaro(t, 0.f, 3.5f, false, true, false);
	EXPECT_FALSE(ref.isExternalAidingHealthy(t));

	// Four further accepted updates complete the minimum burst.
	for (int i = 2; i <= 5; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 1.f, true, false);
		ref.fuseBaro(t, 0.f, 3.5f, false, true, false);
		EXPECT_EQ(ref.isExternalAidingHealthy(t), i == 5);
	}

	for (int i = 1; i <= 41; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 1.f, true, false);
		EXPECT_EQ(ref.isExternalAidingHealthy(t), i <= 40);
	}

	ref.fuseBaro(t, 0.f, 3.5f, false, true, false);
	EXPECT_FALSE(ref.isExternalAidingHealthy(t));
}

TEST(RangeValidatorTest, UnreferencedBucketsCannotImmediatelyQualifyRecovery)
{
	// Switch source at 1.8 s after last external
	// update, stream constant range across the [2.0, 2.6] s unreferenced outage, then restore external
	// aiding at 2.6 s. Recovery must require a full 0.5 s of healthy-referenced samples, not qualify
	// on the very first restored frame.
	VerticalReference ref;
	RangeValidator validator;
	uint64_t t = 1'000'000;
	ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
	ref.fuseBaro(t, 0.f, 2.f, false, true, false);

	for (int i = 0; i < 40; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
		validator.update(t, 3.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
	}

	ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

	// Stop external aiding for 1.8 s while range continues
	for (int i = 0; i < 36; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		validator.update(t, 3.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
	}

	// Switch source at 1.8 s and stream constant range through 2.6 s (unreferenced from 2.0 to 2.6 s)
	for (int i = 0; i < 16; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		validator.update(t, 3.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 2);
	}

	ASSERT_EQ(validator.state(), RangeValidator::State::RECOVERY);

	// Restore GNSS velocity at 2.6 s: first frame must NOT immediately pass RECOVERY
	t += 50'000;
	ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
	ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
	auto res = validator.update(t, 3.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 2);
	EXPECT_TRUE(res.ref_healthy);
	EXPECT_EQ(res.state, RangeValidator::State::RECOVERY);

	// After >= 0.5 s of healthy-referenced plateau, RECOVERY succeeds
	for (int i = 0; i < 12; i++) {
		t += 50'000;
		ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
		ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
		res = validator.update(t, 3.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 1.f, 2);
	}

	EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT);
	EXPECT_TRUE(res.allow_fusion);
}

TEST(RangeValidatorTest, BaroOnlyHighAccNoiseStuckClimbAndControls)
{
	// Baro-only high-noise stuck climb and controls:
	// EKF2_ACC_NOISE=1.0, EKF2_BARO_NOISE=3.5, 20 Hz baro-only, 40 s warmup, d=5 m, R=0.0725.
	auto run_climb_case = [](float target_vz, bool stuck, bool with_gnss, float baro_step_m, int steps,
	float d_ripple_amp = 0.f, int stuck_after_step = 0) {
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;
		const float dt = 0.05f;
		const float R_d = 0.0725f;
		ref.predict(t, 0.f, dt, 1.0f, true, false);
		ref.fuseBaro(t, 0.f, 3.5f, false, true, false);

		for (int i = 0; i < 800; i++) {
			t += 50'000;
			ref.predict(t, 0.f, dt, 1.0f, true, false);
			ref.fuseBaro(t, 0.f, 3.5f, false, true, false);

			if (with_gnss) {
				ref.fuseGnssVelDown(t, 0.f, 0.2f, 0.3f);
			}

			validator.update(t, 5.f, R_d, ref, 1.0f, 0.f, 0.5f, 1.f, 1);
		}

		EXPECT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

		float z_true = 0.f;
		float v_true = 0.f;
		bool saw_inconsistent = false;
		bool all_fused = true;

		for (int i = 0; i < steps; i++) {
			t += 50'000;
			const float dv = (i < 10) ? (target_vz / 10.f) : 0.f;
			const float v_prev = v_true;
			v_true += dv;
			z_true += 0.5f * (v_prev + v_true) * dt;

			ref.predict(t, dv, dt, 1.0f, true, false);
			ref.fuseBaro(t, -z_true + baro_step_m, 3.5f, false, true, false);

			if (with_gnss) {
				ref.fuseGnssVelDown(t, v_true, 0.2f, 0.3f);
			}

			const float ripple = (d_ripple_amp > 0.f) ? (d_ripple_amp * sinf(1.7f * static_cast<float>(i))) : 0.f;
			const bool is_stuck_now = stuck && (i >= stuck_after_step);
			const float d_base = is_stuck_now ? (5.f - ((stuck_after_step > 0) ? (target_vz * (static_cast<float>(stuck_after_step) - 5.f) * dt) : 0.f))
					     : (5.f - z_true);
			const float d_meas = d_base + ripple;
			const auto res = validator.update(t, d_meas, R_d, ref, 1.0f, 0.f, 0.5f, 1.f, 1);

			if (res.state == RangeValidator::State::INCONSISTENT) {
				saw_inconsistent = true;
			}

			if (!res.allow_fusion) {
				all_fused = false;
			}
		}

		return std::pair<bool, bool> {saw_inconsistent, all_fused};
	};

	// 1. Slow 1 m/s climb for 10 s with stuck rangefinder at high acc_noise (baro-only) -> MUST catch INCONSISTENT
	const auto slow_stuck = run_climb_case(-1.0f, true, false, 0.f, 200);
	EXPECT_TRUE(slow_stuck.first);

	// 2. Fast 3 m/s climb for 4 s with stuck rangefinder (baro-only) -> MUST catch INCONSISTENT
	const auto fast_stuck = run_climb_case(-3.0f, true, false, 0.f, 80);
	EXPECT_TRUE(fast_stuck.first);

	// 3. Normal 1 m/s and 3 m/s climb with working rangefinder (baro-only) -> MUST stay CONSISTENT & fusing
	const auto slow_ok = run_climb_case(-1.0f, false, false, 0.f, 120);
	EXPECT_FALSE(slow_ok.first);
	EXPECT_TRUE(slow_ok.second);

	const auto fast_ok = run_climb_case(-3.0f, false, false, 0.f, 80);
	EXPECT_FALSE(fast_ok.first);
	EXPECT_TRUE(fast_ok.second);

	// 4. Pure +4 m baro step while hovering at high acc_noise -> MUST stay CONSISTENT & fusing
	const auto baro_step = run_climb_case(0.f, true, false, 4.f, 120);
	EXPECT_FALSE(baro_step.first);
	EXPECT_TRUE(baro_step.second);
	EXPECT_TRUE(run_climb_case(0.f, true, false, -4.f, 120).second);

	// 5. Noisy stuck climb (+/-0.06 m measurement ripple > 0.08 m p2p) & mid-climb freeze -> MUST catch INCONSISTENT
	const auto noisy_stuck = run_climb_case(-1.0f, true, false, 0.f, 200, 0.06f, 0);
	EXPECT_TRUE(noisy_stuck.first);

	const auto mid_stuck = run_climb_case(-1.0f, true, false, 0.f, 200, 0.04f, 40);
	EXPECT_TRUE(mid_stuck.first);

	// 6. GNSS control: 1 m/s stuck climb caught quickly
	const auto gnss_stuck = run_climb_case(-1.0f, true, true, 0.f, 60);
	EXPECT_TRUE(gnss_stuck.first);
}

TEST(RangeValidatorTest, SustainedClimbWithIntermittentMotionEvidence)
{
	enum class Profile { Dropouts, VariableSpeed, PartialTracking, MidClimbFreeze, Tracking, StopAndReverse };

	auto detects_fault = [](Profile profile) {
		VerticalReference ref;
		RangeValidator validator;
		constexpr float dt = 0.05f;
		const float d0 = profile == Profile::PartialTracking ? 2.f : 5.f;
		const float variance = 0.01f + 0.0025f * d0 * d0;
		uint64_t t = 1'000'000;
		float z = 0.f;
		float v = 0.f;
		float d = d0;

		const int steps = profile == Profile::PartialTracking ? 125 : 200; // 0.9 m range drift over a 6 m climb

		for (int j = -800; j <= steps; j++) {
			t += 50'000;
			const float prev_v = v;

			if (j > 0) {
				v = -math::min(1.f, j / 10.f);

				if (profile == Profile::VariableSpeed || profile == Profile::MidClimbFreeze || profile == Profile::Tracking) {
					v = -0.6f + 0.4f * cosf(2.f * M_PI_F * j / 40.f);

				} else if (profile == Profile::StopAndReverse && j > 80) {
					v = math::constrain((j - 100) / 10.f, 0.f, 1.f);
				}
			}

			z += 0.5f * (v + prev_v) * dt;
			ref.predict(t, v - prev_v, dt, 1.f, true, false);
			ref.fuseBaro(t, -z, 3.5f, false, true, false);

			if (profile == Profile::Dropouts && j > 0 && j % 40 == 0) {
				validator.onInvalidSample(t);
				continue;
			}

			if (profile == Profile::PartialTracking) {
				d = d0 - 0.15f * z;

			} else if (profile == Profile::Tracking || profile == Profile::StopAndReverse
				   || (profile == Profile::MidClimbFreeze && j <= 40)) {
				d = d0 - z;
			}

			const auto result = validator.update(t, d, variance, ref, 1.f, 0.f, 0.5f, 1.f, 1);

			if (j == 0) {
				EXPECT_EQ(result.state, RangeValidator::State::CONSISTENT);
			}

			if (result.state == RangeValidator::State::INCONSISTENT) {
				return true;
			}
		}

		return false;
	};

	EXPECT_TRUE(detects_fault(Profile::Dropouts));
	EXPECT_TRUE(detects_fault(Profile::VariableSpeed));
	EXPECT_TRUE(detects_fault(Profile::PartialTracking));
	EXPECT_TRUE(detects_fault(Profile::MidClimbFreeze));
	EXPECT_FALSE(detects_fault(Profile::Tracking));
	EXPECT_FALSE(detects_fault(Profile::StopAndReverse));
}

TEST(RangeValidatorTest, TakeoffClimbWithLargeBaroSuctionQualifiesWithoutFalseInconsistent)
{
	// Synthetic takeoff inspired by 24106-ddbf2f12: ground rest -> liftoff with +5.8 m indoor prop-wash baro suction
	// while rangefinder rises smoothly from about 0.55 m to 1.20 m (real climb ~0.45 m/s) with EKF2_RNG_K_GATE=0.5.
	VerticalReference ref;
	RangeValidator validator;
	uint64_t t = 1'000'000;
	const float dt = 0.05f;
	ref.predict(t, 0.f, dt, 0.35f, false, true);
	ref.fuseBaro(t, 50.55f, 3.5f, false, false, true);

	// 2 s on ground
	for (int i = 0; i < 40; i++) {
		t += 50'000;
		ref.predict(t, 0.f, dt, 0.35f, false, true);
		ref.fuseBaro(t, 50.55f, 3.5f, false, false, true);
	}

	// 1.4 s liftoff with +5.8 m baro suction before range becomes valid (simulating quality hold)
	float z_true = 0.f;
	float v_true = 0.f;

	for (int i = 0; i < 28; i++) {
		t += 50'000;
		const float dv = (i < 10) ? (-0.45f / 10.f) : 0.f;
		v_true += dv;
		z_true += v_true * dt;
		const float baro_suction = math::min(5.8f, 5.8f * (static_cast<float>(i + 1) / 20.f));
		ref.predict(t, dv, dt, 0.35f, true, false);
		ref.fuseBaro(t, 50.55f - z_true + baro_suction, 3.5f, false, true, false);
	}

	// Range becomes valid and tracks true climb smoothly over next 1.5 s while baro stays +5.8 m high
	bool saw_inconsistent = false;
	bool became_consistent = false;

	for (int i = 0; i < 30; i++) {
		t += 50'000;
		z_true += v_true * dt;
		ref.predict(t, 0.f, dt, 0.35f, true, false);
		ref.fuseBaro(t, 50.55f - z_true + 5.8f, 3.5f, false, true, false);
		const float d_meas = math::max(0.23f, -z_true);
		const float R_d = 0.01f * 0.01f + (0.05f * d_meas) * (0.05f * d_meas);
		const auto res = validator.update(t, d_meas, R_d, ref, 0.35f, 0.f, 0.5f, 0.5f, 1);

		if (res.state == RangeValidator::State::INCONSISTENT) {
			saw_inconsistent = true;
		}

		if (res.state == RangeValidator::State::CONSISTENT && res.allow_fusion) {
			became_consistent = true;
		}
	}

	EXPECT_FALSE(saw_inconsistent);
	EXPECT_TRUE(became_consistent);
}

TEST(RangeValidatorTest, TightGateTakeoffSurvivesLargeBidirectionalBaroStep)
{
	// Takeoff from ground rest with +/-6 m baro step starting 0.5 s before liftoff and lasting 5.5 s
	// while rangefinder becomes valid above 0.20 m and tracks true climb smoothly at K_GATE=0.5.
	for (float baro_noise : {2.f, 3.5f}) {
		for (float baro_step : {6.f, -6.f}) {
			VerticalReference ref;
			RangeValidator validator;
			uint64_t t = 1'000'000;
			const float dt = 0.02f;
			ref.predict(t, 0.f, dt, 0.35f, false, true);
			ref.fuseBaro(t, 489.4f, baro_noise, false, false, true);

			for (int i = 0; i < 100; i++) {
				t += 20'000;
				ref.predict(t, 0.f, dt, 0.35f, false, true);
				ref.fuseBaro(t, 489.4f, baro_noise, false, false, true);
			}

			float z_true = 0.f;
			float v_true = 0.f;
			bool saw_consistent = false;
			bool saw_false_step_or_inconsistent = false;

			for (int i = 0; i < 350; i++) {
				t += 20'000;
				const bool in_air = (i >= 25);
				const bool at_rest = !in_air;
				float v_target = 0.f;

				if (i >= 25 && i < 165) {
					v_target = -0.65f;

				} else if (i >= 165 && i < 200) {
					v_target = -0.65f * static_cast<float>(200 - i) / 35.f;
				}

				const float dv = v_target - v_true;
				const float v_prev = v_true;
				v_true = v_target;
				z_true += 0.5f * (v_prev + v_true) * dt;

				const float baro_off = (i < 275) ? baro_step : 0.f;
				ref.predict(t, dv, dt, 0.35f, in_air, at_rest);
				ref.fuseBaro(t, 489.4f - z_true + baro_off, baro_noise, false, in_air, at_rest);

				const float d_true = -z_true;

				if (d_true < 0.20f) {
					validator.onInvalidSample(t);
					continue;
				}

				const float R_d = 0.01f + (0.05f * d_true) * (0.05f * d_true);
				const auto res = validator.update(t, d_true, R_d, ref, 0.35f, 0.f, 0.5f, 0.5f, 1);

				if (res.state == RangeValidator::State::CONSISTENT && res.allow_fusion) {
					saw_consistent = true;
				}

				if (res.state == RangeValidator::State::STEP || res.state == RangeValidator::State::INCONSISTENT) {
					saw_false_step_or_inconsistent = true;
				}
			}

			EXPECT_TRUE(saw_consistent) << "baro_noise=" << baro_noise << " step=" << baro_step;
			EXPECT_FALSE(saw_false_step_or_inconsistent) << "baro_noise=" << baro_noise << " step=" << baro_step;
		}
	}
}

TEST(RangeValidatorTest, TightGateHoverSurvivesLargeBidirectionalBaroStep)
{
	// +/-6 m hover baro step at K_GATE=0.5 must stay CONSISTENT and continuously fusing.
	for (float baro_noise : {2.f, 3.5f}) {
		for (float baro_step : {6.f, -6.f}) {
			VerticalReference ref;
			RangeValidator validator;
			uint64_t t = 1'000'000;

			for (int i = 0; i < 400; i++) {
				t += 50'000;
				ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
				ref.fuseBaro(t, 0.f, baro_noise, false, true, false);
				validator.update(t, 2.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 0.5f, 1);
			}

			ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

			for (int i = 0; i < 300; i++) {
				t += 50'000;
				ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
				ref.fuseBaro(t, baro_step, baro_noise, false, true, false);
				const auto res = validator.update(t, 2.f, 0.02f, ref, 0.35f, 0.f, 0.5f, 0.5f, 1);
				EXPECT_EQ(res.state, RangeValidator::State::CONSISTENT) << "bn=" << baro_noise << " step=" << baro_step << " i=" << i;
				EXPECT_TRUE(res.allow_fusion) << "bn=" << baro_noise << " step=" << baro_step << " i=" << i;
			}
		}
	}
}

TEST(RangeValidatorTest, DelayedFreezeAfterSustainedBiasClimbRejected)
{
	// Same-sign baro bias compensation during sustained climb/descent must not wind up baro_v_pull
	// and mask a rangefinder that tracks cleanly first and then freezes mid-maneuver.
	struct FreezeStats {
		int first_inc{-1};
		int allowed{0};
		int reallowed_after_inc{0};
	};

	auto run_case = [](float v_mag, float ramp_dv, int track_s, int freeze_s, float bias,
	int baro_hz, float baro_noise, float d0, bool climb_up, bool freeze_range) -> FreezeStats {
		VerticalReference ref;
		RangeValidator validator;
		uint64_t t = 1'000'000;
		float z = 0.f;
		float v = 0.f;
		float d = d0;
		const int n_track = track_s * 100;
		const int n_total = (track_s + freeze_s) * 100;
		const int baro_stride = 100 / baro_hz;
		const float sgn = climb_up ? -1.f : 1.f;
		FreezeStats stats{};
		bool seen_inc = false;

		for (int i = -6000; i < n_total; ++i)
		{
			const float vn = (i < 0) ? 0.f : (sgn * fminf(v_mag, static_cast<float>(i + 1) * ramp_dv));
			z += 0.5f * (vn + v) * 0.01f;
			t += 10'000;
			ref.predict(t, vn - v + bias * 0.01f, 0.01f, 0.35f, true, false);
			v = vn;

			if (((i + 1) % baro_stride) == 0) {
				ref.fuseBaro(t, -z, baro_noise, false, true, false);
			}

			if (((i + 1) % 5) != 0) {
				continue;
			}

			if (!freeze_range || (i < n_track)) {
				d = d0 - z;
			}

			const auto r = validator.update(t, d, 0.01f + 0.0025f * d * d, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

			if (i < n_track) {
				continue;
			}

			const int j = (i + 1) / 5 - (n_track / 5) - 1;
			EXPECT_TRUE(r.ref_healthy);

			if (r.allow_fusion) {
				++stats.allowed;

				if (seen_inc) {
					++stats.reallowed_after_inc;
				}
			}

			if (r.state == RangeValidator::State::INCONSISTENT) {
				seen_inc = true;

				if (stats.first_inc < 0) {
					stats.first_inc = j;
				}
			}
		}

		return stats;
	};

	// Primary delayed-freeze case: -0.8 m/s climb, +0.05 m/s^2 bias, 6 s tracking then 10 s frozen.
	{
		const auto s = run_case(0.8f, 0.016f, 6, 10, 0.05f, 20, 3.5f, 2.f, true, true);
		EXPECT_GE(s.first_inc, 0);
		EXPECT_LT(s.allowed, 200);
		EXPECT_EQ(s.reallowed_after_inc, 0);
	}

	// Control: same bias and climb, but healthy rangefinder tracking throughout must stay allowed.
	{
		const auto s = run_case(0.8f, 0.016f, 6, 10, 0.05f, 20, 3.5f, 2.f, true, false);
		EXPECT_EQ(s.first_inc, -1);
		EXPECT_EQ(s.allowed, 200);
		EXPECT_EQ(s.reallowed_after_inc, 0);
	}

	// Matrix: 20/50 Hz x 2.0/3.5 m baro noise x climb(+0.05)/descent(-0.05), 1 m/s tracking 10 s then frozen 10 s.
	for (int baro_hz : {20, 50}) {
		for (float baro_noise : {2.f, 3.5f}) {
			for (bool climb_up : {true, false}) {
				const float bias = climb_up ? 0.05f : -0.05f;
				const float d0 = climb_up ? 2.f : 21.5f;
				const auto s = run_case(1.f, 0.02f, 10, 10, bias, baro_hz, baro_noise, d0, climb_up, true);
				EXPECT_GE(s.first_inc, 0) << "hz=" << baro_hz << " bn=" << baro_noise << " up=" << climb_up;
				EXPECT_LT(s.allowed, 200) << "hz=" << baro_hz << " bn=" << baro_noise << " up=" << climb_up;
				EXPECT_EQ(s.reallowed_after_inc, 0) << "hz=" << baro_hz << " bn=" << baro_noise << " up=" << climb_up;
			}
		}
	}
}

TEST(RangeValidatorTest, SustainedBiasClimbStaysRejectedWithoutReallowing)
{
	// Extended 400-frame stuck climb with +0.05 m/s^2 residual accel bias must reject and never re-allow.
	VerticalReference ref;
	RangeValidator validator;
	uint64_t t = 1'000'000;
	const float dt = 0.05f;
	const float d = 5.f;
	const float R = 0.01f + 0.0025f * d * d;

	for (int i = 0; i < 1200; i++) {
		t += 50'000;
		ref.predict(t, 0.05f * dt, dt, 0.35f, true, false);
		ref.fuseBaro(t, 0.f, 2.f, false, true, false);
		validator.update(t, d, R, ref, 0.35f, 0.f, 0.5f, 1.f, 1);
	}

	ASSERT_EQ(validator.state(), RangeValidator::State::CONSISTENT);

	float z_true = 0.f;
	float v_true = 0.f;
	int first_inc = -1;
	int reallowed_after_inc = 0;

	for (int i = 0; i < 400; i++) {
		t += 50'000;
		const float dv = (i < 10) ? (-1.f / 10.f) : 0.f;
		v_true += dv;
		z_true += v_true * dt;
		ref.predict(t, dv + 0.05f * dt, dt, 0.35f, true, false);
		ref.fuseBaro(t, -z_true, 2.f, false, true, false);
		const auto res = validator.update(t, d, R, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

		if (res.state == RangeValidator::State::INCONSISTENT && first_inc < 0) {
			first_inc = i;

		} else if (first_inc >= 0 && res.allow_fusion) {
			++reallowed_after_inc;
		}
	}

	EXPECT_GE(first_inc, 0);
	EXPECT_LT(first_inc, 100);
	EXPECT_EQ(reallowed_after_inc, 0);
}

TEST(RangeValidatorTest, NoisyHoverSurvivesBaroStepWithoutFalseTerrainStep)
{
	// Normal zero-mean range measurement jitter during a baro pressure step must not rectify
	// into a false STEP or false terrain step confirmation.
	struct HoverCase {
		float baro_step;
		int step_end;
		float range_jitter;
		float k_gate;
	};

	const HoverCase cases[] = {
		{6.f, 300, 0.05f, 1.f},
		{6.f, 110, 0.05f, 1.f},
		{2.f, 300, 0.02f, 0.5f},
		{-6.f, 110, 0.05f, 1.f},
	};

	for (const auto &c : cases) {
		VerticalReference ref;
		RangeValidator val;
		uint64_t t = 1'000'000;
		int blocked = 0;
		int confirmed = 0;

		for (int i = -400; i < 300; ++i) {
			t += 50'000;
			ref.predict(t, 0.f, 0.05f, 0.35f, true, false);
			ref.fuseBaro(t, (i >= 0 && i < c.step_end) ? c.baro_step : 0.f, 3.5f, false, true, false);
			const float d = 2.f + ((i < 0) ? 0.f : (c.range_jitter * ((i % 2) ? 1.f : -1.f)));
			const auto r = val.update(t, d, 0.02f, ref, 0.35f, 0.f, 0.5f, c.k_gate, 1);

			if (i >= 0) {
				EXPECT_TRUE(r.ref_healthy);
				blocked += !r.allow_fusion;
				confirmed += r.step_confirmed;
			}
		}

		EXPECT_EQ(blocked, 0) << "step=" << c.baro_step << " end=" << c.step_end << " kgate=" << c.k_gate;
		EXPECT_EQ(confirmed, 0) << "step=" << c.baro_step << " end=" << c.step_end << " kgate=" << c.k_gate;
	}
}

TEST(RangeValidatorTest, DelayedFreezeAfterBaroPulseAndBiasClimbRejected)
{
	// A baro pulse or persistent pressure step combined with residual accel bias during sustained
	// climb must neither mask a delayed range freeze nor re-allow fusion while still frozen.
	struct PulseCase {
		float bias;
		float pulse;
		int pulse_end;
		bool freeze_range;
		int warmup_s{60};
	};

	const PulseCase cases[] = {
		{0.f, 2.f, 550, true},
		{0.05f, 2.f, 550, true},
		{0.05f, 6.f, 550, true},
		{-0.05f, -2.f, 550, true},
		{0.05f, -6.f, 9999, true},
		{0.f, 2.f, 1000, true},
		{0.f, 6.f, 700, true},
		{0.f, 6.f, 1000, true},
		{0.f, 2.f, 1000, false},
		{0.f, 6.f, 700, false},
		{0.f, 6.f, 1000, false},
		{0.05f, 6.f, 550, true, 10},
		{-0.05f, -6.f, 550, true, 10},
		{0.05f, 6.f, 550, false, 10},
		{-0.05f, -6.f, 550, false, 10},
		{0.05f, 2.f, 550, false},
		{-0.05f, -2.f, 550, false},
	};

	for (const auto &c : cases) {
		VerticalReference ref;
		RangeValidator val;
		uint64_t t = 1'000'000;
		float z = 0.f;
		float v = 0.f;
		float d = 2.f;
		int first_inc = -1;
		int allowed = 0;
		int reallowed_after_inc = 0;
		bool seen_inc = false;

		for (int i = -100 * c.warmup_s; i < 1800; ++i) {
			const float vn = (i < 0) ? 0.f : -fminf(0.8f, static_cast<float>(i + 1) * 0.016f);
			z += 0.5f * (vn + v) * 0.01f;
			t += 10'000;
			ref.predict(t, vn - v + c.bias * 0.01f, 0.01f, 0.35f, true, false);
			v = vn;

			if (((i + 1) % 5) != 0) {
				continue;
			}

			const float pulse = (i >= 0 && i < c.pulse_end) ? c.pulse : 0.f;
			ref.fuseBaro(t, -z + pulse, 3.5f, false, true, false);

			if (!c.freeze_range || (i < 600) || (i >= 1600)) {
				d = 2.f - z;
			}

			const auto r = val.update(t, d, 0.01f + 0.0025f * d * d, ref, 0.35f, 0.f, 0.5f, 1.f, 1);

			if (i < 600) {
				continue;
			}

			const int j = (i + 1) / 5 - 121;
			EXPECT_TRUE(r.ref_healthy);

			// A healthy rangefinder resumes tracking after ten seconds frozen.
			if (i >= 1600) {
				if (i >= 1700) {
					EXPECT_TRUE(r.allow_fusion) << "bias=" << c.bias << " pulse=" << c.pulse;
				}

				continue;
			}

			if (r.allow_fusion) {
				++allowed;

				if (seen_inc) {
					++reallowed_after_inc;
				}
			}

			if (r.state == RangeValidator::State::INCONSISTENT) {
				seen_inc = true;

				if (first_inc < 0) {
					first_inc = j;
				}
			}
		}

		if (c.freeze_range) {
			EXPECT_GE(first_inc, 0) << "bias=" << c.bias << " pulse=" << c.pulse << " end=" << c.pulse_end;
			EXPECT_LT(allowed, 200) << "bias=" << c.bias << " pulse=" << c.pulse << " end=" << c.pulse_end;
			EXPECT_EQ(reallowed_after_inc, 0) << "bias=" << c.bias << " pulse=" << c.pulse << " end=" << c.pulse_end;

		} else {
			EXPECT_EQ(first_inc, -1) << "healthy bias=" << c.bias << " pulse=" << c.pulse;
			EXPECT_EQ(allowed, 200) << "healthy bias=" << c.bias << " pulse=" << c.pulse;
		}
	}
}

TEST(RangeValidatorTest, FrozenClimbCanRecoverAtRestOrOnValidSlope)
{
	for (bool slope : {false, true}) {
		VerticalReference ref;
		RangeValidator val;
		uint64_t t = 1'000'000;
		seedConsistentHover(ref, val, t, 2.f);
		float z = 0.f;
		float v = 0.f;
		bool rejected = false;

		for (int i = 0; i < 300; i++) {
			const float vn = (i < 150 || slope) ? -fminf(1.f, (i + 1) * 0.04f) : fminf(v + 0.04f, 0.f);
			t += kDtUs;
			z += (v + vn) * 0.5f * kDtS;
			ref.predict(t, vn - v, kDtS, kAccNoise, true, false);
			v = vn;
			ref.fuseBaro(t, -z, kBaroNoise, false, true, false);
			ref.fuseGnssVelDown(t, v, 0.1f, kGpsVelNoise);
			const float speed = (slope && i >= 150) ? 4.f : 0.f;
			const auto result = val.update(t, 2.f, 0.02f, ref, kAccNoise, speed, kTerrGrad, kGate, 0);

			if (i < 150) {
				rejected |= result.state == RangeValidator::State::INCONSISTENT;

			} else if (i >= 250) {
				EXPECT_TRUE(result.allow_fusion) << "slope=" << slope;
			}
		}

		EXPECT_TRUE(rejected);
	}
}
