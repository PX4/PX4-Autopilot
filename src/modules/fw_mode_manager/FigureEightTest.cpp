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

#include "figure_eight/FigureEight.hpp"

using namespace matrix;

static Vector2f unitVector(float angle)
{
	return Vector2f{cosf(angle), sinf(angle)};
}

TEST(FigureEightTest, CurveIsHippopede)
{
	for (float angle = 0.f; angle < 2.f * M_PI_F; angle += 0.1f) {
		const Vector2f p = FigureEight::evaluateCurve(unitVector(angle), 1.f).position;
		const float r_sq = p.norm_squared();
		// (x^2 + y^2)^2 = 3x^2 - y^2 scaled to unit major radius
		EXPECT_NEAR(r_sq * r_sq, p(0) * p(0) - p(1) * p(1) / 3.f, 1e-6f) << angle;
	}
}

TEST(FigureEightTest, DerivativesMatchFiniteDifferences)
{
	const float h = 1e-2f;

	for (float angle = 0.f; angle < 2.f * M_PI_F; angle += 0.1f) {
		for (float lateral_sign : {1.f, -1.f}) {
			const FigureEight::CurvePoint p = FigureEight::evaluateCurve(unitVector(angle), lateral_sign);
			const FigureEight::CurvePoint p_minus = FigureEight::evaluateCurve(unitVector(angle - h), lateral_sign);
			const FigureEight::CurvePoint p_plus = FigureEight::evaluateCurve(unitVector(angle + h), lateral_sign);

			const Vector2f first = (p_plus.position - p_minus.position) / (2.f * h);
			const Vector2f second = (p_plus.first_derivative - p_minus.first_derivative) / (2.f * h);
			EXPECT_LT((first - p.first_derivative).norm(), 1e-3f) << angle;
			EXPECT_LT((second - p.second_derivative).norm(), 1e-3f) << angle;
		}
	}
}

TEST(FigureEightTest, Curvature)
{
	const float tip_curvature = 1.f / FigureEight::TIP_RADIUS_RATIO;

	// lobe on the positive major axis is clockwise, the other one counter-clockwise
	EXPECT_NEAR(FigureEight::evaluateCurve(unitVector(0.f), 1.f).curvature(), tip_curvature, 1e-5f);
	EXPECT_NEAR(FigureEight::evaluateCurve(unitVector(M_PI_F), 1.f).curvature(), -tip_curvature, 1e-5f);
	EXPECT_NEAR(FigureEight::evaluateCurve(unitVector(0.f), -1.f).curvature(), -tip_curvature, 1e-5f);

	// straight through the crossing
	EXPECT_NEAR(FigureEight::evaluateCurve(unitVector(M_PI_F / 2.f), 1.f).curvature(), 0.f, 1e-5f);

	// tips are the tightest turns
	for (float angle = 0.f; angle < 2.f * M_PI_F; angle += 0.01f) {
		EXPECT_LE(fabsf(FigureEight::evaluateCurve(unitVector(angle), 1.f).curvature()), tip_curvature + 1e-5f);
	}
}
