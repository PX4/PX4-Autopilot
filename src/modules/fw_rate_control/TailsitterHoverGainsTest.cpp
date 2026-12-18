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

#include "TailsitterHoverGains.hpp"
#include <gtest/gtest.h>

using matrix::Vector3f;
using tailsitter_hover::selectGains;

TEST(TailsitterHoverGains, SelectsEachSurfaceAxisIndependently)
{
	const Vector3f fw(0.1f, 0.2f, 0.3f);
	const Vector3f hover = selectGains(fw, true, 0.f, -1.f, 0.f);
	EXPECT_FLOAT_EQ(hover(0), 0.f);
	EXPECT_FLOAT_EQ(hover(1), fw(1));
	EXPECT_FLOAT_EQ(hover(2), fw(2));

	const Vector3f pitch_override = selectGains(fw, true, -1.f, 0.5f, 0.f);
	EXPECT_FLOAT_EQ(pitch_override(0), fw(0));
	EXPECT_FLOAT_EQ(pitch_override(1), 0.5f);
}

TEST(TailsitterHoverGains, PreservesSignedFeedforwardAndInheritsCurrentFixedWingGain)
{
	const Vector3f fw(-2.f, 0.2f, 0.3f);
	const Vector3f hover = selectGains(fw, true, -11.f, -1.f, -10.f);
	EXPECT_FLOAT_EQ(hover(0), fw(0));
	EXPECT_FLOAT_EQ(hover(1), -1.f);
	EXPECT_FLOAT_EQ(selectGains(fw, true, -10.f, 0.f, -10.f)(0), -10.f);
}

TEST(TailsitterHoverGains, IgnoresOverridesOutsideHover)
{
	const Vector3f fw(0.1f, 0.2f, 0.3f);
	const Vector3f selected = selectGains(fw, false, 5.f, 6.f, 0.f);

	for (int i = 0; i < 3; ++i) {
		EXPECT_FLOAT_EQ(selected(i), fw(i));
	}
}
