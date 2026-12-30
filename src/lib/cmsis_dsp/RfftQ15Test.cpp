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
#include "RfftQ15.hpp"

TEST(RfftQ15, MatchesFullArmTables)
{
	const struct {
		uint32_t length;
		const arm_cfft_instance_q15 *cfft;
	} cases[] {
		{256, &arm_cfft_sR_q15_len128},
		{512, &arm_cfft_sR_q15_len256},
		{1024, &arm_cfft_sR_q15_len512},
	};

	for (const auto &test : cases) {
		SCOPED_TRACE(test.length);
		arm_rfft_instance_q15 compact;
		ASSERT_TRUE(cmsis_dsp::rfftQ15(test.length, compact));
		const uint32_t length = test.length;
		const arm_rfft_instance_q15 full{length, 0, 1, 8192U / length, realCoefAQ15, realCoefBQ15, test.cfft};
		ASSERT_EQ(compact.fftLenReal, length);

		alignas(4) q15_t input[1024], reference_input[1024];
		alignas(4) q15_t output[2048], expected[2048];
		uint32_t random = 1;

		for (uint32_t i = 0; i < length; ++i) {
			random = 1664525U * random + 1013904223U;
			input[i] = reference_input[i] = static_cast<int>(random >> 17) - 16384;
		}

		arm_rfft_q15(&full, reference_input, expected);
		arm_rfft_q15(&compact, input, output);

		for (uint32_t i = 0; i < 2 * length; ++i) {
			ASSERT_EQ(output[i], expected[i]) << i;
		}
	}
}

TEST(RfftQ15, RejectsUnsupportedLengths)
{
	for (const int length : {-256, 0, 128, 255, 2048, 4096}) {
		SCOPED_TRACE(length);
		arm_rfft_instance_q15 rfft{};
		EXPECT_FALSE(cmsis_dsp::rfftQ15(length, rfft));
	}
}
