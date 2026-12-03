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

#include "RelativeTimestamp.hpp"

using namespace ekf2_relative_timestamp;

// Recorded logs hold these values, so the encoding cannot change
TEST(Ekf2RelativeTimestamp, encodesDifferenceOfTruncatedTimestamps)
{
	EXPECT_EQ(encode(12345678, 12349020), -34);
	EXPECT_EQ(encode(12349020, 12345678), 34);

	EXPECT_EQ(encode(1099, 1000), 0);
	EXPECT_EQ(encode(1000, 1099), 0);
	EXPECT_EQ(encode(1100, 1099), 1);
	EXPECT_EQ(encode(1099, 1100), -1);
}

TEST(Ekf2RelativeTimestamp, latestSampleTimestampIsLastOneWithTheSameEncoding)
{
	static constexpr uint64_t kReferenceTimestampUs = 5000000;
	static constexpr int64_t kSampleOffsetsUs[] {-3000000, -4500, -100, 0, 100, 2500, 3000000};

	for (uint64_t reference_remainder_us = 0; reference_remainder_us < kResolutionUs; reference_remainder_us++) {
		const uint64_t reference_timestamp_us = kReferenceTimestampUs + reference_remainder_us;

		for (uint64_t sample_remainder_us = 0; sample_remainder_us < kResolutionUs; sample_remainder_us++) {
			for (const int64_t sample_offset_us : kSampleOffsetsUs) {
				const uint64_t sample_timestamp_us = kReferenceTimestampUs + sample_offset_us + sample_remainder_us;

				const int16_t timestamp_rel = encode(sample_timestamp_us, reference_timestamp_us);
				const uint64_t latest_timestamp_us = latestSampleTimestamp(reference_timestamp_us, timestamp_rel);

				ASSERT_GE(latest_timestamp_us, sample_timestamp_us);
				ASSERT_LT(latest_timestamp_us - sample_timestamp_us, kResolutionUs);
				ASSERT_EQ(encode(latest_timestamp_us, reference_timestamp_us), timestamp_rel);
				ASSERT_EQ(encode(latest_timestamp_us + 1, reference_timestamp_us), timestamp_rel + 1);
			}
		}
	}
}
