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

#pragma once

#include <arm_const_structs.h>

#if defined(ARM_MATH_MVEI) && !defined(ARM_MATH_AUTOVECTORIZE)
#error "cmsis_dsp::rfftQ15 does not support Helium (MVE) builds yet; initialize cfftInst with arm_cfft_init_q15"
#endif

namespace cmsis_dsp
{

extern const q15_t realCoefAQ15[1024];
extern const q15_t realCoefBQ15[1024];

// Set up a forward Q15 real FFT of 256, 512 or 1024 points with the compact tables, selecting
// the matching complex transform and table stride together. Returns false for any other length.
inline bool rfftQ15(int length, arm_rfft_instance_q15 &rfft)
{
	const arm_cfft_instance_q15 *cfft = nullptr;

	switch (length) {
	case 256:
		cfft = &arm_cfft_sR_q15_len128;
		break;

	case 512:
		cfft = &arm_cfft_sR_q15_len256;
		break;

	case 1024:
		cfft = &arm_cfft_sR_q15_len512;
		break;

	default:
		return false;
	}

	// Named fields keep this independent of the struct's layout across CMSIS-DSP versions.
	rfft = {};
	rfft.fftLenReal = 2U * cfft->fftLen;
	rfft.ifftFlagR = 0;
	rfft.bitReverseFlagR = 1;
	rfft.twidCoefRModifier = 1024U / rfft.fftLenReal;
	rfft.pTwiddleAReal = realCoefAQ15;
	rfft.pTwiddleBReal = realCoefBQ15;
	rfft.pCfft = cfft;
	return true;
}

} // namespace cmsis_dsp
