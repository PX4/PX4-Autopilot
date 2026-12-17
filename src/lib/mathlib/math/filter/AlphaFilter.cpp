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

#include "AlphaFilter.hpp"

void AlphaFilterBase::setParameters(float sample_interval_s, float time_constant_s)
{
	const float denominator = time_constant_s + sample_interval_s;

	if (denominator > FLT_EPSILON) {
		_alpha = sample_interval_s / denominator;
	}

	_time_constant = time_constant_s;
}

void AlphaFilterBase::setParameters(uint64_t sample_interval_us, uint64_t time_constant_us)
{
	setParameters(static_cast<float>(sample_interval_us) * 1e-6f,
		      static_cast<float>(time_constant_us) * 1e-6f);
}

bool AlphaFilterBase::setCutoffFreq(float sample_freq, float cutoff_freq)
{
	if ((sample_freq <= 0.f) || (cutoff_freq <= 0.f) || (cutoff_freq >= sample_freq / 2.f)
	    || !isFinite(sample_freq) || !isFinite(cutoff_freq)) {

		// Invalid parameters
		return false;
	}

	setParameters(1.f / sample_freq, 1.f / (M_TWOPI_F * cutoff_freq));
	return true;
}

void AlphaFilterBase::setCutoffFreq(float cutoff_freq)
{
	if (cutoff_freq > FLT_EPSILON) {
		_time_constant = 1.f / (M_TWOPI_F * cutoff_freq);

	} else {
		_time_constant = 0.f;
	}
}

float AlphaFilterBase::getCutoffFreq() const
{
	return (_time_constant > FLT_EPSILON) ? 1.f / (M_TWOPI_F * _time_constant) : INFINITY;
}
