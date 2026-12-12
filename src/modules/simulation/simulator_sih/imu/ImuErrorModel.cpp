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

/**
 * @file ImuErrorModel.cpp
 */

#include "ImuErrorModel.hpp"

#include <mathlib/math/Functions.hpp>
#include <mathlib/math/WhiteGaussianNoise.hpp>

using matrix::Vector3f;

namespace
{

/**
 * 1 - exp(-x) for x >= 0.
 * For small x it uses Taylor series of exp(x) truncated at the third factor
 * to compensate for the loss of precision introduced by `expf`.
 */
float one_minus_exp_neg(float x)
{
	if (x < 1e-2f) {
		return x * (1.f - 0.5f * x * (1.f - x / 3.f));
	}

	return 1.f - expf(-x);
}

} // namespace

void ImuErrorModel::configure(float noise_density, float bias_std, float bias_tau)
{
	_noise_density = math::max(noise_density, 0.f);
	_bias_tau = math::max(bias_tau, 1e-3f);
	bias_std = math::max(bias_std, 0.f);

	// keep the bias at its steady-state distribution
	if (bias_std <= 0.f) {
		_bias.zero();

	} else if (_bias_std <= 0.f) {
		_bias = math::noiseGauss3f(bias_std, bias_std, bias_std);

	} else {
		_bias *= bias_std / _bias_std;
	}

	_bias_std = bias_std;
}

Vector3f ImuErrorModel::sample(float dt)
{
	if (dt <= 0.f) {
		return _bias;
	}

	if (_bias_std > 0.f) {
		// bias += -(1 - phi) * bias + bias_std * sqrt(1 - phi^2) * w, with phi = exp(-dt / tau)
		const float one_minus_phi = one_minus_exp_neg(dt / _bias_tau);
		const float drive_std = _bias_std * sqrtf(one_minus_exp_neg(2.f * dt / _bias_tau));
		_bias += -one_minus_phi * _bias + math::noiseGauss3f(drive_std, drive_std, drive_std);
	}

	// a white noise density integrated over dt: the standard deviation of a sample scales with 1/sqrt(dt)
	const float noise_std = _noise_density / sqrtf(dt);
	return _bias + math::noiseGauss3f(noise_std, noise_std, noise_std);
}
