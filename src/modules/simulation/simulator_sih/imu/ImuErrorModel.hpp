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
 * @file ImuErrorModel.hpp
 * Sample-time independent error model of a 3-axis inertial sensor.
 */

#pragma once

#include <matrix/matrix/math.hpp>

/**
 * Sensor error made of white noise and a drifting bias, independent on each axis.
 *
 * The white noise is given as a density, so its power spectral density is the same at any sample rate.
 * The bias is a first-order Gauss-Markov process propagated with the exact solution of the continuous
 * process, so its steady-state standard deviation and correlation time hold for any, even irregular, dt.
 */
class ImuErrorModel
{
public:
	/**
	 * Set the error parameters. A changed bias standard deviation rescales the current bias,
	 * or draws it from the steady-state distribution when the bias was disabled.
	 *
	 * @param noise_density white noise density [unit/sqrt(Hz)], 0 disables the noise
	 * @param bias_std steady-state standard deviation of the bias [unit], 0 disables the bias
	 * @param bias_tau correlation time of the bias [s]
	 */
	void configure(float noise_density, float bias_std, float bias_tau);

	/**
	 * Propagate the bias by dt and draw the error of one sample.
	 *
	 * @param dt time since the previous sample [s]
	 * @return bias plus white noise [unit]
	 */
	matrix::Vector3f sample(float dt);

	const matrix::Vector3f &bias() const { return _bias; }

private:
	float _noise_density{0.f};
	float _bias_std{0.f}; // the standard deviation _bias is currently scaled to
	float _bias_tau{1.f};
	matrix::Vector3f _bias{};
};
