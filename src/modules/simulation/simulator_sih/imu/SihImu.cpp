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
 * @file SihImu.cpp
 */

#include "SihImu.hpp"

#include <mathlib/math/WhiteGaussianNoise.hpp>

#include <stdio.h>

using matrix::Vector3f;

namespace
{

uint32_t device_id(uint8_t instance)
{
	static constexpr uint32_t device_ids[SihImu::MAX_INSTANCES] {
		1310988, // DRV_IMU_DEVTYPE_SIM, BUS: 1, ADDR: 1, TYPE: SIMULATION
		1310996, // DRV_IMU_DEVTYPE_SIM, BUS: 2, ADDR: 1, TYPE: SIMULATION
		1311004, // DRV_IMU_DEVTYPE_SIM, BUS: 3, ADDR: 1, TYPE: SIMULATION
	};

	return device_ids[(instance < SihImu::MAX_INSTANCES) ? instance : 0];
}

} // namespace

SihImu::SihImu(uint8_t instance, float temperature) :
	_px4_accel(device_id(instance)),
	_px4_gyro(device_id(instance))
{
	_px4_accel.set_temperature(temperature);
	_px4_gyro.set_temperature(temperature);

#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
	// finding the parameters marks them used, so only the simulated IMUs show theirs
	_accel_error.find_parameters("ACC", instance);
	_gyro_error.find_parameters("GYR", instance);
#endif
}

void SihImu::update_parameters()
{
#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
	_accel_error.update_parameters();
	_gyro_error.update_parameters();
#endif
}

void SihImu::update(hrt_abstime timestamp, float dt, const Vector3f &specific_force_B, const Vector3f &angular_rate_B)
{
#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
	const Vector3f accel = specific_force_B + _accel_error.model.sample(dt);
	const Vector3f gyro = angular_rate_B + _gyro_error.model.sample(dt);
#else
	const Vector3f accel = specific_force_B + math::noiseGauss3f(0.1f, 0.1f, 0.1f);
	const Vector3f gyro = angular_rate_B + math::noiseGauss3f(0.01f, 0.01f, 0.01f);
#endif

	_px4_accel.update(timestamp, accel(0), accel(1), accel(2));
	_px4_gyro.update(timestamp, gyro(0), gyro(1), gyro(2));
}

#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
void SihImu::SensorError::find_parameters(const char *sensor, uint8_t instance)
{
	char name[17]; // parameter names have at most 16 characters

	snprintf(name, sizeof(name), "SIH_%s%u_NOISE", sensor, instance);
	noise = param_find(name);
	snprintf(name, sizeof(name), "SIH_%s%u_B_STD", sensor, instance);
	bias_std = param_find(name);
	snprintf(name, sizeof(name), "SIH_%s%u_B_TAU", sensor, instance);
	bias_tau = param_find(name);
}

void SihImu::SensorError::update_parameters()
{
	float noise_value = 0.f;
	float bias_std_value = 0.f;
	float bias_tau_value = 1.f;
	param_get(noise, &noise_value);
	param_get(bias_std, &bias_std_value);
	param_get(bias_tau, &bias_tau_value);
	model.configure(noise_value, bias_std_value, bias_tau_value);
}
#endif
