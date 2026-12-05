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
 * @file SihImu.hpp
 * A simulated IMU of SIH.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/px4_config.h>

#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
#include "ImuErrorModel.hpp"

#include <parameters/param.h>
#endif

/**
 * Simulated accelerometer and gyroscope of one IMU instance, publishing through PX4Accelerometer and
 * PX4Gyroscope, which also apply the failure injection of the instance.
 *
 * With CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL the measurement errors follow ImuErrorModel, configured by
 * the SIH_ACC<i>_* and SIH_GYR<i>_* parameters of instance i. Otherwise every sample gets a fixed white noise.
 *
 * Constructing an IMU advertises its topics and the sensors module starts a pipeline for every advertised
 * IMU, so only construct the IMUs to simulate.
 */
class SihImu
{
public:
	static constexpr uint8_t MAX_INSTANCES = 3;

	/**
	 * @param instance IMU instance < MAX_INSTANCES, selects the device ID and the parameters
	 * @param temperature reported temperature [deg C]
	 */
	SihImu(uint8_t instance, float temperature);

	/** load the error parameters, required once before the first update() */
	void update_parameters();

	/**
	 * Publish one measurement of the true motion.
	 *
	 * @param timestamp sample time
	 * @param dt time since the previous sample [s]
	 * @param specific_force_B specific force in body frame [m/s^2]
	 * @param angular_rate_B angular rate in body frame, including the Earth rotation [rad/s]
	 */
	void update(hrt_abstime timestamp, float dt, const matrix::Vector3f &specific_force_B,
		    const matrix::Vector3f &angular_rate_B);

private:
	PX4Accelerometer _px4_accel;
	PX4Gyroscope _px4_gyro;

#if defined(CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL)
	/** error model of one sensor and its SIH_<sensor><i>_NOISE, _B_STD and _B_TAU parameters */
	struct SensorError {
		ImuErrorModel model{};
		param_t noise{PARAM_INVALID};
		param_t bias_std{PARAM_INVALID};
		param_t bias_tau{PARAM_INVALID};

		void find_parameters(const char *sensor, uint8_t instance);
		void update_parameters();
	};

	SensorError _accel_error{};
	SensorError _gyro_error{};
#endif
};
