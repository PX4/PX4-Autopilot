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
 * @file HiwonderEMM.hpp
 *
 * Driver for the Hiwonder 4-channel encoder motor driver over I2C.
 *
 * Product: https://www.hiwonder.com/products/4-channel-encoder-motor-driver
 *
 */

#pragma once

#include <cstdint>
#include <drivers/device/i2c.h>
#include <px4_boardconfig.h>
#include <px4_log.h>
#include <drivers/device/device.h>
#include <lib/mixer_module/mixer_module.hpp>
#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/module.h>
#include <lib/perf/perf_counter.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/i2c.h>
#include <px4_platform_common/sem.hpp>
#include <px4_defines.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/wheel_encoders.h>

using namespace time_literals;

static constexpr uint8_t I2C_ADDR = 0x34;                     // I2C address
static constexpr uint8_t ADC_BAT_ADDR = 0;                    // Voltage address
static constexpr uint8_t MOTOR_TYPE_ADDR = 0x14;              // Set the motor type
static constexpr uint8_t MOTOR_ENCODER_POLARITY_ADDR = 21;    // Set the encoder direction polarity
static constexpr uint8_t MOTOR_FIXED_PWM_ADDR = 31;           // Fixed PWM control, open loop
static constexpr uint8_t MOTOR_FIXED_SPEED_ADDR = 51;         // Fixed speed control, closed loop
static constexpr uint8_t MOTOR_ENCODER_TOTAL_ADDR = 60;       // Total pulse value of 4 encoder motors
static constexpr uint8_t CHANNEL_COUNT = 4;                   // Number of output channels
static constexpr float OUTPUT_STOP = 128.f;                   // Mixer output value that stops a motor
static constexpr float MOTOR_FIXED_PWM_MAX = 100.f;           // Open-loop PWM register accepts [-100, 100]
static constexpr hrt_abstime ENCODER_READ_INTERVAL = 100_ms;  // Period of encoder polling and wheel_encoders publication

class HiwonderEMM : public ModuleBase, public OutputModuleInterface, public device::I2C
{
public:
	static Descriptor desc;

	explicit HiwonderEMM(int bus);
	~HiwonderEMM() override = default;

	// I2C
	int init() override;

	// ModuleBase
	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	// OutputModuleInterface
	bool updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs,
			   unsigned num_control_groups_updated) override;

protected:
	int probe() override;

private:
	enum class OperationMode : int32_t {
		Velocity = 0, // Closed-loop speed control using the encoders
		Effort = 1,   // Open-loop PWM duty cycle
	};

	enum class MotorType : int32_t {
		WithoutEncoder = 0,
		TT = 1,
		N20 = 2,
		JGB37_520 = 3, // All gear ratios of the JGB37-520 share this type
	};

	/**
	 * @brief Create and initialize a driver instance on the given I2C bus.
	 * @return PX4_OK if the EMM was found and the driver is running, PX4_ERROR otherwise.
	 */
	static int start_on_bus(int bus);

	void updateParams() override;

	/**
	 * @brief Write the motor type and encoder polarity from the parameters to the module.
	 * @return OK if both transfers were successful, -errno otherwise.
	 */
	int write_motor_config();

	/**
	 * @brief Write the changed motor config and keep it pending until the write succeeds.
	 *        Only called while disarmed.
	 */
	void apply_pending_motor_config();

	OperationMode operation_mode() const { return static_cast<OperationMode>(_param_hwndr_emm_opmode.get()); }

	MixingOutput _mixing_output {
		"EMM",
		CHANNEL_COUNT,
		*this,
		MixingOutput::SchedulingPolicy::Auto,
		false
	};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	void Run() override;

	/**
	 * @brief Read the input voltage supplied to the motor driver.
	 * @param adc_value [mV] Reference to store the ADC value.
	 * @return OK if the transfer was successful, -errno otherwise.
	 */
	int read_adc(int &adc_value);

	/**
	 * @brief Read the encoder counts for all motors.
	 * @param encoder_counts Array to store the encoder counts for each motor.
	 * @param count Number of encoder counts to read (should be equal to CHANNEL_COUNT).
	 * @return OK if the transfer was successful, -errno otherwise.
	 */
	int read_encoder_counts(int32_t *encoder_counts, const uint8_t count);

	/**
	 * @brief Read the encoders and publish them as wheel_encoders.
	 *        Wheel speed is derived from the count difference since the previous successful read.
	 */
	void publish_wheel_encoders();

	float counts_per_wheel_rev() const
	{
		return math::max(_param_hwndr_emm_gear.get() * static_cast<float>(_param_hwndr_emm_cpr.get()), 1.f);
	}

	/**
	 * @brief Send the motor command for all motors.
	 *        Writes the closed-loop speed or the open-loop PWM register depending on HWNDR_EMM_OPMODE.
	 * @param speed_values Array of signed command values for each motor: 0 is stop, negative is reverse,
	 *                     positive is forward. Speed is in [-128, 127], PWM duty in [-100, 100].
	 * @param count Number of values provided in the array (should be equal to CHANNEL_COUNT).
	 * @return OK if the transfer was successful, -errno otherwise.
	 */
	int set_motor_speed(const int8_t *speed_values, const uint8_t count);

	bool _set_speed_failed{false};
	bool _encoder_read_failed{false};
	bool _motor_config_pending{false}; // Changed motor type or polarity not yet written, applied when disarmed
	bool _motor_config_failed{false};

	uORB::PublicationMulti<wheel_encoders_s> _wheel_encoders_pub{ORB_ID(wheel_encoders)};
	hrt_abstime _last_encoder_poll{0};      // Last read attempt, rate limits polling also when the bus fails
	hrt_abstime _last_encoder_timestamp{0}; // Last successful read, used for the wheel speed derivative
	int32_t _last_encoder_counts[CHANNEL_COUNT] {};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::HWNDR_EMM_OPMODE>) _param_hwndr_emm_opmode,
		(ParamInt<px4::params::HWNDR_EMM_MTYPE>) _param_hwndr_emm_mtype,
		(ParamBool<px4::params::HWNDR_EMM_ENCPOL>) _param_hwndr_emm_encpol,
		(ParamFloat<px4::params::HWNDR_EMM_GEAR>) _param_hwndr_emm_gear,
		(ParamInt<px4::params::HWNDR_EMM_CPR>) _param_hwndr_emm_cpr
	)
};
