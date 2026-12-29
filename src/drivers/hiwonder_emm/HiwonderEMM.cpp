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

#include "HiwonderEMM.hpp"

ModuleBase::Descriptor HiwonderEMM::desc{
	HiwonderEMM::task_spawn,
	HiwonderEMM::custom_command,
	HiwonderEMM::print_usage,
};

HiwonderEMM::HiwonderEMM(int bus) :
	OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default), I2C(DRV_MOTOR_DEVTYPE_HIWONDER_EMM,
			MODULE_NAME, bus, I2C_ADDR, 400000)
{
	_mixing_output.setAllMinValues(0);
	_mixing_output.setAllMaxValues(255);
}

int HiwonderEMM::init()
{
	int ret = I2C::init();

	if (ret != PX4_OK) {
		DEVICE_DEBUG("I2C init failed on bus %d. Error: %d", get_device_bus(), ret);
		return ret;
	}

	ret = write_motor_config();

	if (ret != PX4_OK) {
		PX4_ERR("Failed to write motor config. Error: %d", ret);
		return ret;
	}

	this->ChangeWorkQueue(px4::device_bus_to_wq(this->get_device_id()));

	PX4_INFO("Hiwonder EMM running on I2C bus %d address 0x%.2x", this->get_device_bus(), this->get_device_address());

	ScheduleNow();

	return PX4_OK;
}

int HiwonderEMM::write_motor_config()
{
	const int32_t motor_type = math::constrain(_param_hwndr_emm_mtype.get(),
				   static_cast<int32_t>(MotorType::WithoutEncoder), static_cast<int32_t>(MotorType::JGB37_520));

	const uint8_t set_motor_type[2] = {MOTOR_TYPE_ADDR, static_cast<uint8_t>(motor_type)};
	int ret = transfer(set_motor_type, sizeof(set_motor_type), nullptr, 0);

	if (ret != PX4_OK) {
		DEVICE_DEBUG("Failed to set motor type. Error: %d", ret);
		return ret;
	}

	const uint8_t set_encoder_polarity[2] = {MOTOR_ENCODER_POLARITY_ADDR, _param_hwndr_emm_encpol.get() ? uint8_t{1} : uint8_t{0}};
	ret = transfer(set_encoder_polarity, sizeof(set_encoder_polarity), nullptr, 0);

	if (ret != PX4_OK) {
		DEVICE_DEBUG("Failed to set encoder polarity. Error: %d", ret);
		return ret;
	}

	return PX4_OK;
}

void HiwonderEMM::apply_pending_motor_config()
{
	const int ret = write_motor_config();
	_motor_config_pending = (ret != PX4_OK);

	if (ret != PX4_OK && !_motor_config_failed) {
		PX4_ERR("Failed to apply motor config, retrying. Error: %d", ret);
	}

	_motor_config_failed = (ret != PX4_OK);
}

void HiwonderEMM::updateParams()
{
	const int32_t motor_type_prev = _param_hwndr_emm_mtype.get();
	const bool encoder_polarity_prev = _param_hwndr_emm_encpol.get();

	ModuleParams::updateParams();

	if (motor_type_prev != _param_hwndr_emm_mtype.get() || encoder_polarity_prev != _param_hwndr_emm_encpol.get()) {
		_motor_config_pending = true;
	}
}

bool HiwonderEMM::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs,
				unsigned num_control_groups_updated)
{
	// The open-loop PWM register takes a duty cycle in [-100, 100] instead of a speed in [-128, 127]
	const float scale = (operation_mode() == OperationMode::Effort) ? (MOTOR_FIXED_PWM_MAX / OUTPUT_STOP) : 1.f;
	int8_t speed_values[CHANNEL_COUNT] {};

	for (unsigned i = 0; i < num_outputs && i < CHANNEL_COUNT; i++) {
		speed_values[i] = static_cast<int8_t>((outputs[i] - OUTPUT_STOP) * scale);
	}

	set_motor_speed(speed_values, CHANNEL_COUNT);

	return true;
}

void HiwonderEMM::Run()
{
	if (should_exit()) {
		ScheduleClear();
		_mixing_output.unregister();
		exit_and_cleanup(desc);
		return;
	}

	_mixing_output.update();

	if (_parameter_update_sub.updated()) {
		parameter_update_s pu;
		_parameter_update_sub.copy(&pu);
		updateParams();
	}

	if (hrt_elapsed_time(&_last_encoder_poll) >= ENCODER_READ_INTERVAL) {
		_last_encoder_poll = hrt_absolute_time();

		// Changing the encoder polarity under closed-loop control inverts the speed feedback
		if (_motor_config_pending && !_mixing_output.armed().armed) {
			apply_pending_motor_config();
		}

		publish_wheel_encoders();
	}

	_mixing_output.updateSubscriptions(false);
}

int HiwonderEMM::probe()
{
	int ret = I2C::probe();

	if (ret != PX4_OK) {
		DEVICE_DEBUG("I2C probe failed on bus %d. Error: %d", get_device_bus(), ret);
		return ret;
	}

	int adc_value{0};
	ret = read_adc(adc_value);

	if (ret != PX4_OK) {
		DEVICE_DEBUG("No Hiwonder EMM found on bus %d. Error: %d", get_device_bus(), ret);
		return ret;
	}

	return PX4_OK;
}

int HiwonderEMM::read_adc(int &adc_value)
{
	const uint8_t cmd = ADC_BAT_ADDR;
	uint8_t buf[2] = {};
	const int ret = transfer(&cmd, sizeof(cmd), buf, sizeof(buf));

	if (ret != PX4_OK) {
		DEVICE_DEBUG("Failed to read ADC. Error: %d", ret);
		adc_value = 0;
		return ret;
	}

	adc_value = buf[0] | (buf[1] << 8);
	return ret;
}

int HiwonderEMM::read_encoder_counts(int32_t *encoder_counts, const uint8_t count)
{
	const uint8_t cmd = MOTOR_ENCODER_TOTAL_ADDR;
	uint8_t buf[CHANNEL_COUNT * sizeof(int32_t)]; // Each encoder count is a little-endian 32-bit integer
	const int ret = transfer(&cmd, sizeof(cmd), buf, sizeof(buf));

	if (ret != PX4_OK) {
		DEVICE_DEBUG("Failed to read encoder counts. Error: %d", ret);
		return ret;
	}

	for (unsigned i = 0; i < count && i < CHANNEL_COUNT; i++) {
		const uint8_t *b = &buf[i * sizeof(int32_t)];
		encoder_counts[i] = static_cast<int32_t>(static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8)
				    | (static_cast<uint32_t>(b[2]) << 16) | (static_cast<uint32_t>(b[3]) << 24));
	}

	return ret;
}

void HiwonderEMM::publish_wheel_encoders()
{
	int32_t encoder_counts[CHANNEL_COUNT] {};
	const int ret = read_encoder_counts(encoder_counts, CHANNEL_COUNT);

	if (ret != PX4_OK) {
		if (!_encoder_read_failed) {
			PX4_ERR("Failed to read encoder counts. Error: %d", ret);
			_encoder_read_failed = true;
		}

		return;

	} else if (_encoder_read_failed) {
		PX4_INFO("Encoder read recovered");
		_encoder_read_failed = false;
	}

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (_last_encoder_timestamp > 0) ? static_cast<float>(now - _last_encoder_timestamp) * 1e-6f : 0.f;
	const float counts_per_rev = counts_per_wheel_rev();
	const float rad_per_count = M_TWOPI_F / counts_per_rev;

	wheel_encoders_s wheel_encoders{};
	wheel_encoders.timestamp = now;

	for (unsigned i = 0; i < CHANNEL_COUNT; i++) {
		// Unused channels keep counts_per_rev = 0
		if (_mixing_output.isFunctionSet(i)) {
			wheel_encoders.counts_per_rev[i] = static_cast<uint32_t>(lroundf(counts_per_rev));
			wheel_encoders.encoder_counts[i] = encoder_counts[i];
			wheel_encoders.wheel_angle[i] = static_cast<float>(encoder_counts[i]) * rad_per_count;

			if (dt > 0.f) {
				wheel_encoders.wheel_speed[i] = static_cast<float>(encoder_counts[i] - _last_encoder_counts[i]) * rad_per_count / dt;
			}
		}

		_last_encoder_counts[i] = encoder_counts[i];
	}

	_last_encoder_timestamp = now;
	_wheel_encoders_pub.publish(wheel_encoders);
}

int HiwonderEMM::set_motor_speed(const int8_t *speed_values, const uint8_t count)
{
	uint8_t cmd[1 + CHANNEL_COUNT] {};
	cmd[0] = (operation_mode() == OperationMode::Effort) ? MOTOR_FIXED_PWM_ADDR : MOTOR_FIXED_SPEED_ADDR;

	for (unsigned int i = 0; i < count && i < CHANNEL_COUNT; i++) {
		cmd[i + 1] = speed_values[i];
	}

	const int ret = transfer(cmd, sizeof(cmd), nullptr, 0);

	if (ret != PX4_OK) {
		if (!_set_speed_failed) {
			PX4_ERR("Failed to set motor speed. Error: %d", ret);
			_set_speed_failed = true;
		}

	} else if (_set_speed_failed) {
		PX4_INFO("Motor speed write recovered");
		_set_speed_failed = false;
	}

	return ret;
}

int HiwonderEMM::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

I2C driver for the Hiwonder 4-Channel Encoder Motor Module (EMM), a small motor controller that drives up to
four brushed DC motors with on-board encoder feedback. By default the driver probes every external I2C bus
of the board (at the fixed address 0x34) and uses the first bus on which the EMM responds. Use `-b` to pin a
specific bus.

The encoder counts of the four channels are published as `wheel_encoders` at 10 Hz; set `HWNDR_EMM_GEAR` and
`HWNDR_EMM_CPR` to the motor's gearbox ratio and encoder resolution so counts convert to wheel rotation.

To use this driver, the board configuration must include `CONFIG_DRIVERS_HIWONDER_EMM=y` so the driver is
compiled into the firmware. At runtime, the driver is enabled by setting the `HIWONDER_EMM_EN` parameter to
`1` and reboot. It is then started automatically by the rover startup script (`rc.rover`) for ackermann, differential,
and mecanum rover airframes.

The command to start this driver manually is: `$ hiwonder_emm start`
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hiwonder_emm", "driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start the task");
	PRINT_MODULE_USAGE_PARAM_INT('b', -1, 1, 255, "I2C bus (default: scan all external buses)", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

int HiwonderEMM::print_status()
{
	int ret =  ModuleBase::print_status();
	PX4_INFO("HiwonderEMM @I2C Bus %d, address 0x%.2x",
		 this->get_device_bus(),
		 this->get_device_address());
	PX4_INFO("encoder counts: %" PRId32 " %" PRId32 " %" PRId32 " %" PRId32 " (%.1f counts per wheel revolution)",
		 _last_encoder_counts[0], _last_encoder_counts[1], _last_encoder_counts[2], _last_encoder_counts[3],
		 static_cast<double>(counts_per_wheel_rev()));

	return ret;
}

int HiwonderEMM::custom_command(int argc, char **argv)
{
	return PX4_OK;
}

int HiwonderEMM::task_spawn(int argc, char **argv)
{
	int bus = -1;

	int ch;
	int myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "b:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'b':
			bus = atoi(myoptarg);
			break;

		default:
			print_usage("unrecognized flag");
			return PX4_ERROR;
		}
	}

	if (bus != -1) {
		if (start_on_bus(bus) == PX4_OK) {
			return PX4_OK;
		}

		PX4_ERR("no Hiwonder EMM found on I2C bus %d", bus);
		return PX4_ERROR;
	}

	// No bus given: probe the board's external I2C buses in order and use the first that responds.
	I2CBusIterator iterator(I2CBusIterator::FilterType::ExternalBus);

	while (iterator.next()) {
		if (start_on_bus(iterator.bus().bus) == PX4_OK) {
			return PX4_OK;
		}
	}

	PX4_ERR("no Hiwonder EMM found on any external I2C bus");
	return PX4_ERROR;
}

int HiwonderEMM::start_on_bus(int bus)
{
	auto *instance = new HiwonderEMM(bus);

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;

	if (instance->init() == PX4_OK) {
		return PX4_OK;
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

extern "C" __EXPORT int hiwonder_emm_main(int argc, char *argv[])
{
	return ModuleBase::main(HiwonderEMM::desc, argc, argv);
}
