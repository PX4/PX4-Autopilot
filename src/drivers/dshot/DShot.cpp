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

#include "DShot.h"
#include <px4_arch/io_timer.h>
#include <px4_platform_common/sem.hpp>

ModuleBase::Descriptor DShot::desc{task_spawn, custom_command, print_usage};

char DShot::_serial_port_path[20] {};
bool DShot::_telemetry_swap_rxtx{false};
px4::atomic_bool DShot::_request_telemetry_init{false};

DShot::DShot() :
	OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default)
{
	_mixing_output.setAllDisarmedValues(DSHOT_DISARM_VALUE);
	_mixing_output.setAllMinValues(DSHOT_MIN_THROTTLE);
	_mixing_output.setAllMaxValues(DSHOT_MAX_THROTTLE);

	// Avoid using the PWM failsafe params
	_mixing_output.setAllFailsafeValues(UINT16_MAX);

	// Advertise early to ensure we beat uavcan
	_esc_status_pub.advertise();
}

DShot::~DShot()
{
	// make sure outputs are off
	up_dshot_arm(false);

	// release the pins for other users (e.g. the ESC configuration UART); a motor output that
	// up_dshot_init() could not claim belongs to another driver
	for (unsigned i = 0; i < 32; i++) {
		if (_claimed_mask & (1u << i)) {
			io_timer_unallocate_channel(i);
		}
	}

	perf_free(_cycle_perf);
	perf_free(_bdshot_recv_perf);
	perf_free(_bdshot_error_perf);
	perf_free(_serial_telem_success_perf);
	perf_free(_serial_telem_error_perf);
	perf_free(_serial_telem_timeout_perf);
	perf_free(_serial_telem_allsampled_perf);
}

int DShot::init()
{
	_buzzer.init();
	update_params();

	if (initialize_dshot()) {
		ScheduleNow();
		return PX4_OK;
	}

	return PX4_ERROR;
}

void DShot::Run()
{
	if (should_exit()) {
		ScheduleClear();
		_mixing_output.unregister();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_cycle_perf);

	_mixing_output.update();

	bool serial_updated = process_serial_telemetry();
	bool bdshot_updated = process_bdshot_telemetry();

	_telemetry.publishSettings();

	if (serial_updated || bdshot_updated) {
		_esc_status.timestamp = hrt_absolute_time();
		_esc_status.esc_count = _motor_count;
		_esc_status.counter++;
		_esc_status_pub.publish(_esc_status);
	}

	if (_parameter_update_sub.updated()) {
		update_params();
	}

	// Telemetry init hook, retried until the motor mask is known
	if (_request_telemetry_init.load() && init_telemetry(_serial_port_path, _telemetry_swap_rxtx)) {
		_request_telemetry_init.store(false);
	}

	handle_vehicle_commands();

	// check at end of cycle (updateSubscriptions() can potentially change to a different WorkQueue thread)
	_mixing_output.updateSubscriptions(true);

	perf_end(_cycle_perf);
}

bool DShot::updateOutputs(float *outputs, unsigned num_outputs, unsigned num_control_groups_updated)
{
	if (!_hardware_initialized || !_motor_count) {
		return false;
	}

	uint16_t hw_outputs[MAX_ACTUATORS] = {};

	for (unsigned i = 0; i < num_outputs; i++) {
		hw_outputs[i] = static_cast<uint16_t>(lroundf(outputs[i]));
	}

	const uint16_t raw_armed_mask = esc_armed_mask(hw_outputs, num_outputs);
	const bool raw_armed = raw_armed_mask != 0;

	_buzzer.update(raw_armed, hrt_absolute_time());

	const bool holding_for_arm_beep = raw_armed && _buzzer.isArmDelayActive();

	if (holding_for_arm_beep) {
		for (unsigned i = 0; i < num_outputs; i++) {
			hw_outputs[i] = DSHOT_DISARM_VALUE;
		}
	}

	const bool armed = raw_armed && !holding_for_arm_beep;
	_esc_status.esc_armed_flags = armed ? raw_armed_mask : 0;

	if (!_armed_prev && armed) {
		restart_interrupted_command();
	}

	if (_armed_prev && !armed) {
		_outputs_stopped_time = hrt_absolute_time();
		_waiting_for_motor_stop = true;

		// Bluejay drops EDT when the motor stops, so it has to be re-enabled after every flight.
		for (int i = 0; i < DSHOT_MAX_MOTORS; i++) {
			clear_edt_confirmation(i);
		}
	}

	_armed_prev = armed;

	// Latched, so telemetry flickering afterwards cannot split a command's frames with motor stops
	if (_waiting_for_motor_stop && motors_stopped()) {
		_waiting_for_motor_stop = false;
	}

	const bool commands_allowed = !armed && !_waiting_for_motor_stop;

	if (commands_allowed && _telemetry.telemetryResponseFinished() && _current_command.finished()
	    && _telemetry.commandResponseFinished() && hrt_absolute_time() >= _command_hold_until) {
		select_next_command();
	}

	if (commands_allowed && !_current_command.finished()) {
		update_motor_commands(num_outputs);

	} else {
		update_motor_outputs(hw_outputs, num_outputs);
	}

	up_dshot_trigger();

	return true;
}

// Runs with the motors stopped and nothing on the wire: the previous command has gone out in full and no
// telemetry or command response is pending.
void DShot::select_next_command()
{
	// An EEPROM write is expanded one setting at a time as the queue drains, so nothing lands between its frames
	// and its save goes out only after the last setting.
	if (_command_queue.empty()) {
		queue_eeprom_write();
	}

	// With nothing requested, bring the ESCs up: enable EDT first, then read the settings
	if (_command_queue.empty() && _eeprom_write_next < 0 && !queue_edt_request()) {
		queue_settings_request();
	}

	if (_command_queue.pop(_current_command)) {
		_current_command_repetitions = _current_command.num_repetitions;

	} else if (_eeprom_write_next < 0) {
		uint16_t buzzer_cmd = 0;
		uint16_t buzzer_mask = 0;
		int buzzer_reps = 0;

		if (_buzzer.nextCommand(_motor_mask, hrt_absolute_time(), buzzer_cmd, buzzer_mask, buzzer_reps)) {
			_current_command.command = buzzer_cmd;
			_current_command.motor_mask = buzzer_mask;
			_current_command.num_repetitions = buzzer_reps;
			_current_command_repetitions = buzzer_reps;
		}
	}
}

bool DShot::queue_eeprom_write()
{
	if (_eeprom_write_next < 0) {
		if (!_esc_eeprom_write_sub.updated()) {
			return false;
		}

		const unsigned last_generation = _esc_eeprom_write_sub.get_last_generation();
		_esc_eeprom_write_sub.copy(&_eeprom_write);

		if (_esc_eeprom_write_sub.get_last_generation() != last_generation + 1) {
			PX4_ERR("esc_eeprom_write lost, generation %u -> %u", last_generation, _esc_eeprom_write_sub.get_last_generation());
		}

		// A command for a motor without an output is never sent and would never finish
		_eeprom_write_motor_mask = _motor_mask;

		if (_eeprom_write.index != 255) {
			_eeprom_write_motor_mask = _eeprom_write.index < DSHOT_MAX_MOTORS ? (_motor_mask & (1u << _eeprom_write.index)) : 0;
		}

		if (_eeprom_write_motor_mask == 0) {
			PX4_ERR("esc_eeprom_write: invalid index %u", _eeprom_write.index);
			return false;
		}

		if ((_eeprom_write.write_mask[0] | _eeprom_write.write_mask[1]) == 0) {
			PX4_ERR("esc_eeprom_write: no settings selected");
			return false;
		}

		PX4_DEBUG("ESC%u: starting programming", _eeprom_write.index + 1);
		_eeprom_write_next = 0;
	}

	// Each setting is written as enter, address, value and exit frames
	const int length = math::min((int)_eeprom_write.length, (int)sizeof(_eeprom_write.data));

	while (_eeprom_write_next < length) {
		const int index = _eeprom_write_next++;

		if (_eeprom_write.write_mask[index / 32] & (1u << (index % 32))) {
			PX4_DEBUG("ESC%u: writing setting %d = %u", _eeprom_write.index + 1, index, _eeprom_write.data[index]);
			queue_command(DSHOT_CMD_ENTER_PROGRAMMING_MODE, _eeprom_write_motor_mask, 6, true);
			queue_command(index, _eeprom_write_motor_mask, 1, true);
			queue_command(_eeprom_write.data[index], _eeprom_write_motor_mask, 1, true);
			queue_command(DSHOT_CMD_EXIT_PROGRAMMING_MODE, _eeprom_write_motor_mask, 1, true);
			_eeprom_write_setting = index;
			return true;
		}
	}

	PX4_DEBUG("ESC%u: all settings written, saving", _eeprom_write.index + 1);
	DShotCommand save{};
	save.command = DSHOT_CMD_SAVE_SETTINGS;
	save.motor_mask = _eeprom_write_motor_mask;
	save.num_repetitions = 6;
	save.saves_settings = true;
	_command_queue.push(save);
	_eeprom_write_next = -1;
	return true;
}

// One EDT enable for the first bidirectional motor that needs it and can take it
bool DShot::queue_edt_request()
{
	if (!_bdshot_edt_enabled) {
		return false;
	}

	// Motor-order masks
	const uint16_t motors_to_request = _bdshot_motor_mask & _bdshot_telem_online_mask & ~_bdshot_edt_confirmed_mask;
	const hrt_abstime now = hrt_absolute_time();

	for (int motor_index = 0; motor_index < DSHOT_MAX_MOTORS; motor_index++) {
		if (!(motors_to_request & (1 << motor_index))) {
			continue;
		}

		// The ESC only takes commands once it has seen zero throttle for a while (AM32: one second plus
		// its arming tune), so hold off after it comes online and space the retries.
		if (_bdshot_telem_online_timestamps[motor_index] == 0
		    || (now - _bdshot_telem_online_timestamps[motor_index]) < 1_s
		    || (now - _bdshot_edt_last_request[motor_index]) < BDSHOT_EDT_RETRY_INTERVAL) {
			continue;
		}

		if (_bdshot_edt_attempts[motor_index] >= BDSHOT_EDT_MAX_ATTEMPTS) {
			// Warn once, a retry interval after the last attempt went unanswered
			if (_bdshot_edt_attempts[motor_index] == BDSHOT_EDT_MAX_ATTEMPTS) {
				PX4_WARN("ESC%d: no EDT frames after %d enable requests", motor_index + 1, BDSHOT_EDT_MAX_ATTEMPTS);
				_bdshot_edt_attempts[motor_index]++;
			}

			continue;
		}

		queue_command(DSHOT_EXTENDED_TELEMETRY_ENABLE, 1 << motor_index, 10);
		_bdshot_edt_attempts[motor_index]++;
		_bdshot_edt_last_request[motor_index] = now;
		PX4_DEBUG("ESC%d: requesting EDT (attempt %d)", motor_index + 1, _bdshot_edt_attempts[motor_index]);
		return true;
	}

	return false;
}

// One settings read, with the vehicle disarmed so the response can hold the telemetry wire
bool DShot::queue_settings_request()
{
	if (_esc_type == 0 || !_serial_telemetry_enabled || _mixing_output.armed().armed
	    || hrt_absolute_time() < _serial_telem_delay_until) {
		return false;
	}

	const int motor_index = _telemetry.getSettingsRequest(_motor_mask & _serial_telem_online_mask);

	if (motor_index < 0) {
		return false;
	}

	DShotCommand read{};
	read.command = DSHOT_CMD_ESC_INFO;
	read.motor_mask = 1 << motor_index;
	read.num_repetitions = 6;
	read.expect_response = true;
	_command_queue.push(read);
	PX4_DEBUG("ESC%d: requesting settings", motor_index + 1);
	return true;
}

void DShot::queue_command(uint16_t command, uint16_t motor_mask, uint8_t num_repetitions, bool programming)
{
	DShotCommand queued{};
	queued.command = command;
	queued.motor_mask = motor_mask;
	queued.num_repetitions = num_repetitions;
	queued.programming = programming;
	_command_queue.push(queued);
}

// Throttle frames between a command's repetitions restart the ESC's count, and take an ESC out of programming mode
// before the rest of a setting arrives. Send the interrupted command again in full, and an interrupted setting again
// from its enter frame.
void DShot::restart_interrupted_command()
{
	DShotCommand next{};
	const bool next_continues_setting = _command_queue.front(next) && next.programming
					    && next.command != DSHOT_CMD_ENTER_PROGRAMMING_MODE;

	if ((!_current_command.finished() && _current_command.programming) || next_continues_setting) {
		_current_command = {};

		while (_command_queue.front(next) && next.programming && next.command != DSHOT_CMD_ENTER_PROGRAMMING_MODE) {
			_command_queue.pop(next);
		}

		_eeprom_write_next = _eeprom_write_setting;

	} else if (!_current_command.finished()) {
		if (_current_command.command >= DSHOT_CMD_BEEP1 && _current_command.command <= DSHOT_CMD_BEEP5) {
			_current_command = {};

		} else {
			_current_command.num_repetitions = _current_command_repetitions;
		}
	}
}

void DShot::update_motor_outputs(uint16_t outputs[MAX_ACTUATORS], int num_outputs)
{
	for (int i = 0; i < num_outputs; i++) {
		int motor_index = motor_index_from_output(i);

		if (motor_index < 0) {
			up_dshot_motor_command(i, DSHOT_CMD_MOTOR_STOP, false);
			continue;
		}

		bool set_telemetry_bit = (_telemetry_motor_index == motor_index
					  && _serial_telemetry_enabled
					  && _telemetry.telemetryResponseFinished()
					  && _telemetry.commandResponseFinished()
					  && hrt_absolute_time() > _serial_telem_delay_until);

		if (set_telemetry_bit) {
			_telemetry.startTelemetryRequest();
		}

		if (outputs[i] == DSHOT_DISARM_VALUE) {
			up_dshot_motor_command(i, DSHOT_CMD_MOTOR_STOP, set_telemetry_bit);

		} else {
			uint16_t output = calculate_output_value(outputs[i], i);

			// 3D deadzone: send motor stop to avoid MIN_throttle offset in up_dshot_motor_data_set
			if (output == DSHOT_DISARM_VALUE) {
				up_dshot_motor_command(i, DSHOT_CMD_MOTOR_STOP, set_telemetry_bit);

			} else {
				up_dshot_motor_data_set(i, output, set_telemetry_bit);
			}
		}
	}
}

void DShot::update_motor_commands(int num_outputs)
{
	bool command_sent = false;

	for (int i = 0; i < num_outputs; i++) {
		uint16_t command = DSHOT_CMD_MOTOR_STOP;
		int motor_index = motor_index_from_output(i);

		if (motor_index >= 0 && (_current_command.motor_mask & (1 << motor_index))) {
			if (_current_command.expect_response) {
				_telemetry.setExpectCommandResponse(motor_index, _current_command.command);
			}

			command = _current_command.command;
			command_sent = true;
		}

		// Bluejay/BLHeli_S discard commands unless the tlm bit is set. It stays clear on commands answered
		// over the telemetry UART: AM32 reads it as a KISS request and starts that frame on the same wire,
		// then aborts it a few loop iterations later to send the EEPROM dump.
		const bool request_telemetry = command != DSHOT_CMD_MOTOR_STOP && !_current_command.expect_response;
		up_dshot_motor_command(i, command, request_telemetry);
	}

	if (!command_sent) {
		// No configured motor carries it, so it would never finish
		PX4_DEBUG("command %u for no motor dropped", _current_command.command);
		_current_command = {};
		return;
	}

	--_current_command.num_repetitions;

	if (_current_command.finished() && _current_command.saves_settings) {
		// The ESC writes its flash now, so hold the telemetry requests, and the cached settings are stale until re-read
		_telemetry.invalidateSettings(_current_command.motor_mask);
		_serial_telem_delay_until = hrt_absolute_time() + 500_ms;
	}

	const bool beep = _current_command.command == DSHOT_CMD_BEEP1 && !_current_command.programming;

	if (_current_command.finished() && (beep || _current_command.saves_settings)) {
		_command_hold_until = hrt_absolute_time() + ESC_TONE_HOLD;
	}
}

bool DShot::motors_stopped() const
{
	const hrt_abstime since_stop = hrt_elapsed_time(&_outputs_stopped_time);

	if (since_stop < MOTOR_STOP_MIN_WAIT) {
		return false;
	}

	if (since_stop >= MOTOR_STOP_MAX_WAIT) {
		return true;
	}

	for (int motor_index = 0; motor_index < DSHOT_MAX_MOTORS; motor_index++) {
		const uint16_t motor_bit = 1u << motor_index;

		if ((_motor_mask & motor_bit)
		    && (!(_esc_status.esc_online_flags & motor_bit) || _esc_status.esc[motor_index].esc_rpm != 0)) {
			return false;
		}
	}

	return true;
}

void DShot::clear_edt_confirmation(int motor_index)
{
	_bdshot_edt_confirmed_mask &= ~(1 << motor_index);
	_bdshot_edt_attempts[motor_index] = 0;
	_bdshot_edt_last_request[motor_index] = hrt_absolute_time();
}

uint16_t DShot::esc_armed_mask(uint16_t *outputs, uint8_t num_outputs)
{
	uint16_t mask = 0;

	for (uint8_t i = 0; i < num_outputs; i++) {
		int motor_index = motor_index_from_output(i);

		if (motor_index >= 0 && outputs[i] != DSHOT_DISARM_VALUE) {
			mask |= (1 << motor_index);
		}
	}

	return mask;
}

uint16_t DShot::calculate_output_value(uint16_t raw, int index)
{
	uint16_t output = raw;
	const bool reversible = _mixing_output.reversibleOutputs() & (1u << index);

	// Reverse output if required
	if (_3d_enabled || reversible) {
		output = convert_output_to_3d_scaling(raw, reversible);
	}

	output = math::min(output, DSHOT_MAX_THROTTLE);

	return output;
}

bool DShot::process_serial_telemetry()
{
	if (!_serial_telemetry_enabled) {
		return false;
	}

	// Periodically retry skipped motors when disarmed so channels that came online late
	// (e.g. ESC power-cycled after boot) can recover. We don't retry while armed to avoid
	// timeout blips on healthy channels during flight.
	bool armed = _esc_status.esc_armed_flags != 0;

	if (!armed && _serial_telem_skip_mask != 0
	    && hrt_elapsed_time(&_serial_telem_last_retry) > SERIAL_TELEM_RETRY_INTERVAL) {
		_serial_telem_skip_mask = 0;

		for (int i = 0; i < DSHOT_MAX_MOTORS; i++) {
			_serial_telem_consecutive_timeouts[i] = 0;
		}

		_serial_telem_last_retry = hrt_absolute_time();
	}

	bool all_telem_sampled = false;

	if (!_telemetry.commandResponseFinished()) {
		if (_telemetry.commandResponseStarted()) {
			_telemetry.parseCommandResponse();
		}

	} else if (_telemetry_motor_index < 0) {
		// Bootstrap: pick the first motor to poll
		set_next_telemetry_index();

	} else {

		int motor_index = _telemetry_motor_index;

		EscData esc {};
		esc.source = TelemetrySource::Serial;
		esc.motor_index = motor_index;

		switch (_telemetry.parseTelemetryPacket(&esc)) {
		case TelemetryStatus::NotStarted:
			// no-op, should not hit this case
			break;

		case TelemetryStatus::NotReady:
			// no-op, will eventually timeout
			break;

		case TelemetryStatus::Ready:

			// Reset consecutive timeout counter on any successful response
			_serial_telem_consecutive_timeouts[motor_index] = 0;
			_serial_telem_skip_mask &= ~(1 << motor_index);

			// Online mask is in motor order for consistency with BDShot
			if (_serial_telem_online_mask & (1 << motor_index)) {
				consume_esc_data(esc);
				all_telem_sampled = set_next_telemetry_index();
				perf_count(_serial_telem_success_perf);

			} else {
				hrt_abstime now = hrt_absolute_time();

				// Timestamps are in actuator order to match _esc_status.esc[]
				if (_serial_telem_online_timestamps[motor_index] == 0) {
					_serial_telem_online_timestamps[motor_index] = now;
				}

				// Mark as online only after 100_ms without errors
				if (now - _serial_telem_online_timestamps[motor_index] > 100_ms) {
					_serial_telem_online_mask |= (1 << motor_index);
				}
			}

			break;

		case TelemetryStatus::Timeout:
			_serial_telem_errors[motor_index]++;
			serial_telemetry_failed(motor_index);
			all_telem_sampled = set_next_telemetry_index();
			perf_count(_serial_telem_timeout_perf);
			break;

		case TelemetryStatus::ParseError:
			PX4_WARN("Telem parse error, ESC %d", motor_index);
			_serial_telem_errors[motor_index]++;
			serial_telemetry_failed(motor_index);
			all_telem_sampled = set_next_telemetry_index();
			_serial_telem_delay_until = hrt_absolute_time() + 1_s;
			perf_count(_serial_telem_error_perf);
			break;
		}
	}

	return all_telem_sampled;
}

bool DShot::set_next_telemetry_index()
{
	// Round-robin through motor indices (Motor1=0, Motor2=1, ...).
	// _telemetry_motor_index and _telemetry_requested_mask are in motor-index domain.

	// Active motors are those that exist and aren't being skipped
	uint16_t active_motor_mask = _motor_mask & ~_serial_telem_skip_mask;

	if (active_motor_mask == 0) {
		_telemetry_motor_index = -1;
		_telemetry_requested_mask = 0;
		return true;
	}

	int start = (_telemetry_motor_index < 0) ? 0 : (_telemetry_motor_index + 1) % DSHOT_MAX_MOTORS;
	int motor = start;

	do {
		if ((active_motor_mask & (1 << motor)) && !(_telemetry_requested_mask & (1 << motor))) {
			_telemetry_motor_index = motor;
			_telemetry_requested_mask |= (1 << motor);
			return false;
		}

		motor = (motor + 1) % DSHOT_MAX_MOTORS;
	} while (motor != start);

	// All active motors have been sampled
	_telemetry_motor_index = -1;
	_telemetry_requested_mask = 0;
	perf_count(_serial_telem_allsampled_perf);
	return true;
}

// One missed or garbled response keeps the last values and the online state, so a dropout publishes no zero
// voltage, current or temperature and does not hold the ESC offline for the 100 ms it takes to come back.
void DShot::serial_telemetry_failed(int motor_index)
{
	if (_serial_telem_consecutive_timeouts[motor_index] < SERIAL_TELEM_SKIP_THRESHOLD) {
		_serial_telem_consecutive_timeouts[motor_index]++;
	}

	const int failures = _serial_telem_consecutive_timeouts[motor_index];

	if (failures == SERIAL_TELEM_OFFLINE_THRESHOLD) {
		_serial_telem_online_mask &= ~(1 << motor_index);
		_serial_telem_online_timestamps[motor_index] = 0;

		EscData esc{};
		esc.source = TelemetrySource::Serial;
		esc.motor_index = motor_index;
		consume_esc_data(esc);
	}

	if (failures == SERIAL_TELEM_SKIP_THRESHOLD) {
		_serial_telem_skip_mask |= (1 << motor_index);
		_telemetry.invalidateSettings(1u << motor_index);
		PX4_DEBUG("ESC%d serial telemetry lost, skipping", motor_index + 1);
	}
}

bool DShot::process_bdshot_telemetry()
{
	if (!_bdshot_output_mask) {
		return false;
	}

	hrt_abstime now = hrt_absolute_time();

	// Don't try to process any telem data until after ESCs have been given time to boot
	if (now < ESC_INIT_TELEM_DELAY) {
		return false;
	}

	// We wait until all BDShot channels are ready.
	if ((up_bdshot_get_ready_mask() & _bdshot_output_mask) != _bdshot_output_mask) {
		return false;
	}

	for (uint8_t output_channel = 0; output_channel < DSHOT_MAXIMUM_CHANNELS; output_channel++) {
		if (!(_bdshot_output_mask & (1 << output_channel))) {
			continue;
		}

		int motor_index = motor_index_from_output(output_channel);

		if (motor_index < 0) {
			continue;
		}

		EscData esc = {};
		esc.source = TelemetrySource::BDShot;
		esc.motor_index = motor_index;
		esc.timestamp = now;

		_bdshot_telem_errors[motor_index] = up_bdshot_num_errors(output_channel);

		if (up_bdshot_channel_online(output_channel)) {

			// Record when this motor first came online
			if (!(_bdshot_telem_online_mask & (1 << motor_index))) {
				_bdshot_telem_online_timestamps[motor_index] = now;
			}

			// Online mask is in motor order for command/request logic
			_bdshot_telem_online_mask |= (1 << motor_index);

			// Only update RPM if online
			int erpm = 0;

			if (up_bdshot_get_erpm(output_channel, &erpm) == PX4_OK) {
				esc.erpm = erpm * 100;

			} else {
				// Use previous value (esc_status is indexed by motor_index)
				int pole_count = math::max(get_pole_count(motor_index), 2); // constrain to 2 to avoid divide by zero
				esc.erpm = _esc_status.esc[motor_index].esc_rpm * (pole_count / 2);
			}

			// Extended DShot Telemetry
			if (_bdshot_edt_enabled) {

				uint8_t value = 0;

				// The enable ack is a single state/event frame and can be lost, so any EDT frame counts
				bool edt_frame = up_bdshot_get_extended_telemetry(output_channel, DSHOT_EDT_STATE_EVENT, &value) == PX4_OK;

				if (up_bdshot_get_extended_telemetry(output_channel, DSHOT_EDT_TEMPERATURE, &value) == PX4_OK) {
					esc.temperature = value; // BDShot temperature is in C
					edt_frame = true;

				} else {
					esc.temperature = _esc_status.esc[motor_index].esc_temperature; // use previous
				}

				if (up_bdshot_get_extended_telemetry(output_channel, DSHOT_EDT_VOLTAGE, &value) == PX4_OK) {
					esc.voltage = static_cast<float>(value) / 4.f; // BDShot voltage is in 0.25V
					edt_frame = true;

				} else {
					esc.voltage = _esc_status.esc[motor_index].esc_voltage; // use previous
				}

				if (up_bdshot_get_extended_telemetry(output_channel, DSHOT_EDT_CURRENT, &value) == PX4_OK) {
					esc.current = static_cast<float>(value); // EDT current is in 1A steps
					edt_frame = true;

				} else {
					esc.current = _esc_status.esc[motor_index].esc_current; // use previous
				}

				// Only frames after our own request count, or one still in flight at the disarm edge would
				// hide Bluejay dropping EDT with the motor stop.
				if (edt_frame && _bdshot_edt_attempts[motor_index] > 0) {
					_bdshot_edt_confirmed_mask |= (1 << motor_index);
				}
			}

		} else {
			_bdshot_telem_online_mask &= ~(1 << motor_index);
			_bdshot_telem_online_timestamps[motor_index] = 0;
			clear_edt_confirmation(motor_index);
			perf_count(_bdshot_error_perf);
		}

		consume_esc_data(esc);
	}

	perf_count(_bdshot_recv_perf);

	return true;
}

void DShot::consume_esc_data(const EscData &esc)
{
	int motor_index = esc.motor_index;

	if (!math::isInRange(motor_index, 0, DSHOT_MAX_MOTORS - 1)) {
		return;
	}

	// Determine if this motor is online based on its telemetry sources.
	// Intentionally conservative: when both BDShot and serial telemetry are enabled,
	// both must report online. A motor reporting offline on either source indicates
	// a degraded setup that should be surfaced to the operator.
	uint16_t motor_bit = 1u << motor_index;
	bool is_bdshot = _bdshot_motor_mask & motor_bit;

	// Both sources must report online when enabled (conservative)
	bool motor_online = (!is_bdshot || (_bdshot_telem_online_mask & motor_bit))
			    && (!_serial_telemetry_enabled || (_serial_telem_online_mask & motor_bit));

	if (motor_online) {
		_esc_status.esc_online_flags |= motor_bit;

	} else {
		_esc_status.esc_online_flags &= ~motor_bit;
	}

	// esc_status is indexed by motor_index (Motor1=0, Motor2=1, ...)
	_esc_status.esc[motor_index].esc_errorcount = _serial_telem_errors[motor_index] +
			_bdshot_telem_errors[motor_index];

	if (esc.source == TelemetrySource::Serial) {
		// Only use SerialTelemetry eRPM when BDShot is disabled
		if (!is_bdshot) {
			_esc_status.esc[motor_index].timestamp = esc.timestamp;
			int pole_count = math::max(get_pole_count(motor_index), 2); // constrain to 2 to avoid divide by zero
			_esc_status.esc[motor_index].esc_rpm = esc.erpm / (pole_count / 2);
		}

		_esc_status.esc[motor_index].esc_voltage = esc.voltage;
		_esc_status.esc[motor_index].esc_current = esc.current;
		_esc_status.esc[motor_index].esc_temperature = esc.temperature;

	} else if (esc.source == TelemetrySource::BDShot) {
		_esc_status.esc[motor_index].timestamp = esc.timestamp;
		int pole_count = math::max(get_pole_count(motor_index), 2); // constrain to 2 to avoid divide by zero
		_esc_status.esc[motor_index].esc_rpm = esc.erpm / (pole_count / 2);

		// Only use BDShot Volt/Curr/Temp when Serial Telemetry is disabled
		if (!_serial_telemetry_enabled) {
			_esc_status.esc[motor_index].esc_voltage = esc.voltage;
			_esc_status.esc[motor_index].esc_current = esc.current;
			_esc_status.esc[motor_index].esc_temperature = esc.temperature;
		}
	}
}

uint16_t DShot::convert_output_to_3d_scaling(uint16_t output, bool reversible)
{
	// DShot 3D splits the throttle ranges in two.
	// This is in terms of DShot values, code below is in terms of actuator_output
	// Direction 1) 48 is the slowest, 1047 is the fastest.
	// Direction 2) 1049 is the slowest, 2047 is the fastest.

	// The deadband guards a neutral, which only a reversible output has.
	if (reversible && output >= _3d_dead_l && output <= _3d_dead_h) {
		return DSHOT_DISARM_VALUE;
	}

	bool upper_range = output >= DSHOT_3D_SPLIT;

	if (upper_range) {
		output -= DSHOT_3D_SPLIT;

	} else {
		output = DSHOT_3D_SPLIT - 1 - output; // lower range is inverted
	}

	float max_output = DSHOT_3D_SPLIT - 1;
	float min_output = max_output * _dshot_min;
	output = math::min(max_output, (min_output + output * (max_output - min_output) / max_output));

	if (upper_range) {
		output += DSHOT_3D_SPLIT;
	}

	return output;
}

void DShot::handle_vehicle_commands()
{
	vehicle_command_s command = {};

	while (_vehicle_command_sub.update(&command)) {

		switch (command.command) {
		case vehicle_command_s::VEHICLE_CMD_CONFIGURE_ACTUATOR:
			handle_configure_actuator(command);
			break;

		case vehicle_command_s::VEHICLE_CMD_ESC_REQUEST_EEPROM:
			handle_esc_request_eeprom(command);
			break;

		default:
			break;
		}
	}
}

void DShot::handle_configure_actuator(const vehicle_command_s &command)
{
	int function = (int)(command.param5 + 0.5);

	if (function > 1000) {
		// NOTE: backwards compatibility for QGC - 1101=Motor1, 1102=Motor2, etc
		function -= 1000;

	} else if (function >= 1 && function <= 16) {
		// MAVLink standard: ACTUATOR_OUTPUT_FUNCTION_MOTOR1=1 .. MOTOR16=16
		// PX4 internal:     OutputFunction::Motor1=101 .. Motor12=112
		function += 100;
	}

	int motor_index = -1;

	if (function >= (int)OutputFunction::Motor1 && function < ((int)OutputFunction::Motor1 + DSHOT_MAXIMUM_CHANNELS)) {
		for (int i = 0; i < DSHOT_MAXIMUM_CHANNELS; ++i) {
			if ((int)_mixing_output.outputFunction(i) == function && motor_index_from_output(i) >= 0) {
				motor_index = motor_index_from_output(i);
			}
		}
	}

	vehicle_command_ack_s command_ack = {};
	command_ack.command = command.command;
	command_ack.target_system = command.source_system;
	command_ack.target_component = command.source_component;
	command_ack.result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_UNSUPPORTED;

	if ((motor_index >= 0) && (motor_index < DSHOT_MAX_MOTORS)) {
		const int type = lroundf(command.param1);
		PX4_DEBUG("motor_index: %i type: %i", motor_index, type);

		DShotCommand actuator_command{};
		actuator_command.motor_mask = 1 << motor_index;
		actuator_command.num_repetitions = 10;
		bool save = false;

		switch (type) {
		case vehicle_command_s::ACTUATOR_CONFIGURATION_BEEP:
			actuator_command.command = DSHOT_CMD_BEEP1;
			break;

		case vehicle_command_s::ACTUATOR_CONFIGURATION_3D_MODE_OFF:
			actuator_command.command = DSHOT_CMD_3D_MODE_OFF;
			save = true;
			break;

		case vehicle_command_s::ACTUATOR_CONFIGURATION_3D_MODE_ON:
			actuator_command.command = DSHOT_CMD_3D_MODE_ON;
			save = true;
			break;

		case vehicle_command_s::ACTUATOR_CONFIGURATION_SPIN_DIRECTION1:
			actuator_command.command = DSHOT_CMD_SPIN_DIRECTION_1;
			save = true;
			break;

		case vehicle_command_s::ACTUATOR_CONFIGURATION_SPIN_DIRECTION2:
			actuator_command.command = DSHOT_CMD_SPIN_DIRECTION_2;
			save = true;
			break;

		default:
			PX4_WARN("unknown command: %i", type);
			break;
		}

		if (actuator_command.command != DSHOT_CMD_MOTOR_STOP) {
			if (_command_queue.space() < (save ? 2 : 1)) {
				command_ack.result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;

			} else {
				_command_queue.push(actuator_command);

				if (save) {
					actuator_command.command = DSHOT_CMD_SAVE_SETTINGS;
					actuator_command.saves_settings = true;
					_command_queue.push(actuator_command);
				}

				command_ack.result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;
			}
		}
	}

	command_ack.timestamp = hrt_absolute_time();
	_command_ack_pub.publish(command_ack);
}

void DShot::handle_esc_request_eeprom(const vehicle_command_s &command)
{
	PX4_DEBUG("Received ESC_REQUEST_EEPROM");
	PX4_DEBUG("esc_index: %d", (int)command.param2);

	int esc_index = lroundf(command.param2);

	if (esc_index != 255 && (esc_index < 0 || esc_index >= DSHOT_MAX_MOTORS)) {
		PX4_ERR("ESC_REQUEST_EEPROM: invalid esc_index %d", esc_index);
		return;
	}

	_telemetry.requestSettings(esc_index == 255 ? _motor_mask : (1u << esc_index));
}

int DShot::get_pole_count(int motor_index) const
{
	if (motor_index >= 0 && motor_index < DSHOT_MAX_MOTORS) {
		return _pole_count_params[motor_index];
	}

	return 14;
}

void DShot::apply_min_values(uint32_t reversible)
{
	for (uint8_t i = 0; i < DSHOT_MAXIMUM_CHANNELS; i++) {
		if (reversible & (1u << i)) {
			// Spans both halves, so neutral has to land on the split.
			_mixing_output.minValue(i) = DSHOT_MIN_THROTTLE;

		} else if (_3d_enabled) {
			_mixing_output.minValue(i) = DSHOT_3D_FORWARD_START;

		} else {
			const float min_value = _dshot_min * (float)DSHOT_MAX_THROTTLE;
			_mixing_output.minValue(i) = math::constrain((uint16_t)min_value, DSHOT_MIN_THROTTLE, DSHOT_MAX_THROTTLE);
		}
	}
}

void DShot::reversibleMaskChanged(uint32_t reversible_mask)
{
	apply_min_values(reversible_mask);
}

void DShot::update_params()
{
	parameter_update_s pupdate;
	_parameter_update_sub.copy(&pupdate);

	updateParams();

	// Cache params used in hot path
	_bdshot_edt_enabled = _param_dshot_bidir_edt.get();
	_3d_enabled = _param_dshot_3d_enable.get();
	_3d_dead_l = _param_dshot_3d_dead_l.get();
	_3d_dead_h = _param_dshot_3d_dead_h.get();
	_dshot_min = _param_dshot_min.get();
	_esc_type = _param_dshot_esc_type.get();
	_buzzer.setConfig(_param_dshot_buzz_cfg.get(),
			  _param_dshot_buzz_aux.get(),
			  _param_dshot_buzz_tone.get(),
			  _param_dshot_buzz_mode.get(),
			  _param_dshot_arm_beep.get(),
			  _param_dshot_arm_delay.get());

	// Re-apply after updateParams(), which reloads the minimums from the shared output params.
	apply_min_values(_mixing_output.reversibleOutputs());

	// Update per-motor pole count param handles and cached values
	for (int i = 0; i < DSHOT_MAX_MOTORS; i++) {
		char name[20];
		snprintf(name, sizeof(name), "DSHOT_MOT_POL%d", i + 1);
		_param_pole_count_handles[i] = param_find(name);

		int32_t pole_count = 14;
		param_get(_param_pole_count_handles[i], &pole_count);
		_pole_count_params[i] = pole_count;
	}
}

void DShot::mixerChanged()
{
	PX4_DEBUG("mixerChanged");

	_esc_status.esc_connectiontype = esc_status_s::ESC_CONNECTION_TYPE_DSHOT;

	// Build actuator-order and motor-order masks from actual motor assignments
	uint32_t new_output_mask = 0;
	uint32_t new_motor_mask = 0;

	for (int actuator_channel = 0; actuator_channel < DSHOT_MAXIMUM_CHANNELS; actuator_channel++) {
		int motor_index = motor_index_from_output(actuator_channel);

		if (motor_index >= 0) {
			new_output_mask |= (1 << actuator_channel);
			new_motor_mask |= (1 << motor_index);
			_esc_status.esc[motor_index].actuator_function = (uint8_t)_mixing_output.outputFunction(actuator_channel);
		}
	}

	// Check if we need to (re)initialize hardware
	// bool needs_init = !_hardware_initialized || (new_output_mask != _output_mask);

	if (!_hardware_initialized) {
		PX4_DEBUG("Output mask changed: 0x%" PRIx32 " -> 0x%" PRIx32, _output_mask, new_output_mask);
		_output_mask = new_output_mask;
		_motor_mask = new_motor_mask;
		_motor_count = __builtin_popcount(_output_mask);

		uint32_t new_bdshot_output_mask = _bdshot_timer_channels & _output_mask;
		PX4_DEBUG("BDShot Output mask changed: 0x%" PRIx32 " -> 0x%" PRIx32, _bdshot_output_mask, new_bdshot_output_mask);
		_bdshot_output_mask = new_bdshot_output_mask;

		// Compute motor-order BDShot mask
		uint32_t new_bdshot_motor_mask = 0;

		for (int actuator_channel = 0; actuator_channel < DSHOT_MAXIMUM_CHANNELS; actuator_channel++) {
			int motor_index = motor_index_from_output(actuator_channel);

			if (motor_index >= 0 && (new_bdshot_output_mask & (1 << actuator_channel))) {
				new_bdshot_motor_mask |= (1 << motor_index);
			}
		}

		_bdshot_motor_mask = new_bdshot_motor_mask;
		PX4_DEBUG("Motor mask: 0x%" PRIx32 ", BDShot motor mask: 0x%" PRIx32, _motor_mask, _bdshot_motor_mask);

		const int claimed_mask = up_dshot_init(_output_mask, _bdshot_output_mask, _dshot_frequency, _bdshot_edt_enabled);

		if (claimed_mask < 0) {
			_output_mask = 0;
			_motor_mask = 0;
			_motor_count = 0;
			return;
		}

		_claimed_mask = claimed_mask;

		up_dshot_arm(true);
		_hardware_initialized = true;
	}
}

bool DShot::initialize_dshot()
{
	uint32_t dshot_timer_channels = 0;  // Channels on DShot-enabled timers

#if defined(CONFIG_DRIVERS_GPIO_OUT)
	char gpio_param_name[17] = {};
	snprintf(gpio_param_name, sizeof(gpio_param_name), "%s_GPIO_EN", _mixing_output.paramPrefix());

	int32_t gpio_en = 0;
	param_get(param_find(gpio_param_name), &gpio_en);
	_gpio_mask = (uint32_t)gpio_en;
#endif

	// Iterate through timers to determine DShot frequency and BDShot channels
	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {

		// Get mask of actuator channels associated with this timer group
		uint32_t timer_channels = io_timer_get_group(timer_index);

		if (timer_channels == 0) {
			continue;
		}

		char param_name[17] = {};
		snprintf(param_name, sizeof(param_name), "%s_TIM%u", _mixing_output.paramPrefix(), timer_index);

		int32_t tim_config = 0;
		param_t handle = param_find(param_name);
		param_get(handle, &tim_config);

		// Map timer config to DShot frequency and BDShot flag
		uint32_t freq = 0;
		bool is_bdshot = false;

		switch (tim_config) {
		case TIM_CONFIG_DSHOT150:  freq = DSHOT150; break;

		case TIM_CONFIG_DSHOT300:  freq = DSHOT300; break;

		case TIM_CONFIG_DSHOT600:  freq = DSHOT600; break;

		case TIM_CONFIG_BDSHOT150: freq = DSHOT150; is_bdshot = true; break;

		case TIM_CONFIG_BDSHOT300: freq = DSHOT300; is_bdshot = true; break;

		case TIM_CONFIG_BDSHOT600: freq = DSHOT600; is_bdshot = true; break;

		default: break;
		}

		if (freq > 0) {
			if (_dshot_frequency != 0 && _dshot_frequency != freq) {
				PX4_WARN("Mixed DShot frequencies across timers, using freq: %" PRIu32, freq);
			}

			_dshot_frequency = freq;
			dshot_timer_channels |= timer_channels;

			if (is_bdshot) {
				_bdshot_timer_channels |= timer_channels;
			}
		}
	}

	if (dshot_timer_channels == 0) {
		PX4_INFO("No channels configured");
		return false;
	}

	// The outputs on the other timers belong to pwm_out, which disables the DShot timers in turn.
	for (int i = 0; i < DSHOT_MAXIMUM_CHANNELS; i++) {
		if (!(dshot_timer_channels & (1u << i))) {
			_mixing_output.disableFunction(i);
		}
	}

	return true;
}

bool DShot::init_telemetry(const char *device, bool swap_rxtx)
{
	if (!device) {
		return true;
	}

	// The settings handlers are created per motor, and the mask is only known once the mixer has run
	if (_motor_mask == 0) {
		return false;
	}

	if (_telemetry.init(device, swap_rxtx) != PX4_OK) {
		PX4_ERR("telemetry init failed");
		return true;
	}

	// Enable serial telemetry now that we've successfully initialized
	_serial_telemetry_enabled = true;

	// Initialize ESC settings handlers based on ESC type
	ESCType esc_type = static_cast<ESCType>(_param_dshot_esc_type.get());
	_telemetry.initSettingsHandlers(esc_type, _motor_mask);

	return true;
}

static void print_spacer()
{
	for (int i = 0; i < 64; i++) {
		PX4_INFO_RAW("-");
	}

	PX4_INFO_RAW("\n");
}

int DShot::print_status()
{
	print_spacer();
	PX4_INFO("DShot Driver Status");
	print_spacer();

	// Configuration
	PX4_INFO("Configuration:");
	PX4_INFO("  Output Mask:        0x%02lx (%u channels)", (unsigned long)_output_mask, _motor_count);
	PX4_INFO("  BDShot Telemetry:   %s", _bdshot_output_mask ? "Enabled" : "Disabled");
	PX4_INFO("  Serial Telemetry:   %s", _serial_telemetry_enabled ? "Enabled" : "Disabled");
	PX4_INFO("  Extended DShot:     %s", _bdshot_edt_enabled ? "Enabled" : "Disabled");

	const char *esc_type_str = "Unknown";

	switch (_param_dshot_esc_type.get()) {
	case 1: esc_type_str = "AM32"; break;

	default: break;
	}

	PX4_INFO("  ESC Type:           %s (%" PRId32 ")", esc_type_str, _param_dshot_esc_type.get());
	PX4_INFO("  3D Mode:            %s", _param_dshot_3d_enable.get() ? "Enabled" : "Disabled");
	PX4_INFO("  DShot Buzzer:       cfg=0x%" PRIx32 " aux=%" PRId32 " tone=%u mode=%s arm=%s(%.1fs) beacon=%s",
		 static_cast<uint32_t>(_buzzer.configMask()),
		 _buzzer.auxChannel(),
		 (unsigned)_buzzer.beaconTone(),
		 _buzzer.isModeBeepEnabled() ? "On" : "Off",
		 _buzzer.isArmBeepEnabled() ? "On" : "Off",
		 (double)_buzzer.armDelaySeconds(),
		 _buzzer.isBeaconActive() ? "Active" : "Idle");

	// Per-motor pole counts
	PX4_INFO("  Motor Poles:");

	for (int i = 0; i < DSHOT_MAX_MOTORS; i++) {
		if (_motor_mask & (1 << i)) {
			PX4_INFO("    Motor %d: %d poles", i + 1, get_pole_count(i));
		}
	}

	// Telemetry Status
	if (_bdshot_output_mask || _serial_telemetry_enabled) {
		print_spacer();
		PX4_INFO("Telemetry Status:");
		PX4_INFO("  %-4s %-6s %-8s %-8s %-12s %-12s", "Ch", "Motor", "BDShot", "Serial", "BDShot Err", "Serial Err");

		for (int actuator_channel = 0; actuator_channel < DSHOT_MAXIMUM_CHANNELS; actuator_channel++) {
			int motor_index = motor_index_from_output(actuator_channel);

			if (motor_index < 0) {
				continue;
			}

			const char *bdshot_status = "-";
			const char *serial_status = "-";

			// Online masks are in motor order
			if (_bdshot_output_mask & (1 << actuator_channel)) {
				if (!up_bdshot_channel_capture_supported(actuator_channel)) {
					bdshot_status = "No DMA";

				} else {
					bdshot_status = (_bdshot_telem_online_mask & (1 << motor_index)) ? "Online" : "Offline";
				}
			}

			if (_serial_telemetry_enabled) {
				serial_status = (_serial_telem_online_mask & (1 << motor_index)) ? "Online" : "Offline";
			}

			// Error arrays are in actuator order
			PX4_INFO("  %-4d %-6d %-8s %-8s %-12lu %-12lu",
				 actuator_channel + 1,
				 motor_index + 1,
				 bdshot_status,
				 serial_status,
				 (unsigned long)_bdshot_telem_errors[motor_index],
				 (unsigned long)_serial_telem_errors[motor_index]);
		}

		if (_bdshot_output_mask && _bdshot_edt_enabled) {
			PX4_INFO("  EDT Confirmed Mask (motor order): 0x%02x", _bdshot_edt_confirmed_mask);
		}
	}

	// Bidirectional DShot hardware status
	if (_bdshot_output_mask) {
		print_spacer();
		PX4_INFO("Bidirectional DShot Hardware:");
		up_bdshot_status();
	}

	// Serial telemetry stats
	if (_serial_telemetry_enabled) {
		print_spacer();
		PX4_INFO("Serial Telemetry Stats:");
		_telemetry.printStatus();
	}

	print_spacer();
	PX4_INFO("Mixer Information:");
	_mixing_output.printStatus();

	print_spacer();
	PX4_INFO("Performance Counters:");
	perf_print_counter(_cycle_perf);

	if (_bdshot_output_mask) {
		perf_print_counter(_bdshot_recv_perf);
		perf_print_counter(_bdshot_error_perf);
	}

	if (_serial_telemetry_enabled) {
		perf_print_counter(_serial_telem_success_perf);
		perf_print_counter(_serial_telem_error_perf);
		perf_print_counter(_serial_telem_timeout_perf);
		perf_print_counter(_serial_telem_allsampled_perf);
	}

	print_spacer();

	return 0;
}

int DShot::custom_command(int argc, char *argv[])
{
	const char *verb = argv[0];

	int myoptind = 1;
	bool swap_rxtx = false;
	const char *device_name = nullptr;
	int beep_tone = DSHOT_CMD_BEEP1;
	int beep_motor = 0;
	int ch;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "xd:t:m:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'x':
			swap_rxtx = true;
			break;

		case 'd':
			device_name = myoptarg;
			break;

		case 't':
			beep_tone = strtol(myoptarg, nullptr, 10);
			break;

		case 'm':
			beep_motor = strtol(myoptarg, nullptr, 10);
			break;

		default:
			return print_usage("unrecognized flag");
		}
	}

	if (!strcmp(verb, "telemetry")) {
		if (device_name) {
			// telemetry can be requested before the module is started
			strncpy(_serial_port_path, device_name, sizeof(_serial_port_path) - 1);
			_serial_port_path[sizeof(_serial_port_path) - 1] = '\0';
			_telemetry_swap_rxtx = swap_rxtx;
			_request_telemetry_init.store(true);
		}

		return 0;
	}

	if (!strcmp(verb, "beep")) {
		if (!is_running(desc)) {
			PX4_ERR("dshot driver not running");
			return PX4_ERROR;
		}

		if (beep_motor < 0 || beep_motor > DSHOT_MAX_MOTORS) {
			PX4_ERR("invalid motor index %d (expected 1..%d)", beep_motor, DSHOT_MAX_MOTORS);
			return PX4_ERROR;
		}

		const uint16_t motor_mask = (beep_motor > 0) ? static_cast<uint16_t>(1u << (beep_motor - 1)) : 0u;
		DShotBuzzer::requestManualBeep(static_cast<uint8_t>(math::constrain(beep_tone, (int)DSHOT_CMD_BEEP1, (int)DSHOT_CMD_BEEP5)),
					       motor_mask);
		return 0;
	}

	if (!is_running(desc)) {
		int ret = DShot::task_spawn(argc, argv);

		if (ret) {
			return ret;
		}
	}

	return print_usage("unknown command");
}

int DShot::task_spawn(int argc, char *argv[])
{
	int ret = PX4_ERROR;
	DShot *instance = new DShot();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init() == PX4_OK) {
			return PX4_OK;
		}

		PX4_INFO("Exiting");
		ret = PX4_OK;

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return ret;
}

int DShot::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
This is the DShot output driver. It can be used as drop-in replacement
to use DShot as ESC communication protocol instead of PWM.

It supports:
- DShot150, DShot300, DShot600
- telemetry via separate UART and publishing as esc_status message

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("dshot", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");

	PRINT_MODULE_USAGE_COMMAND_DESCR("telemetry", "Enable Telemetry on a UART");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<device>", "UART device", false);
	PRINT_MODULE_USAGE_PARAM_FLAG('x', "Swap RX/TX pins", true);

	PRINT_MODULE_USAGE_COMMAND_DESCR("beep", "Send a DShot beep command while disarmed");
	PRINT_MODULE_USAGE_PARAM_INT('t', 1, 1, 5, "Beep tone (1..5)", true);
	PRINT_MODULE_USAGE_PARAM_INT('m', 0, 1, DSHOT_MAX_MOTORS, "Motor index (1-based, omit for all)", true);

	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int dshot_main(int argc, char *argv[])
{
	return ModuleBase::main(DShot::desc, argc, argv);
}
