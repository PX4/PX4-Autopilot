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

#include <drivers/drv_dshot.h>
#include <lib/mixer_module/mixer_module.hpp>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/esc_eeprom_write.h>

#include "DShotCommon.h"
#include "DShotBuzzer.h"
#include "DShotTelemetry.h"

using namespace time_literals;

static_assert(DSHOT_MAXIMUM_CHANNELS <= 16, "DShot driver uses uint16_t bitmasks");

static constexpr hrt_abstime ESC_INIT_TELEM_DELAY = 5_s;

/// Dshot PWM frequency (Hz)
static constexpr uint32_t DSHOT150 = 150000u;
static constexpr uint32_t DSHOT300 = 300000u;
static constexpr uint32_t DSHOT600 = 600000u;

/// Timer config values from PWM_TIM param (matches pwm_out/module.yaml enum)
static constexpr int32_t TIM_CONFIG_DSHOT150  = -5;
static constexpr int32_t TIM_CONFIG_DSHOT300  = -4;
static constexpr int32_t TIM_CONFIG_DSHOT600  = -3;
static constexpr int32_t TIM_CONFIG_BDSHOT150 = -8;
static constexpr int32_t TIM_CONFIG_BDSHOT300 = -7;
static constexpr int32_t TIM_CONFIG_BDSHOT600 = -6;

// A 3D ESC reads the range as two halves meeting here: below is reverse, above is forward.
static constexpr uint16_t DSHOT_3D_SPLIT = 1000;
// Forward-only channels start at the bottom of the forward half. The DSHOT_MIN idle floor is
// applied within that half by convert_output_to_3d_scaling(), so it must not be added here.
static constexpr uint16_t DSHOT_3D_FORWARD_START = DSHOT_3D_SPLIT + 1;

static constexpr uint16_t DSHOT_DISARM_VALUE = 0;
static constexpr uint16_t DSHOT_MIN_THROTTLE = 1;
static constexpr uint16_t DSHOT_MAX_THROTTLE = 1999;

class DShot final : public ModuleBase, public OutputModuleInterface
{
public:
	static Descriptor desc;

	DShot();
	~DShot() override;

	// @see ModuleBase
	static int custom_command(int argc, char *argv[]);

	// @see ModuleBase
	int print_status() override;

	// @see ModuleBase
	static int print_usage(const char *reason = nullptr);

	// @see ModuleBase
	static int task_spawn(int argc, char *argv[]);

	int init();

	void mixerChanged() override;

	bool updateOutputs(float *outputs, unsigned num_outputs, unsigned num_control_groups_updated) override;

private:

	// Disallow copy construction and move assignment
	DShot(const DShot &) = delete;
	DShot operator=(const DShot &) = delete;

	bool initialize_dshot();
	/**
	 * Initialize serial telemetry and the ESC settings handlers.
	 * @return false if the request has to be retried later
	 */
	bool init_telemetry(const char *device, bool swap_rxtx);

	// Map output channel to motor index [0..DSHOT_MAX_MOTORS-1], or -1 if not a motor
	int motor_index_from_output(int output_channel) const
	{
		if (!_mixing_output.isMotor(output_channel)) { return -1; }

		// channels selected as GPIO are driven by gpio_out
		if (_gpio_mask & (1u << output_channel)) { return -1; }

		int idx = (int)_mixing_output.outputFunction(output_channel) - (int)OutputFunction::Motor1;
		return (idx >= 0 && idx < DSHOT_MAX_MOTORS) ? idx : -1;
	}

	uint16_t esc_armed_mask(uint16_t *outputs, uint8_t num_outputs);

	void update_motor_outputs(uint16_t *outputs, int num_outputs);
	void update_motor_commands(int num_outputs);
	void select_next_command();
	bool queue_eeprom_write();
	bool queue_edt_request();
	bool queue_settings_request();
	void queue_command(uint16_t command, uint16_t motor_mask, uint8_t num_repetitions, bool programming = false);
	void restart_interrupted_command();
	void clear_edt_confirmation(int motor_index);
	bool motors_stopped() const;

	bool set_next_telemetry_index(); // Returns true when the telemetry index has wrapped, indicating all configured motors have been sampled.
	bool process_serial_telemetry();
	void serial_telemetry_failed(int motor_index);
	bool process_bdshot_telemetry();

	void consume_esc_data(const EscData &data);

	uint16_t calculate_output_value(uint16_t raw, int index);
	uint16_t convert_output_to_3d_scaling(uint16_t output, bool reversible);

	void Run() override;
	void update_params();

	// Per-channel minimums must match how calculate_output_value() encodes each channel.
	void apply_min_values(uint32_t reversible);
	void reversibleMaskChanged(uint32_t reversible_mask) override;

	// Mavlink command handlers
	void handle_vehicle_commands();
	void handle_configure_actuator(const vehicle_command_s &command);
	void handle_esc_request_eeprom(const vehicle_command_s &command);

	// Mixer
	MixingOutput _mixing_output{PARAM_PREFIX, DSHOT_MAXIMUM_CHANNELS, *this, MixingOutput::SchedulingPolicy::Auto, false, false};

	// Actuator-order masks (indexed by output channel)
	uint32_t _output_mask{0};
	uint32_t _bdshot_output_mask{0};
	uint32_t _claimed_mask{0};	///< channels claimed by up_dshot_init(), released on destruction
	uint32_t _gpio_mask{0};

	// Motor-order masks (indexed by motor number: Motor1=0, Motor2=1, etc.)
	uint32_t _motor_mask{0};
	uint32_t _bdshot_motor_mask{0};
	uint8_t _motor_count{0};

	// uORB
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _vehicle_command_sub{ORB_ID(vehicle_command)};
	uORB::Subscription _esc_eeprom_write_sub{ORB_ID(esc_eeprom_write)};

	uORB::PublicationMultiData<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
	uORB::Publication<vehicle_command_ack_s> _command_ack_pub{ORB_ID(vehicle_command_ack)};

	esc_status_s _esc_status{};

	// Status information
	uint32_t _bdshot_telem_online_mask = 0; // Mask indicating telem receive status for bidirectional dshot telem
	uint32_t _serial_telem_online_mask = 0; // Mask indicating telem receive status for serial telem
	uint32_t _serial_telem_errors[DSHOT_MAX_MOTORS] = {};
	uint32_t _bdshot_telem_errors[DSHOT_MAX_MOTORS] = {};

	// EDT enable is acked with a state/event frame, but any EDT frame proves it took. Retry until one arrives,
	// giving up until reconnect or disarm so ESCs without EDT do not get a command burst every second.
	static constexpr int BDSHOT_EDT_MAX_ATTEMPTS = 5;
	static constexpr hrt_abstime BDSHOT_EDT_RETRY_INTERVAL = 1_s;
	uint16_t _bdshot_edt_confirmed_mask = 0;
	uint8_t _bdshot_edt_attempts[DSHOT_MAX_MOTORS] = {};
	hrt_abstime _bdshot_edt_last_request[DSHOT_MAX_MOTORS] = {};
	bool _armed_prev = false;

	// An ESC ignores commands while it still drives a motor coasting down from its last throttle (AM32 takes them
	// only when not running), so commands wait for every motor to report zero RPM. The minimum covers telemetry
	// not yet resampled after the stop; past the maximum, a motor without telemetry or one whose RPM never reads
	// zero no longer holds them.
	static constexpr hrt_abstime MOTOR_STOP_MIN_WAIT = 100_ms;
	static constexpr hrt_abstime MOTOR_STOP_MAX_WAIT = 3_s;
	hrt_abstime _outputs_stopped_time{0};
	bool _waiting_for_motor_stop{false};

	// AM32 plays a blocking tone of up to 300 ms after a beep or a save, and with bidirectional DShot it decodes no
	// frames meanwhile, so a setting sent then is lost.
	static constexpr hrt_abstime ESC_TONE_HOLD = 400_ms;
	hrt_abstime _command_hold_until{0};

	// Array of timestamps indicating when the telemetry came online
	hrt_abstime _serial_telem_online_timestamps[DSHOT_MAX_MOTORS] = {};
	hrt_abstime _bdshot_telem_online_timestamps[DSHOT_MAX_MOTORS] = {};

	// Serial telemetry adaptive skip: stop polling motors that never respond
	static constexpr int SERIAL_TELEM_OFFLINE_THRESHOLD = 3; // consecutive failures before the ESC is offline and zeroed
	static constexpr int SERIAL_TELEM_SKIP_THRESHOLD = 10; // consecutive failures before skipping
	static constexpr hrt_abstime SERIAL_TELEM_RETRY_INTERVAL = 3_s; // disarmed retry period
	uint16_t _serial_telem_skip_mask = 0; // motors to skip in round-robin
	uint8_t _serial_telem_consecutive_timeouts[DSHOT_MAX_MOTORS] = {};
	hrt_abstime _serial_telem_last_retry = 0;

	// Serial Telemetry
	DShotTelemetry _telemetry;
	DShotBuzzer _buzzer;
	static char _serial_port_path[20];
	static bool _telemetry_swap_rxtx;
	static px4::atomic_bool _request_telemetry_init;
	int _telemetry_motor_index = -1;
	uint32_t _telemetry_requested_mask = 0;
	hrt_abstime _serial_telem_delay_until = ESC_INIT_TELEM_DELAY;

	// Parameters we must load only at init
	bool _serial_telemetry_enabled = false;
	bool _bdshot_edt_enabled = false;

	// Cached parameters (updated in update_params())
	bool _3d_enabled = false;
	int _3d_dead_l = 0;
	int _3d_dead_h = 0;
	float _dshot_min = 0.f;
	int _esc_type = 0;

	// Hardware initialization state
	bool _hardware_initialized = false;
	uint32_t _dshot_frequency = 0;
	uint32_t _bdshot_timer_channels = 0;

	// Perf counters
	perf_counter_t	_cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t	_bdshot_recv_perf{perf_alloc(PC_COUNT, MODULE_NAME": bdshot recv")};
	perf_counter_t	_bdshot_error_perf{perf_alloc(PC_COUNT, MODULE_NAME": bdshot error")};
	perf_counter_t	_serial_telem_success_perf{perf_alloc(PC_COUNT, MODULE_NAME": serial telem success")};
	perf_counter_t	_serial_telem_error_perf{perf_alloc(PC_COUNT, MODULE_NAME": serial telem error")};
	perf_counter_t	_serial_telem_timeout_perf{perf_alloc(PC_COUNT, MODULE_NAME": serial telem timeout")};
	perf_counter_t	_serial_telem_allsampled_perf{perf_alloc(PC_COUNT, MODULE_NAME": serial telem all sampled")};

	// One DShot command, repeated for a number of frames to a set of motors
	struct DShotCommand {
		uint16_t command{DSHOT_CMD_MOTOR_STOP};
		uint16_t motor_mask{0};
		uint8_t num_repetitions{0};
		bool expect_response{false}; // the ESC answers over the telemetry UART
		bool saves_settings{false}; // the ESC writes its settings to flash
		bool programming{false}; // one of an EEPROM setting's enter, address, value and exit frames

		bool finished() const { return num_repetitions == 0; }
	};

	// Commands go out one at a time while the motors are stopped. A sequence nothing may interrupt (one EEPROM
	// setting as enter, address, value and exit; an actuator command with its save) is queued whole.
	class CommandQueue
	{
	public:
		bool push(const DShotCommand &command)
		{
			if (_count == CAPACITY) {
				return false;
			}

			_commands[(_head + _count++) % CAPACITY] = command;
			return true;
		}

		bool pop(DShotCommand &command)
		{
			if (_count == 0) {
				return false;
			}

			command = _commands[_head];
			_head = (_head + 1) % CAPACITY;
			_count--;
			return true;
		}

		bool front(DShotCommand &command) const
		{
			if (_count == 0) {
				return false;
			}

			command = _commands[_head];
			return true;
		}

		bool empty() const { return _count == 0; }
		int space() const { return CAPACITY - _count; }

	private:
		static constexpr int CAPACITY = 8;
		DShotCommand _commands[CAPACITY] {};
		int _head{0};
		int _count{0};
	};

	CommandQueue _command_queue;
	DShotCommand _current_command{};
	uint8_t _current_command_repetitions{0};

	// The EEPROM write in progress, expanded one setting at a time as the queue drains
	esc_eeprom_write_s _eeprom_write{};
	uint16_t _eeprom_write_motor_mask{0};
	int _eeprom_write_next{-1}; // index of the next setting to queue, -1 when no write is in progress
	int _eeprom_write_setting{-1}; // index of the setting whose frames were queued last

	param_t _param_pole_count_handles[DSHOT_MAX_MOTORS] {};
	int32_t _pole_count_params[DSHOT_MAX_MOTORS] {};
	int get_pole_count(int motor_index) const;

	// Parameters
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::DSHOT_ESC_TYPE>) _param_dshot_esc_type,
		(ParamFloat<px4::params::DSHOT_MIN>)    _param_dshot_min,
		(ParamBool<px4::params::DSHOT_3D_ENABLE>) _param_dshot_3d_enable,
		(ParamInt<px4::params::DSHOT_3D_DEAD_H>) _param_dshot_3d_dead_h,
		(ParamInt<px4::params::DSHOT_3D_DEAD_L>) _param_dshot_3d_dead_l,
		(ParamBool<px4::params::DSHOT_BIDIR_EDT>) _param_dshot_bidir_edt,
		(ParamInt<px4::params::DSHOT_BUZZ_CFG>) _param_dshot_buzz_cfg,
		(ParamInt<px4::params::DSHOT_BUZZ_AUX>) _param_dshot_buzz_aux,
		(ParamInt<px4::params::DSHOT_BUZZ_TONE>) _param_dshot_buzz_tone,
		(ParamBool<px4::params::DSHOT_BUZZ_MODE>) _param_dshot_buzz_mode,
		(ParamBool<px4::params::DSHOT_ARM_BEEP>) _param_dshot_arm_beep,
		(ParamFloat<px4::params::DSHOT_ARM_DELAY>) _param_dshot_arm_delay
	)
};
