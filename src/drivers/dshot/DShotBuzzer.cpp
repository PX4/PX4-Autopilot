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

#include "DShotBuzzer.h"

#include <lib/circuit_breaker/circuit_breaker.h>
#include <mathlib/mathlib.h>

using namespace time_literals;

// DShot ESCs require at least 260 ms between consecutive BEEP commands
static constexpr hrt_abstime BEEP_HOLD_INTERVAL = 300_ms;
static constexpr hrt_abstime RC_BEACON_INTERVAL = 1_s;
static constexpr hrt_abstime RC_STALE_TIMEOUT = 1_s;
static constexpr hrt_abstime ESC_BOOT_SETTLE_DELAY = 3_s;
static constexpr hrt_abstime MODE_REJECT_TIMEOUT = 150_ms;
static constexpr hrt_abstime ARM_BEEP_INTERVAL = 500_ms;
static constexpr hrt_abstime ARM_SPINUP_QUIET_TAIL = 350_ms;
static constexpr int BEEP_REPETITIONS = 2;

px4::atomic<uint32_t> DShotBuzzer::_manual_beep_request{0};

void DShotBuzzer::init()
{
	_init_time = hrt_absolute_time();
	_cbrk_buzzer_enabled = circuit_breaker_enabled("CBRK_BUZZER", CBRK_BUZZER_KEY);
}

void DShotBuzzer::setConfig(int32_t cfg_mask, int32_t aux_channel, int32_t beacon_tone,
			    bool mode_beep_enabled, bool arm_beep_enabled, float arm_delay_s)
{
	_cfg_mask = cfg_mask;
	_aux_channel = math::constrain<int32_t>(aux_channel, 0, 6);
	_beacon_tone = clampTone(beacon_tone);
	_mode_beep_enabled = mode_beep_enabled;
	_arm_beep_enabled = arm_beep_enabled;
	const float clamped_delay = math::constrain(arm_delay_s, 0.f, 5.f);
	_arm_delay_us = static_cast<hrt_abstime>(clamped_delay * 1e6f);
	_cbrk_buzzer_enabled = circuit_breaker_enabled("CBRK_BUZZER", CBRK_BUZZER_KEY);

	if (!(_cfg_mask & CFG_BIT_SYSTEM_TUNES) && !_mode_beep_enabled) {
		clearSequence();
	}

	if (!(_cfg_mask & CFG_BIT_RC_BEACON) || _aux_channel == 0) {
		_beacon_active = false;
	}

	if (!_arm_beep_enabled || _arm_delay_us == 0) {
		_arm_delay_active = false;
	}
}

void DShotBuzzer::requestManualBeep(uint8_t tone, uint16_t motor_mask)
{
	const uint8_t clamped_tone = math::constrain<uint8_t>(tone, DSHOT_CMD_BEEP1, DSHOT_CMD_BEEP5);
	const uint32_t packed = (1u << 31) | (static_cast<uint32_t>(clamped_tone) << 16) | motor_mask;
	_manual_beep_request.store(packed);
}

void DShotBuzzer::update(bool raw_armed, hrt_abstime now)
{
	if (_init_time == 0) {
		_init_time = now;
	}

	actuator_armed_s actuator_armed{};

	if (_actuator_armed_sub.update(&actuator_armed)) {
		_actuator_armed = actuator_armed.armed;
	}

	vehicle_land_detected_s land_detected{};

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
	}

	// Only delay motor spin-up on a normal ground arming transition;
	// mid-air re-arming and actuator tests bypass the delay.
	if (!raw_armed) {
		_arm_delay_active = false;

	} else if (!_raw_armed_prev && raw_armed) {
		if (_arm_beep_enabled && _arm_delay_us > 0 && _actuator_armed && _landed) {
			_arm_delay_active = true;
			_arm_delay_end_time = now + _arm_delay_us;
			_arm_beep_last_time = 0;
			clearSequence();
			_beacon_active = false;
			_mode_slot_change_time = 0;
		}

	} else if (_arm_delay_active && (now >= _arm_delay_end_time || !_landed)) {
		_arm_delay_active = false;
	}

	_raw_armed_prev = raw_armed;

	const bool motors_spinning = raw_armed && !_arm_delay_active;
	_motors_spinning = motors_spinning;

	updateModeSwitchBeep(motors_spinning, now);

	const uint32_t manual_req = _manual_beep_request.fetch_and(0u);

	if ((manual_req & (1u << 31)) != 0u && !motors_spinning && !_arm_delay_active) {
		_pending_manual_tone = clampTone(static_cast<int32_t>((manual_req >> 16) & 0xFFu));
		_pending_manual_mask = static_cast<uint16_t>(manual_req & 0xFFFFu);
	}

	if (motors_spinning) {
		clearSequence();
		_beacon_active = false;
		_pending_manual_tone = 0;
		_pending_manual_mask = 0;

		// Drain stale tunes so they do not replay on landing
		tune_control_s tune{};

		while (_tune_control_sub.update(&tune)) {
		}

		return;
	}

	if (_arm_delay_active) {
		tune_control_s tune{};

		while (_tune_control_sub.update(&tune)) {
		}

		return;
	}

	tune_control_s tune{};

	while (_tune_control_sub.update(&tune)) {
		if ((_cfg_mask & CFG_BIT_SYSTEM_TUNES) && !_cbrk_buzzer_enabled) {
			handleTuneControl(tune, now);
		}
	}

	updateRcBeacon(now);
}

bool DShotBuzzer::nextCommand(uint16_t all_motors_mask, hrt_abstime now,
			      uint16_t &command, uint16_t &motor_mask, int &num_repetitions)
{
	if (_motors_spinning || all_motors_mask == 0) {
		return false;
	}

	if (now < _next_allowed_beep) {
		return false;
	}

	if (_arm_delay_active) {
		// Leave a quiet zero-throttle tail so ESCs finish the last beep before spin-up
		if (_arm_delay_end_time > now && (_arm_delay_end_time - now) >= ARM_SPINUP_QUIET_TAIL) {
			if (_arm_beep_last_time == 0 || (now - _arm_beep_last_time) >= ARM_BEEP_INTERVAL) {
				command = DSHOT_CMD_BEEP5;
				motor_mask = all_motors_mask;
				num_repetitions = BEEP_REPETITIONS;

				_arm_beep_last_time = now;
				_next_allowed_beep = now + BEEP_HOLD_INTERVAL;
				return true;
			}
		}

		return false;
	}

	if (_pending_manual_tone != 0) {
		command = _pending_manual_tone;
		motor_mask = (_pending_manual_mask != 0) ? (_pending_manual_mask & all_motors_mask) : all_motors_mask;
		num_repetitions = BEEP_REPETITIONS;

		_pending_manual_tone = 0;
		_pending_manual_mask = 0;

		if (motor_mask != 0) {
			_next_allowed_beep = now + BEEP_HOLD_INTERVAL;
			return true;
		}
	}

	if ((now - _init_time) < ESC_BOOT_SETTLE_DELAY) {
		return false;
	}

	if (_beacon_active && (_cfg_mask & CFG_BIT_RC_BEACON)) {
		if (_last_beacon_time == 0 || (now - _last_beacon_time) >= RC_BEACON_INTERVAL) {
			command = _beacon_tone;
			motor_mask = all_motors_mask;
			num_repetitions = BEEP_REPETITIONS;

			_last_beacon_time = now;
			_next_allowed_beep = now + BEEP_HOLD_INTERVAL;
			return true;
		}

		return false;
	}

	if (_sequence_active) {
		if (_note_index >= _active_pattern.length && _active_pattern.repeat_interval > 0 && now >= _repeat_due_time) {
			_note_index = 0;
		}

		if (_note_index < _active_pattern.length) {
			command = _active_pattern.notes[_note_index];
			motor_mask = all_motors_mask;
			num_repetitions = BEEP_REPETITIONS;

			_note_index++;
			_next_allowed_beep = now + BEEP_HOLD_INTERVAL;

			if (_note_index >= _active_pattern.length) {
				if (_active_pattern.repeat_interval > 0) {
					_repeat_due_time = now + _active_pattern.repeat_interval;

				} else {
					_sequence_active = false;
				}
			}

			return true;
		}
	}

	return false;
}

void DShotBuzzer::updateModeSwitchBeep(bool motors_spinning, hrt_abstime now)
{
	const bool boot_settled = (now - _init_time) >= ESC_BOOT_SETTLE_DELAY;
	const bool can_emit = _mode_beep_enabled && !motors_spinning && !_arm_delay_active && !_beacon_active && boot_settled;

	vehicle_status_s status{};

	if (_vehicle_status_sub.update(&status)) {
		if (!_nav_state_initialized) {
			_last_nav_state = status.nav_state;
			_nav_state_initialized = true;

		} else if (status.nav_state != _last_nav_state) {
			_last_nav_state = status.nav_state;
			_mode_slot_change_time = 0;

			if (can_emit) {
				Pattern p{};
				p.notes[0] = DSHOT_CMD_BEEP4;
				p.length = 1;
				startPattern(p, now);
			}
		}
	}

	manual_control_switches_s switches{};

	if (_manual_control_switches_sub.update(&switches)) {
		if (!_mode_slot_initialized) {
			_last_mode_slot = switches.mode_slot;
			_mode_slot_initialized = true;

		} else if (switches.mode_slot != _last_mode_slot) {
			_last_mode_slot = switches.mode_slot;

			if (can_emit && switches.mode_slot != manual_control_switches_s::MODE_SLOT_NONE) {
				_mode_slot_change_time = now;

			} else {
				_mode_slot_change_time = 0;
			}
		}
	}

	// Mode slot moved without a matching nav_state change: signal mode rejection
	if (_mode_slot_change_time != 0) {
		if (!can_emit) {
			_mode_slot_change_time = 0;

		} else if ((now - _mode_slot_change_time) >= MODE_REJECT_TIMEOUT) {
			_mode_slot_change_time = 0;
			Pattern p{};
			p.notes[0] = DSHOT_CMD_BEEP2;
			p.notes[1] = DSHOT_CMD_BEEP1;
			p.length = 2;
			startPattern(p, now);
		}
	}
}

void DShotBuzzer::handleTuneControl(const tune_control_s &tune, hrt_abstime now)
{
	if (tune.timestamp == 0) {
		return;
	}

	if (tune.tune_id == tune_control_s::TUNE_ID_STOP && tune.frequency == 0) {
		clearSequence();
		return;
	}

	if (_sequence_active && _active_pattern.repeat_interval == 0 && !tune.tune_override) {
		return;
	}

	Pattern p{};

	switch (tune.tune_id) {
	case tune_control_s::TUNE_ID_STOP:
		p.notes[0] = toneFromFrequency(tune.frequency);
		p.length = 1;
		break;

	case tune_control_s::TUNE_ID_STARTUP:
		p.notes[0] = DSHOT_CMD_BEEP1;
		p.notes[1] = DSHOT_CMD_BEEP3;
		p.notes[2] = DSHOT_CMD_BEEP5;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_ERROR:
		p.notes[0] = DSHOT_CMD_BEEP5;
		p.notes[1] = DSHOT_CMD_BEEP1;
		p.notes[2] = DSHOT_CMD_BEEP5;
		p.notes[3] = DSHOT_CMD_BEEP1;
		p.length = 4;
		break;

	case tune_control_s::TUNE_ID_NOTIFY_POSITIVE:
		p.notes[0] = DSHOT_CMD_BEEP3;
		p.notes[1] = DSHOT_CMD_BEEP5;
		p.length = 2;
		break;

	case tune_control_s::TUNE_ID_NOTIFY_NEUTRAL:
		p.notes[0] = DSHOT_CMD_BEEP3;
		p.notes[1] = DSHOT_CMD_BEEP3;
		p.length = 2;
		break;

	case tune_control_s::TUNE_ID_NOTIFY_NEGATIVE:
		p.notes[0] = DSHOT_CMD_BEEP4;
		p.notes[1] = DSHOT_CMD_BEEP2;
		p.notes[2] = DSHOT_CMD_BEEP1;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_ARMING_WARNING:
		p.notes[0] = DSHOT_CMD_BEEP5;
		p.length = 1;
		break;

	case tune_control_s::TUNE_ID_BATTERY_WARNING_SLOW:
		p.notes[0] = DSHOT_CMD_BEEP2;
		p.notes[1] = DSHOT_CMD_BEEP2;
		p.length = 2;
		p.repeat_interval = 3_s;
		break;

	case tune_control_s::TUNE_ID_BATTERY_WARNING_FAST:
		p.notes[0] = DSHOT_CMD_BEEP5;
		p.notes[1] = DSHOT_CMD_BEEP5;
		p.notes[2] = DSHOT_CMD_BEEP5;
		p.length = 3;
		p.repeat_interval = 1500_ms;
		break;

	case tune_control_s::TUNE_ID_GPS_WARNING:
		p.notes[0] = DSHOT_CMD_BEEP4;
		p.notes[1] = DSHOT_CMD_BEEP4;
		p.notes[2] = DSHOT_CMD_BEEP2;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_ARMING_FAILURE:
		p.notes[0] = DSHOT_CMD_BEEP3;
		p.notes[1] = DSHOT_CMD_BEEP1;
		p.notes[2] = DSHOT_CMD_BEEP1;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_PARACHUTE_RELEASE:
		p.notes[0] = DSHOT_CMD_BEEP5;
		p.notes[1] = DSHOT_CMD_BEEP3;
		p.notes[2] = DSHOT_CMD_BEEP5;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_SINGLE_BEEP:
		p.notes[0] = _beacon_tone;
		p.length = 1;
		break;

	case tune_control_s::TUNE_ID_HOME_SET:
		p.notes[0] = DSHOT_CMD_BEEP2;
		p.notes[1] = DSHOT_CMD_BEEP4;
		p.notes[2] = DSHOT_CMD_BEEP5;
		p.length = 3;
		break;

	case tune_control_s::TUNE_ID_SD_INIT:
	case tune_control_s::TUNE_ID_PROG_PX4IO_OK:
		p.notes[0] = DSHOT_CMD_BEEP2;
		p.notes[1] = DSHOT_CMD_BEEP4;
		p.length = 2;
		break;

	case tune_control_s::TUNE_ID_SD_ERROR:
	case tune_control_s::TUNE_ID_PROG_PX4IO_ERR:
		p.notes[0] = DSHOT_CMD_BEEP2;
		p.notes[1] = DSHOT_CMD_BEEP1;
		p.length = 2;
		break;

	case tune_control_s::TUNE_ID_POWER_OFF:
		p.notes[0] = DSHOT_CMD_BEEP5;
		p.notes[1] = DSHOT_CMD_BEEP3;
		p.notes[2] = DSHOT_CMD_BEEP1;
		p.length = 3;
		break;

	default:
		return;
	}

	if (p.length > 0) {
		startPattern(p, now);
	}
}

void DShotBuzzer::updateRcBeacon(hrt_abstime now)
{
	if (!(_cfg_mask & CFG_BIT_RC_BEACON) || _aux_channel < 1 || _aux_channel > 6) {
		_beacon_active = false;
		return;
	}

	manual_control_setpoint_s manual_ctrl{};

	if (!_manual_control_setpoint_sub.copy(&manual_ctrl)) {
		_beacon_active = false;
		return;
	}

	if (!manual_ctrl.valid || manual_ctrl.timestamp == 0 || hrt_elapsed_time(&manual_ctrl.timestamp) > RC_STALE_TIMEOUT) {
		_beacon_active = false;
		return;
	}

	float aux_val = NAN;

	switch (_aux_channel) {
	case 1: aux_val = manual_ctrl.aux1; break;

	case 2: aux_val = manual_ctrl.aux2; break;

	case 3: aux_val = manual_ctrl.aux3; break;

	case 4: aux_val = manual_ctrl.aux4; break;

	case 5: aux_val = manual_ctrl.aux5; break;

	case 6: aux_val = manual_ctrl.aux6; break;

	default: break;
	}

	const bool active = PX4_ISFINITE(aux_val) && (aux_val > 0.5f);

	if (active && !_beacon_active) {
		_last_beacon_time = 0;
	}

	_beacon_active = active;
}

void DShotBuzzer::startPattern(const Pattern &pattern, hrt_abstime now)
{
	_active_pattern = pattern;
	_note_index = 0;
	_sequence_active = true;
	_repeat_due_time = now;
}

void DShotBuzzer::clearSequence()
{
	_sequence_active = false;
	_note_index = 0;
	_active_pattern.length = 0;
	_active_pattern.repeat_interval = 0;
}

uint8_t DShotBuzzer::toneFromFrequency(uint16_t frequency) const
{
	if (frequency == 0) {
		return _beacon_tone;
	}

	if (frequency < 600) {
		return DSHOT_CMD_BEEP1;

	} else if (frequency < 1000) {
		return DSHOT_CMD_BEEP2;

	} else if (frequency < 1500) {
		return DSHOT_CMD_BEEP3;

	} else if (frequency < 2200) {
		return DSHOT_CMD_BEEP4;
	}

	return DSHOT_CMD_BEEP5;
}

uint8_t DShotBuzzer::clampTone(int32_t tone) const
{
	return static_cast<uint8_t>(math::constrain<int32_t>(tone, DSHOT_CMD_BEEP1, DSHOT_CMD_BEEP5));
}
