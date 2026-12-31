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
#include <drivers/drv_hrt.h>
#include <px4_platform_common/atomic.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/tune_control.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

class DShotBuzzer
{
public:
	static constexpr int32_t CFG_BIT_SYSTEM_TUNES = (1 << 0);
	static constexpr int32_t CFG_BIT_RC_BEACON = (1 << 1);

	DShotBuzzer() = default;
	~DShotBuzzer() = default;

	void init();

	void setConfig(int32_t cfg_mask, int32_t aux_channel, int32_t beacon_tone,
		       bool mode_beep_enabled, bool arm_beep_enabled, float arm_delay_s);

	void update(bool raw_armed, hrt_abstime now);

	bool isArmDelayActive() const { return _arm_delay_active; }

	bool nextCommand(uint16_t all_motors_mask, hrt_abstime now,
			 uint16_t &command, uint16_t &motor_mask, int &num_repetitions);

	// Thread-safe one-shot CLI request (motor_mask == 0 targets all motors)
	static void requestManualBeep(uint8_t tone, uint16_t motor_mask);

	bool isBeaconActive() const { return _beacon_active; }
	bool isModeBeepEnabled() const { return _mode_beep_enabled; }
	bool isArmBeepEnabled() const { return _arm_beep_enabled; }
	float armDelaySeconds() const { return static_cast<float>(_arm_delay_us) * 1e-6f; }
	int32_t configMask() const { return _cfg_mask; }
	int32_t auxChannel() const { return _aux_channel; }
	uint8_t beaconTone() const { return _beacon_tone; }

private:
	static constexpr uint8_t MAX_SEQUENCE_NOTES = 4;

	struct Pattern {
		uint8_t notes[MAX_SEQUENCE_NOTES] {};
		uint8_t length{0};
		hrt_abstime repeat_interval{0};
	};

	void handleTuneControl(const tune_control_s &tune, hrt_abstime now);
	void updateModeSwitchBeep(bool motors_spinning, hrt_abstime now);
	void updateRcBeacon(hrt_abstime now);
	void startPattern(const Pattern &pattern, hrt_abstime now);
	void clearSequence();

	uint8_t toneFromFrequency(uint16_t frequency) const;
	uint8_t clampTone(int32_t tone) const;

	uORB::Subscription _tune_control_sub{ORB_ID(tune_control)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _manual_control_switches_sub{ORB_ID(manual_control_switches)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _actuator_armed_sub{ORB_ID(actuator_armed)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};

	int32_t _cfg_mask{0};
	int32_t _aux_channel{0};
	uint8_t _beacon_tone{DSHOT_CMD_BEEP1};
	bool _mode_beep_enabled{false};
	bool _arm_beep_enabled{false};
	hrt_abstime _arm_delay_us{2500000};

	bool _cbrk_buzzer_enabled{false};
	bool _motors_spinning{false};
	bool _raw_armed_prev{false};
	bool _actuator_armed{false};
	bool _landed{true};
	bool _beacon_active{false};

	bool _arm_delay_active{false};
	hrt_abstime _arm_delay_end_time{0};
	hrt_abstime _arm_beep_last_time{0};

	bool _nav_state_initialized{false};
	uint8_t _last_nav_state{0};
	bool _mode_slot_initialized{false};
	uint8_t _last_mode_slot{manual_control_switches_s::MODE_SLOT_NONE};
	hrt_abstime _mode_slot_change_time{0};

	hrt_abstime _init_time{0};
	hrt_abstime _next_allowed_beep{0};
	hrt_abstime _last_beacon_time{0};

	Pattern _active_pattern{};
	uint8_t _note_index{0};
	bool _sequence_active{false};
	hrt_abstime _repeat_due_time{0};

	// Packed CLI request: bit 31 = pending, bits 16..23 = tone (1..5), bits 0..15 = motor mask
	static px4::atomic<uint32_t> _manual_beep_request;
	uint8_t _pending_manual_tone{0};
	uint16_t _pending_manual_mask{0};
};
