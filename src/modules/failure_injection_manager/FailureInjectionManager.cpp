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

#include "FailureInjectionManager.hpp"
#include "FailureStrings.hpp"

#include <cmath>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

ModuleBase::Descriptor FailureInjectionManager::desc{task_spawn, custom_command, print_usage};

FailureInjectionManager::FailureInjectionManager() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

bool FailureInjectionManager::init()
{
	if (!_vehicle_command_sub.registerCallback()) {
		PX4_ERR("vehicle_command callback registration failed");
		return false;
	}

	if (_param_sys_fail_rc_rst.get() != 0 && !rcResetEnabled()) {
		PX4_WARN("SYS_FAIL_RC_RST uses the same aux input as SYS_FAIL_RC_SRC, reset switch disabled");
	}

	if (_param_sys_fail_rc_src.get() != 0 || rcResetEnabled()) {
		if (!_manual_control_setpoint_sub.registerCallback()) {
			PX4_ERR("manual_control_setpoint callback registration failed");
			return false;
		}
	}

	_failure_injection_pub.advertise();

	return true;
}

void FailureInjectionManager::Run()
{
	if (should_exit()) {
		_vehicle_command_sub.unregisterCallback();
		_manual_control_setpoint_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	vehicle_command_s cmd;

	for (int i = 0; i < vehicle_command_s::ORB_QUEUE_LENGTH && _vehicle_command_sub.update(&cmd); i++) {
		if (cmd.command == vehicle_command_s::VEHICLE_CMD_INJECT_FAILURE) {
			handleCommand(cmd);
		}
	}

	evaluateRcInjection();

	// Republish only when the configuration actually changed
	if (_table.changed()) {
		failure_injection_s msg{};
		_table.fill(msg);
		msg.timestamp = hrt_absolute_time();
		_failure_injection_pub.publish(msg);
		_table.clearChanged();
	}
}

float FailureInjectionManager::auxValue(const manual_control_setpoint_s &manual_control_setpoint, int32_t aux)
{
	// Aux inputs only come from RC; other sources (e.g. MAVLink joystick) report them as 0
	if (!manual_control_setpoint.valid || manual_control_setpoint.data_source != manual_control_setpoint_s::SOURCE_RC) {
		return NAN;
	}

	switch (aux) {
	case 1: return manual_control_setpoint.aux1;

	case 2: return manual_control_setpoint.aux2;

	case 3: return manual_control_setpoint.aux3;

	case 4: return manual_control_setpoint.aux4;

	case 5: return manual_control_setpoint.aux5;

	case 6: return manual_control_setpoint.aux6;

	default: return NAN; // 0 = disabled, or out of range
	}
}

bool FailureInjectionManager::rcResetEnabled() const
{
	return _param_sys_fail_rc_rst.get() != 0 && _param_sys_fail_rc_rst.get() != _param_sys_fail_rc_src.get();
}

void FailureInjectionManager::evaluateRcReset(float value)
{
	if (!PX4_ISFINITE(value)) {
		_rc_reset_position = SwitchPosition::Unknown;
		return;
	}

	SwitchPosition position = _rc_reset_position;

	if (value > 0.5f) {
		position = SwitchPosition::High;

	} else if (value < -0.5f) {
		position = SwitchPosition::Low;

	} else if (fabsf(value) < 0.25f) {
		position = SwitchPosition::Middle;
	}

	if (_rc_reset_position != SwitchPosition::Unknown && position != _rc_reset_position) {
		_table.clearAll();
		mavlink_log_warning(&_mavlink_log_pub, "Cleared: all failures");

		_rc_active = false;
		_rc_latched = true;
	}

	_rc_reset_position = position;
}

void FailureInjectionManager::evaluateRcInjection()
{
	const bool reset_enabled = rcResetEnabled();

	if (_param_sys_fail_rc_src.get() == 0 && !reset_enabled) {
		return;
	}

	manual_control_setpoint_s manual_control_setpoint;

	if (_manual_control_setpoint_sub.update(&manual_control_setpoint)) {
		if (reset_enabled) {
			evaluateRcReset(auxValue(manual_control_setpoint, _param_sys_fail_rc_rst.get()));
		}

		if (_param_sys_fail_rc_src.get() == 0) {
			return;
		}

		const float value = auxValue(manual_control_setpoint, _param_sys_fail_rc_src.get());
		const bool triggered = PX4_ISFINITE(value) && value > 0.5f;

		if (PX4_ISFINITE(value) && !triggered) {
			_rc_latched = false;
		}

		if (triggered && !_rc_active && !_rc_latched) {
			const int32_t raw = _param_sys_fail_rc_inst.get();
			_rc_active_unit = static_cast<uint8_t>(_param_sys_fail_rc_unit.get());
			// SYS_FAIL_RC_INST is an instance bitmask (bit 0 = instance 1); 0 = all instances.
			_rc_active_mask = (raw == 0) ? 0xFFFF : static_cast<uint16_t>(raw);
			_rc_active = true;

			const uint8_t type = static_cast<uint8_t>(_param_sys_fail_rc_mode.get());

			if (_table.injectMask(_rc_active_unit, type, _rc_active_mask) == failure_injection::FailureTable::AckResult::Accepted) {
				announceFailure(_rc_active_unit, type, _rc_active_mask);
			}

		} else if (!triggered && _rc_active) {
			if (_table.injectMask(_rc_active_unit, failure_injection_s::FAILURE_TYPE_OK,
					      _rc_active_mask) == failure_injection::FailureTable::AckResult::Accepted) {
				announceFailure(_rc_active_unit, failure_injection_s::FAILURE_TYPE_OK, _rc_active_mask);
			}

			_rc_active = false;
		}
	}
}

void FailureInjectionManager::handleCommand(const vehicle_command_s &cmd)
{
	const uint8_t unit = static_cast<uint8_t>(lroundf(cmd.param1));
	const uint8_t type = static_cast<uint8_t>(lroundf(cmd.param2));

	uint16_t mask;

	if (PX4_ISFINITE(cmd.param3)) {
		mask = failure_injection::FailureTable::instanceToMask(static_cast<uint8_t>(lroundf(cmd.param3)));

	} else {
		mask = PX4_ISFINITE(cmd.param4) ? static_cast<uint16_t>(lroundf(cmd.param4)) : 0;
	}

	const failure_injection::FailureTable::AckResult ack = _table.injectMask(unit, type, mask);

	if (ack == failure_injection::FailureTable::AckResult::Accepted && mask != 0) {
		announceFailure(unit, type, mask);
	}

	uint8_t result;

	switch (ack) {
	case failure_injection::FailureTable::AckResult::Accepted:
		result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;
		break;

	case failure_injection::FailureTable::AckResult::Rejected:
		result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;
		break;

	case failure_injection::FailureTable::AckResult::Unsupported:
	default:
		result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_UNSUPPORTED;
		break;
	}

	publishAck(cmd, result);
}

void FailureInjectionManager::announceFailure(uint8_t unit, uint8_t type, uint16_t mask)
{
	char phrase[64];
	failure_injection::instancePhrase(mask, phrase, sizeof(phrase));

	if (type == failure_injection_s::FAILURE_TYPE_OK) {
		mavlink_log_warning(&_mavlink_log_pub, "Cleared: %s, %s",
				    failure_injection::unitName(unit), phrase);

	} else {
		mavlink_log_warning(&_mavlink_log_pub, "Injected: %s %s, %s",
				    failure_injection::unitName(unit), failure_injection::typeName(type), phrase);
	}
}

void FailureInjectionManager::publishAck(const vehicle_command_s &cmd, uint8_t result)
{
	vehicle_command_ack_s ack{};
	ack.command = cmd.command;
	ack.from_external = false;
	ack.result = result;
	ack.timestamp = hrt_absolute_time();
	_command_ack_pub.publish(ack);
}

int FailureInjectionManager::task_spawn(int argc, char *argv[])
{
	FailureInjectionManager *instance = new FailureInjectionManager();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int FailureInjectionManager::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int FailureInjectionManager::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

Central module for handling failure injection. It collects failure requests, tracks
the set of active failures, and publishes them on the `failure_injection` topic for
the apply-sites to act on.

Failures can be triggered through:
- `MAV_CMD_INJECT_FAILURE` over MAVLink (e.g. from MAVSDK)
- the `failure` console command
- an RC switch: `SYS_FAIL_RC_SRC` selects the aux input, and `SYS_FAIL_RC_UNIT` /
  `SYS_FAIL_RC_MODE` / `SYS_FAIL_RC_INST` define the failure applied while it is on

Any change of the RC switch selected by `SYS_FAIL_RC_RST` clears all active failures.

Requires `SYS_FAILURE_EN` to be set; the startup script only starts this module when it is.

Failures can be applied both in simulation and on real hardware, where the apply-sites are
compiled in alongside this module.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("failure_injection_manager", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int failure_injection_manager_main(int argc, char *argv[])
{
	return ModuleBase::main(FailureInjectionManager::desc, argc, argv);
}
