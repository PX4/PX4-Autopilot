/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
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

#include "BatterySimulator.hpp"
#include <cmath>

ModuleBase::Descriptor BatterySimulator::desc{task_spawn, custom_command, print_usage};

BatterySimulator::BatterySimulator() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
	for (int i = 0; i < battery_status_s::MAX_INSTANCES; i++) {
		_batteries[i] = new Battery(i + 1, this, BATTERY_SIMLATOR_SAMPLE_INTERVAL_US, battery_status_s::SOURCE_POWER_MODULE);

		if (_batteries[i] == nullptr) {
			PX4_ERR("battery %d alloc failed", i + 1);
		}

		char param_name[17]; // 16 chars for parameter name + null terminator

		snprintf(param_name, sizeof(param_name), "SIM_BAT%d_MIN_PCT", i + 1);
		_min_pct_handles[i] = param_find(param_name);

		if (_min_pct_handles[i] == PARAM_INVALID) {
			PX4_ERR("Could not find parameter with name %s", param_name);
		}
	}

	updateParams();
}

BatterySimulator::~BatterySimulator()
{
	for (Battery *battery : _batteries) {
		delete battery;
	}

	perf_free(_loop_perf);
}

bool BatterySimulator::init()
{
	for (Battery *battery : _batteries) {
		if (battery == nullptr) {
			return false;
		}
	}

	ScheduleOnInterval(BATTERY_SIMLATOR_SAMPLE_INTERVAL_US);
	return true;
}

void BatterySimulator::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	// Check if parameters have changed
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams();
	}

	if (_vehicle_status_sub.updated()) {
		vehicle_status_s vehicle_status;

		if (_vehicle_status_sub.copy(&vehicle_status)) {
			_armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);
		}
	}

	const hrt_abstime now_us = hrt_absolute_time();
	const bool disarmed_now = _was_armed && !_armed;
	_was_armed = _armed;
	const float c = current(now_us);
	const float per_battery_current = (_armed || c < 0.f) ? c : 0.f;

	for (int i = 0; i < battery_status_s::MAX_INSTANCES; i++) {
		Battery &battery = *_batteries[i];

		// Without a capacity the battery stays full and has no current measurement. It keeps publishing,
		// otherwise its last status, e.g. with a remaining time from a previous capacity, would remain.
		float percentage = 1.f;
		float ibatt = -1.f;

		if (_battery_enabled[i]) {
			const float capacity = battery.getCapacity(); // capacity = 0 is gated by _battery_enabled
			const float min_percentage = minimumPercentage(i) / 100.f;
			const bool min_percentage_raised = min_percentage > _last_min_percentage[i];
			_last_min_percentage[i] = min_percentage;

			const float min_percentage_discharged_mah = (1.f - min_percentage) * capacity;

			if (disarmed_now) {
				// Fresh battery for the next flight
				battery.resetDischargedMah();

			} else if (min_percentage_raised && battery.getDischargedMah() > min_percentage_discharged_mah) {
				// Regain capacity
				battery.resetDischargedMah(min_percentage_discharged_mah);

			} else {
				// Hold at the minimum charge: the current is still reported, but the count stops there
				battery.limitDischargedMah(min_percentage_discharged_mah);
			}

			percentage = math::max(1.f - battery.getDischargedMah() / capacity, min_percentage);

			ibatt = per_battery_current;
		}

		battery.updateCurrent(ibatt); // update the current first

		// Open circuit voltage from the state of charge
		float vbatt = math::interpolate(percentage, 0.f, 1.f, battery.empty_cell_voltage(),
						battery.full_cell_voltage()) * battery.cell_count();

		// Minus the load drop the Battery library compensates for
		vbatt -= battery.getInternalResistance() * battery.cell_count() * math::max(battery.getCurrent(), 0.f);

		battery.setConnected(true);
		battery.updateVoltage(vbatt);
		battery.updateAndPublishBatteryStatus(now_us);
	}

	perf_end(_loop_perf);
}

void BatterySimulator::updateParams()
{
	ModuleParams::updateParams();

	_enabled_batteries = 0;

	for (int i = 0; i < battery_status_s::MAX_INSTANCES; i++) {

		// Update battery status
		if (_batteries[i] != nullptr && _batteries[i]->isSourceSelected()) {
			_battery_enabled[i] = _batteries[i]->getCapacity() > 0.f;

			if (_battery_enabled[i]) {
				_enabled_batteries++;
				_capacity_warned[i] = false;

			} else if (_param_sim_bat_i_mot.get() > 0.f && !_capacity_warned[i]) {
				// Only a problem when a current is simulated, without it no battery drains
				PX4_WARN("BAT%d_CAPACITY not set, simulated battery %d will not drain", i + 1, i + 1);
				_capacity_warned[i] = true;
			}

		} else {
			_battery_enabled[i] = false;
		}

		if (_min_pct_handles[i] != PARAM_INVALID) {
			param_get(_min_pct_handles[i], &_min_pct_override[i]);
		}
	}
}

float BatterySimulator::current(hrt_abstime now_us)
{
	if (_enabled_batteries < 1 || _param_sim_bat_i_mot.get() <= 0.f) {
		return -1.0f; // no batteries simulated or no current drain simulated
	}

	esc_status_s esc_status;

	if (_esc_status_sub.update(&esc_status)) {
		_esc_current = 0.f;

		for (int i = 0; i < math::min(static_cast<int>(esc_status.esc_count), static_cast<int>(esc_status_s::CONNECTED_ESC_MAX)); i++) {
			// Only motors, servos and other outputs are part of SIM_BAT_I_IDLE
			if (math::isInRange(esc_status.esc[i].actuator_function, esc_report_s::ACTUATOR_FUNCTION_MOTOR1,
					    esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
				_esc_current += esc_status.esc[i].esc_current;
			}
		}

		_esc_status_timestamp = esc_status.timestamp;
	}

	// Without a recent ESC status, e.g. right after startup, only the idle current is drawn
	const bool esc_valid = (_esc_status_timestamp != 0) && (now_us < _esc_status_timestamp + 500_ms);
	const float esc_current = esc_valid ? _esc_current : 0.f;

	return (_param_sim_bat_i_idle.get() + esc_current) / _enabled_batteries;
}

float BatterySimulator::minimumPercentage(int battery_index) const
{
	// Only a negative override means: use the floor shared by all batteries. Zero is a valid floor.
	return (_min_pct_override[battery_index] >= 0.f) ? _min_pct_override[battery_index] : _param_sim_bat_min_pct.get();
}

int BatterySimulator::task_spawn(int argc, char *argv[])
{
	BatterySimulator *instance = new BatterySimulator();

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

int BatterySimulator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int BatterySimulator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description


)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("battery_simulator", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int battery_simulator_main(int argc, char *argv[])
{
	return ModuleBase::main(BatterySimulator::desc, argc, argv);
}
