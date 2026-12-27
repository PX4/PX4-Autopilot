/****************************************************************************
 *
 *   Copyright (c) 2019-2021 PX4 Development Team. All rights reserved.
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

#include <stdio.h>
#include <float.h>
#include <lib/battery/battery.h>
#include <lib/instance_param/InstanceParam.hpp>
#include "analog_battery.h"

// Defaults to use if the parameters are not set
#if BOARD_NUMBER_BRICKS > 0
#if defined(BOARD_BATT_V_LIST) && defined(BOARD_BATT_I_LIST)
static constexpr int   DEFAULT_V_CHANNEL[BOARD_NUMBER_BRICKS] = BOARD_BATT_V_LIST;
static constexpr int   DEFAULT_I_CHANNEL[BOARD_NUMBER_BRICKS] = BOARD_BATT_I_LIST;
#else
#error  "BOARD_BATT_V_LIST and BOARD_BATT_I_LIST need to be defined"
#endif
#else
static constexpr int DEFAULT_V_CHANNEL[1] = {-1};
static constexpr int DEFAULT_I_CHANNEL[1] = {-1};
#endif

// BAT${i}_* parameters of analog batteries; the count matches max_num_config_instances in module.yaml
static constexpr int MAX_ANALOG_BATTERIES = 2;
static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES, 1> V_DIV{"BAT${i}_V_DIV"};
static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES, 1> A_PER_V{"BAT${i}_A_PER_V"};
static constexpr instance_param::Family<int32_t, MAX_ANALOG_BATTERIES, 1> V_CHANNEL{"BAT${i}_V_CHANNEL"};
static constexpr instance_param::Family<int32_t, MAX_ANALOG_BATTERIES, 1> I_CHANNEL{"BAT${i}_I_CHANNEL"};
static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES, 1> V_FILT{"BAT${i}_V_FILT"};
static constexpr instance_param::Family<float, MAX_ANALOG_BATTERIES, 1> I_FILT{"BAT${i}_I_FILT"};

AnalogBattery::AnalogBattery(int index, ModuleParams *parent, const int sample_interval_us, const uint8_t source,
			     const uint8_t priority) :
	Battery(index, parent, sample_interval_us, source)
{
	Battery::setPriority(priority);

	_analog_param_handles.v_offs_cur = param_find("BAT_V_OFFS_CURR");
	_analog_param_handles.v_div = V_DIV.find(index);
	_analog_param_handles.a_per_v = A_PER_V.find(index);
	_analog_param_handles.v_channel = V_CHANNEL.find(index);
	_analog_param_handles.i_channel = I_CHANNEL.find(index);
	_analog_param_handles.v_filt = V_FILT.find(index);
	_analog_param_handles.i_filt = I_FILT.find(index);
}

void
AnalogBattery::updateBatteryStatusADC(hrt_abstime timestamp, float voltage_raw, float current_raw)
{
	float voltage_v = voltage_raw * _analog_params.v_div;
	const bool connected = voltage_v > BOARD_ADC_OPEN_CIRCUIT_V &&
			       (BOARD_ADC_OPEN_CIRCUIT_V <= BOARD_VALID_UV || is_valid());
	float current_a = (current_raw - _analog_params.v_offs_cur) * _analog_params.a_per_v;

	if (_analog_params.v_filt > FLT_EPSILON || _analog_params.i_filt > FLT_EPSILON) {
		if (_last_timestamp == 0) {
			_last_timestamp = timestamp;
		}

		const hrt_abstime dt_us = timestamp - _last_timestamp;
		_last_timestamp = timestamp;

		if (_analog_params.v_filt > FLT_EPSILON) {
			if (!_voltage_filter_seeded) {
				_voltage_filter.reset(fmaxf(voltage_v, 0.f));
				_voltage_filter_seeded = true;
			}

			voltage_v = _voltage_filter.update(fmaxf(voltage_v, 0.f), dt_us);
		}

		if (_analog_params.i_filt > FLT_EPSILON) {
			if (!_current_filter_seeded) {
				_current_filter.reset(fmaxf(current_a, 0.f));
				_current_filter_seeded = true;
			}

			current_a = _current_filter.update(fmaxf(current_a, 0.f), dt_us);
		}
	}

	Battery::setConnected(connected);
	Battery::updateVoltage(voltage_v);
	Battery::updateCurrent(current_a);
	Battery::updateAndPublishBatteryStatus(timestamp);
}

bool AnalogBattery::is_valid()
{
#ifdef BOARD_BRICK_VALID_LIST
	bool valid[BOARD_NUMBER_BRICKS] = BOARD_BRICK_VALID_LIST;
	return valid[_index - 1];
#else
	// TODO: Maybe return false instead?
	return true;
#endif
}

int AnalogBattery::get_voltage_channel()
{
	if (_analog_params.v_channel == V_CHANNEL_DISABLED) {
		return -1;

	} else if (_analog_params.v_channel >= 0) {
		return _analog_params.v_channel;

	} else {
		return DEFAULT_V_CHANNEL[_index - 1];
	}
}


int AnalogBattery::get_current_channel()
{
	if (_analog_params.i_channel >= 0) {
		return _analog_params.i_channel;

	} else {
		return DEFAULT_I_CHANNEL[_index - 1];
	}
}

void
AnalogBattery::updateParams()
{
	param_get(_analog_param_handles.v_div, &_analog_params.v_div);
	param_get(_analog_param_handles.a_per_v, &_analog_params.a_per_v);
	param_get(_analog_param_handles.v_channel, &_analog_params.v_channel);
	param_get(_analog_param_handles.i_channel, &_analog_params.i_channel);
	param_get(_analog_param_handles.v_offs_cur, &_analog_params.v_offs_cur);
	param_get(_analog_param_handles.v_filt, &_analog_params.v_filt);
	param_get(_analog_param_handles.i_filt, &_analog_params.i_filt);

	if (_analog_params.v_filt > FLT_EPSILON) {
		const float voltage_state = _voltage_filter.getState();
		_voltage_filter = AlphaFilter<float>(static_cast<uint64_t>(_analog_params.v_filt * 1e6f));

		if (_voltage_filter_seeded) {
			_voltage_filter.reset(voltage_state);
		}

	} else {
		// reseed from the next sample if the filter is enabled again
		_voltage_filter_seeded = false;
	}

	if (_analog_params.i_filt > FLT_EPSILON) {
		const float current_state = _current_filter.getState();
		_current_filter = AlphaFilter<float>(static_cast<uint64_t>(_analog_params.i_filt * 1e6f));

		if (_current_filter_seeded) {
			_current_filter.reset(current_state);
		}

	} else {
		// reseed from the next sample if the filter is enabled again
		_current_filter_seeded = false;
	}

	Battery::updateParams();
}
