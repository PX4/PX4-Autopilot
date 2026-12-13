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

#include "VehicleDistanceSensor.hpp"

namespace sensors
{

VehicleDistanceSensor::VehicleDistanceSensor(ModuleParams *parent) :
	ModuleParams(parent)
{
	updateParams();
}

void VehicleDistanceSensor::updateParams()
{
	ModuleParams::updateParams();
	_selector.setParameters(_param_sens_rng_delay.get(), _param_sens_rng_qlty_t.get(),
				_param_sens_rng_pitch.get(), _param_sens_rng_pos_x.get(),
				_param_sens_rng_pos_y.get(), _param_sens_rng_pos_z.get());
}

void VehicleDistanceSensor::update(uint64_t now)
{
	vehicle_distance_sensor_s measurement{};

	// Give a dedicated sensor the first opportunity to acquire a vacant selection.
	for (uint8_t i = 0; i < _distance_subs.size(); i++) {
		distance_sensor_s sensor;

		while (_distance_subs[i].update(&sensor)) {
			if (_selector.update(now, i, sensor, measurement)) {
				_distance_pub.publish(measurement);
			}
		}
	}

	for (uint8_t i = 0; i < _flow_subs.size(); i++) {
		sensor_optical_flow_s flow;

		while (_flow_subs[i].update(&flow)) {
			if (_selector.update(now, i, flow, measurement)) {
				_distance_pub.publish(measurement);
			}
		}
	}
}

} // namespace sensors
