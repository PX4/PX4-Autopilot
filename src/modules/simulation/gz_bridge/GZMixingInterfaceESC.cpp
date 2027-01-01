/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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

#include "GZMixingInterfaceESC.hpp"
#include <lib/mathlib/mathlib.h>

bool GZMixingInterfaceESC::init(const std::string &model_name)
{

	// ESC feedback: /x500/command/motor_speed
	std::string motor_speed_topic = "/" + model_name + "/command/motor_speed";

	if (!_node.Subscribe(motor_speed_topic, &GZMixingInterfaceESC::motorSpeedCallback, this)) {
		PX4_ERR("failed to subscribe to %s", motor_speed_topic.c_str());
		return false;
	}

	// output eg /X500/command/motor_speed
	std::string actuator_topic = "/" + model_name + "/command/motor_speed";
	_actuators_pub = _node.Advertise<gz::msgs::Actuators>(actuator_topic);

	if (!_actuators_pub.Valid()) {
		PX4_ERR("failed to advertise %s", actuator_topic.c_str());
		return false;
	}

	_esc_status_pub.advertise();

	pthread_mutex_init(&_node_mutex, nullptr);

	updateParams();

	ScheduleNow();

	return true;
}

bool GZMixingInterfaceESC::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs, unsigned num_control_groups_updated)
{
	unsigned active_output_count = 0;

	for (unsigned i = 0; i < num_outputs; i++) {
		if (_mixing_output.isFunctionSet(i)) {
			active_output_count++;

		} else {
			break;
		}
	}

	// Signed non-motor channels (SIM_GZ_EC_SIGNED): send reverse as a negative value,
	// mirroring the UAVCAN ESC driver.
	for (unsigned i = 0; i < active_output_count; i++) {
		// Encode reversible outputs above the disarmed value.
		if ((_signed_mask & (1u << i)) && !_mixing_output.isMotor(i)
		    && outputs[i] > (float)_mixing_output.disarmedValue(i)) {
			const float min_i = (float)_mixing_output.minValue(i);
			const float max_i = (float)_mixing_output.maxValue(i);
			outputs[i] = math::interpolate(outputs[i], min_i, max_i, -max_i, max_i);
		}
	}

	if (active_output_count > 0) {
		gz::msgs::Actuators rotor_velocity_message;

		auto *vel = rotor_velocity_message.mutable_velocity();
		vel->Clear();
		vel->Reserve(active_output_count);

		for (unsigned i = 0; i < active_output_count; ++i) {
			vel->Add(static_cast<double>(outputs[i]));
		}

		if (_actuators_pub.Valid()) {
			return _actuators_pub.Publish(rotor_velocity_message);
		}
	}

	return false;
}

void GZMixingInterfaceESC::updateParams()
{
	OutputModuleInterface::updateParams();

	// Motor current at full output from the battery simulator, no current without it
	float motor_current_max = 0.f;
	param_get(param_find("SIM_BAT_I_MOT"), &motor_current_max);

	pthread_mutex_lock(&_node_mutex);
	_motor_current_max = motor_current_max;
	pthread_mutex_unlock(&_node_mutex);
}

float GZMixingInterfaceESC::motorCurrent(float speed, float max_speed, float motor_current_max)
{
	// The gz motor model gives a thrust growing with the rotor speed squared and a drag torque proportional to the thrust,
	// so the shaft power, and the current at constant voltage, grows with the rotor speed cubed
	if (max_speed <= 0.f) {
		return 0.f;
	}

	const float speed_ratio = math::constrain(speed / max_speed, 0.f, 1.f);
	return motor_current_max * speed_ratio * speed_ratio * speed_ratio;
}

void GZMixingInterfaceESC::Run()
{
	pthread_mutex_lock(&_node_mutex);
	_mixing_output.update();
	_mixing_output.updateSubscriptions(false);
	pthread_mutex_unlock(&_node_mutex);
}

void GZMixingInterfaceESC::motorSpeedCallback(const gz::msgs::Actuators &actuators)
{
	if (hrt_absolute_time() == 0) {
		return;
	}

	pthread_mutex_lock(&_node_mutex);

	esc_status_s esc_status{};
	int limited_escs = math::min(actuators.velocity_size(), (int)esc_status_s::CONNECTED_ESC_MAX);
	esc_status.esc_count = limited_escs;

	for (int i = 0; i < limited_escs; i++) {
		esc_status.esc[i].timestamp = hrt_absolute_time();
		esc_status.esc[i].esc_rpm = actuators.velocity(i);
		esc_status.esc[i].esc_temperature = 50.f; // arbitrary, fixed ESC temperature
		esc_status.esc_online_flags |= 1 << i;
		esc_status.esc[i].actuator_function = (uint8_t)_mixing_output.outputFunction(i);

		if (_mixing_output.isMotor(i)) {
			esc_status.esc[i].esc_current = motorCurrent(static_cast<float>(actuators.velocity(i)), _mixing_output.maxValue(i),
							_motor_current_max);
		}

		// This is a race condition with the failure detector, for smaller models it always resolves before
		// the failure detector runs, but for larger models (with more than 8 ESCs) the failure detector
		// can run before the velocity of some escs is set > 0. To mitigate this, if one esc has a velocity > 0,
		// we assume all escs are armed.
		if (actuators.velocity(i) > 0) {
			esc_status.esc_armed_flags = (1 << limited_escs) - 1;
		}
	}

	if (esc_status.esc_count > 0) {
		esc_status.timestamp = hrt_absolute_time();
		_failure_config.update();
		_esc_status_pub.publish(failure_injection::process_esc(_failure_config, esc_status));
	}

	pthread_mutex_unlock(&_node_mutex);
}
