/****************************************************************************
 *
 *   Copyright (C) 2014-2025 PX4 Development Team. All rights reserved.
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

/**
 * @file esc.cpp
 *
 * @author Pavel Kirienko <pavel.kirienko@gmail.com>
 */

#include "esc.hpp"
#include <systemlib/err.h>
#include <parameters/param.h>
#include <drivers/drv_hrt.h>
#include <lib/atmosphere/atmosphere.h>

using namespace time_literals;

UavcanEscController::UavcanEscController(uavcan::INode &node) :
	_node(node),
	_uavcan_pub_raw_cmd(node),
	_uavcan_sub_status(node),
	_uavcan_sub_status_extended(node)
{
	_uavcan_pub_raw_cmd.setPriority(uavcan::TransferPriority::NumericallyMin); // Highest priority
}

int UavcanEscController::init()
{
	// ESC status subscription
	int res = _uavcan_sub_status.start(StatusCbBinder(this, &UavcanEscController::esc_status_sub_cb));

	if (res < 0) {
		PX4_ERR("ESC status sub failed %i", res);
		return res;
	}

	// ESC Status Extended subscription
	res = _uavcan_sub_status_extended.start(StatusExtendedCbBinder(this, &UavcanEscController::esc_status_extended_sub_cb));

	if (res < 0) {
		PX4_ERR("ESC status extended sub failed %i", res);
		return res;
	}

	_esc_status_pub.advertise();

	int32_t iface_mask{0xFF};

	if (param_get(param_find("UAVCAN_ESC_IFACE"), &iface_mask) == OK) {
		_uavcan_pub_raw_cmd.getTransferSender().setIfaceMask(iface_mask);
	}

	// One CAN FD frame carries what takes three classic frames for 8 ESCs; classic ports keep classic frames
	_uavcan_pub_raw_cmd.allowCanFd();

	int32_t rate_max{400};

	if (param_get(param_find("UAVCAN_ESC_RTMAX"), &rate_max) == OK) {
		_max_rate_hz = (unsigned)rate_max;
	}

	param_get(param_find("UAVCAN_QUIRKS"), &_param_uavcan_quirks);
	param_get(param_find("UAVCAN_ESC_RPMSC"), &_param_esc_rpm_scale);

	_initialized = true;

	return res;
}

void UavcanEscController::update_outputs(float outputs[MAX_ACTUATORS], uint8_t output_array_size)
{
	const auto timestamp = _node.getMonotonicTime();

	if ((timestamp - _prev_cmd_pub).toUSec() < (1000000 / _max_rate_hz)) {
		return;
	}

	_prev_cmd_pub = timestamp;

	uavcan::equipment::esc::RawCommand msg{};

	for (unsigned i = 0; i < output_array_size; i++) {
		msg.cmd.push_back(static_cast<int>(lroundf(outputs[i])));
	}

	_uavcan_pub_raw_cmd.broadcast(msg);
}

void UavcanEscController::set_rotor_count(uint8_t count)
{
	_rotor_count = count;
	// the set of reporting ESC indices may change with the mixer configuration
	_seen_status_mask = 0;
	_expected_status_mask = 0;
}

void UavcanEscController::esc_status_sub_cb(const uavcan::ReceivedDataStructure<uavcan::equipment::esc::Status> &msg)
{
	uint8_t esc_index = msg.esc_index;

	if (_param_uavcan_quirks & static_cast<int32_t>(Quirk::HobbywingEscIdx1)) {
		if (msg.esc_index == 0) {
			// non-compliant ESC firmware: esc_index 0 is not expected, ignore
			return;
		}

		esc_index -= 1;
	}

	if (esc_index < esc_status_s::CONNECTED_ESC_MAX) {
		esc_report_s &esc_report = _esc_status.esc[esc_index];
		esc_report.timestamp = hrt_absolute_time();
		esc_report.esc_voltage = msg.voltage;
		esc_report.esc_current = msg.current;
		esc_report.esc_temperature = msg.temperature + atmosphere::kAbsoluteNullCelsius; // Kelvin to Celsius
		// esc_report.motor_temperature is filled in the extended status callback
		esc_report.esc_rpm = static_cast<int32_t>(lroundf(msg.rpm * _param_esc_rpm_scale));
		esc_report.esc_errorcount = msg.error_count;
		esc_report.failures = get_failures(msg.getSrcNodeID().get());

		// Publish once per round, as soon as every ESC expected in the round has reported.
		// Publishing when an index repeats (the first message of the next round) would leave
		// the other entries one full round old in the snapshot.
		const uint16_t index_bit = 1u << esc_index;

		if (_seen_status_mask & index_bit) {
			// A round started before all expected ESCs reported: drop the missing indices
			// from the expected set and restart the round with this message.
			_expected_status_mask = _seen_status_mask;
			_seen_status_mask = 0;
		}

		_seen_status_mask |= index_bit;

		if ((_expected_status_mask != 0) && ((_seen_status_mask & _expected_status_mask) == _expected_status_mask)) {
			_esc_status.esc_count = _rotor_count;
			_esc_status.counter += 1;
			_esc_status.esc_connectiontype = esc_status_s::ESC_CONNECTION_TYPE_CAN;
			_esc_status.esc_online_flags = check_escs_status();
			_esc_status.esc_armed_flags = (1 << _rotor_count) - 1;
			_esc_status.timestamp = esc_report.timestamp;

			_failure_config.update();
			_esc_status_pub.publish(failure_injection::process_esc(_failure_config, _esc_status));

			// Learn the set of reporting ESCs for the next round
			_expected_status_mask = _seen_status_mask;
			_seen_status_mask = 0;
		}
	}

	// Register device capability for each ESC channel
	if (_node_info_publisher != nullptr) {
		uint8_t node_id = msg.getSrcNodeID().get();
		uint32_t device_id = esc_index;
		_node_info_publisher->registerDeviceCapability(node_id, device_id, device_information_s::DEVICE_TYPE_ESC);
	}
}

void UavcanEscController::esc_status_extended_sub_cb(const uavcan::ReceivedDataStructure<uavcan::equipment::esc::StatusExtended> &msg)
{
	uint8_t index = msg.esc_index;

	if (_param_uavcan_quirks & static_cast<int32_t>(Quirk::HobbywingEscIdx1)) {
		if (msg.esc_index == 0) {
			// non-compliant ESC firmware: esc_index 0 is not expected, ignore
			return;
		}

		index -= 1;
	}

	if (index < esc_status_s::CONNECTED_ESC_MAX) {
		esc_report_s &esc_report = _esc_status.esc[index];
		// published with the non-extended esc::Status
		esc_report.motor_temperature = msg.motor_temperature_degC;
		esc_report.esc_power = msg.input_pct;
	}
}

uint16_t UavcanEscController::check_escs_status()
{
	uint16_t esc_status_flags = 0;
	const hrt_abstime now = hrt_absolute_time();

	for (int index = 0; index < esc_status_s::CONNECTED_ESC_MAX; index++) {

		if (_esc_status.esc[index].timestamp > 0 && now - _esc_status.esc[index].timestamp < 1200_ms) {
			esc_status_flags |= (1 << index);
		}

	}

	return esc_status_flags;
}

uint32_t UavcanEscController::get_failures(const uint8_t node_id)
{
	if (_node_status_monitor == nullptr) {
		return 0;
	}

	const auto node_status = _node_status_monitor->getNodeStatus(uavcan::NodeID(node_id));

	// Don't report warnings as failures
	if ((node_status.health != uavcan::protocol::NodeStatus::HEALTH_ERROR)
	    && (node_status.health != uavcan::protocol::NodeStatus::HEALTH_CRITICAL)) {
		return 0;
	}

	uint32_t failures = 0;

	// Parse VertiQ = iq_motion ESC error flags
	if (_node_info_publisher != nullptr
	    && _node_info_publisher->getNodeVendor(node_id) == NodeInfoPublisher::NodeVendor::VERTIQ) {
		// https://iqmotion.readthedocs.io/en/latest/communication_protocols/dronecan_protocol.html?highlight=dronecan#vertiq-s-vendor-specific-nodestatus-code-breakdown
		static const struct {
			uint8_t bit;
			uint8_t failure_type;
		} bit_to_failure_map[] = {
			{0, esc_report_s::FAILURE_OVER_VOLTAGE}, // MCU voltage below limits
			{1, esc_report_s::FAILURE_OVER_VOLTAGE}, // input voltage above threshold
			{2, esc_report_s::FAILURE_OVER_VOLTAGE}, // reference voltage above threshold
			{3, esc_report_s::FAILURE_OVER_CURRENT}, // supply current above threshold
			{4, esc_report_s::FAILURE_OVER_CURRENT}, // motor current above threshold
			{5, esc_report_s::FAILURE_OVER_ESC_TEMPERATURE}, // MCU temperature above threshold
			{6, esc_report_s::FAILURE_MOTOR_OVER_TEMPERATURE}, // Coil temperature above threshold
			{7, esc_report_s::FAILURE_GENERIC}, // Not clear from documentation
			{8, esc_report_s::FAILURE_OVER_RPM}, // derating: motor overspeed
			{9, esc_report_s::FAILURE_WARN_ESC_TEMPERATURE}, // derating: MCU temperature
			{10, esc_report_s::FAILURE_MOTOR_WARN_TEMPERATURE}, // derating: Coil temperature
			{11, esc_report_s::FAILURE_OVER_VOLTAGE}, // derating: High voltage from regeneration
		};

		for (const auto &mapping : bit_to_failure_map) {
			if (node_status.vendor_specific_status_code & (1 << mapping.bit)) {
				failures |= (1 << mapping.failure_type);
			}
		}
	}

	if (failures == 0) { // no specific error parsed
		failures = (1 << esc_report_s::FAILURE_GENERIC);
	}

	return failures;
}
