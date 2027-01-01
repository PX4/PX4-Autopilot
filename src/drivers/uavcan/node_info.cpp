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

#include "node_info.hpp"

#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_config.h>
#include <drivers/drv_hrt.h>
#include <lib/drivers/device/Device.hpp>
#include <cstring>

using namespace time_literals;

NodeInfoPublisher::NodeInfoPublisher(uavcan::INode &node, uavcan::NodeInfoRetriever &node_info_retriever)
	: TimerBase(node), _node_info_retriever(node_info_retriever)
{
	_node_info_retriever.addListener(this);
}

NodeInfoPublisher::~NodeInfoPublisher()
{
	_node_info_retriever.removeListener(this);
	delete[] _device_informations;
}

void NodeInfoPublisher::handleNodeInfoRetrieved(uavcan::NodeID node_id, const uavcan::protocol::GetNodeInfo_::Response &node_info)
{
	NodeVendor vendor = NodeVendor::UNKNOWN;

	if (strstr(node_info.name.c_str(), "iq_motion") != nullptr) {
		vendor = NodeVendor::VERTIQ;
	}

	_node_vendors[node_id.get()] = vendor;

	registerNodeInfo(node_id.get(), node_info);
	startTimerIfNotRunning();
}

void NodeInfoPublisher::handleNodeInfoUnavailable(uavcan::NodeID node_id)
{
	PX4_WARN("GetNodeInfo unavailable for node %d (retries exhausted)", node_id.get());
}

void NodeInfoPublisher::handleTimerEvent(const uavcan::TimerEvent &event)
{
	// Publish device information using round-robin approach
	publishDeviceInformationPeriodic();
}

void NodeInfoPublisher::startTimerIfNotRunning()
{
	if (!TimerBase::isRunning()) {
		TimerBase::startPeriodic(uavcan::MonotonicDuration::fromMSec(DEVICE_INFO_PUBLISH_INTERVAL_MS));
	}
}

void NodeInfoPublisher::registerNodeInfo(uint8_t node_id, const uavcan::protocol::GetNodeInfo_::Response &node_info)
{
	bool found = false;

	for (size_t i = 0; i < _device_informations_size; ++i) {
		if (_device_informations[i].node_id != node_id) { continue; }

		found = true;

		// libuavcan re-requests GetNodeInfo after a node restarts or reconnects, always take the latest response
		populateDeviceInfoFields(_device_informations[i], node_info);

		if (_device_informations[i].device_type != DEVICE_TYPE_NONE) {
			publishSingleDeviceInformation(_device_informations[i]);
		}
	}

	if (!found && extendDeviceInformationsArray()) {
		// No capability yet: registerCapability() types it, otherwise published as generic after the grace period
		DeviceInformation &entry = _device_informations[_device_informations_size - 1];
		entry = DeviceInformation();
		entry.node_id = node_id;
		populateDeviceInfoFields(entry, node_info);
	}
}

void NodeInfoPublisher::populateDeviceInfoFields(DeviceInformation &device_info,
		const uavcan::protocol::GetNodeInfo_::Response &node_info)
{
	device_info.has_node_info = true;
	device_info.node_info_timestamp = hrt_absolute_time();
	snprintf(device_info.name, sizeof(device_info.name), "%s", node_info.name.c_str());
	device_info.sw_major = node_info.software_version.major;
	device_info.sw_minor = node_info.software_version.minor;
	device_info.sw_vcs_commit = node_info.software_version.vcs_commit;
	device_info.hw_major = node_info.hardware_version.major;
	device_info.hw_minor = node_info.hardware_version.minor;
	memcpy(device_info.unique_id, &node_info.hardware_version.unique_id.front(), sizeof(device_info.unique_id));
}

void NodeInfoPublisher::registerCapability(uint8_t node_id, uint32_t device_id, uint8_t device_type)
{
	int template_index = -1;

	for (size_t i = 0; i < _device_informations_size; ++i) {
		if (_device_informations[i].node_id != node_id) { continue; }

		// Exact match — nothing to do
		if (_device_informations[i].device_type == device_type &&
		    _device_informations[i].device_id == device_id) {
			return;
		}

		// Remember another capability on the same node so the new entry inherits node info
		if (_device_informations[i].device_type != DEVICE_TYPE_NONE) {
			template_index = i;
			continue;
		}

		// Untyped entries come only from registerNodeInfo(), so this one already has node info
		_device_informations[i].device_id = device_id;
		_device_informations[i].device_type = device_type;
		publishSingleDeviceInformation(_device_informations[i]);
		return;
	}

	// No existing entry to update — create a new one
	if (extendDeviceInformationsArray()) {
		DeviceInformation &entry = _device_informations[_device_informations_size - 1];

		if (template_index >= 0) {
			entry = _device_informations[template_index];

		} else {
			entry = DeviceInformation();
		}

		entry.node_id = node_id;
		entry.device_id = device_id;
		entry.device_type = device_type;

		if (entry.has_node_info) {
			publishSingleDeviceInformation(entry);
		}
	}
}

void NodeInfoPublisher::registerDeviceCapability(uint8_t node_id, uint32_t device_id, uint8_t device_type)
{
	if (node_id < 1 || node_id > uavcan::NodeID::Max) { return; }

	registerCapability(node_id, device_id, device_type);
}

void NodeInfoPublisher::publishDeviceInformationPeriodic()
{
	// Using round-robin approach to publish one device info per timer event
	if (_device_informations_size == 0) {
		return;
	}

	size_t devices_checked = 0;

	while (devices_checked < _device_informations_size) {
		if (_next_device_to_publish >= _device_informations_size) {
			_next_device_to_publish = 0;
		}

		const auto &device_info = _device_informations[_next_device_to_publish];

		const bool typed = device_info.device_type != DEVICE_TYPE_NONE;
		const bool generic_settled = hrt_elapsed_time(&device_info.node_info_timestamp) > GENERIC_GRACE_PERIOD;

		if (device_info.has_node_info && (typed || generic_settled)) {
			publishSingleDeviceInformation(device_info);
			_next_device_to_publish++;
			return;
		}

		_next_device_to_publish++;
		devices_checked++;
	}

	PX4_DEBUG("No devices ready for periodic publishing");
}

void NodeInfoPublisher::publishSingleDeviceInformation(const DeviceInformation &device_info)
{
	const uint64_t now = hrt_absolute_time();

	device_information_s msg{};
	msg.timestamp = now;

	if (device_info.device_type == DEVICE_TYPE_NONE) {
		// No bridge claimed this node, encode the node ID so the entry stays identifiable
		device::Device::DeviceId device_id{};
		device_id.devid_s.bus_type = device::Device::DeviceBusType_UAVCAN;
		device_id.devid_s.address = device_info.node_id;
		msg.device_type = device_information_s::DEVICE_TYPE_GENERIC;
		msg.device_id = device_id.devid;

	} else {
		msg.device_type = device_info.device_type;
		msg.device_id = device_info.device_id;
	}

	static_assert(sizeof(msg.name) == sizeof(device_info.name), "Array size mismatch");
	memcpy(msg.name, device_info.name, sizeof(msg.name));
	msg.name[sizeof(msg.name) - 1] = '\0';

	// Format strings at publish time
	const auto &uid = device_info.unique_id;
	snprintf(msg.serial_number, sizeof(msg.serial_number),
		 "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x",
		 uid[0], uid[1], uid[2], uid[3], uid[4], uid[5], uid[6], uid[7],
		 uid[8], uid[9], uid[10], uid[11], uid[12], uid[13], uid[14], uid[15]);
	snprintf(msg.firmware_version, sizeof(msg.firmware_version),
		 "%d.%d.%lu", device_info.sw_major, device_info.sw_minor,
		 static_cast<unsigned long>(device_info.sw_vcs_commit));
	snprintf(msg.hardware_version, sizeof(msg.hardware_version),
		 "%d.%d", device_info.hw_major, device_info.hw_minor);

	_device_info_pub.publish(msg);

	PX4_DEBUG("Published device info for node %d, device_id %lu, type %d",
		  device_info.node_id, static_cast<unsigned long>(device_info.device_id),
		  static_cast<int>(device_info.device_type));
}


bool NodeInfoPublisher::extendDeviceInformationsArray()
{
	if (_device_informations_size < _device_informations_capacity) {
		_device_informations_size++;
		return true;
	}

	const size_t new_capacity = _device_informations_capacity + 4;
	DeviceInformation *new_array = new DeviceInformation[new_capacity];

	if (!new_array) {
		PX4_DEBUG("Failed to extend device informations array");
		return false;
	}

	if (_device_informations_size > 0 && _device_informations != nullptr) {
		memcpy(new_array, _device_informations, _device_informations_size * sizeof(DeviceInformation));
		delete[] _device_informations;
	}

	_device_informations = new_array;
	_device_informations_capacity = new_capacity;
	_device_informations_size++;
	return true;
}
