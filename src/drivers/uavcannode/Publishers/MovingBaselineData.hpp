/****************************************************************************
 *
 *   Copyright (c) 2021 PX4 Development Team. All rights reserved.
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

#include "UavcanPublisherBase.hpp"

#include <ardupilot/gnss/MovingBaselineData.hpp>

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

#include <lib/drivers/device/Device.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/rtcm_data.h>

namespace uavcannode
{

class MovingBaselineDataPub :
	public UavcanPublisherBase,
	public uORB::SubscriptionCallbackWorkItem,
	private uavcan::Publisher<ardupilot::gnss::MovingBaselineData>
{
public:
	MovingBaselineDataPub(px4::WorkItem *work_item, uavcan::INode &node) :
		UavcanPublisherBase(ardupilot::gnss::MovingBaselineData::DefaultDataTypeID),
		uORB::SubscriptionCallbackWorkItem(work_item, ORB_ID(rtcm_moving_baseline)),
		uavcan::Publisher<ardupilot::gnss::MovingBaselineData>(node)
	{
		// Above the lowest priority, where bulk streams such as the DroneCAN tunnel sit: at the same priority the
		// tunnel's lower message ID goes first, and a moving base streaming its receiver output over the tunnel let
		// its own moving-baseline frames expire in the TX queue
		this->setPriority(uavcan::TransferPriority::OneHigherThanLowest);
	}

	void PrintInfo() override
	{
		if (uORB::SubscriptionCallbackWorkItem::advertised()) {
			printf("\t%s -> %s:%d\n",
			       uORB::SubscriptionCallbackWorkItem::get_topic()->o_name,
			       ardupilot::gnss::MovingBaselineData::getDataTypeFullName(),
			       id());
		}
	}

	// A rover can't take frames at bus speed: sent at once, an MSM7 epoch (1.2 kB) overflowed an ARK X20 rover's
	// 70-frame receive queue. So one 128-byte transfer goes out at most every 5 ms, and the rest of an epoch waits in
	// the uORB queue. The node's 10 ms cycle can stretch that to 10 ms, which still moves such an
	// epoch in about 100 ms, inside the 150 ms u-blox allows a moving base at 5 Hz.
	void BroadcastAnyUpdates() override
	{
		const hrt_abstime now = hrt_absolute_time();

		if (now >= _next_send) {
			ardupilot::gnss::MovingBaselineData mbd{};

			// The transfer is filled across chunks, or a stream of short RTCM messages would go out in short transfers
			while (mbd.data.size() < kTransferSize) {
				if (!_pending_valid) {
					const unsigned last_generation = uORB::SubscriptionCallbackWorkItem::get_last_generation();

					if (!uORB::SubscriptionCallbackWorkItem::update(&_pending)) {
						break;
					}

					const unsigned generation = uORB::SubscriptionCallbackWorkItem::get_last_generation();

					if (generation != last_generation + 1) {
						PX4_WARN("rtcm_moving_baseline lost, generation %u -> %u", last_generation, generation);
					}

					// Don't rebroadcast moving-baseline RTCM that we received over CAN. Without this, a node
					// configured with both CANNODE_PUB_MBD and CANNODE_SUB_MBD would echo peer broadcasts back
					// onto the bus, creating a CAN rebroadcast loop.
					union device::Device::DeviceId device_id;
					device_id.devid = _pending.device_id;

					if (device_id.devid_s.bus_type == device::Device::DeviceBusType::DeviceBusType_UAVCAN) {
						continue;
					}

					_pending_offset = 0;
					_pending_valid = true;
				}

				const size_t len = math::min<size_t>(_pending.len, sizeof(_pending.data));

				while ((_pending_offset < len) && (mbd.data.size() < kTransferSize)) {
					mbd.data.push_back(_pending.data[_pending_offset++]);
				}

				if (_pending_offset >= len) {
					_pending_valid = false;
				}
			}

			if (mbd.data.size() > 0) {
				uavcan::Publisher<ardupilot::gnss::MovingBaselineData>::broadcast(mbd);
				_next_send = now + kTransferIntervalUs;
			}
		}

		// ensure callback is registered
		uORB::SubscriptionCallbackWorkItem::registerCallback();
	}

private:
	static constexpr size_t kTransferSize{128};
	static constexpr hrt_abstime kTransferIntervalUs{5000};

	rtcm_data_s _pending{};		///< chunk being sent, from _pending_offset on
	size_t _pending_offset{0};
	bool _pending_valid{false};
	hrt_abstime _next_send{0};
};
} // namespace uavcannode
