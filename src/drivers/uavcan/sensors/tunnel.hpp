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

#include "sensor_bridge.hpp"

#include <uavcan/tunnel/Broadcast.hpp>
#include <uavcan/transport/transfer_receiver.hpp>

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/dronecan_tunnel.h>

/**
 * Publishes every received uavcan.tunnel.Broadcast as dronecan_tunnel_rx, unparsed, for the logger or a consumer
 * of the protocol it carries.
 */
class UavcanTunnelBridge : public IUavcanSensorBridge
{
public:
	static const char *const NAME;

	explicit UavcanTunnelBridge(uavcan::INode &node);

	const char *get_name() const override { return NAME; }

	int init() override;

	unsigned get_num_redundant_channels() const override { return 0; }

	void print_status() const override;

private:
	void tunnel_sub_cb(const uavcan::ReceivedDataStructure<uavcan::tunnel::Broadcast> &msg);

	typedef uavcan::MethodBinder < UavcanTunnelBridge *,
		void (UavcanTunnelBridge::*)(const uavcan::ReceivedDataStructure<uavcan::tunnel::Broadcast> &) >
		TunnelCbBinder;

	struct Source {
		hrt_abstime last_receive{0};
		uint32_t transfers{0};
		uint32_t bytes{0};
		uint32_t transfers_lost{0};
		uint16_t sequence{0};
		uint8_t node_id{0};
		uint8_t last_transfer_id{0};
	};

	static constexpr int kMaxSources = 8;

	// libuavcan restarts transfer ID tracking after this long without a transfer (a node reboot, for one), so a
	// jump in the ID after a pause that long is not a loss
	static constexpr hrt_abstime kTransferIdTimeout = uavcan::TransferReceiver::DefaultTidTimeoutMSec * 1000ULL;

	Source *find_source(uint8_t node_id, hrt_abstime now);

	uavcan::Subscriber<uavcan::tunnel::Broadcast, TunnelCbBinder> _sub_tunnel;
	uORB::Publication<dronecan_tunnel_s> _tunnel_pub{ORB_ID(dronecan_tunnel_rx)};

	Source _sources[kMaxSources] {};
	uint32_t _reused_sources{0};
	uint32_t _untracked_transfers{0};
};
