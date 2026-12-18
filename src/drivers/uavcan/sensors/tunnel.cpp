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


#include "tunnel.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

const char *const UavcanTunnelBridge::NAME = "tunnel";

UavcanTunnelBridge::UavcanTunnelBridge(uavcan::INode &node) :
	_sub_tunnel(node)
{
}

int UavcanTunnelBridge::init()
{
	const int res = _sub_tunnel.start(TunnelCbBinder(this, &UavcanTunnelBridge::tunnel_sub_cb));

	if (res < 0) {
		PX4_ERR("failed to start uavcan sub: %d", res);
		return res;
	}

	// advertise up front so the logger, which starts after uavcan, picks up the topic
	_tunnel_pub.advertise();

	return 0;
}

UavcanTunnelBridge::Source *UavcanTunnelBridge::find_source(uint8_t node_id, hrt_abstime now)
{
	Source *stalest = &_sources[0];

	for (Source &source : _sources) {
		if (source.node_id == node_id) {
			return &source;
		}

		// an unused slot has never received, so it counts as the stalest
		if (source.last_receive < stalest->last_receive) {
			stalest = &source;
		}
	}

	// A new sender takes an unused slot, or one whose sender has gone quiet, and its sequence starts over. With
	// every slot busy it stays untracked rather than evict a live sender.
	if ((stalest->node_id != 0) && (now - stalest->last_receive < kTransferIdTimeout)) {
		return nullptr;
	}

	if (stalest->node_id != 0) {
		_reused_sources++;
	}

	*stalest = Source{};
	stalest->node_id = node_id;
	return stalest;
}

void UavcanTunnelBridge::tunnel_sub_cb(const uavcan::ReceivedDataStructure<uavcan::tunnel::Broadcast> &msg)
{
	const uint8_t node_id = msg.getSrcNodeID().get();
	const uint8_t transfer_id = msg.getTransferID().get();

	dronecan_tunnel_s tunnel{};
	tunnel.node_id = node_id;
	tunnel.protocol = msg.protocol.protocol;
	tunnel.channel_id = msg.channel_id;
	tunnel.len = math::min(static_cast<size_t>(msg.buffer.size()), sizeof(tunnel.data));
	memcpy(tunnel.data, msg.buffer.begin(), tunnel.len);

	const hrt_abstime now = hrt_absolute_time();
	Source *source = find_source(node_id, now);

	if (source) {
		if ((source->transfers > 0) && (now - source->last_receive < kTransferIdTimeout)) {
			// the transfer ID is 5 bits, so a gap of 32 or more transfers is undercounted
			tunnel.transfers_lost = (transfer_id - source->last_transfer_id - 1) & uavcan::TransferID::Max;
		}

		tunnel.sequence = source->sequence++;
		source->last_receive = now;
		source->last_transfer_id = transfer_id;
		source->transfers++;
		source->bytes += tunnel.len;
		source->transfers_lost += tunnel.transfers_lost;

	} else {
		// sequence stays 0, which the tools read as a restart rather than a gap
		_untracked_transfers++;
	}

	tunnel.timestamp = now;
	_tunnel_pub.publish(tunnel);
}

void UavcanTunnelBridge::print_status() const
{
	for (const Source &source : _sources) {
		if (source.node_id != 0) {
			PX4_INFO("node %u: %lu transfers, %lu bytes, %lu transfers lost", source.node_id,
				 (unsigned long)source.transfers, (unsigned long)source.bytes, (unsigned long)source.transfers_lost);
		}
	}

	if (_reused_sources > 0) {
		PX4_INFO("%lu times a new node took a quiet node's slot", (unsigned long)_reused_sources);
	}

	if (_untracked_transfers > 0) {
		PX4_INFO("%lu transfers from untracked nodes", (unsigned long)_untracked_transfers);
	}
}
