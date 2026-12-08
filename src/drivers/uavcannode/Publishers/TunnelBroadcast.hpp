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

#include "UavcanPublisherBase.hpp"

#include <uavcan/tunnel/Broadcast.hpp>

#include <lib/mathlib/math/Limits.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/uORBManager.hpp>
#include <uORB/topics/dronecan_tunnel.h>

namespace uavcannode
{

/**
 * Sends dronecan_tunnel_tx as uavcan.tunnel.Broadcast at the lowest priority, paced to a byte rate and only while the
 * CAN TX queue has room, so the stream never crowds out other traffic. The uORB queue holds the backlog.
 *
 * Every chunk gets its own transfer ID, sent or not, so a chunk lost here shows up at the receiver as a
 * transfer ID gap, the same as one lost on the bus.
 */
class TunnelBroadcast :
	public UavcanPublisherBase,
	private uavcan::Publisher<uavcan::tunnel::Broadcast>
{
public:
	TunnelBroadcast(uavcan::INode &node, int32_t max_rate_bytes_per_s) :
		UavcanPublisherBase(uavcan::tunnel::Broadcast::DefaultDataTypeID),
		uavcan::Publisher<uavcan::tunnel::Broadcast>(node),
		_node(node),
		_max_rate(math::max(max_rate_bytes_per_s, static_cast<int32_t>(0)))
	{
		this->setPriority(uavcan::TransferPriority::Lowest);
	}

	void PrintInfo() override
	{
		if (_sub.advertised()) {
			printf("\t%s -> %s:%d\n", _sub.get_topic()->o_name, uavcan::tunnel::Broadcast::getDataTypeFullName(),
			       uavcan::tunnel::Broadcast::DefaultDataTypeID);
			printf("\t\tsent: %lu transfers, %lu bytes, rate limit %ld B/s\n", (unsigned long)_sent_transfers,
			       (unsigned long)_sent_bytes, (long)_max_rate);
			printf("\t\tlost: %lu queue overflow, %lu send failed\n", (unsigned long)_lost_overflow,
			       (unsigned long)_lost_send_failed);
			printf("\t\tbacklog peak: %u of %u\n", _backlog_peak, (unsigned)dronecan_tunnel_s::ORB_QUEUE_LENGTH);
		}
	}

	void BroadcastAnyUpdates() override
	{
		const hrt_abstime now = hrt_absolute_time();

		if (_last_refill != 0) {
			_tokens = math::min(_tokens + _max_rate * 1e-6f * (now - _last_refill), kBucketDepth);
		}

		_last_refill = now;

		const unsigned backlog = _sub.backlog() + (_have_pending ? 1 : 0);

		if (backlog > _backlog_peak) {
			_backlog_peak = backlog;
		}

		for (unsigned i = 0; i < kMaxTransfersPerCycle; i++) {
			if (!_have_pending) {
				const unsigned last_generation = _sub.get_last_generation();

				if (!_sub.update(&_pending)) {
					break;
				}

				// the publisher lapped us: those chunks are gone, and their transfer IDs go with them
				const unsigned lost = _sub.get_last_generation() - last_generation - 1;

				if (_have_read && (lost > 0)) {
					_lost_overflow += lost;
					skipTransferIds(lost);
				}

				_have_read = true;
				_have_pending = true;
			}

			if ((_tokens < _pending.len) || !txQueueHasRoom()) {
				break;
			}

			const uint8_t len = math::min(_pending.len, static_cast<uint8_t>(sizeof(_pending.data)));
			uavcan::tunnel::Broadcast msg{};
			msg.protocol.protocol = _pending.protocol;
			msg.channel_id = _pending.channel_id;

			for (uint8_t b = 0; b < len; b++) {
				msg.buffer.push_back(_pending.data[b]);
			}

			if (uavcan::Publisher<uavcan::tunnel::Broadcast>::broadcast(msg, uavcan::TransferID(_transfer_id)) < 0) {
				_lost_send_failed++;

			} else {
				_sent_transfers++;
				_sent_bytes += len;
			}

			_transfer_id = (_transfer_id + 1) % kTransferIdCount;
			_tokens -= len;
			_have_pending = false;
		}
	}

private:
	class BacklogSubscription : public uORB::Subscription
	{
	public:
		using uORB::Subscription::Subscription;

		unsigned backlog() { return subscribe() ? uORB::Manager::updates_available(_node, _last_generation) : 0; }
	};

	// The transfer ID wraps at 32, so a skip of 32 would look like no gap at all and a skip of 31 would make the
	// next transfer look like a repeat of the last one, which the receiver drops. Any loss skips 1 to 30 IDs, so
	// the receiver always sees a gap, at most as large as the loss.
	void skipTransferIds(unsigned lost)
	{
		static constexpr unsigned kMaxSkip = kTransferIdCount - 2;
		_transfer_id = (_transfer_id + 1 + (lost - 1) % kMaxSkip) % kTransferIdCount;
	}

	bool txQueueHasRoom()
	{
		auto &io = _node.getDispatcher().getCanIOManager();

		for (uint8_t i = 0; i < io.getNumIfaces(); i++) {
			const uavcan::CanTxQueuePerfCounters txq = io.getTxQueuePerfCounters(i);

			if (txq.used_blocks + kFramesPerTransfer > txq.block_limit / kTxQueueShareDivisor) {
				return false;
			}
		}

		return true;
	}

	// A full transfer is at most 10 classic CAN frames, each taking one TX queue block.
	static constexpr uint16_t kFramesPerTransfer = 10;

	// The tunnel may fill a quarter of the TX queue; the rest stays free for everything else the node sends.
	static constexpr uint16_t kTxQueueShareDivisor = 4;

	// Allows two full transfers back to back after an idle period, no more.
	static constexpr float kBucketDepth = 2.f * sizeof(dronecan_tunnel_s::data);

	static constexpr unsigned kMaxTransfersPerCycle = 4;

	static constexpr unsigned kTransferIdCount = uavcan::TransferID::Max + 1;

	uavcan::INode &_node;
	BacklogSubscription _sub{ORB_ID(dronecan_tunnel_tx)};

	const int32_t _max_rate;
	float _tokens{0.f};
	hrt_abstime _last_refill{0};

	dronecan_tunnel_s _pending{};
	bool _have_pending{false};
	bool _have_read{false};
	uint8_t _transfer_id{0};

	uint32_t _sent_transfers{0};
	uint32_t _sent_bytes{0};
	uint32_t _lost_overflow{0};
	uint32_t _lost_send_failed{0};
	unsigned _backlog_peak{0};
};

} // namespace uavcannode
