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

/**
 * @file ExtMavlinkExampleHandler.hpp
 *
 * Handler of the out-of-tree example, compiled into the mavlink module: it counts EXT_EXAMPLE_PING
 * and holds the latest one for the ext_mavlink_example module, which answers it from its own thread.
 * It also holds the counters MavlinkStreamExtExampleStatus reports.
 */

#pragma once

#include <px4_platform_common/atomic.h>

#include <pthread.h>

#include "mavlink_bridge_header.h"

class Mavlink;

class ExtMavlinkExampleHandler
{
public:
	explicit ExtMavlinkExampleHandler(Mavlink &) {}

	void handle_message(const mavlink_message_t *msg);

	/** @return true and the latest unanswered EXT_EXAMPLE_PING, if there is one */
	static bool take_ping(mavlink_ext_example_ping_t &ping);

	static void add_pongs_sent(uint32_t count) { _pongs_sent.fetch_add(count); }

	static uint32_t pings_received() { return _pings_received.load(); }
	static uint32_t pongs_sent() { return _pongs_sent.load(); }
	static uint32_t next_status_seq() { return _status_seq.fetch_add(1) + 1; }

private:
	// Written on the receiver thread of each MAVLink instance, read on the module's work queue
	static pthread_mutex_t _ping_mutex;
	static mavlink_ext_example_ping_t _ping;
	static bool _ping_pending;

	static px4::atomic<uint32_t> _pings_received;
	static px4::atomic<uint32_t> _pongs_sent;
	static px4::atomic<uint32_t> _status_seq;
};
