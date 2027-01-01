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

#include "ExtMavlinkExampleHandler.hpp"

pthread_mutex_t ExtMavlinkExampleHandler::_ping_mutex = PTHREAD_MUTEX_INITIALIZER;
mavlink_ext_example_ping_t ExtMavlinkExampleHandler::_ping{};
bool ExtMavlinkExampleHandler::_ping_pending{false};

px4::atomic<uint32_t> ExtMavlinkExampleHandler::_pings_received{0};
px4::atomic<uint32_t> ExtMavlinkExampleHandler::_pongs_sent{0};
px4::atomic<uint32_t> ExtMavlinkExampleHandler::_status_seq{0};

void ExtMavlinkExampleHandler::handle_message(const mavlink_message_t *msg)
{
	if (msg->msgid != MAVLINK_MSG_ID_EXT_EXAMPLE_PING) {
		return;
	}

	pthread_mutex_lock(&_ping_mutex);
	mavlink_msg_ext_example_ping_decode(msg, &_ping);
	_ping_pending = true;
	pthread_mutex_unlock(&_ping_mutex);

	_pings_received.fetch_add(1);
}

bool ExtMavlinkExampleHandler::take_ping(mavlink_ext_example_ping_t &ping)
{
	pthread_mutex_lock(&_ping_mutex);
	const bool pending = _ping_pending;

	if (pending) {
		ping = _ping;
		_ping_pending = false;
	}

	pthread_mutex_unlock(&_ping_mutex);
	return pending;
}
