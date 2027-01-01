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

#include "ExtMavlinkExample.hpp"

#include "ExtMavlinkExampleHandler.hpp"
#include "mavlink_ext_send.h"

#include <string.h>

using namespace time_literals;

ModuleBase::Descriptor ExtMavlinkExample::desc{task_spawn, custom_command, print_usage};

ExtMavlinkExample::ExtMavlinkExample() :
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default)
{
}

bool ExtMavlinkExample::init()
{
	ScheduleOnInterval(20_ms);
	return true;
}

void ExtMavlinkExample::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	mavlink_ext_example_ping_t ping;

	if (!ExtMavlinkExampleHandler::take_ping(ping)) {
		return;
	}

	mavlink_ext_example_pong_t pong{};
	pong.seq = ping.seq;
	memcpy(pong.payload, ping.payload, sizeof(pong.payload));

	for (uint8_t byte : ping.payload) {
		pong.payload_sum += byte;
	}

	const int queued = mavlink_ext_send(send_pong, &pong, sizeof(pong));

	if (queued > 0) {
		ExtMavlinkExampleHandler::add_pongs_sent((uint32_t)queued);
	}
}

void ExtMavlinkExample::send_pong(uint8_t channel, const void *data)
{
	mavlink_msg_ext_example_pong_send_struct(static_cast<mavlink_channel_t>(channel),
			static_cast<const mavlink_ext_example_pong_t *>(data));
}

int ExtMavlinkExample::task_spawn(int argc, char *argv[])
{
	ExtMavlinkExample *instance = new ExtMavlinkExample();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int ExtMavlinkExample::print_status()
{
	PX4_INFO("pings received: %" PRIu32 ", pongs sent: %" PRIu32,
		 ExtMavlinkExampleHandler::pings_received(), ExtMavlinkExampleHandler::pongs_sent());
	return 0;
}

int ExtMavlinkExample::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int ExtMavlinkExample::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Out-of-tree example answering EXT_EXAMPLE_PING with EXT_EXAMPLE_PONG on every MAVLink instance.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ext_mavlink_example", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int ext_mavlink_example_main(int argc, char *argv[])
{
	return ModuleBase::main(ExtMavlinkExample::desc, argc, argv);
}
