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
 * @file mavlink_ext_send.h
 *
 * One-shot MAVLink sends from a thread outside the mavlink module, for out-of-tree modules.
 * Periodic messages belong in a stream added with px4_add_mavlink_extension().
 *
 * Compiled only when EXTERNAL_MODULES_LOCATION is set.
 */

#pragma once

#include <cstddef>
#include <cstdint>

/** Largest `data` of mavlink_ext_send(), enough for the struct of any MAVLink message. */
static constexpr size_t MAVLINK_EXT_SEND_DATA_MAX = 256;

/**
 * Emits on `channel` with mavlink_msg_<name>_send_struct(). `data` is the copy mavlink_ext_send()
 * made, aligned to 8 bytes and valid during the call. Keep it short.
 */
typedef void (*mavlink_ext_send_fn)(uint8_t channel, const void *data);

/**
 * Queues fn with a copy of `data` on every running mavlink instance. Each instance calls it once
 * from its own main loop: on NuttX only the instance's task can write to its file descriptor.
 * Call it from module threads and px4_add_mavlink_extension() handlers, not from fn or a stream's
 * send().
 * @return number of instances that queued it (an instance with a full queue does not), -1 on invalid arguments
 */
int mavlink_ext_send(mavlink_ext_send_fn fn, const void *data, size_t len);
