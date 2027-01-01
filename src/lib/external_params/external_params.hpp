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
 * @file external_params.hpp
 *
 * Parameters of other devices, such as DroneCAN nodes, kept in RAM beside the autopilot's own parameters.
 *
 * The driver that talks to a device stores what it reads, and invalidates it when the device goes away or restarts. Every
 * log starts with the valid values, and a running log gets each change. How and when a device is read is up to its driver.
 *
 * Entries have no param_t: they are not part of the autopilot's parameter list, hash or storage, so a ground station
 * doesn't see them as autopilot parameters. They are never freed, so they can be read without a lock.
 */

#pragma once

#include <stdint.h>

#include <parameters/param.h>
#include <px4_platform_common/atomic.h>

namespace external_params
{

enum class Source : uint8_t {
	DroneCAN, // device is the node ID
};

struct Entry {
	px4::atomic<Entry *> next{nullptr};
	param_value_u value{};
	px4::atomic<bool> valid{false};  // the device has this value now
	px4::atomic<bool> logged{false}; // the running log has this value, owned by the logger except that a change clears it
	param_type_t type{PARAM_TYPE_UNKNOWN};
	Source source{};
	uint8_t device{0};
	char name[1]; // allocated to fit
};

/**
 * Store the value a device reports for a parameter.
 *
 * @return false if there is no room for it
 */
bool set(Source source, uint8_t device, const char *name, param_type_t type, param_value_u value);

/**
 * Invalidate all parameters of a device, until it reports them again.
 */
void invalidate(Source source, uint8_t device);

/**
 * First entry, in the order they were added, or nullptr.
 */
Entry *first();

/**
 * Set when there can be a valid entry the running log doesn't have.
 */
extern px4::atomic<bool> log_pending;

} // namespace external_params
