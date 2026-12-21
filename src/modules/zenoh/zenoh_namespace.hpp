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
 * @file zenoh_namespace.hpp
 *
 * ROS 2 namespace of the Zenoh bridge topics, kept without leading and trailing '/'
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

// Strips leading and trailing '/'; -1 and "" if the rest is not a valid namespace
int zenoh_namespace_normalize(const char *name, char *out, size_t out_size);

// A given name wins, else a non-negative index gives uav_<index>; -1 and "" if either is invalid
int zenoh_namespace_resolve(const char *name, int32_t index, char *out, size_t out_size);

// "/fmu/out/x" -> "/uav_1/fmu/out/x" in place; -1 with the topic unchanged if it is not absolute or too long
int zenoh_namespace_prefix_topic(const char *ns, char *topic, size_t topic_size);

// rmw_zenoh liveliness form: "" -> "%", "fleet/uav_1" -> "%fleet%uav_1"
int zenoh_namespace_liveliness(const char *ns, char *out, size_t out_size);
