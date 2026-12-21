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

#include "zenoh_namespace.hpp"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static constexpr int32_t NAMESPACE_INDEX_MAX = 9999;

static bool is_name_start_char(char c)
{
	return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
}

static bool is_name_char(char c)
{
	return is_name_start_char(c) || (c >= '0' && c <= '9');
}

int zenoh_namespace_normalize(const char *name, char *out, size_t out_size)
{
	if (out == nullptr || out_size == 0) {
		return -1;
	}

	out[0] = '\0';

	if (name == nullptr) {
		return -1;
	}

	while (*name == '/') {
		name++;
	}

	size_t len = strlen(name);

	while (len > 0 && name[len - 1] == '/') {
		len--;
	}

	if (len == 0 || len >= out_size) {
		return -1;
	}

	bool token_start = true;

	for (size_t i = 0; i < len; i++) {
		const char c = name[i];

		if (c == '/') {
			if (token_start) {
				return -1;
			}

			token_start = true;

		} else if (token_start ? is_name_start_char(c) : is_name_char(c)) {
			token_start = false;

		} else {
			return -1;
		}
	}

	memcpy(out, name, len);
	out[len] = '\0';
	return 0;
}

int zenoh_namespace_resolve(const char *name, int32_t index, char *out, size_t out_size)
{
	if (out == nullptr || out_size == 0) {
		return -1;
	}

	out[0] = '\0';

	if (name != nullptr) {
		return zenoh_namespace_normalize(name, out, out_size);
	}

	if (index < 0) {
		return 0;
	}

	if (index > NAMESPACE_INDEX_MAX) {
		return -1;
	}

	const int len = snprintf(out, out_size, "uav_%" PRId32, index);

	if (len < 0 || (size_t)len >= out_size) {
		out[0] = '\0';
		return -1;
	}

	return 0;
}

int zenoh_namespace_prefix_topic(const char *ns, char *topic, size_t topic_size)
{
	if (ns == nullptr || topic == nullptr) {
		return -1;
	}

	const size_t ns_len = strlen(ns);

	if (ns_len == 0) {
		return 0;
	}

	const size_t topic_len = strnlen(topic, topic_size);

	if (topic_len == topic_size || topic[0] != '/') {
		return -1;
	}

	// '/' + namespace + topic + terminator
	if (1 + ns_len + topic_len + 1 > topic_size) {
		return -1;
	}

	memmove(topic + 1 + ns_len, topic, topic_len + 1);
	topic[0] = '/';

	for (size_t i = 0; i < ns_len; i++) {
		topic[1 + i] = ns[i];
	}

	return 0;
}

int zenoh_namespace_liveliness(const char *ns, char *out, size_t out_size)
{
	if (ns == nullptr || out == nullptr) {
		return -1;
	}

	const size_t ns_len = strlen(ns);

	// '%' + namespace + terminator
	if (ns_len + 2 > out_size) {
		return -1;
	}

	out[0] = '%';

	for (size_t i = 0; i < ns_len; i++) {
		out[i + 1] = (ns[i] == '/') ? '%' : ns[i];
	}

	out[ns_len + 1] = '\0';
	return 0;
}
