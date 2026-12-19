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

#include "external_params.hpp"

#include <new>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include <containers/LockGuard.hpp>

namespace external_params
{

static constexpr unsigned MAX_ENTRIES = 1024; // bounds the RAM that devices can take

px4::atomic<bool> log_pending{false};

static pthread_mutex_t write_mutex = PTHREAD_MUTEX_INITIALIZER;
static px4::atomic<Entry *> head{nullptr};
static unsigned count = 0;

bool set(Source source, uint8_t device, const char *name, param_type_t type, param_value_u value)
{
	const LockGuard lg{write_mutex};

	px4::atomic<Entry *> *link = &head;

	for (Entry *entry = link->load(); entry != nullptr; entry = link->load()) {
		if (entry->device == device && entry->source == source && entry->type == type && strcmp(entry->name, name) == 0) {
			if (entry->value.i != value.i) {
				entry->value = value;
				entry->logged.store(false);
			}

			entry->valid.store(true);

			if (!entry->logged.load()) {
				log_pending.store(true);
			}

			return true;
		}

		link = &entry->next;
	}

	const size_t name_length = strlen(name);
	void *memory = (count < MAX_ENTRIES) ? malloc(sizeof(Entry) + name_length) : nullptr;

	if (memory == nullptr) {
		return false;
	}

	Entry *entry = new (memory) Entry();
	entry->value = value;
	entry->valid.store(true);
	entry->type = type;
	entry->source = source;
	entry->device = device;
	memcpy(entry->name, name, name_length + 1);

	link->store(entry);
	count++;
	log_pending.store(true);
	return true;
}

void invalidate(Source source, uint8_t device)
{
	const LockGuard lg{write_mutex};

	for (Entry *entry = head.load(); entry != nullptr; entry = entry->next.load()) {
		if (entry->device == device && entry->source == source) {
			entry->valid.store(false);
		}
	}
}

Entry *first() { return head.load(); }

} // namespace external_params
