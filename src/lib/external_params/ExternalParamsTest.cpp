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

#include <gtest/gtest.h>

#include <string.h>

#include "external_params.hpp"

using namespace external_params;

static bool set_int(uint8_t device, const char *name, int32_t i)
{
	param_value_u value{};
	value.i = i;
	return set(Source::DroneCAN, device, name, PARAM_TYPE_INT32, value);
}

static Entry *find(uint8_t device, const char *name)
{
	for (Entry *entry = first(); entry != nullptr; entry = entry->next.load()) {
		if (entry->device == device && strcmp(entry->name, name) == 0) {
			return entry;
		}
	}

	return nullptr;
}

// What the logger does with an entry it has written
static void mark_logged(Entry *entry)
{
	entry->logged.store(true);
	log_pending.store(false);
}

TEST(ExternalParams, KeepsDevicesApart)
{
	EXPECT_TRUE(set_int(10, "CAN_NODE", 1));
	EXPECT_TRUE(set_int(11, "CAN_NODE", 2));
	EXPECT_TRUE(set_int(11, "a.name.longer.than.an.autopilot.parameter", 3));

	ASSERT_NE(find(10, "CAN_NODE"), nullptr);
	ASSERT_NE(find(11, "CAN_NODE"), nullptr);
	ASSERT_NE(find(11, "a.name.longer.than.an.autopilot.parameter"), nullptr);
	EXPECT_EQ(find(10, "CAN_NODE")->value.i, 1);
	EXPECT_EQ(find(11, "CAN_NODE")->value.i, 2);

	invalidate(Source::DroneCAN, 11);
	EXPECT_TRUE(find(10, "CAN_NODE")->valid.load());
	EXPECT_FALSE(find(11, "CAN_NODE")->valid.load());
	EXPECT_FALSE(find(11, "a.name.longer.than.an.autopilot.parameter")->valid.load());
}

TEST(ExternalParams, ChangeIsLoggedOnce)
{
	ASSERT_TRUE(set_int(20, "GAIN", 1));
	EXPECT_TRUE(log_pending.load());
	Entry *entry = find(20, "GAIN");
	ASSERT_NE(entry, nullptr);
	mark_logged(entry);

	// Read again, unchanged
	EXPECT_TRUE(set_int(20, "GAIN", 1));
	EXPECT_TRUE(entry->logged.load());
	EXPECT_FALSE(log_pending.load());

	EXPECT_TRUE(set_int(20, "GAIN", 5));
	EXPECT_EQ(entry->value.i, 5);
	EXPECT_FALSE(entry->logged.load());
	EXPECT_TRUE(log_pending.load());
}

TEST(ExternalParams, DeviceReturns)
{
	ASSERT_TRUE(set_int(30, "GAIN", 1));
	Entry *entry = find(30, "GAIN");
	ASSERT_NE(entry, nullptr);
	mark_logged(entry);

	// Back with the same value during a log: the log has it
	invalidate(Source::DroneCAN, 30);
	EXPECT_TRUE(set_int(30, "GAIN", 1));
	EXPECT_TRUE(entry->valid.load());
	EXPECT_FALSE(log_pending.load());

	// A log that started while it was gone doesn't have it
	invalidate(Source::DroneCAN, 30);
	entry->logged.store(false);
	EXPECT_TRUE(set_int(30, "GAIN", 1));
	EXPECT_TRUE(log_pending.load());
}

TEST(ExternalParams, StopsAtTheLimit)
{
	char name[16];
	int added = 0;

	while (added < 5000) {
		snprintf(name, sizeof(name), "P%d", added);

		if (!set_int(40, name, added)) { break; }

		added++;
	}

	EXPECT_GT(added, 900);
	EXPECT_LE(added, 1024);

	// Known entries still update
	EXPECT_TRUE(set_int(40, "P0", 7));
	EXPECT_EQ(find(40, "P0")->value.i, 7);
}
