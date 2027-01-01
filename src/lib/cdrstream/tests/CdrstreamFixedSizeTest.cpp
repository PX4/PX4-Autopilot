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

// Standalone test for the XCDR1 fixed-size walker the zenoh subscriber uses
// to reject truncated payloads before the vendored deserializer reads them
// (its only bounds are asserts, which release builds compile out). The walker
// result is compared against dds_stream_write() for every ops shape px4_msgs
// generates.

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <dds_serializer.h>

// Ops mirroring a fixed-layout uORB message as generated for the zenoh
// inbound path: fixed primitives plus a fixed-size array, no dynamic types.
struct POD {
	uint64_t timestamp;
	uint8_t frame;
	uint16_t distances[72];
	float increment;
};

static const uint32_t topic_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), offsetof(struct POD, timestamp),
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_1BY), offsetof(struct POD, frame),
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_ARR) | static_cast<uint32_t>(DDS_OP_SUBTYPE_2BY),
	offsetof(struct POD, distances), 72u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_4BY) | static_cast<uint32_t>(DDS_OP_FLAG_FP),
	offsetof(struct POD, increment),
	DDS_OP_RTS
};

// XCDR1 body size with natural alignment: u64 (8) + u8 (1, padded to 2) +
// u16[72] (144) + f32 (4) = 160.
static const uint32_t kBodySize = 160;

// Nested struct (EXT) and array of structs (ARR|STU) shaped like the
// generated PositionSetpointTriplet and EscStatus ops.
static const uint32_t nested_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_EXT), 8u, (3u << 16u) + 4u,
	DDS_OP_RTS,
	/* nested struct */
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_BLN), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_4BY) | static_cast<uint32_t>(DDS_OP_FLAG_FP), 4u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY) | static_cast<uint32_t>(DDS_OP_FLAG_FP), 8u,
	DDS_OP_RTS
};

static const uint32_t struct_array_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_2BY), 8u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_1BY), 10u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_1BY), 11u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_2BY), 12u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_2BY), 14u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_ARR) | static_cast<uint32_t>(DDS_OP_SUBTYPE_STU), 16u, 12u, (5u << 16u) + 6u, 24u,
	DDS_OP_RTS,
	/* array element */
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_4BY), 8u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_4BY) | static_cast<uint32_t>(DDS_OP_FLAG_FP), 12u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_2BY), 16u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_1BY), 18u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_1BY), 19u,
	DDS_OP_RTS
};

static const uint32_t bool_array_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_BLN), 8u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_ARR) | static_cast<uint32_t>(DDS_OP_SUBTYPE_BLN), 9u, 5u,
	DDS_OP_RTS
};

static const uint32_t enum_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_ENU), 8u, 3u,
	DDS_OP_RTS
};

static const uint32_t string_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_STR), 8u,
	DDS_OP_RTS
};

static const uint32_t optional_ops[] = {
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_8BY), 0u,
	static_cast<uint32_t>(DDS_OP_ADR) | static_cast<uint32_t>(DDS_OP_TYPE_4BY) | static_cast<uint32_t>(DDS_OP_FLAG_OPT), 8u,
	DDS_OP_RTS
};

static int failures = 0;

static void check(const char *name, bool ok)
{
	printf("%-55s %s\n", name, ok ? "PASS" : "FAIL");

	if (!ok) {
		failures++;
	}
}

static const struct dds_cdrstream_allocator heap_alloc = { malloc, realloc, free };

static uint32_t write_size(const uint32_t *ops)
{
	alignas(8) uint8_t data[2048] = {};
	dds_ostream_t os;
	dds_ostream_init(&os, &heap_alloc, sizeof(data), DDSI_RTPS_CDR_ENC_VERSION_1);
	const bool ok = dds_stream_write(&os, &heap_alloc, reinterpret_cast<const char *>(data), ops) != nullptr;
	const uint32_t size = os.m_index;
	dds_ostream_fini(&os, &heap_alloc);

	return ok ? size : UINT32_MAX;
}

// Same length guard as uORB_Zenoh_Subscriber::data_handler()
static bool payload_accepted(size_t len, uint32_t body_size, size_t max_payload_size)
{
	return !(len > max_payload_size || len < 4 || len - 4 < body_size);
}

int main()
{
	// null allocator: fixed-layout reads never allocate, and a successful
	// allocation attempt would mean the ops are dynamic (not px4_msgs shape)
	struct Alloc {
		static void *malloc(size_t) { return nullptr; }
		static void *realloc(void *, size_t) { return nullptr; }
		static void free(void *) { }
	};
	const struct dds_cdrstream_allocator alloc = { Alloc::malloc, Alloc::realloc, Alloc::free };

	// 1. walker matches the XCDR1 size produced by dds_stream_write()
	check("flat primitives and array match write size",
	      dds_stream_fixed_size_xcdr1(topic_ops) == kBodySize &&
	      write_size(topic_ops) == kBodySize);
	check("nested struct (EXT) matches write size",
	      dds_stream_fixed_size_xcdr1(nested_ops) == write_size(nested_ops) &&
	      write_size(nested_ops) != UINT32_MAX);
	check("array of structs matches write size",
	      dds_stream_fixed_size_xcdr1(struct_array_ops) == write_size(struct_array_ops) &&
	      write_size(struct_array_ops) != UINT32_MAX);
	check("bool array matches write size",
	      dds_stream_fixed_size_xcdr1(bool_array_ops) == write_size(bool_array_ops) &&
	      write_size(bool_array_ops) != UINT32_MAX);

	// 2. unsupported ops return UINT32_MAX so every packet is dropped
	check("enum ops rejected", dds_stream_fixed_size_xcdr1(enum_ops) == UINT32_MAX);
	check("string ops rejected", dds_stream_fixed_size_xcdr1(string_ops) == UINT32_MAX);
	check("optional member rejected", dds_stream_fixed_size_xcdr1(optional_ops) == UINT32_MAX);

	// 3. subscriber length guard: exact body accepted, truncated and
	//    oversized payloads rejected, UINT32_MAX body rejects everything
	{
		const uint32_t body = dds_stream_fixed_size_xcdr1(topic_ops);
		const size_t max_payload = sizeof(struct POD) + 4 + CDR_SAFETY_MARGIN;
		check("guard accepts exact-size payload", payload_accepted(4 + body, body, max_payload));
		check("guard accepts payload with trailing padding",
		      payload_accepted(4 + body + 8, body, max_payload));
		check("guard rejects truncated payload", !payload_accepted(4 + body - 1, body, max_payload));
		check("guard rejects header-only payload", !payload_accepted(4, body, max_payload));
		check("guard rejects payload shorter than header", !payload_accepted(3, body, max_payload));
		check("guard rejects oversized payload", !payload_accepted(max_payload + 1, body, max_payload));
		check("guard rejects unsupported ops", !payload_accepted(4 + body, UINT32_MAX, max_payload));
	}

	// 4. after the guard passes, a read stays within the payload
	{
		uint8_t body[kBodySize];
		memset(body, 0xAB, sizeof(body));
		dds_istream_t is = {body, kBodySize, 0, DDSI_RTPS_CDR_ENC_VERSION_1};
		struct POD data {};
		memset(&data, 0x77, sizeof(data));

		dds_stream_read(&is, reinterpret_cast<char *>(&data), &alloc, topic_ops);
		check("guarded read stays in bounds", is.m_index <= is.m_size);
	}

	printf("%s\n", failures ? "FAILURES" : "ALL PASSED");
	return failures ? 1 : 0;
}
