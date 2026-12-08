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

// Standalone test for the CDR normalize entry point the zenoh subscriber
// relies on: the vendored deserializer's only bounds are asserts, which
// release builds compile out, so a truncated payload must be rejected by the
// normalize pass before any read. Run under ASAN for the full check.

#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <dds/cdr/dds_cdrstream.h>

// Check 3 intentionally performs the unnormalized read whose out-of-bounds
// behavior the normalize pass guards against. Sanitizer builds intercept that
// read and abort the test binary, so it only runs unsanitized; the sanitizer
// proof lives in the deserializer-level reproducer.
#if defined(__SANITIZE_ADDRESS__)
#define CDR_TEST_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define CDR_TEST_ASAN 1
#endif
#endif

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

static int failures = 0;

static void check(const char *name, bool ok)
{
	printf("%-55s %s\n", name, ok ? "PASS" : "FAIL");

	if (!ok) {
		failures++;
	}
}

int main()
{
	// null allocator: fixed-layout ops never allocate, and a successful
	// allocation attempt would mean the ops are dynamic (not px4_msgs shape)
	struct Alloc {
		static void *malloc(size_t) { return nullptr; }
		static void *realloc(void *, size_t) { return nullptr; }
		static void free(void *) { }
	};
	const struct dds_cdrstream_allocator alloc = { Alloc::malloc, Alloc::realloc, Alloc::free };

	// 1. normalize rejects a payload too short for the ops tree
	{
		uint8_t body[16];
		memset(body, 0xAB, sizeof(body));
		uint32_t off = 0;
		const bool rejected = dds_stream_normalize_data(reinterpret_cast<char *>(body), &off,
				      sizeof(body), false, DDSI_RTPS_CDR_ENC_VERSION_1,
				      topic_ops) == nullptr;
		check("normalize rejects truncated payload", rejected);
	}

	// 2. normalize accepts an exact-size payload and reports the consumed size
	{
		uint8_t body[kBodySize];
		memset(body, 0xAB, sizeof(body));
		uint32_t off = 0;
		const bool ok = dds_stream_normalize_data(reinterpret_cast<char *>(body), &off,
				kBodySize, false, DDSI_RTPS_CDR_ENC_VERSION_1,
				topic_ops) != nullptr && off == kBodySize;
		check("normalize accepts exact-size payload", ok);
	}

	// 3. documents the failure mode the subscriber normalize pass guards
	//    against: reading a truncated payload walks the reader past m_size
	//    (ASAN: heap-buffer-overflow read in dds_is_get_bytes — skipped here,
	//    sanitizer builds intercept the read and would abort this binary)
#ifndef CDR_TEST_ASAN
	{
		uint8_t body[16];
		memset(body, 0xAB, sizeof(body));
		dds_istream_t is = {body, sizeof(body), 0, DDSI_RTPS_CDR_ENC_VERSION_1};
		struct POD data {};
		memset(&data, 0x77, sizeof(data));

		dds_stream_read(&is, reinterpret_cast<char *>(&data), &alloc, topic_ops);
		check("unnormalized read overreads truncated payload", is.m_index > is.m_size);
	}
#endif

	// 4. after the normalize pass, a read stays within the payload
	{
		uint8_t body[kBodySize];
		memset(body, 0xAB, sizeof(body));
		uint32_t off = 0;

		if (dds_stream_normalize_data(reinterpret_cast<char *>(body), &off,
					      kBodySize, false, DDSI_RTPS_CDR_ENC_VERSION_1,
					      topic_ops) == nullptr) {
			check("normalized read stays in bounds", false);

		} else {
			dds_istream_t is = {body, kBodySize, 0, DDSI_RTPS_CDR_ENC_VERSION_1};
			struct POD data {};
			memset(&data, 0x77, sizeof(data));

			dds_stream_read(&is, reinterpret_cast<char *>(&data), &alloc, topic_ops);
			check("normalized read stays in bounds", is.m_index <= is.m_size);
		}
	}

	// 5. normalize tolerates trailing padding beyond the last field — the
	//    reason the subscriber's length guard allows a margin: a body with
	//    extra bytes is accepted and the consumed size stays exact
	{
		uint8_t body[kBodySize + 8];
		memset(body, 0xAB, sizeof(body));
		uint32_t off = 0;
		const bool ok = dds_stream_normalize_data(reinterpret_cast<char *>(body), &off,
				sizeof(body), false, DDSI_RTPS_CDR_ENC_VERSION_1,
				topic_ops) != nullptr && off == kBodySize;
		check("normalize accepts exact-size body with trailing padding", ok);
	}

	printf("%s\n", failures ? "FAILURES" : "ALL PASSED");
	return failures ? 1 : 0;
}
