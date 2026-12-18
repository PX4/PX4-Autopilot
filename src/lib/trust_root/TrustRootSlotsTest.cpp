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

#include <errno.h>
#include <string.h>

#include <trust_root.h>
#include <trust_root_backend.h>
#include <trust_root_sw_test.h>

#include "trust_root_crypto.h"

namespace
{

/* RFC 5903 section 8.2 initiator private key */
const uint8_t kLogScalar[48] = {
	0x09, 0x9f, 0x3c, 0x70, 0x34, 0xd4, 0xa2, 0xc6, 0x99, 0x88, 0x4d, 0x73, 0xa3, 0x75, 0xa6, 0x7f,
	0x76, 0x24, 0xef, 0x7c, 0x6b, 0x3c, 0x0f, 0x16, 0x06, 0x47, 0xb6, 0x74, 0x14, 0xdc, 0xe6, 0x55,
	0xe3, 0x5b, 0x53, 0x80, 0x41, 0xe6, 0x49, 0xee, 0x3f, 0xae, 0xf8, 0x96, 0x78, 0x3a, 0xb1, 0x94
};

const uint8_t kOperatorScalar[48] = {
	0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
	0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11
};

class TrustRootSlotsTest : public ::testing::Test
{
protected:
	void SetUp() override { trust_root_sw_reset(); }
};

} // namespace

/* First test of this binary: the library is not initialised before it */
TEST_F(TrustRootSlotsTest, InitIsRetriedAfterFailure)
{
	trust_root_sw_fail_next(-ENODEV);
	EXPECT_EQ(trust_root_init(), -ENODEV);
	EXPECT_EQ(trust_root_init(), 0);
	EXPECT_EQ(trust_root_init(), 0);
}

TEST_F(TrustRootSlotsTest, SlotTable)
{
	const struct {
		trust_root_slot_t slot;
		const char *name;
		trust_root_slot_kind_t kind;
		trust_root_use_t use;
	} expected[] = {
		{TRUST_ROOT_SLOT_LOG_KEY, "log_key", TRUST_ROOT_SLOT_KIND_KEYPAIR, TRUST_ROOT_USE_AGREE},
		{TRUST_ROOT_SLOT_IDENTITY_KEY, "identity_key", TRUST_ROOT_SLOT_KIND_KEYPAIR, TRUST_ROOT_USE_SIGN},
		{TRUST_ROOT_SLOT_RECOVERY_KEY, "recovery_key", TRUST_ROOT_SLOT_KIND_PUBLIC_KEY, TRUST_ROOT_USE_NONE},
		{TRUST_ROOT_SLOT_OPERATOR_KEY, "operator_key", TRUST_ROOT_SLOT_KIND_PUBLIC_KEY, TRUST_ROOT_USE_NONE},
	};

	ASSERT_EQ(sizeof(expected) / sizeof(expected[0]), (size_t)TRUST_ROOT_SLOT_COUNT);

	for (const auto &e : expected) {
		trust_root_slot_t slot;
		EXPECT_STREQ(trust_root_slot_name(e.slot), e.name);
		ASSERT_EQ(trust_root_slot_from_name(e.name, &slot), 0);
		EXPECT_EQ(slot, e.slot);
		EXPECT_EQ(trust_root_slot_kind(e.slot), e.kind);
		EXPECT_EQ(trust_root_slot_use(e.slot), e.use);
	}

	trust_root_slot_t slot;
	EXPECT_EQ(trust_root_slot_from_name("ephemeral_key", &slot), -EINVAL);
	EXPECT_STREQ(trust_root_slot_name(TRUST_ROOT_SLOT_COUNT), "invalid");
	EXPECT_EQ(trust_root_slot_use(TRUST_ROOT_SLOT_COUNT), TRUST_ROOT_USE_NONE);
	EXPECT_EQ(trust_root_public_key_len(TRUST_ROOT_KEY_P384), (size_t)TRUST_ROOT_P384_PUBLIC_KEY_LEN);
	EXPECT_EQ(trust_root_public_key_len(TRUST_ROOT_KEY_NONE), 0u);
}

TEST_F(TrustRootSlotsTest, Info)
{
	trust_root_info_t info;
	ASSERT_EQ(trust_root_get_info(&info), 0);
	EXPECT_STREQ(info.backend, "sw");
	EXPECT_EQ(info.slots, (1u << TRUST_ROOT_SLOT_COUNT) - 1);
	EXPECT_EQ(info.features, 0u);
	EXPECT_EQ(info.variant, 0u);
	EXPECT_EQ(info.uid_len, TRUST_ROOT_UID_MAX_LEN);
	EXPECT_EQ(trust_root_get_info(nullptr), -EINVAL);

	for (int slot = 0; slot < TRUST_ROOT_SLOT_COUNT; slot++) {
		EXPECT_TRUE(trust_root_slot_supported((trust_root_slot_t)slot));
	}

	EXPECT_FALSE(trust_root_slot_supported(TRUST_ROOT_SLOT_COUNT));
}

TEST_F(TrustRootSlotsTest, ExistsAndExport)
{
	bool exists = true;
	trust_root_public_key_t key;

	EXPECT_EQ(trust_root_exists(TRUST_ROOT_SLOT_LOG_KEY, &exists), 0);
	EXPECT_FALSE(exists);
	EXPECT_EQ(trust_root_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &key), -ENOENT);
	EXPECT_EQ(trust_root_export_public_key(TRUST_ROOT_SLOT_OPERATOR_KEY, &key), -ENOENT);
	EXPECT_EQ(trust_root_exists(TRUST_ROOT_SLOT_COUNT, &exists), -EINVAL);
	EXPECT_EQ(trust_root_exists(TRUST_ROOT_SLOT_LOG_KEY, nullptr), -EINVAL);
	EXPECT_EQ(trust_root_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, nullptr), -EINVAL);

	ASSERT_EQ(trust_root_sw_set_private_key(TRUST_ROOT_SLOT_LOG_KEY, kLogScalar), 0);
	EXPECT_EQ(trust_root_exists(TRUST_ROOT_SLOT_LOG_KEY, &exists), 0);
	EXPECT_TRUE(exists);
	ASSERT_EQ(trust_root_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &key), 0);
	EXPECT_EQ(key.type, TRUST_ROOT_KEY_P384);
	ASSERT_EQ(key.len, TRUST_ROOT_P384_PUBLIC_KEY_LEN);

	trust_root_public_key_t expected;
	ASSERT_EQ(tr_p384_public_key(kLogScalar, &expected), 0);
	EXPECT_EQ(memcmp(key.key, expected.key, sizeof(expected.key)), 0);

	/* A public key slot returns the object as a key */
	ASSERT_EQ(tr_p384_public_key(kOperatorScalar, &expected), 0);
	ASSERT_EQ(trust_root_backend_put_object(TRUST_ROOT_SLOT_OPERATOR_KEY, expected.key, expected.len), 0);
	ASSERT_EQ(trust_root_export_public_key(TRUST_ROOT_SLOT_OPERATOR_KEY, &key), 0);
	EXPECT_EQ(memcmp(key.key, expected.key, sizeof(expected.key)), 0);
}

TEST_F(TrustRootSlotsTest, BackendErrorPassesThrough)
{
	bool exists;
	ASSERT_EQ(trust_root_init(), 0);
	trust_root_sw_fail_next(-EIO);
	EXPECT_EQ(trust_root_exists(TRUST_ROOT_SLOT_LOG_KEY, &exists), -EIO);
}

TEST_F(TrustRootSlotsTest, SelftestSkipsEmptySlots)
{
	trust_root_selftest_t result;
	EXPECT_EQ(trust_root_selftest(&result), 0);
	EXPECT_EQ(result.info, 0);
	EXPECT_EQ(result.log_key_agree, -ENOENT);
	EXPECT_EQ(result.identity_key_sign, -ENOENT);
	EXPECT_EQ(trust_root_selftest(nullptr), -EINVAL);
}

TEST_F(TrustRootSlotsTest, SelftestPassesWithKeys)
{
	trust_root_selftest_t result;
	ASSERT_EQ(trust_root_init(), 0);
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_IDENTITY_KEY, TRUST_ROOT_KEY_P384), 0);
	EXPECT_EQ(trust_root_selftest(&result), 0);
	EXPECT_EQ(result.info, 0);
	EXPECT_EQ(result.log_key_agree, 0);
	EXPECT_EQ(result.identity_key_sign, 0);
}

TEST_F(TrustRootSlotsTest, SelftestReportsBackendFailure)
{
	trust_root_selftest_t result;
	ASSERT_EQ(trust_root_init(), 0);
	trust_root_sw_fail_next(-EIO);
	EXPECT_EQ(trust_root_selftest(&result), -EIO);
	EXPECT_EQ(result.info, -EIO);
	EXPECT_EQ(result.log_key_agree, -ENOENT);
	EXPECT_EQ(result.identity_key_sign, -ENOENT);
}
