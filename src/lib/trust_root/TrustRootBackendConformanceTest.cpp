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
 * Conformance of a backend to trust_root_backend.h. Each backend registers
 * this test and passes its reset hook, which erases each slot, in the
 * compile definition TRUST_ROOT_BACKEND_TEST_RESET.
 */

#include <gtest/gtest.h>

#include <errno.h>
#include <string.h>

#include "trust_root_backend.h"
#include "trust_root_crypto.h"

#if !defined(TRUST_ROOT_BACKEND_TEST_RESET)
#error "Define TRUST_ROOT_BACKEND_TEST_RESET as the reset hook of the backend"
#endif

extern "C" void TRUST_ROOT_BACKEND_TEST_RESET(void);

namespace
{

class TrustRootBackendConformanceTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		TRUST_ROOT_BACKEND_TEST_RESET();
		ASSERT_EQ(trust_root_backend_init(), 0);
		ASSERT_EQ(trust_root_backend_get_info(&info), 0);
	}

	bool supported(int slot) const { return info.slots & (1u << slot); }

	void expect_empty(trust_root_slot_t slot)
	{
		bool exists = true;
		EXPECT_EQ(trust_root_backend_exists(slot, &exists), 0);
		EXPECT_FALSE(exists);
	}

	void expect_present(trust_root_slot_t slot)
	{
		bool exists = false;
		EXPECT_EQ(trust_root_backend_exists(slot, &exists), 0);
		EXPECT_TRUE(exists);
	}

	trust_root_info_t info{};
};

} // namespace

TEST_F(TrustRootBackendConformanceTest, InitIsIdempotent)
{
	EXPECT_EQ(trust_root_backend_init(), 0);
	EXPECT_EQ(trust_root_backend_init(), 0);
}

TEST_F(TrustRootBackendConformanceTest, Info)
{
	EXPECT_GT(strnlen(info.backend, sizeof(info.backend)), 0u);
	EXPECT_LT(strnlen(info.backend, sizeof(info.backend)), sizeof(info.backend));
	EXPECT_GT(info.uid_len, 0);
	EXPECT_LE(info.uid_len, TRUST_ROOT_UID_MAX_LEN);
	EXPECT_NE(info.slots, 0u);
	EXPECT_EQ(info.slots & ~((1u << TRUST_ROOT_SLOT_COUNT) - 1), 0u);
	EXPECT_EQ(info.features & ~(uint32_t)(TRUST_ROOT_FEATURE_HARDWARE | TRUST_ROOT_FEATURE_PERSISTENT), 0u);

	trust_root_info_t again;
	ASSERT_EQ(trust_root_backend_get_info(&again), 0);
	EXPECT_EQ(again.uid_len, info.uid_len);
	EXPECT_EQ(memcmp(again.uid, info.uid, info.uid_len), 0);
}

TEST_F(TrustRootBackendConformanceTest, KeypairLifecycle)
{
	for (int s = 0; s < TRUST_ROOT_SLOT_COUNT; s++) {
		const trust_root_slot_t slot = (trust_root_slot_t)s;

		if (!supported(s) || trust_root_slot_kind(slot) != TRUST_ROOT_SLOT_KIND_KEYPAIR) {
			continue;
		}

		trust_root_public_key_t key;
		expect_empty(slot);
		EXPECT_EQ(trust_root_backend_export_public_key(slot, &key), -ENOENT);
		EXPECT_EQ(trust_root_backend_generate_key(slot, TRUST_ROOT_KEY_NONE), -ENOTSUP);

		ASSERT_EQ(trust_root_backend_generate_key(slot, TRUST_ROOT_KEY_P384), 0);
		expect_present(slot);
		ASSERT_EQ(trust_root_backend_export_public_key(slot, &key), 0);
		EXPECT_EQ(key.type, TRUST_ROOT_KEY_P384);
		EXPECT_EQ(key.len, TRUST_ROOT_P384_PUBLIC_KEY_LEN);
		EXPECT_EQ(tr_p384_validate(&key), 0);

		EXPECT_EQ(trust_root_backend_destroy_key(slot), 0);
		expect_empty(slot);
		EXPECT_EQ(trust_root_backend_destroy_key(slot), 0);
	}
}

/* Agreement equals the software ECDH of an ephemeral key with the exported public key */
TEST_F(TrustRootBackendConformanceTest, AgreeMatchesSoftware)
{
	const trust_root_slot_t slot = TRUST_ROOT_SLOT_LOG_KEY;

	if (!supported(slot)) {
		GTEST_SKIP();
	}

	trust_root_public_key_t key;
	trust_root_public_key_t ephemeral_public;
	uint8_t ephemeral[TRUST_ROOT_P384_SECRET_LEN];
	uint8_t expected[TRUST_ROOT_P384_SECRET_LEN];
	uint8_t secret[TRUST_ROOT_SECRET_MAX_LEN];
	size_t secret_len = sizeof(secret);

	ASSERT_EQ(tr_p384_keygen(ephemeral, &ephemeral_public), 0);
	EXPECT_EQ(trust_root_backend_key_agreement(slot, &ephemeral_public, secret, &secret_len), -ENOENT);

	ASSERT_EQ(trust_root_backend_generate_key(slot, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(slot, &key), 0);
	ASSERT_EQ(trust_root_backend_key_agreement(slot, &ephemeral_public, secret, &secret_len), 0);
	ASSERT_EQ(secret_len, sizeof(expected));
	ASSERT_EQ(tr_p384_ecdh(ephemeral, &key, expected), 0);
	EXPECT_EQ(memcmp(secret, expected, sizeof(expected)), 0);

	secret_len = TRUST_ROOT_P384_SECRET_LEN - 1;
	EXPECT_EQ(trust_root_backend_key_agreement(slot, &ephemeral_public, secret, &secret_len), -ENOSPC);
}

/* The signature is over the digest as given: a backend that hashes again fails here */
TEST_F(TrustRootBackendConformanceTest, SignVerifiesInSoftware)
{
	const trust_root_slot_t slot = TRUST_ROOT_SLOT_IDENTITY_KEY;

	if (!supported(slot)) {
		GTEST_SKIP();
	}

	trust_root_public_key_t key;
	uint8_t digest[TRUST_ROOT_SHA384_LEN];
	uint8_t signature[TRUST_ROOT_SIGNATURE_MAX_LEN];
	size_t signature_len = sizeof(signature);

	ASSERT_EQ(tr_sha384((const uint8_t *)"conformance", 11, digest), 0);
	EXPECT_EQ(trust_root_backend_sign_hash(slot, digest, sizeof(digest), signature, &signature_len), -ENOENT);

	ASSERT_EQ(trust_root_backend_generate_key(slot, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(slot, &key), 0);
	signature_len = sizeof(signature);
	ASSERT_EQ(trust_root_backend_sign_hash(slot, digest, sizeof(digest), signature, &signature_len), 0);
	EXPECT_LE(signature_len, sizeof(signature));
	EXPECT_EQ(tr_ecdsa_verify(&key, digest, sizeof(digest), signature, signature_len), 0);

	digest[0] ^= 1;
	EXPECT_EQ(tr_ecdsa_verify(&key, digest, sizeof(digest), signature, signature_len), -EACCES);

	signature_len = 8;
	EXPECT_EQ(trust_root_backend_sign_hash(slot, digest, sizeof(digest), signature, &signature_len), -ENOSPC);
}

TEST_F(TrustRootBackendConformanceTest, ObjectStore)
{
	for (int s = 0; s < TRUST_ROOT_SLOT_COUNT; s++) {
		const trust_root_slot_t slot = (trust_root_slot_t)s;

		if (!supported(s) || trust_root_slot_kind(slot) != TRUST_ROOT_SLOT_KIND_PUBLIC_KEY) {
			continue;
		}

		uint8_t object[TRUST_ROOT_OBJECT_MAX_LEN];
		uint8_t read_back[TRUST_ROOT_OBJECT_MAX_LEN];
		size_t len = sizeof(read_back);

		for (size_t i = 0; i < sizeof(object); i++) {
			object[i] = (uint8_t)(i + s);
		}

		expect_empty(slot);
		EXPECT_EQ(trust_root_backend_get_object(slot, read_back, &len), -ENOENT);

		ASSERT_EQ(trust_root_backend_put_object(slot, object, TRUST_ROOT_P384_PUBLIC_KEY_LEN), 0);
		expect_present(slot);
		len = sizeof(read_back);
		ASSERT_EQ(trust_root_backend_get_object(slot, read_back, &len), 0);
		ASSERT_EQ(len, (size_t)TRUST_ROOT_P384_PUBLIC_KEY_LEN);
		EXPECT_EQ(memcmp(read_back, object, len), 0);

		len = TRUST_ROOT_P384_PUBLIC_KEY_LEN - 1;
		EXPECT_EQ(trust_root_backend_get_object(slot, read_back, &len), -ENOSPC);

		/* Replace with an object of the maximum size */
		ASSERT_EQ(trust_root_backend_put_object(slot, object + 1, sizeof(object) - 1), 0);
		ASSERT_EQ(trust_root_backend_put_object(slot, object, sizeof(object)), 0);
		len = sizeof(read_back);
		ASSERT_EQ(trust_root_backend_get_object(slot, read_back, &len), 0);
		ASSERT_EQ(len, sizeof(object));
		EXPECT_EQ(memcmp(read_back, object, len), 0);

		EXPECT_EQ(trust_root_backend_destroy_key(slot), 0);
		expect_empty(slot);
		EXPECT_EQ(trust_root_backend_destroy_key(slot), 0);
	}
}

TEST_F(TrustRootBackendConformanceTest, SlotsAreIndependent)
{
	if (!supported(TRUST_ROOT_SLOT_LOG_KEY) || !supported(TRUST_ROOT_SLOT_IDENTITY_KEY)) {
		GTEST_SKIP();
	}

	trust_root_public_key_t log_key;
	trust_root_public_key_t identity_key;

	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	expect_empty(TRUST_ROOT_SLOT_IDENTITY_KEY);
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_IDENTITY_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &log_key), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_IDENTITY_KEY, &identity_key), 0);
	EXPECT_NE(memcmp(log_key.key, identity_key.key, TRUST_ROOT_P384_PUBLIC_KEY_LEN), 0);

	ASSERT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), 0);
	expect_present(TRUST_ROOT_SLOT_IDENTITY_KEY);
}
