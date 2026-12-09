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

#include "trust_root_crypto.h"

namespace
{

static const uint8_t kSha384Abc[] = {
	0xcb, 0x00, 0x75, 0x3f, 0x45, 0xa3, 0x5e, 0x8b, 0xb5, 0xa0, 0x3d, 0x69,
	0x9a, 0xc6, 0x50, 0x07, 0x27, 0x2c, 0x32, 0xab, 0x0e, 0xde, 0xd1, 0x63,
	0x1a, 0x8b, 0x60, 0x5a, 0x43, 0xff, 0x5b, 0xed, 0x80, 0x86, 0x07, 0x2b,
	0xa1, 0xe7, 0xcc, 0x23, 0x58, 0xba, 0xec, 0xa1, 0x34, 0xc8, 0x25, 0xa7
};

static const uint8_t kEcdhInitiator[] = {
	0x09, 0x9f, 0x3c, 0x70, 0x34, 0xd4, 0xa2, 0xc6, 0x99, 0x88, 0x4d, 0x73,
	0xa3, 0x75, 0xa6, 0x7f, 0x76, 0x24, 0xef, 0x7c, 0x6b, 0x3c, 0x0f, 0x16,
	0x06, 0x47, 0xb6, 0x74, 0x14, 0xdc, 0xe6, 0x55, 0xe3, 0x5b, 0x53, 0x80,
	0x41, 0xe6, 0x49, 0xee, 0x3f, 0xae, 0xf8, 0x96, 0x78, 0x3a, 0xb1, 0x94
};

static const uint8_t kEcdhResponderPublic[] = {
	0x04, 0xe5, 0x58, 0xdb, 0xef, 0x53, 0xee, 0xcd, 0xe3, 0xd3, 0xfc, 0xcf,
	0xc1, 0xae, 0xa0, 0x8a, 0x89, 0xa9, 0x87, 0x47, 0x5d, 0x12, 0xfd, 0x95,
	0x0d, 0x83, 0xcf, 0xa4, 0x17, 0x32, 0xbc, 0x50, 0x9d, 0x0d, 0x1a, 0xc4,
	0x3a, 0x03, 0x36, 0xde, 0xf9, 0x6f, 0xda, 0x41, 0xd0, 0x77, 0x4a, 0x35,
	0x71, 0xdc, 0xfb, 0xec, 0x7a, 0xac, 0xf3, 0x19, 0x64, 0x72, 0x16, 0x9e,
	0x83, 0x84, 0x30, 0x36, 0x7f, 0x66, 0xee, 0xbe, 0x3c, 0x6e, 0x70, 0xc4,
	0x16, 0xdd, 0x5f, 0x0c, 0x68, 0x75, 0x9d, 0xd1, 0xff, 0xf8, 0x3f, 0xa4,
	0x01, 0x42, 0x20, 0x9d, 0xff, 0x5e, 0xaa, 0xd9, 0x6d, 0xb9, 0xe6, 0x38,
	0x6c
};

static const uint8_t kEcdhSecret[] = {
	0x11, 0x18, 0x73, 0x31, 0xc2, 0x79, 0x96, 0x2d, 0x93, 0xd6, 0x04, 0x24,
	0x3f, 0xd5, 0x92, 0xcb, 0x9d, 0x0a, 0x92, 0x6f, 0x42, 0x2e, 0x47, 0x18,
	0x75, 0x21, 0x28, 0x7e, 0x71, 0x56, 0xc5, 0xc4, 0xd6, 0x03, 0x13, 0x55,
	0x69, 0xb9, 0xe9, 0xd0, 0x9c, 0xf5, 0xd4, 0xa2, 0x70, 0xf5, 0x97, 0x46
};

class TrustRootCryptoTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(tr_crypto_init(), 0); }
};

trust_root_public_key_t p384_key(const uint8_t *point)
{
	trust_root_public_key_t key{};
	key.type = TRUST_ROOT_KEY_P384;
	key.len = TRUST_ROOT_P384_PUBLIC_KEY_LEN;
	memcpy(key.key, point, TRUST_ROOT_P384_PUBLIC_KEY_LEN);
	return key;
}

} // namespace

TEST_F(TrustRootCryptoTest, Sha384OneShotAndParts)
{
	uint8_t digest[TRUST_ROOT_SHA384_LEN];
	ASSERT_EQ(tr_sha384((const uint8_t *)"abc", 3, digest), 0);
	EXPECT_EQ(memcmp(digest, kSha384Abc, sizeof(digest)), 0);

	const tr_span_t parts[] = {{(const uint8_t *)"a", 1}, {nullptr, 0}, {(const uint8_t *)"bc", 2}};
	ASSERT_EQ(tr_sha384_parts(parts, 3, digest), 0);
	EXPECT_EQ(memcmp(digest, kSha384Abc, sizeof(digest)), 0);
}

TEST_F(TrustRootCryptoTest, EcdhRfc5903Section81)
{
	const trust_root_public_key_t responder = p384_key(kEcdhResponderPublic);
	uint8_t secret[TRUST_ROOT_P384_SECRET_LEN];

	ASSERT_EQ(tr_p384_ecdh(kEcdhInitiator, &responder, secret), 0);
	EXPECT_EQ(memcmp(secret, kEcdhSecret, sizeof(secret)), 0);
}

TEST_F(TrustRootCryptoTest, PointValidation)
{
	trust_root_public_key_t key = p384_key(kEcdhResponderPublic);
	EXPECT_EQ(tr_p384_validate(&key), 0);

	key.key[96] ^= 1;
	EXPECT_EQ(tr_p384_validate(&key), -EINVAL);

	key = p384_key(kEcdhResponderPublic);
	key.key[0] = 0x02;
	EXPECT_EQ(tr_p384_validate(&key), -EINVAL);

	key = p384_key(kEcdhResponderPublic);
	key.len = 33;
	EXPECT_EQ(tr_p384_validate(&key), -EINVAL);

	key = p384_key(kEcdhResponderPublic);
	key.type = TRUST_ROOT_KEY_NONE;
	EXPECT_EQ(tr_p384_validate(&key), -EINVAL);
}

TEST_F(TrustRootCryptoTest, KeygenSignVerify)
{
	uint8_t private_key[TRUST_ROOT_P384_SECRET_LEN];
	trust_root_public_key_t public_key;
	trust_root_public_key_t derived;
	uint8_t digest[TRUST_ROOT_SHA384_LEN];
	uint8_t signature[TRUST_ROOT_SIGNATURE_MAX_LEN];
	size_t signature_len = sizeof(signature);

	ASSERT_EQ(tr_p384_keygen(private_key, &public_key), 0);
	ASSERT_EQ(tr_p384_public_key(private_key, &derived), 0);
	EXPECT_EQ(memcmp(derived.key, public_key.key, TRUST_ROOT_P384_PUBLIC_KEY_LEN), 0);

	ASSERT_EQ(tr_sha384((const uint8_t *)"message", 7, digest), 0);
	ASSERT_EQ(tr_ecdsa_sign(private_key, digest, sizeof(digest), signature, &signature_len), 0);
	EXPECT_LE(signature_len, (size_t)TRUST_ROOT_SIGNATURE_MAX_LEN);
	EXPECT_EQ(tr_ecdsa_verify(&public_key, digest, sizeof(digest), signature, signature_len), 0);

	digest[0] ^= 1;
	EXPECT_EQ(tr_ecdsa_verify(&public_key, digest, sizeof(digest), signature, signature_len), -EACCES);
	digest[0] ^= 1;

	EXPECT_EQ(tr_ecdsa_verify(&public_key, digest, sizeof(digest), signature, signature_len - 1), -EACCES);

	size_t short_len = 8;
	EXPECT_EQ(tr_ecdsa_sign(private_key, digest, sizeof(digest), signature, &short_len), -ENOSPC);
}
