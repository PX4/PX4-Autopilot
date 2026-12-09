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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include <trust_root_backend.h>

#include "trust_root_sw_test.h"

namespace
{

class TrustRootSwTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		strcpy(_dir, "/tmp/trust_root_sw_XXXXXX");
		ASSERT_NE(mkdtemp(_dir), nullptr);
		trust_root_sw_set_path(_dir);
		trust_root_sw_reset();
		ASSERT_EQ(trust_root_backend_init(), 0);
	}

	void TearDown() override
	{
		trust_root_sw_reset();
		trust_root_sw_set_path(nullptr);
		rmdir(_dir);
	}

	std::string path(const char *name) const { return std::string(_dir) + "/" + name; }

	long file_size(const char *name) const
	{
		struct stat st;
		return lstat(path(name).c_str(), &st) == 0 ? (long)st.st_size : -1;
	}

	char _dir[32];
};

} // namespace

TEST_F(TrustRootSwTest, FilesHoldTheSlots)
{
	trust_root_info_t info;
	ASSERT_EQ(trust_root_backend_get_info(&info), 0);
	EXPECT_EQ(info.features, (uint32_t)TRUST_ROOT_FEATURE_PERSISTENT);

	trust_root_public_key_t key;
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &key), 0);
	EXPECT_EQ(file_size("log_key"), TRUST_ROOT_P384_SECRET_LEN);
	EXPECT_EQ(file_size("log_key.tmp"), -1);

	ASSERT_EQ(trust_root_backend_put_object(TRUST_ROOT_SLOT_OPERATOR_KEY, key.key, key.len), 0);
	EXPECT_EQ(file_size("operator_key"), TRUST_ROOT_P384_PUBLIC_KEY_LEN);
	EXPECT_EQ(file_size("operator_key.tmp"), -1);

	/* A restart keeps the keys: RAM holds no copy */
	trust_root_sw_set_path(nullptr);
	bool exists = true;
	ASSERT_EQ(trust_root_backend_exists(TRUST_ROOT_SLOT_LOG_KEY, &exists), 0);
	EXPECT_FALSE(exists);
	trust_root_sw_set_path(_dir);

	trust_root_public_key_t again;
	ASSERT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &again), 0);
	EXPECT_EQ(memcmp(again.key, key.key, key.len), 0);

	ASSERT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), 0);
	EXPECT_EQ(file_size("log_key"), -1);
	EXPECT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), 0);
}

TEST_F(TrustRootSwTest, DamagedRecordIsAnError)
{
	FILE *f = fopen(path("identity_key").c_str(), "wb");
	ASSERT_NE(f, nullptr);
	ASSERT_EQ(fwrite("short", 1, 5, f), 5u);
	fclose(f);

	trust_root_public_key_t key;
	EXPECT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_IDENTITY_KEY, &key), -EIO);
}

/* exists is false only on ENOENT */
TEST_F(TrustRootSwTest, StorageErrorIsNotAbsence)
{
	const std::string file = path("not_a_directory");
	FILE *f = fopen(file.c_str(), "wb");
	ASSERT_NE(f, nullptr);
	fclose(f);

	trust_root_sw_set_path(file.c_str());
	bool exists = false;
	EXPECT_EQ(trust_root_backend_exists(TRUST_ROOT_SLOT_OPERATOR_KEY, &exists), -EIO);
	EXPECT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), -EIO);

	trust_root_sw_set_path(_dir);
	unlink(file.c_str());
}

TEST_F(TrustRootSwTest, InitFailsWithoutStorage)
{
	const std::string missing = path("missing/store");
	trust_root_sw_set_path(missing.c_str());
	EXPECT_EQ(trust_root_backend_init(), -ENODEV);
	trust_root_sw_set_path(_dir);

	/* No parent is made */
	EXPECT_EQ(file_size("missing"), -1);
}

TEST_F(TrustRootSwTest, InitMakesTheLastComponent)
{
	const std::string store = path("store");
	trust_root_sw_set_path(store.c_str());
	ASSERT_EQ(trust_root_backend_init(), 0);

	struct stat st;
	ASSERT_EQ(stat(store.c_str(), &st), 0);
	EXPECT_TRUE(S_ISDIR(st.st_mode));
	EXPECT_EQ(st.st_mode & 0777, 0700u);

	/* An existing store directory gets mode 0700 */
	ASSERT_EQ(chmod(store.c_str(), 0755), 0);
	ASSERT_EQ(trust_root_backend_init(), 0);
	ASSERT_EQ(stat(store.c_str(), &st), 0);
	EXPECT_EQ(st.st_mode & 0777, 0700u);

	trust_root_sw_set_path(_dir);
	EXPECT_EQ(rmdir(store.c_str()), 0);
}

/* A store directory that goes away after init is not a set of empty slots */
TEST_F(TrustRootSwTest, RemovedStoreIsNotEmpty)
{
	bool exists = true;
	ASSERT_EQ(trust_root_backend_exists(TRUST_ROOT_SLOT_OPERATOR_KEY, &exists), 0);
	EXPECT_FALSE(exists);

	ASSERT_EQ(rmdir(_dir), 0);

	EXPECT_EQ(trust_root_backend_exists(TRUST_ROOT_SLOT_OPERATOR_KEY, &exists), -ENODEV);
	EXPECT_FALSE(exists);

	uint8_t object[TRUST_ROOT_OBJECT_MAX_LEN];
	size_t len = sizeof(object);
	EXPECT_EQ(trust_root_backend_get_object(TRUST_ROOT_SLOT_RECOVERY_KEY, object, &len), -ENODEV);
	EXPECT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), -ENODEV);
	EXPECT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), -ENODEV);

	ASSERT_EQ(mkdir(_dir, 0700), 0);
}

TEST_F(TrustRootSwTest, StaleTemporaryFileDoesNotBlockAWrite)
{
	FILE *f = fopen(path("log_key.tmp").c_str(), "wb");
	ASSERT_NE(f, nullptr);
	ASSERT_EQ(fwrite("stale", 1, 5, f), 5u);
	fclose(f);

	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	EXPECT_EQ(file_size("log_key"), TRUST_ROOT_P384_SECRET_LEN);
	EXPECT_EQ(file_size("log_key.tmp"), -1);
}

TEST_F(TrustRootSwTest, SymlinkAtTemporaryNameIsNotFollowed)
{
	const std::string victim = path("victim");
	FILE *f = fopen(victim.c_str(), "wb");
	ASSERT_NE(f, nullptr);
	ASSERT_EQ(fwrite("keep", 1, 4, f), 4u);
	fclose(f);
	ASSERT_EQ(symlink(victim.c_str(), path("log_key.tmp").c_str()), 0);

	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	EXPECT_EQ(file_size("victim"), 4);
	EXPECT_EQ(file_size("log_key.tmp"), -1);

	struct stat st;
	ASSERT_EQ(lstat(path("log_key").c_str(), &st), 0);
	EXPECT_TRUE(S_ISREG(st.st_mode));
	EXPECT_EQ(st.st_size, TRUST_ROOT_P384_SECRET_LEN);

	EXPECT_EQ(unlink(victim.c_str()), 0);
}

TEST_F(TrustRootSwTest, InitRemovesAStaleTemporaryFile)
{
	FILE *f = fopen(path("identity_key.tmp").c_str(), "wb");
	ASSERT_NE(f, nullptr);
	ASSERT_EQ(fwrite("stale", 1, 5, f), 5u);
	fclose(f);

	ASSERT_EQ(trust_root_backend_init(), 0);
	EXPECT_EQ(file_size("identity_key.tmp"), -1);
}

TEST_F(TrustRootSwTest, WrongSlotKindOrUseIsRefused)
{
	uint8_t buffer[TRUST_ROOT_OBJECT_MAX_LEN] = {};
	size_t len = sizeof(buffer);
	trust_root_public_key_t key;

	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_IDENTITY_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_LOG_KEY, &key), 0);

	/* The object functions do not read or replace a private key */
	EXPECT_EQ(trust_root_backend_get_object(TRUST_ROOT_SLOT_LOG_KEY, buffer, &len), -EINVAL);
	EXPECT_EQ(trust_root_backend_put_object(TRUST_ROOT_SLOT_LOG_KEY, buffer, TRUST_ROOT_P384_SECRET_LEN), -EINVAL);
	EXPECT_EQ(file_size("log_key"), TRUST_ROOT_P384_SECRET_LEN);

	/* A public key slot gets no private key */
	EXPECT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_OPERATOR_KEY, TRUST_ROOT_KEY_P384), -EINVAL);
	EXPECT_EQ(trust_root_backend_export_public_key(TRUST_ROOT_SLOT_OPERATOR_KEY, &key), -EINVAL);

	/* A key has one use */
	len = sizeof(buffer);
	EXPECT_EQ(trust_root_backend_sign_hash(TRUST_ROOT_SLOT_LOG_KEY, buffer, TRUST_ROOT_SHA384_LEN, buffer, &len), -EINVAL);
	len = sizeof(buffer);
	EXPECT_EQ(trust_root_backend_key_agreement(TRUST_ROOT_SLOT_IDENTITY_KEY, &key, buffer, &len), -EINVAL);

	/* A digest has the length of SHA-384 */
	len = sizeof(buffer);
	EXPECT_EQ(trust_root_backend_sign_hash(TRUST_ROOT_SLOT_IDENTITY_KEY, buffer, 32, buffer, &len), -EINVAL);

	bool exists = true;
	EXPECT_EQ(trust_root_backend_exists(TRUST_ROOT_SLOT_COUNT, &exists), -EINVAL);
	EXPECT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_COUNT), -EINVAL);
}

TEST_F(TrustRootSwTest, DestroyRemovesTheFile)
{
	ASSERT_EQ(trust_root_backend_generate_key(TRUST_ROOT_SLOT_LOG_KEY, TRUST_ROOT_KEY_P384), 0);
	ASSERT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), 0);
	EXPECT_EQ(file_size("log_key"), -1);
	EXPECT_EQ(trust_root_backend_destroy_key(TRUST_ROOT_SLOT_LOG_KEY), 0);
}

TEST_F(TrustRootSwTest, RamStoreIsNotPersistent)
{
	trust_root_sw_set_path("");
	trust_root_info_t info;
	ASSERT_EQ(trust_root_backend_get_info(&info), 0);
	EXPECT_EQ(info.features, 0u);
	EXPECT_STREQ(info.backend, "sw");
	EXPECT_EQ(info.uid_len, TRUST_ROOT_UID_MAX_LEN);
	trust_root_sw_set_path(_dir);
}
