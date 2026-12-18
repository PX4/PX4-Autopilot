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
 * @file trust_root_sw.c
 *
 * Software trust root backend. A keypair slot holds the 48-byte P-384
 * private scalar, a public key slot holds its object. Storage is one file
 * for each slot in CONFIG_TRUST_ROOT_SW_PATH, or RAM when the path is empty.
 */

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/board_common.h>

#include <trust_root_backend.h>
#include <trust_root_crypto.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__PX4_NUTTX)
#include <sys/statfs.h>
#endif

#if defined(TRUST_ROOT_SW_TEST_HOOKS)
#include "trust_root_sw_test.h"
#endif

#if defined(__PX4_NUTTX)
_Static_assert(sizeof(CONFIG_TRUST_ROOT_SW_PATH) > 1, "CONFIG_TRUST_ROOT_SW_PATH: a NuttX build needs a key store directory");
#endif

#define RECORD_MAX_LEN	TRUST_ROOT_OBJECT_MAX_LEN
#define PATH_MAX_LEN	96

typedef struct {
	size_t len;		/* 0: empty */
	uint8_t data[RECORD_MAX_LEN];
} record_t;

static const char *_path = CONFIG_TRUST_ROOT_SW_PATH;
static record_t _ram[TRUST_ROOT_SLOT_COUNT];

#if defined(TRUST_ROOT_SW_TEST_HOOKS)
static int _fail_next;
static uint8_t _uid[TRUST_ROOT_UID_MAX_LEN];
static size_t _uid_len;

static int injected_failure(void)
{
	int err = _fail_next;
	_fail_next = 0;
	return err;
}
#else
static int injected_failure(void)
{
	return 0;
}
#endif

static bool use_files(void)
{
	return _path[0] != '\0';
}

static int slot_path(trust_root_slot_t slot, const char *suffix, char *out)
{
	int len = snprintf(out, PATH_MAX_LEN, "%s/%s%s", _path, trust_root_slot_name(slot), suffix);
	return (len > 0 && len < PATH_MAX_LEN) ? 0 : -EIO;
}

/*
 * 0 when path is a directory on a mounted file system. NuttX mkdir() makes
 * a RAM directory in the pseudo file system where no file system is
 * mounted, and statfs() reports PROC_SUPER_MAGIC for each pseudo inode.
 */
static int dir_on_storage(const char *path)
{
	struct stat st;

	if (stat(path, &st) != 0) {
		return (errno == ENOENT || errno == ENOTDIR) ? -ENODEV : -EIO;
	}

	if (!S_ISDIR(st.st_mode)) {
		return -ENODEV;
	}

#if defined(__PX4_NUTTX)
	struct statfs fs;

	if (statfs(path, &fs) != 0) {
		return -EIO;
	}

	if (fs.f_type == PROC_SUPER_MAGIC) {
		return -ENODEV;
	}

#endif
	return 0;
}

/* A slot file is absent: the slot is empty only when the store directory is present */
static int slot_file_absent(int empty)
{
	int ret = dir_on_storage(_path);
	return ret < 0 ? ret : empty;
}

static int slot_file_read(trust_root_slot_t slot, record_t *record)
{
	char path[PATH_MAX_LEN];
	int ret = slot_path(slot, "", path);

	if (ret < 0) {
		return ret;
	}

	int fd = open(path, O_RDONLY);

	if (fd < 0) {
		return errno == ENOENT ? slot_file_absent(-ENOENT) : -EIO;
	}

	/* One byte more than a record detects a file that is too long */
	uint8_t buffer[RECORD_MAX_LEN + 1];
	ssize_t n = read(fd, buffer, sizeof(buffer));

	if (close(fd) != 0) {
		n = -1;
	}

	if (n > 0 && n <= RECORD_MAX_LEN) {
		memcpy(record->data, buffer, n);
		record->len = n;

	} else {
		ret = -EIO;
	}

	tr_wipe(buffer, sizeof(buffer));
	return ret;
}

static int write_all(int fd, const uint8_t *data, size_t len)
{
	return (write(fd, data, len) == (ssize_t)len && fsync(fd) == 0) ? 0 : -EIO;
}

/*
 * Overwrite a file, then remove it. The overwrite is best effort: a flash
 * file system can keep the old blocks. Returns 0 or a negative errno.
 */
static int scrub_unlink(const char *path)
{
	int flags = O_WRONLY;
#if defined(O_NOFOLLOW)
	flags |= O_NOFOLLOW;
#endif
	int fd = open(path, flags);

	if (fd >= 0) {
		static const uint8_t zero[RECORD_MAX_LEN];
		(void)write_all(fd, zero, sizeof(zero));
		close(fd);
	}

	return unlink(path) == 0 ? 0 : -errno;
}

/* Make a rename in the store directory persistent */
static int sync_store_dir(void)
{
#if defined(__PX4_NUTTX)
	/* NuttX fsync() of a directory descriptor fails with EINVAL */
	return 0;
#else
	int fd = open(_path, O_RDONLY);

	if (fd < 0) {
		return -EIO;
	}

	int ret = fsync(fd) == 0 ? 0 : -EIO;

	if (close(fd) != 0) {
		ret = -EIO;
	}

	return ret;
#endif
}

/* Write a temporary file, then rename it: a reset during the write keeps the previous record */
static int slot_file_write(trust_root_slot_t slot, const uint8_t *data, size_t len)
{
	char path[PATH_MAX_LEN];
	char temporary[PATH_MAX_LEN];
	int ret = slot_path(slot, "", path);

	if (ret == 0) {
		ret = slot_path(slot, ".tmp", temporary);
	}

	if (ret < 0) {
		return ret;
	}

	/* The library lock serialises writers, so a fixed name is safe. A stale file is left by a reset. */
	ret = scrub_unlink(temporary);

	if (ret < 0 && ret != -ENOENT) {
		return -EIO;
	}

	int flags = O_WRONLY | O_CREAT | O_EXCL;
#if defined(O_NOFOLLOW)
	flags |= O_NOFOLLOW;
#endif
	int fd = open(temporary, flags, 0600);

	if (fd < 0) {
		return errno == ENOENT ? slot_file_absent(-EIO) : -EIO;
	}

	ret = write_all(fd, data, len);

	if (close(fd) != 0) {
		ret = -EIO;
	}

	if (ret == 0 && rename(temporary, path) != 0) {
		ret = -EIO;
	}

	if (ret < 0) {
		scrub_unlink(temporary);
		return ret;
	}

	return sync_store_dir();
}

static int slot_file_erase(trust_root_slot_t slot)
{
	char path[PATH_MAX_LEN];
	int ret = slot_path(slot, "", path);

	if (ret == 0) {
		ret = scrub_unlink(path);

		if (ret < 0) {
			ret = ret == -ENOENT ? slot_file_absent(0) : -EIO;
		}
	}

	return ret;
}

/* A reset during a write leaves a temporary file that can hold a private key */
static void remove_stale_temporaries(void)
{
	char temporary[PATH_MAX_LEN];

	for (int slot = 0; slot < TRUST_ROOT_SLOT_COUNT; slot++) {
		if (slot_path((trust_root_slot_t)slot, ".tmp", temporary) == 0) {
			scrub_unlink(temporary);
		}
	}
}

/* False only when the file does not exist in a present store directory */
static int slot_file_exists(trust_root_slot_t slot, bool *exists)
{
	char path[PATH_MAX_LEN];
	struct stat st;
	int ret = slot_path(slot, "", path);

	if (ret < 0) {
		return ret;
	}

	*exists = false;

	if (stat(path, &st) == 0) {
		*exists = true;
		return 0;
	}

	return errno == ENOENT ? slot_file_absent(0) : -EIO;
}

/*
 * Make the last component of the store path. The parent must be a directory
 * on storage: a store on a file system that is not mounted is not present.
 */
static int store_dir_open(void)
{
	char parent[PATH_MAX_LEN];
	size_t len = strlen(_path);

	if (len >= sizeof(parent)) {
		return -EIO;
	}

	memcpy(parent, _path, len + 1);

	while (len > 1 && parent[len - 1] == '/') {
		parent[--len] = '\0';
	}

	char *slash = strrchr(parent, '/');

	if (slash == NULL) {
		strcpy(parent, ".");

	} else if (slash == parent) {
		parent[1] = '\0';

	} else {
		*slash = '\0';
	}

	int ret = dir_on_storage(parent);

	if (ret < 0) {
		return ret;
	}

	if (mkdir(_path, 0700) != 0 && errno != EEXIST) {
		return -ENODEV;
	}

	ret = dir_on_storage(_path);

#if !defined(__PX4_NUTTX)

	if (ret == 0 && chmod(_path, 0700) != 0) {
		ret = -EIO;
	}

#endif

	if (ret == 0) {
		remove_stale_temporaries();
	}

	return ret;
}

static int store_read(trust_root_slot_t slot, record_t *record)
{
	if (use_files()) {
		return slot_file_read(slot, record);
	}

	if (_ram[slot].len == 0) {
		return -ENOENT;
	}

	*record = _ram[slot];
	return 0;
}

static int store_write(trust_root_slot_t slot, const uint8_t *data, size_t len)
{
	if (use_files()) {
		return slot_file_write(slot, data, len);
	}

	memcpy(_ram[slot].data, data, len);
	_ram[slot].len = len;
	return 0;
}

static int store_erase(trust_root_slot_t slot)
{
	if (use_files()) {
		return slot_file_erase(slot);
	}

	tr_wipe(&_ram[slot], sizeof(_ram[slot]));
	return 0;
}

static int store_exists(trust_root_slot_t slot, bool *exists)
{
	if (use_files()) {
		return slot_file_exists(slot, exists);
	}

	*exists = _ram[slot].len > 0;
	return 0;
}

/* The files give no protection of the kind and the use of a slot, so the backend checks them */
static int check_keypair(trust_root_slot_t slot, trust_root_use_t use)
{
	if ((unsigned)slot >= TRUST_ROOT_SLOT_COUNT || trust_root_slot_kind(slot) != TRUST_ROOT_SLOT_KIND_KEYPAIR) {
		return -EINVAL;
	}

	return (use == TRUST_ROOT_USE_NONE || trust_root_slot_use(slot) == use) ? 0 : -EINVAL;
}

static int check_public_key(trust_root_slot_t slot)
{
	return ((unsigned)slot < TRUST_ROOT_SLOT_COUNT
		&& trust_root_slot_kind(slot) == TRUST_ROOT_SLOT_KIND_PUBLIC_KEY) ? 0 : -EINVAL;
}

static int check_slot(trust_root_slot_t slot)
{
	return (unsigned)slot < TRUST_ROOT_SLOT_COUNT ? 0 : -EINVAL;
}

/* The private scalar of a keypair slot */
static int load_scalar(trust_root_slot_t slot, uint8_t *scalar)
{
	record_t record;
	int ret = store_read(slot, &record);

	if (ret == 0 && record.len != TRUST_ROOT_P384_SECRET_LEN) {
		ret = -EIO;
	}

	if (ret == 0) {
		memcpy(scalar, record.data, TRUST_ROOT_P384_SECRET_LEN);
	}

	tr_wipe(&record, sizeof(record));
	return ret;
}

int trust_root_backend_init(void)
{
	int ret = injected_failure();

	if (ret == 0) {
		ret = tr_crypto_init();
	}

	if (ret == 0 && use_files()) {
		ret = store_dir_open();
	}

	return ret;
}

static void device_uid(trust_root_info_t *info)
{
#if defined(TRUST_ROOT_SW_TEST_HOOKS)

	if (_uid_len > 0) {
		memcpy(info->uid, _uid, _uid_len);
		info->uid_len = _uid_len;
		return;
	}

#endif
	px4_guid_t guid;
	board_get_px4_guid(guid);
	memcpy(info->uid, guid, sizeof(guid));
	info->uid_len = sizeof(guid);
}

int trust_root_backend_get_info(trust_root_info_t *info)
{
	int ret = injected_failure();

	if (ret < 0) {
		return ret;
	}

	memset(info, 0, sizeof(*info));
	strncpy(info->backend, "sw", sizeof(info->backend) - 1);
	info->features = use_files() ? TRUST_ROOT_FEATURE_PERSISTENT : 0;
	info->slots = (1u << TRUST_ROOT_SLOT_COUNT) - 1;
	info->variant = 0;
	device_uid(info);
	return 0;
}

int trust_root_backend_exists(trust_root_slot_t slot, bool *exists)
{
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_slot(slot);
	}

	return ret < 0 ? ret : store_exists(slot, exists);
}

int trust_root_backend_generate_key(trust_root_slot_t slot, trust_root_key_type_t type)
{
	int ret = injected_failure();

	if (ret < 0) {
		return ret;
	}

	if (type != TRUST_ROOT_KEY_P384) {
		return -ENOTSUP;
	}

	ret = check_keypair(slot, TRUST_ROOT_USE_NONE);

	if (ret < 0) {
		return ret;
	}

	uint8_t scalar[TRUST_ROOT_P384_SECRET_LEN];
	trust_root_public_key_t public_key;
	ret = tr_p384_keygen(scalar, &public_key);

	if (ret == 0) {
		ret = store_write(slot, scalar, sizeof(scalar));
	}

	tr_wipe(scalar, sizeof(scalar));
	return ret;
}

int trust_root_backend_export_public_key(trust_root_slot_t slot, trust_root_public_key_t *key)
{
	uint8_t scalar[TRUST_ROOT_P384_SECRET_LEN];
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_keypair(slot, TRUST_ROOT_USE_NONE);
	}

	if (ret == 0) {
		ret = load_scalar(slot, scalar);
	}

	if (ret == 0) {
		ret = tr_p384_public_key(scalar, key);
	}

	tr_wipe(scalar, sizeof(scalar));
	return ret;
}

int trust_root_backend_key_agreement(trust_root_slot_t slot, const trust_root_public_key_t *peer,
				     uint8_t *secret, size_t *secret_len)
{
	uint8_t scalar[TRUST_ROOT_P384_SECRET_LEN];
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_keypair(slot, TRUST_ROOT_USE_AGREE);
	}

	if (ret == 0 && *secret_len < TRUST_ROOT_P384_SECRET_LEN) {
		ret = -ENOSPC;
	}

	if (ret == 0) {
		ret = load_scalar(slot, scalar);
	}

	if (ret == 0) {
		ret = tr_p384_ecdh(scalar, peer, secret);
	}

	if (ret == 0) {
		*secret_len = TRUST_ROOT_P384_SECRET_LEN;
	}

	tr_wipe(scalar, sizeof(scalar));
	return ret;
}

int trust_root_backend_sign_hash(trust_root_slot_t slot, const uint8_t *digest, size_t digest_len,
				 uint8_t *signature, size_t *signature_len)
{
	uint8_t scalar[TRUST_ROOT_P384_SECRET_LEN];
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_keypair(slot, TRUST_ROOT_USE_SIGN);
	}

	if (ret == 0 && digest_len != TRUST_ROOT_SHA384_LEN) {
		ret = -EINVAL;
	}

	if (ret == 0) {
		ret = load_scalar(slot, scalar);
	}

	if (ret == 0) {
		ret = tr_ecdsa_sign(scalar, digest, digest_len, signature, signature_len);
	}

	tr_wipe(scalar, sizeof(scalar));
	return ret;
}

int trust_root_backend_put_object(trust_root_slot_t slot, const uint8_t *data, size_t len)
{
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_public_key(slot);
	}

	if (ret == 0 && (len == 0 || len > RECORD_MAX_LEN)) {
		ret = -EINVAL;
	}

	return ret < 0 ? ret : store_write(slot, data, len);
}

int trust_root_backend_get_object(trust_root_slot_t slot, uint8_t *data, size_t *len)
{
	record_t record;
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_public_key(slot);
	}

	if (ret == 0) {
		ret = store_read(slot, &record);
	}

	if (ret == 0 && record.len > *len) {
		ret = -ENOSPC;
	}

	if (ret == 0) {
		memcpy(data, record.data, record.len);
		*len = record.len;
	}

	return ret;
}

int trust_root_backend_destroy_key(trust_root_slot_t slot)
{
	int ret = injected_failure();

	if (ret == 0) {
		ret = check_slot(slot);
	}

	return ret < 0 ? ret : store_erase(slot);
}

#if defined(TRUST_ROOT_SW_TEST_HOOKS)
void trust_root_sw_reset(void)
{
	for (int slot = 0; slot < TRUST_ROOT_SLOT_COUNT; slot++) {
		store_erase((trust_root_slot_t)slot);
	}

	_fail_next = 0;
}

int trust_root_sw_set_private_key(trust_root_slot_t slot, const uint8_t *scalar)
{
	trust_root_public_key_t key;

	if ((unsigned)slot >= TRUST_ROOT_SLOT_COUNT || trust_root_slot_kind(slot) != TRUST_ROOT_SLOT_KIND_KEYPAIR) {
		return -EINVAL;
	}

	int ret = tr_p384_public_key(scalar, &key);
	return ret < 0 ? ret : store_write(slot, scalar, TRUST_ROOT_P384_SECRET_LEN);
}

void trust_root_sw_fail_next(int err)
{
	_fail_next = err;
}

void trust_root_sw_set_path(const char *path)
{
	_path = path != NULL ? path : CONFIG_TRUST_ROOT_SW_PATH;
}

void trust_root_sw_set_uid(const uint8_t *uid, size_t len)
{
	_uid_len = (uid != NULL && len <= sizeof(_uid)) ? len : 0;

	if (_uid_len > 0) {
		memcpy(_uid, uid, _uid_len);
	}
}
#endif
