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

#include <px4_platform_common/px4_config.h>

#include "trust_root.h"
#include "trust_root_backend.h"
#include "trust_root_crypto.h"
#include "trust_root_internal.h"

#include <errno.h>
#include <pthread.h>
#include <string.h>

#include <px4_random.h>

#if defined(__PX4_NUTTX) && !defined(CONFIG_DEV_RANDOM)
#  error "trust_root needs CONFIG_DEV_RANDOM: px4_get_secure_random() reads the hardware RNG"
#endif

static const struct {
	const char *name;
	trust_root_slot_kind_t kind;
	trust_root_use_t use;
} slot_table[TRUST_ROOT_SLOT_COUNT] = {
	[TRUST_ROOT_SLOT_LOG_KEY]	= {"log_key",		TRUST_ROOT_SLOT_KIND_KEYPAIR,		TRUST_ROOT_USE_AGREE},
	[TRUST_ROOT_SLOT_IDENTITY_KEY]	= {"identity_key",	TRUST_ROOT_SLOT_KIND_KEYPAIR,		TRUST_ROOT_USE_SIGN},
	[TRUST_ROOT_SLOT_RECOVERY_KEY]	= {"recovery_key",	TRUST_ROOT_SLOT_KIND_PUBLIC_KEY,	TRUST_ROOT_USE_NONE},
	[TRUST_ROOT_SLOT_OPERATOR_KEY]	= {"operator_key",	TRUST_ROOT_SLOT_KIND_PUBLIC_KEY,	TRUST_ROOT_USE_NONE},
};

static pthread_mutex_t _lock = PTHREAD_MUTEX_INITIALIZER;
static bool _ready;
static trust_root_info_t _info;

static bool slot_in_range(trust_root_slot_t slot)
{
	return (unsigned)slot < TRUST_ROOT_SLOT_COUNT;
}

const char *trust_root_slot_name(trust_root_slot_t slot)
{
	return slot_in_range(slot) ? slot_table[slot].name : "invalid";
}

int trust_root_slot_from_name(const char *name, trust_root_slot_t *slot)
{
	if (name == NULL || slot == NULL) {
		return -EINVAL;
	}

	for (int i = 0; i < TRUST_ROOT_SLOT_COUNT; i++) {
		if (strcmp(name, slot_table[i].name) == 0) {
			*slot = (trust_root_slot_t)i;
			return 0;
		}
	}

	return -EINVAL;
}

/* An invalid slot reads as a public key slot: it permits no private key operation */
trust_root_slot_kind_t trust_root_slot_kind(trust_root_slot_t slot)
{
	return slot_in_range(slot) ? slot_table[slot].kind : TRUST_ROOT_SLOT_KIND_PUBLIC_KEY;
}

trust_root_use_t trust_root_slot_use(trust_root_slot_t slot)
{
	return slot_in_range(slot) ? slot_table[slot].use : TRUST_ROOT_USE_NONE;
}

size_t trust_root_public_key_len(trust_root_key_type_t type)
{
	return type == TRUST_ROOT_KEY_P384 ? TRUST_ROOT_P384_PUBLIC_KEY_LEN : 0;
}

void tr_lock(void)
{
	pthread_mutex_lock(&_lock);
}

void tr_unlock(void)
{
	pthread_mutex_unlock(&_lock);
}

/* A random source that gives no data keeps the trust root not ready */
static int random_source_check(void)
{
	uint8_t probe[16];
	int ret = px4_get_secure_random(probe, sizeof(probe)) == sizeof(probe) ? 0 : -EIO;
	tr_wipe(probe, sizeof(probe));
	return ret;
}

int tr_init_locked(void)
{
	if (_ready) {
		return 0;
	}

	int ret = tr_crypto_init();

	if (ret == 0) {
		ret = random_source_check();
	}

	if (ret == 0) {
		ret = trust_root_backend_init();
	}

	if (ret == 0) {
		ret = trust_root_backend_get_info(&_info);
	}

	if (ret == 0 && _info.uid_len > TRUST_ROOT_UID_MAX_LEN) {
		ret = -EIO;
	}

	_ready = ret == 0;
	return ret;
}

void tr_uid_locked(uint8_t *uid)
{
	memset(uid, 0, TRUST_ROOT_UID_MAX_LEN);
	memcpy(uid, _info.uid, _info.uid_len);
}

int tr_slot_check_locked(trust_root_slot_t slot)
{
	return (_info.slots & (1u << slot)) ? 0 : -ENOTSUP;
}

int tr_backend_present_locked(trust_root_slot_t slot, bool *present)
{
	*present = false;
	return tr_slot_check_locked(slot) == 0 ? trust_root_backend_exists(slot, present) : 0;
}

/* A public key slot holds the 97-byte point as a backend object */
static int read_public_key_object(trust_root_slot_t slot, trust_root_public_key_t *key)
{
	uint8_t object[TRUST_ROOT_OBJECT_MAX_LEN];
	size_t len = sizeof(object);
	int ret = trust_root_backend_get_object(slot, object, &len);

	if (ret < 0) {
		return ret;
	}

	if (len != TRUST_ROOT_P384_PUBLIC_KEY_LEN) {
		return -EIO;
	}

	key->type = TRUST_ROOT_KEY_P384;
	key->len = TRUST_ROOT_P384_PUBLIC_KEY_LEN;
	memcpy(key->key, object, len);
	return 0;
}

int tr_backend_public_key_locked(trust_root_slot_t slot, trust_root_public_key_t *key)
{
	int ret = tr_slot_check_locked(slot);

	if (ret < 0) {
		return ret;
	}

	if (slot_table[slot].kind == TRUST_ROOT_SLOT_KIND_PUBLIC_KEY) {
		return read_public_key_object(slot, key);
	}

	ret = trust_root_backend_export_public_key(slot, key);

	if (ret == 0 && (key->type != TRUST_ROOT_KEY_P384 || key->len != TRUST_ROOT_P384_PUBLIC_KEY_LEN)) {
		ret = -EIO;
	}

	return ret;
}

int trust_root_init(void)
{
	tr_lock();
	int ret = tr_init_locked();
	tr_unlock();
	return ret;
}

int trust_root_get_info(trust_root_info_t *info)
{
	if (info == NULL) {
		return -EINVAL;
	}

	tr_lock();
	int ret = tr_init_locked();

	if (ret == 0) {
		*info = _info;
	}

	tr_unlock();
	return ret;
}

bool trust_root_slot_supported(trust_root_slot_t slot)
{
	if (!slot_in_range(slot)) {
		return false;
	}

	tr_lock();
	bool supported = tr_init_locked() == 0 && tr_slot_check_locked(slot) == 0;
	tr_unlock();
	return supported;
}

int trust_root_exists(trust_root_slot_t slot, bool *exists)
{
	if (!slot_in_range(slot) || exists == NULL) {
		return -EINVAL;
	}

	tr_lock();
	int ret = tr_init_locked();

	if (ret == 0) {
		ret = tr_slot_check_locked(slot);
	}

	if (ret == 0) {
		ret = trust_root_backend_exists(slot, exists);
	}

	tr_unlock();
	return ret;
}

int trust_root_export_public_key(trust_root_slot_t slot, trust_root_public_key_t *key)
{
	if (!slot_in_range(slot) || key == NULL) {
		return -EINVAL;
	}

	tr_lock();
	int ret = tr_init_locked();

	if (ret == 0) {
		ret = tr_backend_public_key_locked(slot, key);
	}

	tr_unlock();
	return ret;
}

int trust_root_verify(const trust_root_public_key_t *key, const uint8_t *digest, size_t digest_len,
		      const uint8_t *signature, size_t signature_len)
{
	if (key == NULL || digest == NULL || signature == NULL || digest_len != TRUST_ROOT_SHA384_LEN) {
		return -EINVAL;
	}

	/* Software only, so no backend init. The lock covers the libtomcrypt registration. */
	tr_lock();
	int ret = tr_ecdsa_verify(key, digest, digest_len, signature, signature_len);
	tr_unlock();
	return ret;
}

static int selftest_info(void)
{
	trust_root_info_t info;
	int ret = trust_root_backend_get_info(&info);

	if (ret == 0 && (info.uid_len == 0 || info.uid_len > TRUST_ROOT_UID_MAX_LEN)) {
		ret = -EIO;
	}

	return ret;
}

/* The backend agreement of the log key equals the software agreement with its public key */
static int selftest_log_key_agree(void)
{
	trust_root_public_key_t log_key;
	trust_root_public_key_t ephemeral_public;
	uint8_t ephemeral[TRUST_ROOT_P384_SECRET_LEN];
	uint8_t expected[TRUST_ROOT_P384_SECRET_LEN];
	uint8_t secret[TRUST_ROOT_SECRET_MAX_LEN];
	size_t secret_len = sizeof(secret);

	int ret = tr_backend_public_key_locked(TRUST_ROOT_SLOT_LOG_KEY, &log_key);

	if (ret == 0) {
		ret = tr_p384_keygen(ephemeral, &ephemeral_public);
	}

	if (ret == 0) {
		ret = trust_root_backend_key_agreement(TRUST_ROOT_SLOT_LOG_KEY, &ephemeral_public, secret, &secret_len);
	}

	if (ret == 0) {
		ret = tr_p384_ecdh(ephemeral, &log_key, expected);
	}

	if (ret == 0 && (secret_len != sizeof(expected) || tr_compare(secret, expected, sizeof(expected)) != 0)) {
		ret = -EIO;
	}

	tr_wipe(ephemeral, sizeof(ephemeral));
	tr_wipe(expected, sizeof(expected));
	tr_wipe(secret, sizeof(secret));
	return ret;
}

/* A backend signature verifies in software and fails for another digest */
static int selftest_identity_key_sign(void)
{
	trust_root_public_key_t identity_key;
	uint8_t digest[TRUST_ROOT_SHA384_LEN];
	uint8_t signature[TRUST_ROOT_SIGNATURE_MAX_LEN];
	size_t signature_len = sizeof(signature);

	int ret = tr_backend_public_key_locked(TRUST_ROOT_SLOT_IDENTITY_KEY, &identity_key);

	if (ret == 0 && px4_get_secure_random(digest, sizeof(digest)) != sizeof(digest)) {
		ret = -EIO;
	}

	if (ret == 0) {
		ret = trust_root_backend_sign_hash(TRUST_ROOT_SLOT_IDENTITY_KEY, digest, sizeof(digest), signature, &signature_len);
	}

	if (ret == 0) {
		ret = tr_ecdsa_verify(&identity_key, digest, sizeof(digest), signature, signature_len);
	}

	if (ret == 0) {
		digest[0] ^= 0x01;
		ret = tr_ecdsa_verify(&identity_key, digest, sizeof(digest), signature, signature_len) == -EACCES ? 0 : -EIO;
	}

	return ret;
}

/* A slot that the backend does not have is skipped like an empty slot */
static int selftest_skip_unsupported(int ret)
{
	return ret == -ENOTSUP ? -ENOENT : ret;
}

static bool selftest_failed(int ret)
{
	return ret < 0 && ret != -ENOENT;
}

int trust_root_selftest(trust_root_selftest_t *result)
{
	if (result == NULL) {
		return -EINVAL;
	}

	tr_lock();
	int ret = tr_init_locked();

	if (ret == 0) {
		result->info = selftest_info();
		result->log_key_agree = selftest_skip_unsupported(selftest_log_key_agree());
		result->identity_key_sign = selftest_skip_unsupported(selftest_identity_key_sign());

	} else {
		result->info = ret;
		result->log_key_agree = ret;
		result->identity_key_sign = ret;
	}

	tr_unlock();

	if (ret < 0) {
		return ret;
	}

	return (selftest_failed(result->info) || selftest_failed(result->log_key_agree) ||
		selftest_failed(result->identity_key_sign)) ? -EIO : 0;
}
