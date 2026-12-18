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
 * @file trust_root.h
 *
 * Trust root: key custody for PX4. Consumer interface.
 *
 * A consumer addresses a key by a slot with a fixed purpose. The private key
 * of a slot stays in the backend: a consumer sees public keys and status
 * codes. The library checks the kind and the use of a slot, so each backend
 * sees valid requests only.
 *
 * Build states. Without a backend in the build no trust root code links and
 * CONFIG_TRUST_ROOT_BACKEND is not defined: a consumer puts its trust root
 * code under #if defined(CONFIG_TRUST_ROOT_BACKEND). With a backend:
 *
 *   -ENODEV  the backend is in the build and its key store is not present
 *   -ENOENT  the key store is present and the slot is empty
 *   0        the slot holds a key
 *
 * Each function returns 0 or a negative errno. -ENOTSUP: the backend does
 * not have the slot or the key type. -EINVAL: the slot has another kind or
 * use, or an argument is not valid. -EIO: the backend failed.
 *
 * Calls block. A hardware backend can need seconds for the first call and
 * hundreds of milliseconds for each later call: call from a task, not from a
 * work queue or an interrupt. The library serialises all calls, so two tasks
 * can call at the same time. The first call initialises the backend; a
 * failed initialisation is tried again on the next call.
 *
 * Symmetric keys are out of scope.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__cplusplus)
extern "C" {
#endif

#define TRUST_ROOT_UID_MAX_LEN		18
#define TRUST_ROOT_BACKEND_NAME_LEN	16
#define TRUST_ROOT_P384_PUBLIC_KEY_LEN	97	/* 0x04 | X | Y */
#define TRUST_ROOT_P384_SECRET_LEN	48
#define TRUST_ROOT_P384_SIGNATURE_LEN	96	/* r | s, big endian, as in RFC 9053 and PSA Crypto */
#define TRUST_ROOT_PUBLIC_KEY_MAX_LEN	TRUST_ROOT_P384_PUBLIC_KEY_LEN
#define TRUST_ROOT_SECRET_MAX_LEN	TRUST_ROOT_P384_SECRET_LEN
#define TRUST_ROOT_SIGNATURE_MAX_LEN	TRUST_ROOT_P384_SIGNATURE_LEN
#define TRUST_ROOT_SHA384_LEN		48
#define TRUST_ROOT_OBJECT_MAX_LEN	128

typedef enum {
	TRUST_ROOT_KEY_NONE = 0,
	TRUST_ROOT_KEY_P384 = 1,
} trust_root_key_type_t;

/* Slot values are fixed. A new slot gets the next value. */
typedef enum {
	TRUST_ROOT_SLOT_LOG_KEY = 0,		/* keypair, agree: recipient of wrapped log keys */
	TRUST_ROOT_SLOT_IDENTITY_KEY = 1,	/* keypair, sign: attestation key of the device */
	TRUST_ROOT_SLOT_RECOVERY_KEY = 2,	/* public key: second recipient of wrapped log keys */
	TRUST_ROOT_SLOT_OPERATOR_KEY = 3,	/* public key: authorises unwrap and management */
	TRUST_ROOT_SLOT_COUNT
} trust_root_slot_t;

typedef enum {
	TRUST_ROOT_SLOT_KIND_KEYPAIR,		/* generated in the backend, the private key stays there */
	TRUST_ROOT_SLOT_KIND_PUBLIC_KEY,	/* imported, stored as a backend object */
} trust_root_slot_kind_t;

/* A keypair has one use. FIPS-mode elements keep the two apart. */
typedef enum {
	TRUST_ROOT_USE_NONE,
	TRUST_ROOT_USE_SIGN,
	TRUST_ROOT_USE_AGREE,
} trust_root_use_t;

enum {
	TRUST_ROOT_FEATURE_HARDWARE	= 1u << 0,	/* private keys stay in key custody hardware */
	TRUST_ROOT_FEATURE_PERSISTENT	= 1u << 1,	/* slots survive a reboot */
};

typedef struct {
	char backend[TRUST_ROOT_BACKEND_NAME_LEN];
	uint32_t features;			/* TRUST_ROOT_FEATURE_* */
	uint32_t slots;				/* bit n: the backend has slot n */
	uint32_t variant;			/* backend specific, for example a part number */
	uint8_t uid_len;
	uint8_t uid[TRUST_ROOT_UID_MAX_LEN];	/* device identifier, zero padded */
} trust_root_info_t;

typedef struct {
	trust_root_key_type_t type;
	uint8_t len;
	uint8_t key[TRUST_ROOT_PUBLIC_KEY_MAX_LEN];
} trust_root_public_key_t;

/* Result of each selftest step: 0 passed, -ENOENT skipped on an empty slot, other values failed */
typedef struct {
	int info;
	int log_key_agree;	/* backend agreement equals a software agreement */
	int identity_key_sign;	/* backend signature verifies in software */
} trust_root_selftest_t;

const char *trust_root_slot_name(trust_root_slot_t slot);
int trust_root_slot_from_name(const char *name, trust_root_slot_t *slot);
trust_root_slot_kind_t trust_root_slot_kind(trust_root_slot_t slot);
trust_root_use_t trust_root_slot_use(trust_root_slot_t slot);
size_t trust_root_public_key_len(trust_root_key_type_t type);

/* Optional: the first call of each other function does the same */
int trust_root_init(void);

int trust_root_get_info(trust_root_info_t *info);

/* True when the backend has the slot. False also when the backend is not present. */
bool trust_root_slot_supported(trust_root_slot_t slot);

/* *exists is false only when the backend proves that the slot is empty */
int trust_root_exists(trust_root_slot_t slot, bool *exists);

/* Public key of a keypair slot or of a public key slot */
int trust_root_export_public_key(trust_root_slot_t slot, trust_root_public_key_t *key);

/* Software verify of an ECDSA signature, r | s. -EACCES: the signature does not verify. */
int trust_root_verify(const trust_root_public_key_t *key, const uint8_t *digest, size_t digest_len,
		      const uint8_t *signature, size_t signature_len);

/*
 * Conformance check of the backend against software. Changes no slot.
 * Returns 0 when no step failed.
 */
int trust_root_selftest(trust_root_selftest_t *result);

#if defined(__cplusplus)
}
#endif
