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
 * @file trust_root_backend.h
 *
 * Trust root backend contract. One backend links into a build as the CMake
 * target trust_root_backend and selects the hidden Kconfig symbol
 * TRUST_ROOT_BACKEND. Only the trust root library calls these functions.
 *
 * The backend holds the private keys and a small object store. The library
 * does all other work in software: ephemeral keys, signature verify, key
 * derivation, authorisation.
 *
 * The library guarantees for each call:
 *   - one call at a time, so a backend needs no lock
 *   - trust_root_backend_init() returned 0 before each other call
 *   - the slot is in range and has the kind and the use of the operation
 *   - pointers are not NULL
 *
 * A backend whose key store does not enforce the kind and the use of a slot
 * checks them again and returns -EINVAL.
 *
 * Return values: 0 or a negative errno.
 *   -ENODEV   the key store is not present or the transport failed
 *   -ENOENT   the slot is empty
 *   -ENOTSUP  the backend does not have the slot or the key type
 *   -ENOSPC   the output buffer is too small
 *   -EIO      each other failure
 */

#pragma once

#include "trust_root.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* Open the key store. Called again after a failure. */
int trust_root_backend_init(void);

int trust_root_backend_get_info(trust_root_info_t *info);

/*
 * *exists is false only when the backend proves that the slot is empty.
 * Each other failure is an error: the library keeps management locked then.
 */
int trust_root_backend_exists(trust_root_slot_t slot, bool *exists);

/*
 * Generate a persistent keypair. The private key is not exportable. The key
 * has the one use trust_root_slot_use() names. The slot is empty.
 */
int trust_root_backend_generate_key(trust_root_slot_t slot, trust_root_key_type_t type);

int trust_root_backend_export_public_key(trust_root_slot_t slot, trust_root_public_key_t *key);

/* Raw ECDH shared secret: the X coordinate. *secret_len holds the buffer size, then the length. */
int trust_root_backend_key_agreement(trust_root_slot_t slot, const trust_root_public_key_t *peer,
				     uint8_t *secret, size_t *secret_len);

/*
 * ECDSA over the digest as given, with no second hash. The signature is
 * r | s, TRUST_ROOT_P384_SIGNATURE_LEN bytes. *signature_len holds the buffer
 * size, then the length.
 */
int trust_root_backend_sign_hash(trust_root_slot_t slot, const uint8_t *digest, size_t digest_len,
				 uint8_t *signature, size_t *signature_len);

/* Store or replace a persistent object of up to TRUST_ROOT_OBJECT_MAX_LEN bytes in a public key slot */
int trust_root_backend_put_object(trust_root_slot_t slot, const uint8_t *data, size_t len);

/* *len holds the buffer size, then the length */
int trust_root_backend_get_object(trust_root_slot_t slot, uint8_t *data, size_t *len);

/*
 * Erase a slot of each kind. An empty slot returns 0. The documentation of a
 * backend states if the key material stays on its storage medium.
 */
int trust_root_backend_destroy_key(trust_root_slot_t slot);

#if defined(__cplusplus)
}
#endif
