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
 * @file trust_root_crypto.h
 *
 * Software cryptography of the trust root library. Not a consumer interface.
 *
 * Each function returns 0 or a negative errno. Random numbers come from
 * px4_get_secure_random(). The caller wipes the secrets it passes in.
 */

#pragma once

#include "trust_root.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
	const uint8_t *data;
	size_t len;
} tr_span_t;

/* Register the libtomcrypt math, hash and PRNG descriptors. Idempotent, not thread-safe. */
int tr_crypto_init(void);

int tr_sha384(const uint8_t *data, size_t len, uint8_t *digest);

/* SHA-384 over the concatenation of the parts */
int tr_sha384_parts(const tr_span_t *parts, size_t count, uint8_t *digest);

/* -EINVAL: the key is not an uncompressed P-384 point on the curve */
int tr_p384_validate(const trust_root_public_key_t *key);

int tr_p384_keygen(uint8_t *private_key, trust_root_public_key_t *public_key);
int tr_p384_public_key(const uint8_t *private_key, trust_root_public_key_t *public_key);

/* X coordinate of private_key * peer */
int tr_p384_ecdh(const uint8_t *private_key, const trust_root_public_key_t *peer, uint8_t *secret);

/* ECDSA over the digest as given: r | s. *signature_len holds the buffer size, then the length. */
int tr_ecdsa_sign(const uint8_t *private_key, const uint8_t *digest, size_t digest_len,
		  uint8_t *signature, size_t *signature_len);

/* -EINVAL: the key is not valid. -EACCES: the signature does not verify. */
int tr_ecdsa_verify(const trust_root_public_key_t *key, const uint8_t *digest, size_t digest_len,
		    const uint8_t *signature, size_t signature_len);

void tr_wipe(void *data, size_t len);

/* 0 when equal, in constant time */
int tr_compare(const uint8_t *a, const uint8_t *b, size_t len);

#if defined(__cplusplus)
}
#endif
