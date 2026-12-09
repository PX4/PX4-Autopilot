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

#include "trust_root_crypto.h"

#include <errno.h>
#include <string.h>

#include <monocypher.h>
#include <tomcrypt.h>

extern void libtomcrypt_init(void);

static int _prng_index = -1;
static const ltc_ecc_curve *_p384;

int tr_crypto_init(void)
{
	if (_p384 != NULL) {
		return 0;
	}

	/* The tables in libtomcrypt_wrappers.c are fixed: register_hash() would write past them */
	libtomcrypt_init();
	_prng_index = find_prng("sprng");

	const ltc_ecc_curve *curve = NULL;

	if (find_hash("sha384") < 0 || _prng_index < 0 || ecc_find_curve("SECP384R1", &curve) != CRYPT_OK) {
		return -ENOTSUP;
	}

	_p384 = curve;
	return 0;
}

void tr_wipe(void *data, size_t len)
{
	crypto_wipe(data, len);
}

int tr_compare(const uint8_t *a, const uint8_t *b, size_t len)
{
	uint8_t diff = 0;

	for (size_t i = 0; i < len; i++) {
		diff |= a[i] ^ b[i];
	}

	return diff == 0 ? 0 : -1;
}

int tr_sha384(const uint8_t *data, size_t len, uint8_t *digest)
{
	const tr_span_t part = {data, len};
	return tr_sha384_parts(&part, 1, digest);
}

int tr_sha384_parts(const tr_span_t *parts, size_t count, uint8_t *digest)
{
	hash_state md;
	int err = sha384_init(&md);

	for (size_t i = 0; err == CRYPT_OK && i < count; i++) {
		if (parts[i].len > 0) {
			err = sha512_process(&md, parts[i].data, parts[i].len);
		}
	}

	if (err == CRYPT_OK) {
		err = sha384_done(&md, digest);
	}

	tr_wipe(&md, sizeof(md));
	return err == CRYPT_OK ? 0 : -EIO;
}

/* On success the caller frees the key with ecc_free() */
static int load_public_key(const trust_root_public_key_t *in, ecc_key *key)
{
	if (in->type != TRUST_ROOT_KEY_P384 || in->len != TRUST_ROOT_P384_PUBLIC_KEY_LEN || in->key[0] != 0x04) {
		return -EINVAL;
	}

	int ret = tr_crypto_init();

	if (ret < 0) {
		return ret;
	}

	/* Both calls free the key on failure. ecc_set_key() checks that the point is on the curve. */
	if (ecc_set_curve(_p384, key) != CRYPT_OK) {
		return -ENOMEM;
	}

	return ecc_set_key(in->key, in->len, PK_PUBLIC, key) == CRYPT_OK ? 0 : -EINVAL;
}

/* On success the caller frees the key with ecc_free() */
static int load_private_key(const uint8_t *scalar, ecc_key *key)
{
	int ret = tr_crypto_init();

	if (ret < 0) {
		return ret;
	}

	if (ecc_set_curve(_p384, key) != CRYPT_OK) {
		return -ENOMEM;
	}

	return ecc_set_key(scalar, TRUST_ROOT_P384_SECRET_LEN, PK_PRIVATE, key) == CRYPT_OK ? 0 : -EINVAL;
}

static int export_public_key(const ecc_key *key, trust_root_public_key_t *out)
{
	unsigned long len = sizeof(out->key);

	if (ecc_get_key(out->key, &len, PK_PUBLIC, key) != CRYPT_OK || len != TRUST_ROOT_P384_PUBLIC_KEY_LEN) {
		return -EIO;
	}

	out->type = TRUST_ROOT_KEY_P384;
	out->len = TRUST_ROOT_P384_PUBLIC_KEY_LEN;
	return 0;
}

int tr_p384_validate(const trust_root_public_key_t *key)
{
	ecc_key k;
	int ret = load_public_key(key, &k);

	if (ret == 0) {
		ecc_free(&k);
	}

	return ret;
}

int tr_p384_keygen(uint8_t *private_key, trust_root_public_key_t *public_key)
{
	int ret = tr_crypto_init();

	if (ret < 0) {
		return ret;
	}

	ecc_key k;

	if (ecc_make_key_ex(NULL, _prng_index, &k, _p384) != CRYPT_OK) {
		return -EIO;
	}

	unsigned long len = TRUST_ROOT_P384_SECRET_LEN;

	if (ecc_get_key(private_key, &len, PK_PRIVATE, &k) != CRYPT_OK || len != TRUST_ROOT_P384_SECRET_LEN) {
		ret = -EIO;
	}

	if (ret == 0) {
		ret = export_public_key(&k, public_key);
	}

	ecc_free(&k);

	if (ret < 0) {
		tr_wipe(private_key, TRUST_ROOT_P384_SECRET_LEN);
	}

	return ret;
}

int tr_p384_public_key(const uint8_t *private_key, trust_root_public_key_t *public_key)
{
	ecc_key k;
	int ret = load_private_key(private_key, &k);

	if (ret == 0) {
		ret = export_public_key(&k, public_key);
		ecc_free(&k);
	}

	return ret;
}

int tr_p384_ecdh(const uint8_t *private_key, const trust_root_public_key_t *peer, uint8_t *secret)
{
	ecc_key peer_key;
	int ret = load_public_key(peer, &peer_key);

	if (ret < 0) {
		return ret;
	}

	ecc_key k;
	ret = load_private_key(private_key, &k);

	if (ret == 0) {
		unsigned long len = TRUST_ROOT_P384_SECRET_LEN;

		if (ecc_shared_secret(&k, &peer_key, secret, &len) != CRYPT_OK || len != TRUST_ROOT_P384_SECRET_LEN) {
			tr_wipe(secret, TRUST_ROOT_P384_SECRET_LEN);
			ret = -EIO;
		}

		ecc_free(&k);
	}

	ecc_free(&peer_key);
	return ret;
}

int tr_ecdsa_sign(const uint8_t *private_key, const uint8_t *digest, size_t digest_len,
		  uint8_t *signature, size_t *signature_len)
{
	if (*signature_len < TRUST_ROOT_P384_SIGNATURE_LEN) {
		return -ENOSPC;
	}

	ecc_key k;
	int ret = load_private_key(private_key, &k);

	if (ret < 0) {
		return ret;
	}

	unsigned long len = *signature_len;
	int err = ecc_sign_hash_rfc7518(digest, digest_len, signature, &len, NULL, _prng_index, &k);
	ecc_free(&k);

	if (err == CRYPT_BUFFER_OVERFLOW) {
		return -ENOSPC;
	}

	if (err != CRYPT_OK) {
		return -EIO;
	}

	*signature_len = len;
	return 0;
}

int tr_ecdsa_verify(const trust_root_public_key_t *key, const uint8_t *digest, size_t digest_len,
		    const uint8_t *signature, size_t signature_len)
{
	ecc_key k;
	int ret = load_public_key(key, &k);

	if (ret < 0) {
		return ret;
	}

	/* A malformed signature does not verify */
	int stat = 0;
	int err = ecc_verify_hash_rfc7518(signature, signature_len, digest, digest_len, &stat, &k);
	ecc_free(&k);

	return (err == CRYPT_OK && stat == 1) ? 0 : -EACCES;
}
