/****************************************************************************
 *
 *   Copyright (c) 2020 Technology Innovation Institute. All rights reserved.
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
 * @file crypto.c
 *
 * Wrapper for the monocypher crypto
 *
 */

#include <inttypes.h>
#include <stdbool.h>

#include <lib/crypto/libtomcrypt/src/headers/tomcrypt.h>
#include <lib/crypto/monocypher/src/optional/monocypher-ed25519.h>
#include <lib/crypto/crypto_utils/secure_heap.h>
#include <px4_platform_common/crypto_backend.h>
#include <px4_random.h>
#include <tomcrypt.h>

extern void libtomcrypt_init(void);

/* room for 16 keys */
#define KEY_CACHE_LEN 16

#ifndef SECMEM_ALLOC
#define SECMEM_ALLOC XMALLOC
#endif

#ifndef SECMEM_FREE
#define SECMEM_FREE XFREE
#endif

#define SHA256_HASHLEN 32
#define OAEP_MAX_RSA_MODLEN 256 /* RSA2048 */
#define OAEP_MAX_MSGLEN (OAEP_MAX_RSA_MODLEN - 2 * SHA256_HASHLEN - 2)

#define RSA_SIG_MIN_MODLEN 256 /* RSA2048 */
#define RSA_SIG_MIN_EXPONENT 65537

/*
 * For now, this is just a dummy up/down counter for tracking open/close calls
 */
static int crypto_open_count = 0;

/*
 * Status of libtomcrypt initialization. This is a large library, which
 * is initialized & pulled in by linker only when it is actually used
 */
static bool tomcrypt_initialized = false;

typedef struct {
	size_t key_size;
	uint8_t *key;
} volatile_key_t;

static volatile_key_t key_cache[KEY_CACHE_LEN];

/*
 * A nonce is used for one authenticated message, or for one stream. The
 * two modes derive their key stream from the same nonce, so they never share
 * one. crypto_renew_nonce() starts a new nonce and clears the two flags.
 */
typedef struct {
	uint8_t nonce[24];
	uint64_t ctr;
	bool nonce_used_stream;
	bool nonce_used_aead;
} chacha20_context_t;

/* DER prefix of an Ed25519 public key: SubjectPublicKeyInfo, RFC 8410 */
static const uint8_t ed25519_spki_prefix[] = {
	0x30, 0x2a, 0x30, 0x05, 0x06, 0x03, 0x2b, 0x65, 0x70, 0x03, 0x21, 0x00
};

/* DER prefix of an Ed25519 private key: PKCS #8 with no attributes, RFC 8410 */
static const uint8_t ed25519_pkcs8_prefix[] = {
	0x30, 0x2e, 0x02, 0x01, 0x00, 0x30, 0x05, 0x06, 0x03, 0x2b, 0x65, 0x70, 0x04, 0x22, 0x04, 0x20
};

/*
 * Returns the 32 raw bytes of an Ed25519 key, or NULL. A key is the 32 raw
 * bytes or the DER form with the given prefix. A key of another type or
 * length is refused.
 */
static const uint8_t *ed25519_raw_key(const uint8_t *key, size_t keylen, const uint8_t *prefix, size_t prefix_len)
{
	if (keylen == 32) {
		return key;
	}

	if (keylen == prefix_len + 32 && memcmp(key, prefix, prefix_len) == 0) {
		return key + prefix_len;
	}

	return NULL;
}

static inline void initialize_tomcrypt(void)
{
	if (!tomcrypt_initialized) {
		libtomcrypt_init();
		tomcrypt_initialized = true;
	}
}

/* Clear key cache */
static void clear_key_cache(void)
{
	for (int i = 0; i < KEY_CACHE_LEN; i++) {
		SECMEM_FREE(key_cache[i].key);
		key_cache[i].key = NULL;
		key_cache[i].key_size = 0;
	}
}

/* Retrieve a direct pointer to the cached temporary/public key */
static const uint8_t *crypto_get_key_ptr(keystore_session_handle_t handle,
		uint8_t key_idx,
		size_t *len)
{
	uint8_t *ret;

	if (key_idx >= KEY_CACHE_LEN) {
		*len = 0;
		return NULL;
	}

	ret = key_cache[key_idx].key;

	/* if the key doesn't exist in the key cache, try to read it in there from keystore */
	if (ret == NULL) {
		/* First check if the key exists in the keystore and retrieve its length */
		*len = keystore_get_key(handle, key_idx, NULL, 0);

		if (*len > 0) {
			/* Allocate memory for the key in the cache */
			ret = SECMEM_ALLOC(*len);

			/* Retrieve the key from the keystore */
			if (ret) {
				if (keystore_get_key(handle, key_idx, ret, *len) > 0) {
					/* Success, store the key in cache */
					key_cache[key_idx].key_size = *len;
					key_cache[key_idx].key = ret;

				} else {
					/* key retrieval failed, free the memory */
					SECMEM_FREE(ret);
				}
			}
		}
	}

	*len = key_cache[key_idx].key_size;

	return ret;
}

void crypto_init()
{
	secure_heap_init();
	keystore_init();
	clear_key_cache();
}

void crypto_deinit()
{
	keystore_deinit();
}

crypto_session_handle_t crypto_open(px4_crypto_algorithm_t algorithm)
{
	crypto_session_handle_t ret;
	ret.keystore_handle = keystore_open();

	if (keystore_session_handle_valid(ret.keystore_handle)) {
		ret.algorithm = algorithm;
		ret.handle = ++crypto_open_count;

	} else {
		ret.handle = 0;
		ret.context = NULL;
		ret.algorithm = CRYPTO_NONE;
		return ret;
	}

	switch (algorithm) {
	case CRYPTO_XCHACHA20: {
			chacha20_context_t *context = XMALLOC(sizeof(chacha20_context_t));

			if (!context) {
				ret.handle = 0;
				crypto_open_count--;

			} else {
				ret.context = context;
				px4_get_secure_random(context->nonce, sizeof(context->nonce));
				context->ctr = 0;
				context->nonce_used_stream = false;
				context->nonce_used_aead = false;
			}
		}
		break;

	default:
		ret.context = NULL;
	}

	return ret;
}

void crypto_close(crypto_session_handle_t *handle)
{
	// Not open?
	if (!crypto_session_handle_valid(*handle)) {
		return;
	}

	crypto_open_count--;
	handle->handle = 0;
	keystore_close(&handle->keystore_handle);
	XFREE(handle->context);
	handle->context = NULL;
}

bool crypto_signature_gen(crypto_session_handle_t handle,
			  uint8_t key_index,
			  uint8_t *signature,
			  const uint8_t *message,
			  size_t message_size)
{
	bool ret = false;
	size_t keylen = 0;
	const uint8_t *private_key = NULL;

	if (crypto_session_handle_valid(handle)) {
		private_key = crypto_get_key_ptr(handle.keystore_handle, key_index, &keylen);
	}

	if (keylen == 0 || private_key == NULL) {
		return false;
	}

	switch (handle.algorithm) {
	case CRYPTO_ED25519:
		private_key = ed25519_raw_key(private_key, keylen, ed25519_pkcs8_prefix, sizeof(ed25519_pkcs8_prefix));

		if (private_key != NULL && signature != NULL) {
			crypto_ed25519_sign(signature, private_key, 0, message, message_size);
			ret = true;
		}

		break;

	default:
		ret = false;
	}

	return ret;
}

bool crypto_signature_check(crypto_session_handle_t handle,
			    uint8_t key_index,
			    const uint8_t *signature,
			    const uint8_t *message,
			    size_t message_size)
{
	bool ret = false;
	size_t keylen = 0;
	const uint8_t *public_key = NULL;

	if (crypto_session_handle_valid(handle)) {
		public_key = crypto_get_key_ptr(handle.keystore_handle, key_index, &keylen);
	}

	if (keylen == 0 || public_key == NULL) {
		return false;
	}

	switch (handle.algorithm) {
	case CRYPTO_ED25519:
		public_key = ed25519_raw_key(public_key, keylen, ed25519_spki_prefix, sizeof(ed25519_spki_prefix));

		if (public_key != NULL) {
			ret = crypto_ed25519_check(signature, public_key, message, message_size) == 0;
		}

		break;

#if defined(SW_CRYPTO_RSA_SIG)

	case CRYPTO_RSA_SIG: {
			rsa_key key;

			initialize_tomcrypt();

			if (rsa_import(public_key, keylen, &key) == CRYPT_OK) {
				const int hash_idx = find_hash("sha256");

				/* The minimum is a 2048-bit modulus and the public exponent 65537 */
				const bool key_strength_ok = rsa_get_size(&key) >= RSA_SIG_MIN_MODLEN
							     && ltc_mp.compare_d(key.e, RSA_SIG_MIN_EXPONENT) != LTC_MP_LT;

				if (hash_idx >= 0 && key_strength_ok) {
					const unsigned long hash_len = 32;
					unsigned char hash[32];
					hash_state md;

					// Hash message.

					if (sha256_init(&md) == CRYPT_OK
					    && sha256_process(&md, message, message_size) == CRYPT_OK
					    && sha256_done(&md, hash) == CRYPT_OK)

					{
						// Define padding scheme.
						const int padding = LTC_PKCS_1_V1_5;
						const unsigned long saltlen = 0;

						// Verify signature.
						int stat = 0;

						if (rsa_verify_hash_ex(
							    signature, rsa_get_size(&key), hash, hash_len, padding, hash_idx, saltlen, &stat, &key)
						    == CRYPT_OK
						    && stat) {
							ret = true;
						}
					}

					// Clean up.
					memset(hash, 0, sizeof(hash));
					memset(&md, 0, sizeof(md));
				}

				// Free RSA key.
				rsa_free(&key);
			}
		}
		break;

#endif
#if defined(SW_CRYPTO_ECDSA_P384)

	case CRYPTO_ECDSA_P384: {
			const ltc_ecc_curve *cu;
			ecc_key key;

			/* In the DER format secp384r1 pubkey the raw key part is always the last 97 bytes.
			 * This simple "parsing" works for both "raw" key and DER format
			 */
			if (keylen < 97) {
				return false;
			}

			public_key += keylen - 97;
			keylen = 97;

			initialize_tomcrypt();

			if (ecc_find_curve("SECP384R1", &cu) != CRYPT_OK) {
				break;
			}

			int ecc_ret = ecc_ansi_x963_import_ex(public_key, keylen, &key, cu);

			if (ecc_ret == CRYPT_OK) {
				unsigned long hash_len = 48;
				unsigned char hash[48];
				hash_state md;

				// Hash message.
				if (hash_memory(find_hash("sha384"), message, message_size, hash, &hash_len) == CRYPT_OK) {
					// Verify signature.
					int stat = 0;

					if (ecc_verify_hash_rfc7518(signature, 96, hash, hash_len, &stat, &key) == CRYPT_OK
					    && stat) {
						ret = true;
					}
				}

				// Clean up.
				memset(hash, 0, sizeof(hash));
				memset(&md, 0, sizeof(md));

				// Free ECC key.
				ecc_free(&key);
			}

		}
		break;

#endif

	default:
		ret = false;
		break;
	}

	return ret;
}

bool crypto_encrypt_data(crypto_session_handle_t handle,
			 const uint8_t key_idx,
			 const uint8_t *message,
			 const size_t message_size,
			 uint8_t *cipher,
			 size_t *cipher_size,
			 uint8_t *mac,
			 size_t *mac_size)
{
	bool ret = false;

	if (!crypto_session_handle_valid(handle)) {
		return ret;
	}

	switch (handle.algorithm) {
	case CRYPTO_NONE:
		if (*cipher_size >= message_size) {
			/* In-place there is no copy needed */
			if (message != cipher) {
				memcpy(cipher, message, message_size);
			}

			*cipher_size = message_size;
			ret = true;
		}

		break;

	case CRYPTO_XCHACHA20: {
			size_t key_sz;
			uint8_t *key = (uint8_t *) crypto_get_key_ptr(handle.keystore_handle, key_idx, &key_sz);
			chacha20_context_t *context = handle.context;

			if (context && key_sz == 32 && *cipher_size >= message_size) {
				if (mac && *mac_size < 16) {
					ret = false;

				} else if (!mac) {
					if (!context->nonce_used_aead) {
						context->nonce_used_stream = true;
						context->ctr = crypto_xchacha20_ctr(cipher,
										    message,
										    message_size,
										    key,
										    context->nonce,
										    context->ctr);
						*cipher_size = message_size;
						ret = true;
					}

				} else if (!context->nonce_used_aead && !context->nonce_used_stream) {
					/* One authenticated message for each nonce */
					context->nonce_used_aead = true;
					crypto_lock(mac, cipher, key, context->nonce, message, message_size);
					*mac_size = 16;
					*cipher_size = message_size;
					ret = true;
				}
			}
		}
		break;

	case CRYPTO_RSA_OAEP: {
			rsa_key key;
			size_t key_sz;
			unsigned long outlen = *cipher_size;
			uint8_t *public_key = (uint8_t *) crypto_get_key_ptr(handle.keystore_handle,
					      key_idx,
					      &key_sz);
			*cipher_size = 0;

			initialize_tomcrypt();

			if (public_key && rsa_import(public_key, key_sz, &key) == CRYPT_OK) {
				if (outlen >= ltc_mp.unsigned_size(key.N)
				    && pkcs_1_oaep_encode(message,
							  message_size,
							  NULL,
							  0,
							  ltc_mp.count_bits(key.N),
							  NULL,
							  0,
							  0,
							  cipher,
							  &outlen)
				    == CRYPT_OK
				    && ltc_mp.rsa_me(cipher, outlen, cipher, &outlen, PK_PUBLIC, &key) == CRYPT_OK) {
					*cipher_size = outlen;
					ret = true;
				}

				rsa_free(&key);
			}
		}
		break;

	default:
		break;
	}

	return ret;
}

bool crypto_generate_keypair(crypto_session_handle_t handle,
			     size_t key_size,
			     uint8_t key_idx,
			     bool persistent)
{
	/* unimplemented */
	return false;
}

bool crypto_generate_key(crypto_session_handle_t handle, uint8_t idx, bool persistent)
{
	bool ret = false;

	if (idx >= KEY_CACHE_LEN) {
		return false;
	}

	switch (handle.algorithm) {
	case CRYPTO_XCHACHA20:
		if (key_cache[idx].key_size < 32) {
			if (key_cache[idx].key_size > 0) {
				SECMEM_FREE(key_cache[idx].key);
				key_cache[idx].key_size = 0;
			}

			key_cache[idx].key = SECMEM_ALLOC(32);
		}

		if (key_cache[idx].key) {
			key_cache[idx].key_size = 32;
			px4_get_secure_random(key_cache[idx].key, 32);
			ret = true;

		} else {
			key_cache[idx].key_size = 0;
		}

		break;

	default:
		break;
	}

	if (ret && persistent) {
		keystore_put_key(handle.keystore_handle, idx, key_cache[idx].key, key_cache[idx].key_size);
	}

	return ret;
}

bool crypto_get_encrypted_key(crypto_session_handle_t handle,
			      uint8_t key_idx,
			      uint8_t *key,
			      size_t *max_len,
			      uint8_t encryption_key_idx)
{
	// Retrieve the plaintext key
	bool ret = true;
	size_t key_sz;
	const uint8_t *plain_key = crypto_get_key_ptr(handle.keystore_handle, key_idx, &key_sz);

	if (key_sz == 0) {
		return false;
	}

	// Encrypt it
	if (key != NULL) {
		size_t mac_size = 0;
		ret = crypto_encrypt_data(handle,
					  encryption_key_idx,
					  plain_key,
					  key_sz,
					  key,
					  max_len,
					  NULL,
					  &mac_size);

	} else {
		switch (handle.algorithm) {
		case CRYPTO_RSA_OAEP:
			/* The length is the RSA key modulus length, and the maximum plaintext
			 * length is calculated from that. This is now just fixed for RSA2048,
			 * but one could also parse the RSA key
			 * (encryption_key_idx) here and calculate the lengths.
			 */

			*max_len = key_sz <= OAEP_MAX_MSGLEN ? OAEP_MAX_RSA_MODLEN : 0;
			ret = true;
			break;

		default:
			*max_len = 0;
			break;
		}
	}

	return ret;
}

bool crypto_set_key(crypto_session_handle_t handle,
		    uint8_t authentication_key_idx,
		    const uint8_t *signature,
		    const uint8_t *key,
		    size_t key_len,
		    uint8_t key_idx)
{
	bool ret = false;
	bool verified = false;

	if (key_idx >= KEY_CACHE_LEN) {
		return ret;
	}

	if (!crypto_session_handle_valid(handle)) {
		return ret;
	}

	// A key with no signature is refused: the keystore accepts authenticated keys only
	if (signature && key && key_len > 0) {
		verified = crypto_signature_check(handle,
						  authentication_key_idx,
						  signature,
						  key,
						  key_len);
	}

	if (verified) {
		if (keystore_put_key(handle.keystore_handle, key_idx, key, key_len)) {
			// The cached copy is replaced only when the new key is stored
			if (key_cache[key_idx].key) {
				SECMEM_FREE(key_cache[key_idx].key);
				key_cache[key_idx].key = NULL;
				key_cache[key_idx].key_size = 0;
			}

			ret = true;
		}
	}

	return ret;
}

bool crypto_get_nonce(crypto_session_handle_t handle, uint8_t *nonce, size_t *nonce_len)
{
	switch (handle.algorithm) {
	case CRYPTO_XCHACHA20: {
			chacha20_context_t *context = handle.context;

			if (nonce != NULL && context != NULL) {
				memcpy(nonce, context->nonce, sizeof(context->nonce));
			}

			*nonce_len = sizeof(context->nonce);
		}
		break;

	default:
		*nonce_len = 0;
	}

	return true;
}

size_t crypto_get_min_blocksize(crypto_session_handle_t handle, uint8_t key_idx)
{
	size_t ret;

	switch (handle.algorithm) {
	case CRYPTO_XCHACHA20:
		ret = 64;
		break;

	default:
		ret = 1;
	}

	return ret;
}

bool crypto_renew_nonce(crypto_session_handle_t handle, const uint8_t *nonce, size_t nonce_size)
{
	bool ret = false;

	if (!handle.context) {
		return ret;
	}

	switch (handle.algorithm) {
	case CRYPTO_XCHACHA20: {
			chacha20_context_t *context = handle.context;

			if (nonce_size != sizeof(context->nonce)) {
				ret = false;
				break;
			}

			if (nonce != NULL) {
				memcpy(context->nonce, nonce, sizeof(context->nonce));
				ret = true;

			} else {
				px4_get_secure_random(context->nonce, sizeof(context->nonce));
				ret = true;
			}

			context->ctr = 0;
			context->nonce_used_stream = false;
			context->nonce_used_aead = false;
			ret = true;
		}
		break;

	default:
		break;
	}

	return ret;
}

bool crypto_decrypt_data(crypto_session_handle_t handle,
			 uint8_t key_index,
			 const uint8_t *cipher,
			 const size_t cipher_size,
			 const uint8_t *mac,
			 const size_t mac_size,
			 uint8_t *message,
			 size_t *message_size)
{
	bool ret = false;

	if (!crypto_session_handle_valid(handle)) {
		return ret;
	}

	switch (handle.algorithm) {
	case CRYPTO_NONE:
		if (*message_size >= cipher_size) {
			/* In-place there is no copy needed */
			if (cipher != message) {
				memcpy(message, cipher, cipher_size);
			}

			*message_size = cipher_size;
			ret = true;
		}

		break;

	case CRYPTO_XCHACHA20: {
			size_t key_sz;
			uint8_t *key = (uint8_t *) crypto_get_key_ptr(handle.keystore_handle, key_index, &key_sz);
			chacha20_context_t *context = handle.context;

			if (context && key_sz == 32 && *message_size >= cipher_size) {
				if (!mac) {
					if (!context->nonce_used_aead) {
						context->nonce_used_stream = true;
						context->ctr = crypto_xchacha20_ctr(message,
										    cipher,
										    cipher_size,
										    key,
										    context->nonce,
										    context->ctr);
						ret = true;
						*message_size = cipher_size;
					}

				} else if (mac_size == 16 && !context->nonce_used_stream) {
					/* The nonce belongs to the received message: no later encryption with it */
					context->nonce_used_aead = true;

					if (crypto_unlock(message, key, context->nonce, mac, cipher, cipher_size) == 0) {
						*message_size = cipher_size;
						ret = true;
					}
				}
			}
		}

		break;

	default:
		break;
	}

	return ret;
}
