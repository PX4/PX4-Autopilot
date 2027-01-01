/****************************************************************************
 *
 *   Copyright (c) 2021 Technology Innovation Institute. All rights reserved.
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

#if defined(PX4_CRYPTO)

#include <px4_platform_common/crypto.h>
#include <px4_platform_common/crypto_backend.h>
#include <px4_platform_common/defines.h>
#include <px4_platform/board_ctrl.h>

#include <string.h>

extern "C" {
#include <nuttx/random.h>
}


px4_sem_t PX4Crypto::_lock;
bool PX4Crypto::_initialized = false;

void PX4Crypto::px4_crypto_init()
{
	if (PX4Crypto::_initialized) {
		return;
	}

	px4_sem_init(&PX4Crypto::_lock, 0, 1);

	// Initialize nuttx random pool, if it is being used by crypto
#ifdef CONFIG_CRYPTO_RANDOM_POOL
	up_randompool_initialize();
#endif

	// initialize keystore functionality
	keystore_init();

	// initialize actual crypto algoritms
	crypto_init();

	// initialize user ioctl interface for crypto
#if !defined(CONFIG_BUILD_FLAT)
	px4_register_boardct_ioctl(_CRYPTOIOCBASE, crypto_ioctl);
#endif

	PX4Crypto::_initialized = true;
}

PX4Crypto::PX4Crypto()
{
	// Initialize an empty handle
	crypto_session_handle_init(&_crypto_handle);
}

PX4Crypto::~PX4Crypto()
{
	close();
}

bool PX4Crypto::open(px4_crypto_algorithm_t algorithm)
{
	bool ret = false;
	lock();

	// HW specific crypto already open? Just close before proceeding
	if (crypto_session_handle_valid(_crypto_handle)) {
		crypto_close(&_crypto_handle);
	}

	// Open the HW specific crypto handle
	_crypto_handle = crypto_open(algorithm);

	if (crypto_session_handle_valid(_crypto_handle)) {
		ret = true;
	}

	unlock();

	return ret;
}

void PX4Crypto::close()
{
	if (!crypto_session_handle_valid(_crypto_handle)) {
		return;
	}

	lock();
	crypto_close(&_crypto_handle);
	unlock();
}

bool PX4Crypto::sign(uint8_t key_index,
		     uint8_t *signature,
		     const uint8_t *message,
		     size_t message_size)
{
	return crypto_signature_gen(_crypto_handle, key_index, signature, message, message_size);
}

bool PX4Crypto::signature_check(uint8_t key_index,
				const uint8_t *signature,
				const uint8_t *message,
				size_t message_size)
{
	return crypto_signature_check(_crypto_handle, key_index, signature, message, message_size);
}

bool PX4Crypto::encrypt_data(uint8_t key_index,
			     const uint8_t *message,
			     size_t message_size,
			     uint8_t *cipher,
			     size_t *cipher_size,
			     uint8_t *mac,
			     size_t *mac_size)
{
	return crypto_encrypt_data(_crypto_handle, key_index, message, message_size, cipher, cipher_size, mac, mac_size);
}

bool PX4Crypto::decrypt_data(uint8_t key_index,
			     const uint8_t *cipher,
			     size_t cipher_size,
			     const uint8_t *mac,
			     size_t mac_size,
			     uint8_t *message,
			     size_t *message_size)
{
	return crypto_decrypt_data(_crypto_handle, key_index, cipher, cipher_size, mac, mac_size, message,
				   message_size);
}

bool PX4Crypto::generate_key(uint8_t idx,
			     bool persistent)
{
	return crypto_generate_key(_crypto_handle, idx, persistent);
}

bool PX4Crypto::generate_keypair(size_t key_size,
				 uint8_t key_idx,
				 bool persistent)
{
	return crypto_generate_keypair(_crypto_handle, key_size, key_idx, persistent);
}

bool PX4Crypto::renew_nonce(const uint8_t *nonce,
			    size_t nonce_size)
{
	return crypto_renew_nonce(_crypto_handle, nonce, nonce_size);
}

bool PX4Crypto::get_nonce(uint8_t *nonce,
			  size_t *nonce_len)
{
	return crypto_get_nonce(_crypto_handle, nonce, nonce_len);
}

bool PX4Crypto::set_key(uint8_t authentication_key_idx,
			const uint8_t *signature,
			const uint8_t *key,
			size_t key_len,
			uint8_t key_idx)
{
	return crypto_set_key(_crypto_handle, authentication_key_idx, signature, key, key_len, key_idx);
}

bool PX4Crypto::get_encrypted_key(uint8_t key_idx,
				  uint8_t *key,
				  size_t *key_len,
				  uint8_t encryption_key_idx)
{
	return crypto_get_encrypted_key(_crypto_handle, key_idx, key, key_len, encryption_key_idx);
}

size_t PX4Crypto::get_min_blocksize(uint8_t key_idx)
{
	return crypto_get_min_blocksize(_crypto_handle, key_idx);
}

#if !defined(CONFIG_BUILD_FLAT)

/* Sessions that user space opened through the call gate.
 *
 * User space holds a copy of the session handle. The kernel never uses that
 * copy: it finds its own handle that is equal to it, byte for byte, and uses
 * that one. A handle that the kernel did not issue is refused.
 */

static constexpr int CRYPTO_USER_SESSIONS = 8;

static struct {
	bool used;
	crypto_session_handle_t handle;
} g_user_sessions[CRYPTO_USER_SESSIONS];

/* Returns the index of the kernel session for a user handle, or -1. Call with the lock held. */

static int find_user_session(const crypto_session_handle_t *user_handle)
{
	if (user_handle != nullptr) {
		for (int i = 0; i < CRYPTO_USER_SESSIONS; i++) {
			if (g_user_sessions[i].used
			    && memcmp(&g_user_sessions[i].handle, user_handle, sizeof(crypto_session_handle_t)) == 0) {
				return i;
			}
		}
	}

	return -1;
}

int PX4Crypto::crypto_ioctl(unsigned int cmd, unsigned long arg)
{
	int ret = PX4_OK;

	if (arg == 0) {
		return PX4_ERROR;
	}

	if (cmd == CRYPTOIOCOPEN) {
		cryptoiocopen_t *data = (cryptoiocopen_t *)arg;

		if (data->handle == nullptr) {
			return PX4_ERROR;
		}

		crypto_session_handle_init(data->handle);

		lock();

		for (int i = 0; i < CRYPTO_USER_SESSIONS; i++) {
			if (!g_user_sessions[i].used) {
				memset(&g_user_sessions[i].handle, 0, sizeof(crypto_session_handle_t));
				g_user_sessions[i].handle = crypto_open(data->algorithm);

				if (crypto_session_handle_valid(g_user_sessions[i].handle)) {
					g_user_sessions[i].used = true;
					memcpy(data->handle, &g_user_sessions[i].handle, sizeof(crypto_session_handle_t));
				}

				break;
			}
		}

		unlock();
		return ret;
	}

	if (cmd == CRYPTOIOCCLOSE) {
		crypto_session_handle_t *user_handle = (crypto_session_handle_t *)arg;

		lock();
		int i = find_user_session(user_handle);

		if (i >= 0) {
			crypto_close(&g_user_sessions[i].handle);
			g_user_sessions[i].used = false;
			crypto_session_handle_init(user_handle);
		}

		unlock();
		return ret;
	}

	/* All other commands start with a pointer to the user handle */

	crypto_session_handle_t *const *user_handle_ptr = (crypto_session_handle_t *const *)arg;

	lock();
	int session = find_user_session(*user_handle_ptr);
	unlock();

	/* With no kernel session the handle is not valid, and each backend function refuses it */

	crypto_session_handle_t handle;
	crypto_session_handle_init(&handle);

	if (session >= 0) {
		handle = g_user_sessions[session].handle;
	}

	switch (cmd) {
	case CRYPTOIOCENCRYPT: {
			cryptoiocencrypt_t *data = (cryptoiocencrypt_t *)arg;
			data->ret = session >= 0 && crypto_encrypt_data(handle, data->key_index, data->message, data->message_size,
					data->cipher, data->cipher_size, data->mac, data->mac_size);
		}
		break;

	case CRYPTOIOCGENKEY: {
			cryptoiocgenkey_t *data = (cryptoiocgenkey_t *)arg;
			data->ret = session >= 0 && crypto_generate_key(handle, data->idx, data->persistent);
		}
		break;

	case CRYPTOIOCGENKEYPAIR: {
			cryptoiocgenkeypair_t *data = (cryptoiocgenkeypair_t *)arg;
			data->ret = session >= 0 && crypto_generate_keypair(handle, data->key_size, data->key_idx, data->persistent);
		}
		break;

	case CRYPTOIOCRENEWNONCE: {
			cryptoiocrenewnonce_t *data = (cryptoiocrenewnonce_t *)arg;
			data->ret = session >= 0 && crypto_renew_nonce(handle, data->nonce, data->nonce_size);
		}
		break;

	case CRYPTOIOCGETNONCE: {
			cryptoiocgetnonce_t *data = (cryptoiocgetnonce_t *)arg;
			data->ret = session >= 0 && crypto_get_nonce(handle, data->nonce, data->nonce_len);
		}
		break;

	case CRYPTOIOCSETKEY: {
			cryptoiocsetkey_t *data = (cryptoiocsetkey_t *)arg;
			data->ret = session >= 0 && crypto_set_key(handle, data->authentication_key_idx, data->signature, data->key,
					data->key_len, data->key_idx);
		}
		break;

	case CRYPTOIOCGETKEY: {
			cryptoiocgetkey_t *data = (cryptoiocgetkey_t *)arg;
			data->ret = session >= 0 && crypto_get_encrypted_key(handle, data->key_idx, data->key, data->max_len,
					data->encryption_key_idx);
		}
		break;

	case CRYPTOIOCSIGN: {
			cryptoiocsign_t *data = (cryptoiocsign_t *)arg;
			data->ret = session >= 0 && crypto_signature_gen(handle, data->key_index, data->signature, data->message,
					data->message_size);
		}
		break;

	case CRYPTOIOCSIGNATURECHECK: {
			cryptoiocsignaturecheck_t *data = (cryptoiocsignaturecheck_t *)arg;
			data->ret = session >= 0 && crypto_signature_check(handle, data->key_index, data->signature, data->message,
					data->message_size);
		}
		break;

	case CRYPTOIOCGETBLOCKSZ: {
			cryptoiocgetblocksz_t *data = (cryptoiocgetblocksz_t *)arg;
			data->ret = session >= 0 ? crypto_get_min_blocksize(handle, data->key_idx) : 0;
		}
		break;

	case CRYPTOIOCDECRYPTDATA: {
			cryptoiocdecryptdata_t *data = (cryptoiocdecryptdata_t *)arg;
			data->ret = session >= 0 && crypto_decrypt_data(handle, data->key_index, data->cipher, data->cipher_size,
					data->mac, data->mac_size, data->message, data->message_size);
		}
		break;

	default:
		ret = PX4_ERROR;
		break;
	}

	return ret;
}
#endif // !defined(CONFIG_BUILD_FLAT)

#endif
