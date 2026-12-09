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
 * @file trust_root_internal.h
 *
 * Shared state of the trust root library. Not a consumer interface.
 *
 * One lock serialises each backend call sequence. A public function takes
 * the lock, calls tr_init_locked() and then only *_locked helpers: a public
 * function that is called with the lock held deadlocks.
 */

#pragma once

#include "trust_root.h"

#if defined(__cplusplus)
extern "C" {
#endif

void tr_lock(void);
void tr_unlock(void);

/* Initialise the backend once. A failure is tried again on the next call. */
int tr_init_locked(void);

/* Device uid, zero padded to TRUST_ROOT_UID_MAX_LEN */
void tr_uid_locked(uint8_t *uid);

/* -ENOTSUP: the backend does not have the slot */
int tr_slot_check_locked(trust_root_slot_t slot);

/* A slot that the backend does not have is absent */
int tr_backend_present_locked(trust_root_slot_t slot, bool *present);

int tr_backend_public_key_locked(trust_root_slot_t slot, trust_root_public_key_t *key);

#if defined(__cplusplus)
}
#endif
