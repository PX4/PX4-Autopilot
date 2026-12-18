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
 * @file trust_root_sw_test.h
 *
 * Test hooks of the sw trust root backend. Only builds with BUILD_TESTING
 * have them.
 */

#pragma once

#include <trust_root.h>

#if defined(__cplusplus)
extern "C" {
#endif

/* Erase each slot and clear an injected failure */
void trust_root_sw_reset(void);

/* Load a known P-384 private scalar (48 bytes) into a keypair slot */
int trust_root_sw_set_private_key(trust_root_slot_t slot, const uint8_t *scalar);

/* Make the next backend call fail with this negative errno */
void trust_root_sw_fail_next(int err);

/* Key store directory. NULL: CONFIG_TRUST_ROOT_SW_PATH. */
void trust_root_sw_set_path(const char *path);

/*
 * Device uid in place of the board GUID. NULL: the board GUID. The library
 * reads the uid once at init, so a test sets it before the first library call.
 */
void trust_root_sw_set_uid(const uint8_t *uid, size_t len);

#if defined(__cplusplus)
}
#endif
