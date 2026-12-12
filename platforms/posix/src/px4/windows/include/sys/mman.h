/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sys/mman.h
 *
 * Memory locking is a no-op on Windows: SITL does not need it, and
 * _POSIX_MEMLOCK stays undefined so PX4 skips the mlockall() call.
 */

#pragma once

#include <sys/types.h>

#define MCL_CURRENT 1
#define MCL_FUTURE  2

#ifdef __cplusplus
extern "C" {
#endif

static inline int mlockall(int flags) { (void)flags; return 0; }
static inline int munlockall(void) { return 0; }

#ifdef __cplusplus
}
#endif
