/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline int strcasecmp(const char *s1, const char *s2) { return _stricmp(s1, s2); }
static inline int strncasecmp(const char *s1, const char *s2, size_t n) { return _strnicmp(s1, s2, n); }
static inline void bzero(void *s, size_t n) { memset(s, 0, n); }
static inline void bcopy(const void *src, void *dest, size_t n) { memmove(dest, src, n); }

#ifdef __cplusplus
}
#endif
