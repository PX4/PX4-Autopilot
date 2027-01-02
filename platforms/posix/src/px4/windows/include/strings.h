/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file strings.h
 *
 * <strings.h>, with the BSD functions that POSIX has removed and that much code still uses.
 */

#pragma once

#ifdef __GNUC__
#pragma GCC system_header // the compiler knows functions with some of these names
#endif

#include <string.h>

PX4_POSIX_C_BEGIN

int px4_posix_ffsll(unsigned long long value);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int ffs(int value) { return px4_posix_ffsll((unsigned int)value); }
PX4_POSIX_INLINE int ffsl(long value) { return px4_posix_ffsll((unsigned long)value); }
PX4_POSIX_INLINE int ffsll(long long value) { return px4_posix_ffsll((unsigned long long)value); }
PX4_POSIX_INLINE int strcasecmp(const char *a, const char *b) { return _stricmp(a, b); }
PX4_POSIX_INLINE int strncasecmp(const char *a, const char *b, size_t size) { return _strnicmp(a, b, size); }

PX4_POSIX_INLINE int bcmp(const void *a, const void *b, size_t size) { return memcmp(a, b, size); }
PX4_POSIX_INLINE void bcopy(const void *from, void *to, size_t size) { memmove(to, from, size); }
PX4_POSIX_INLINE void bzero(void *memory, size_t size) { memset(memory, 0, size); }
PX4_POSIX_INLINE char *index(const char *text, int character) { return (char *)strchr(text, character); }
PX4_POSIX_INLINE char *rindex(const char *text, int character) { return (char *)strrchr(text, character); }

PX4_POSIX_INLINE_END
