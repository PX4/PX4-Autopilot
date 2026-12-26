/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file string.h
 *
 * <string.h>: the functions of the C runtime, and what POSIX adds. strerror() knows all values of
 * <errno.h>; msvcrt.dll has no text for those above 42.
 */

#pragma once

// Some versions of the runtime's header have some of these. It declares them under names that nothing
// defines
#define memccpy    px4_runtime_memccpy
#define memmem     px4_runtime_memmem
#define stpcpy     px4_runtime_stpcpy
#define stpncpy    px4_runtime_stpncpy
#define strdup     px4_runtime_strdup
#define strerror   px4_runtime_strerror
#define strerror_r px4_runtime_strerror_r
#define strlcat    px4_runtime_strlcat
#define strlcpy    px4_runtime_strlcpy
#define strndup    px4_runtime_strndup
#define strsep     px4_runtime_strsep
#define strsignal  px4_runtime_strsignal

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/string.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <string.h>
#endif

#undef memccpy
#undef memmem
#undef stpcpy
#undef stpncpy
#undef strdup
#undef strerror
#undef strerror_r
#undef strlcat
#undef strlcpy
#undef strndup
#undef strsep
#undef strsignal

#include <px4_posix/linkage.h>

#include <stddef.h>

PX4_POSIX_C_BEGIN

void *px4_posix_memmem(const void *text, size_t text_size, const void *part, size_t part_size);
char *px4_posix_strerror(int error);
int px4_posix_strerror_r(int error, char *buffer, size_t size);
size_t px4_posix_strlcat(char *to, const char *from, size_t size);
size_t px4_posix_strlcpy(char *to, const char *from, size_t size);
char *px4_posix_strdup(const char *text);
char *px4_posix_strndup(const char *text, size_t size);
char *px4_posix_strsep(char **text, const char *separators);
char *px4_posix_strsignal(int signal);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE void *memccpy(void *to, const void *from, int last, size_t size) { return _memccpy(to, from, last, size); }

PX4_POSIX_INLINE void *memmem(const void *text, size_t text_size, const void *part, size_t part_size)
{
	return px4_posix_memmem(text, text_size, part, part_size);
}

PX4_POSIX_INLINE char *stpcpy(char *to, const char *from)
{
	const size_t length = strlen(from);
	return (char *)memcpy(to, from, length + 1) + length;
}

PX4_POSIX_INLINE char *stpncpy(char *to, const char *from, size_t size)
{
	const size_t length = strnlen(from, size);
	memset((char *)memcpy(to, from, length) + length, 0, size - length);
	return to + length;
}

PX4_POSIX_INLINE char *strdup(const char *text) { return px4_posix_strdup(text); }
PX4_POSIX_INLINE char *strerror(int error) { return px4_posix_strerror(error); }
PX4_POSIX_INLINE int strerror_r(int error, char *buffer, size_t size) { return px4_posix_strerror_r(error, buffer, size); }
PX4_POSIX_INLINE size_t strlcat(char *to, const char *from, size_t size) { return px4_posix_strlcat(to, from, size); }
PX4_POSIX_INLINE size_t strlcpy(char *to, const char *from, size_t size) { return px4_posix_strlcpy(to, from, size); }
PX4_POSIX_INLINE char *strndup(const char *text, size_t size) { return px4_posix_strndup(text, size); }
PX4_POSIX_INLINE char *strsep(char **text, const char *separators) { return px4_posix_strsep(text, separators); }
PX4_POSIX_INLINE char *strsignal(int signal) { return px4_posix_strsignal(signal); }

#ifndef __MINGW32__ // mingw-w64 always declares it
PX4_POSIX_INLINE char *strtok_r(char *text, const char *separators, char **next) { return strtok_s(text, separators, next); }
#endif

PX4_POSIX_INLINE_END

#include <strings.h> // on Linux and macOS <string.h> has its functions too. At the end, because it needs this file
