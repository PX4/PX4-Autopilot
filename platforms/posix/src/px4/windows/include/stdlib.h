/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stdlib.h
 *
 * <stdlib.h>: the functions of the C runtime, and what POSIX adds.
 *
 *  - free() and realloc() take the memory of aligned_alloc() and posix_memalign(), as they have to. The
 *    runtime has a function of its own for that, so these are functions of the layer.
 *  - _exit() ends the process at once. That of the runtime waits as long as another thread is in exit().
 *  - system() and popen() start `sh -c` if there is an sh.exe on PATH, or that of Git for Windows, and
 *    cmd.exe otherwise.
 *  - The random numbers of drand48() and its relatives, the old functions for passwords and pseudo
 *    terminals do not exist: they are options, and nothing in PX4 uses them.
 */

#ifdef PX4_POSIX_RUNTIME_STDLIB // for the one file of the layer that calls the runtime

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/stdlib.h>
#else
#pragma GCC system_header
#include_next <stdlib.h>
#endif

#else

#pragma once

// These do not behave as in POSIX, or not every runtime has them. Its header declares them under names
// that nothing defines
#define aligned_alloc  px4_runtime_aligned_alloc
#define at_quick_exit  px4_runtime_at_quick_exit
#define free           px4_runtime_free
#define getenv         px4_runtime_getenv
#define getsubopt      px4_runtime_getsubopt
#define mkdtemp        px4_runtime_mkdtemp
#define mkostemp       px4_runtime_mkostemp
#define mkstemp        px4_runtime_mkstemp
#define perror         px4_runtime_perror
#define posix_memalign px4_runtime_posix_memalign
#define putenv         px4_runtime_putenv
#define qsort_r        px4_runtime_qsort_r
#define quick_exit     px4_runtime_quick_exit
#define rand           px4_runtime_rand
#define rand_r         px4_runtime_rand_r
#define random         px4_runtime_random
#define realloc        px4_runtime_realloc
#define reallocarray   px4_runtime_reallocarray
#define realpath       px4_runtime_realpath
#define secure_getenv  px4_runtime_secure_getenv
#define setenv         px4_runtime_setenv
#define srand          px4_runtime_srand
#define srandom        px4_runtime_srandom
#define system         px4_runtime_system
#define unsetenv       px4_runtime_unsetenv
#ifdef _MSC_VER // mingw-w64 has more declarations of these. There the functions of the layer have the same names
#define _Exit          px4_runtime__Exit
#define _exit          px4_runtime__exit
#define abort          px4_runtime_abort
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/stdlib.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#define _GLIBCXX_INCLUDE_NEXT_C_HEADERS // the header of the runtime and not that of libstdc++
#include_next <stdlib.h>
#undef _GLIBCXX_INCLUDE_NEXT_C_HEADERS
#endif

#undef aligned_alloc
#undef at_quick_exit
#undef free
#undef getenv
#undef getsubopt
#undef mkdtemp
#undef mkostemp
#undef mkstemp
#undef perror
#undef posix_memalign
#undef putenv
#undef qsort_r
#undef quick_exit
#undef rand
#undef rand_r
#undef random
#undef realloc
#undef reallocarray
#undef realpath
#undef secure_getenv
#undef setenv
#undef srand
#undef srandom
#undef system
#undef unsetenv
#ifdef _MSC_VER
#undef _Exit
#undef _exit
#undef abort
#endif

#include <px4_posix/linkage.h>
#include <px4_posix/status.h>
#include <px4_posix/threads.h> // px4_posix_abort()

#include <stddef.h>
#include <stdint.h> // SIZE_MAX

PX4_POSIX_C_BEGIN

void *px4_posix_aligned_alloc(size_t alignment, size_t size);
int px4_posix_at_quick_exit(void (*function)(void));
PX4_POSIX_NO_RETURN void px4_posix_exit_at_once(int status);
void px4_posix_free(void *memory);
char *px4_posix_getenv(const char *name);
int px4_posix_getsubopt(char **options, char *const tokens[], char **value);
char *px4_posix_mkdtemp(char *name);
int px4_posix_mkostemp(char *name, int flags);
int px4_posix_posix_memalign(void **memory, size_t alignment, size_t size);
int px4_posix_putenv(char *text);
PX4_POSIX_NO_RETURN void px4_posix_quick_exit(int status);
void px4_posix_qsort_r(void *base, size_t count, size_t size, int (*compare)(const void *, const void *, void *), void *argument);
int px4_posix_rand_r(unsigned int *seed);
long px4_posix_random(void);
void *px4_posix_realloc(void *memory, size_t size);
char *px4_posix_realpath(const char *path, char *resolved);
int px4_posix_setenv(const char *name, const char *value, int overwrite);
void px4_posix_srandom(unsigned int seed);
int px4_posix_system(const char *command);
int px4_posix_unsetenv(const char *name);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

#ifdef _MSC_VER
PX4_POSIX_NO_RETURN PX4_POSIX_INLINE void _Exit(int status) { px4_posix_exit_at_once(status); }
PX4_POSIX_NO_RETURN PX4_POSIX_INLINE void _exit(int status) { px4_posix_exit_at_once(status); }
PX4_POSIX_NO_RETURN PX4_POSIX_INLINE void abort(void) { px4_posix_abort(); }
#endif

PX4_POSIX_INLINE void *aligned_alloc(size_t alignment, size_t size) { return px4_posix_aligned_alloc(alignment, size); }
PX4_POSIX_INLINE int at_quick_exit(void (*function)(void)) { return px4_posix_at_quick_exit(function); }
PX4_POSIX_INLINE void free(void *memory) { px4_posix_free(memory); }
PX4_POSIX_INLINE char *getenv(const char *name) { return px4_posix_getenv(name); }

PX4_POSIX_INLINE int getsubopt(char **options, char *const tokens[], char **value)
{
	return px4_posix_getsubopt(options, tokens, value);
}

PX4_POSIX_INLINE char *mkdtemp(char *name) { return px4_posix_mkdtemp(name); }
PX4_POSIX_INLINE int mkostemp(char *name, int flags) { return px4_posix_mkostemp(name, flags); }
PX4_POSIX_INLINE int mkstemp(char *name) { return px4_posix_mkostemp(name, 0); }

PX4_POSIX_INLINE int posix_memalign(void **memory, size_t alignment, size_t size)
{
	return px4_posix_posix_memalign(memory, alignment, size);
}

PX4_POSIX_INLINE int putenv(char *text) { return px4_posix_putenv(text); }

PX4_POSIX_NO_RETURN PX4_POSIX_INLINE void quick_exit(int status) { px4_posix_quick_exit(status); }

PX4_POSIX_INLINE void qsort_r(void *base, size_t count, size_t size, int (*compare)(const void *, const void *, void *),
			      void *argument)
{
	px4_posix_qsort_r(base, count, size, compare, argument);
}

// The runtime has one sequence for each thread, and 15 bits. These are the numbers of Linux
#undef RAND_MAX
#define RAND_MAX 0x7fffffff
PX4_POSIX_INLINE int rand(void) { return (int)px4_posix_random(); }
PX4_POSIX_INLINE void srand(unsigned int seed) { px4_posix_srandom(seed); }
PX4_POSIX_INLINE int rand_r(unsigned int *seed) { return px4_posix_rand_r(seed); }
PX4_POSIX_INLINE long random(void) { return px4_posix_random(); }

PX4_POSIX_INLINE void *realloc(void *memory, size_t size) { return px4_posix_realloc(memory, size); }

PX4_POSIX_INLINE void *reallocarray(void *memory, size_t count, size_t size)
{
	return realloc(memory, size != 0 && count > SIZE_MAX / size ? SIZE_MAX : count * size); // SIZE_MAX fails with ENOMEM
}

PX4_POSIX_INLINE char *realpath(const char *path, char *resolved) { return px4_posix_realpath(path, resolved); }
PX4_POSIX_INLINE char *secure_getenv(const char *name) { return px4_posix_getenv(name); } // starting a program gives no rights here

PX4_POSIX_INLINE int setenv(const char *name, const char *value, int overwrite)
{
	return px4_posix_setenv(name, value, overwrite);
}

PX4_POSIX_INLINE void srandom(unsigned int seed) { px4_posix_srandom(seed); }
PX4_POSIX_INLINE int system(const char *command) { return px4_posix_system(command); }
PX4_POSIX_INLINE int unsetenv(const char *name) { return px4_posix_unsetenv(name); }

PX4_POSIX_INLINE_END

#ifdef __cplusplus
#include <cstdlib> // C++ programs expect the overloads of abs() from this file as well
#endif

#endif // PX4_POSIX_RUNTIME_STDLIB
