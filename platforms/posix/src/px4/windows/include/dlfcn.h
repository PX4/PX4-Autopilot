/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file dlfcn.h
 *
 * <dlfcn.h>: libraries that a program loads while it runs.
 *
 * Limits against POSIX:
 *
 *  - Windows binds all functions of a library when it is loaded, and to one library by its name. So
 *    RTLD_LAZY and RTLD_NOW are the same, and so are RTLD_LOCAL and RTLD_GLOBAL.
 *  - A program or library has only the symbols that it exports. dladdr() finds no others.
 *  - No library stands in front of another one with the same symbol, so RTLD_NEXT is not declared.
 *  - A name without a slash is looked for in the directory of the program and in that of Windows.
 *  - No library is found under a path that ends in a dot or a space, or that has a directory with one
 *    dot at the end. Windows leaves these out, and that would be another one.
 */

#pragma once

#include <px4_posix/linkage.h>

#define RTLD_LOCAL  0x000
#define RTLD_LAZY   0x001
#define RTLD_NOW    0x002
#define RTLD_GLOBAL 0x100

#define RTLD_DEFAULT ((void *)0) // the program and everything it has loaded

typedef struct {
	const char *dli_fname; // file of the program or library
	void *dli_fbase;       // where it is in memory
	const char *dli_sname; // the exported symbol at or before the address, or null
	void *dli_saddr;       // its address
} Dl_info;

typedef Dl_info Dl_info_t; // the name in POSIX

PX4_POSIX_C_BEGIN

int px4_posix_dladdr(const void *address, Dl_info *information);
int px4_posix_dlclose(void *library);
char *px4_posix_dlerror(void);
void *px4_posix_dlopen(const char *path, int flags);
void *px4_posix_dlsym(void *library, const char *name);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int dladdr(const void *address, Dl_info *information) { return px4_posix_dladdr(address, information); }
PX4_POSIX_INLINE int dlclose(void *library) { return px4_posix_dlclose(library); }
PX4_POSIX_INLINE char *dlerror(void) { return px4_posix_dlerror(); }
PX4_POSIX_INLINE void *dlopen(const char *path, int flags) { return px4_posix_dlopen(path, flags); }
PX4_POSIX_INLINE void *dlsym(void *library, const char *name) { return px4_posix_dlsym(library, name); }

PX4_POSIX_INLINE_END
