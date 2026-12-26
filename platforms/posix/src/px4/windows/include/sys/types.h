/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file types.h
 *
 * <sys/types.h>: the types of POSIX. The runtime's header adds its own types, whose names start
 * with an underscore. Its POSIX names stay out (_CRT_DECLARE_NONSTDC_NAMES=0, NO_OLDNAMES),
 * because they are too small: 32 bits for off_t, 16 bits for ino_t.
 */

#pragma once

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/sys/types.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <sys/types.h>
#endif

#include <stddef.h> // size_t
#include <stdint.h>
#include <time.h> // clock_t, time_t

typedef int pid_t;
typedef unsigned int uid_t;
typedef unsigned int gid_t;
typedef unsigned int id_t;
typedef int key_t;

typedef uint64_t dev_t;
typedef uint64_t ino_t;
typedef unsigned int mode_t;
typedef unsigned int nlink_t;
typedef int64_t off_t;
typedef unsigned short reclen_t;

typedef int blksize_t;
typedef int64_t blkcnt_t;
typedef uint64_t fsblkcnt_t;
typedef uint64_t fsfilcnt_t;

#ifndef _SSIZE_T_DEFINED // mingw-w64 has it in <stddef.h>
#define _SSIZE_T_DEFINED
typedef intptr_t ssize_t;
#endif

typedef long suseconds_t;
typedef unsigned int useconds_t;

// Not in POSIX, but in the <sys/types.h> of Linux and macOS
typedef unsigned char u_char;
typedef unsigned short u_short;
typedef unsigned int u_int;
typedef unsigned long u_long;
typedef unsigned short ushort;
typedef unsigned int uint;

#include <px4_posix/threads.h> // clockid_t, timer_t and the pthread types
