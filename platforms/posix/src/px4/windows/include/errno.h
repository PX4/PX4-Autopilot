/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file errno.h
 *
 * <errno.h>: the runtime's errno and values, and the names that it lacks.
 */

#pragma once

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/errno.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <errno.h>
#endif

// The runtime has two values for "try again". Callers test one or the other, and as on Linux and
// macOS both tests have to find what a socket, a pipe or a serial port reports.
#undef EWOULDBLOCK
#define EWOULDBLOCK EAGAIN

// Above the values of the runtime, which end at 140
#define EDQUOT          150
#define EMULTIHOP       151
#define ESOCKTNOSUPPORT 152
#define ESTALE          153

// Not in POSIX, but on Linux and macOS
#define EHOSTDOWN       154
#define EPFNOSUPPORT    155
#define ESHUTDOWN       156
#define ETOOMANYREFS    157
