/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process.h
 *
 * <process.h> of the C runtime. It declares some functions of <stdlib.h> once more, which clash with
 * those of the layer.
 */

#pragma once

#define at_quick_exit px4_runtime_at_quick_exit
#define quick_exit    px4_runtime_quick_exit
#define system        px4_runtime_system
#ifdef _MSC_VER
#define _Exit         px4_runtime__Exit
#define _exit         px4_runtime__exit
#define abort         px4_runtime_abort
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/process.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <process.h>
#endif

#undef at_quick_exit
#undef quick_exit
#undef system
#ifdef _MSC_VER
#undef _Exit
#undef _exit
#undef abort
#endif
