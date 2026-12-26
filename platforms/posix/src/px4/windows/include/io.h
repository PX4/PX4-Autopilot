/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file io.h
 *
 * <io.h> of the C runtime. It declares remove() and rename() once more, which clash with those of
 * <stdio.h>.
 */

#pragma once

#define remove px4_runtime_remove
#define rename px4_runtime_rename

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/io.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <io.h>
#endif

#undef remove
#undef rename
