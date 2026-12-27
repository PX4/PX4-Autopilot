/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file math.h
 *
 * <math.h> of the C runtime. It has the constants of POSIX, such as M_PI, only on request.
 */

#pragma once

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/math.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <math.h>
#endif
