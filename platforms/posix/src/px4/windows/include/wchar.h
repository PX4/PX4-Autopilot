/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file wchar.h
 *
 * <wchar.h> of the C runtime. It also defines struct tm, so the one of <time.h> has to come first.
 */

#pragma once

#include <time.h>

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/wchar.h> // cl.exe has no #include_next
#else
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <wchar.h>
#endif
