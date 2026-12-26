/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file malloc.h
 *
 * <malloc.h> of the C runtime. It declares some functions of <stdlib.h> once more, which would clash
 * with those of the layer in a file that includes this header first.
 */

#pragma once

#include <stdlib.h>

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/malloc.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <malloc.h>
#endif
