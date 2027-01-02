/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file corecrt_terminate.h
 *
 * Microsoft's <exception> declares abort() through this header and not through <stdlib.h>, which has the
 * one of the layer.
 */

#pragma once

#define abort px4_runtime_abort

#ifdef __clang__
#include_next <corecrt_terminate.h>
#else
#include <../ucrt/corecrt_terminate.h> // cl.exe has no #include_next
#endif

#undef abort
