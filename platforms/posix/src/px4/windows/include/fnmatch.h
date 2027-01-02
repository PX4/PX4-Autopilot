/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file fnmatch.h
 *
 * <fnmatch.h>: whether a name fits a pattern of the shell.
 */

#pragma once

#include <px4_posix/linkage.h>

#define FNM_NOMATCH 1

#define FNM_PATHNAME   0x01 // a "/" fits only a "/"
#define FNM_NOESCAPE   0x02 // a "\" is an ordinary character
#define FNM_PERIOD     0x04 // a "." at the start fits only a "."
#define FNM_CASEFOLD   0x10
#define FNM_IGNORECASE FNM_CASEFOLD

PX4_POSIX_C_BEGIN

int px4_posix_fnmatch(const char *pattern, const char *text, int flags);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int fnmatch(const char *pattern, const char *text, int flags) { return px4_posix_fnmatch(pattern, text, flags); }

PX4_POSIX_INLINE_END
