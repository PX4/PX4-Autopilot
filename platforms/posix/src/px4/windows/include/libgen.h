/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file libgen.h
 *
 * <libgen.h>: the parts of a path. Both functions may change the text that they get. "C:/" is a root
 * directory like "/", and in a path that starts with C:\ or \\server a backslash is a separator too.
 */

#pragma once

#include <px4_posix/linkage.h>

PX4_POSIX_C_BEGIN

char *px4_posix_basename(char *path);
char *px4_posix_dirname(char *path);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE char *basename(char *path) { return px4_posix_basename(path); }
PX4_POSIX_INLINE char *dirname(char *path) { return px4_posix_dirname(path); }

PX4_POSIX_INLINE_END
