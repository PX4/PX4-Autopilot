/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file libgen.h
 *
 * POSIX basename() and dirname() for Windows: both accept '/' and '\'
 * and may modify the string they are given.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

char *basename(char *path);
char *dirname(char *path);

#ifdef __cplusplus
}
#endif
