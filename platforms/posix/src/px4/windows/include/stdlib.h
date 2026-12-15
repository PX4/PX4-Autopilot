/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stdlib.h
 *
 * Adds the POSIX environment and path functions to the C runtime's <stdlib.h>.
 */

#pragma once

#include_next <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

int setenv(const char *name, const char *value, int overwrite);
int unsetenv(const char *name);
char *realpath(const char *path, char *resolved_path);
int mkstemp(char *template_name);

#ifdef __cplusplus
}
#endif
