/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_windows.h
 *
 * Process setup for the native Windows build.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Starts Winsock, sets a 1 ms timer resolution and binary file mode, makes
 * the C runtime report invalid arguments through errno like POSIX, enables
 * VT sequences on the console and prints a stack trace on a crash.
 * It already runs before the C and C++ initializers; calling it again does nothing.
 */
void px4_windows_init(void);

/**
 * Creates a directory link at link_path that points to the target directory:
 * a junction, which unlike a symbolic link needs no privilege. Remove it with
 * rmdir(), which leaves the target alone.
 * @return 0, or -1 with errno set
 */
int px4_windows_link_directory(const char *target, const char *link_path);

#ifdef __cplusplus
}
#endif
