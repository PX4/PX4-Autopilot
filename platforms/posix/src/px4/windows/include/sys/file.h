/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file file.h
 *
 * <sys/file.h>: flock(), a lock on a whole file that belongs to an open file and its duplicates. As on
 * Linux it is independent of the locks of fcntl(), and it keeps no program from reading or writing.
 */

#pragma once

#ifdef __GNUC__
#pragma GCC system_header // -Wshadow does not like a function with the name of a struct
#endif

#include <px4_posix/linkage.h>

#include <fcntl.h>

#define LOCK_SH 1
#define LOCK_EX 2
#define LOCK_NB 4
#define LOCK_UN 8

PX4_POSIX_C_BEGIN

int px4_posix_flock(int fd, int operation);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int flock(int fd, int operation) { return px4_posix_flock(fd, operation); }

PX4_POSIX_INLINE_END
