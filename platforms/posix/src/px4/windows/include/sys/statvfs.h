/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file statvfs.h
 *
 * <sys/statvfs.h>. Windows does not count files, so f_files, f_ffree and f_favail are 0.
 */

#pragma once

#ifdef __GNUC__
#pragma GCC system_header // -Wshadow does not like a function with the name of a struct
#endif

#include <px4_posix/linkage.h>

#include <sys/types.h>

struct statvfs {
	unsigned long f_bsize;
	unsigned long f_frsize;
	fsblkcnt_t f_blocks;
	fsblkcnt_t f_bfree;
	fsblkcnt_t f_bavail;
	fsfilcnt_t f_files;
	fsfilcnt_t f_ffree;
	fsfilcnt_t f_favail;
	unsigned long f_fsid;
	unsigned long f_flag;
	unsigned long f_namemax;
};

#define ST_RDONLY 1
#define ST_NOSUID 2

PX4_POSIX_C_BEGIN

int px4_posix_fstatvfs(int fd, struct statvfs *status);
int px4_posix_statvfs(const char *path, struct statvfs *status);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int fstatvfs(int fd, struct statvfs *status) { return px4_posix_fstatvfs(fd, status); }
PX4_POSIX_INLINE int statvfs(const char *path, struct statvfs *status) { return px4_posix_statvfs(path, status); }

PX4_POSIX_INLINE_END
