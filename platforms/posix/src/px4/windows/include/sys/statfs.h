/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file statfs.h
 *
 * <sys/statfs.h> of Linux, on top of statvfs(). Windows has no f_type, so there is none.
 */

#pragma once

#ifdef __GNUC__
#pragma GCC system_header // -Wshadow does not like a function with the name of a struct
#endif

#include <sys/statvfs.h>

struct statfs {
	unsigned long f_bsize;
	fsblkcnt_t f_blocks;
	fsblkcnt_t f_bfree;
	fsblkcnt_t f_bavail;
	fsfilcnt_t f_files;
	fsfilcnt_t f_ffree;
	unsigned long f_namelen;
	unsigned long f_flags;
};

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int px4_posix_to_statfs(int result, const struct statvfs *from, struct statfs *to)
{
	if (result == 0) {
		to->f_bsize = from->f_frsize;
		to->f_blocks = from->f_blocks;
		to->f_bfree = from->f_bfree;
		to->f_bavail = from->f_bavail;
		to->f_files = from->f_files;
		to->f_ffree = from->f_ffree;
		to->f_namelen = from->f_namemax;
		to->f_flags = from->f_flag;
	}

	return result;
}

PX4_POSIX_INLINE int statfs(const char *path, struct statfs *status)
{
	struct statvfs values;
	return px4_posix_to_statfs(px4_posix_statvfs(path, &values), &values, status);
}

PX4_POSIX_INLINE int fstatfs(int fd, struct statfs *status)
{
	struct statvfs values;
	return px4_posix_to_statfs(px4_posix_fstatvfs(fd, &values), &values, status);
}

PX4_POSIX_INLINE_END
