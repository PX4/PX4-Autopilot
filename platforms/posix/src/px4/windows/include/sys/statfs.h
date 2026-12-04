/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sys/statfs.h
 *
 * statfs() for Windows, built on GetDiskFreeSpaceEx(). Only the size
 * fields are filled in.
 */

#pragma once

#include <sys/types.h>

struct statfs {
	long f_type;
	long f_bsize;
	unsigned long long f_blocks;
	unsigned long long f_bfree;
	unsigned long long f_bavail;
	unsigned long long f_files;
	unsigned long long f_ffree;
	long f_namelen;
	long f_frsize;
	long f_flags;
};

#ifdef __cplusplus
extern "C" {
#endif

int statfs(const char *path, struct statfs *buf);

#ifdef __cplusplus
}
#endif
