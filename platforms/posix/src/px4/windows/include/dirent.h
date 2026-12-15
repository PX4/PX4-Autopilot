/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file dirent.h
 *
 * Directory streams for Windows, built on FindFirstFile/FindNextFile.
 * d_type reports DT_DIR, DT_REG and DT_LNK (reparse points).
 */

#pragma once

#include <sys/types.h>

#define DT_UNKNOWN 0
#define DT_FIFO    1
#define DT_CHR     2
#define DT_DIR     4
#define DT_BLK     6
#define DT_REG     8
#define DT_LNK     10
#define DT_SOCK    12

struct dirent {
	unsigned long long d_ino;
	unsigned short d_reclen;
	unsigned char d_type;
	char d_name[260 * 3]; // a MAX_PATH UTF-16 name as UTF-8
};

typedef struct px4_windows_dir DIR;

#ifdef __cplusplus
extern "C" {
#endif

DIR *opendir(const char *name);
struct dirent *readdir(DIR *dirp);
int closedir(DIR *dirp);
void rewinddir(DIR *dirp);

#ifdef __cplusplus
}
#endif
