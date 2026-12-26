/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file dirent.h
 *
 * <dirent.h>. A stream knows the entries that were in the directory when it was read for the first
 * time after opendir() or rewinddir(), so files can be removed meanwhile without another one being
 * left out. d_type is always known.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <limits.h>
#include <sys/types.h>

#define DT_UNKNOWN 0
#define DT_FIFO    1
#define DT_CHR     2
#define DT_DIR     4
#define DT_BLK     6
#define DT_REG     8
#define DT_LNK     10
#define DT_SOCK    12

// None of these is a file type of its own
#define DT_MQ      64
#define DT_SEM     65
#define DT_SHM     66
#define DT_TMO     67

struct dirent {
	ino_t d_ino;
	reclen_t d_reclen;
	unsigned char d_type;
	char d_name[3 * NAME_MAX + 1]; // see <limits.h> for the 3
};

struct posix_dent {
	ino_t d_ino;
	reclen_t d_reclen;
	unsigned char d_type;
	char d_name[3 * NAME_MAX + 1]; // only as much of it as the name needs, see d_reclen
};

typedef struct px4_posix_directory_stream DIR;

PX4_POSIX_C_BEGIN

int px4_posix_closedir(DIR *stream);
int px4_posix_dirfd(DIR *stream);
DIR *px4_posix_fdopendir(int fd);
ssize_t px4_posix_getdents(int fd, void *buffer, size_t size, int flags);
DIR *px4_posix_opendir(const char *path);
struct dirent *px4_posix_readdir(DIR *stream);
int px4_posix_readdir_r(DIR *stream, struct dirent *entry, struct dirent **result);
void px4_posix_rewinddir(DIR *stream);
int px4_posix_scandir(const char *path, struct dirent ***list, int (*filter)(const struct dirent *),
		      int (*compare)(const struct dirent **, const struct dirent **));
void px4_posix_seekdir(DIR *stream, long position);
long px4_posix_telldir(DIR *stream);
int px4_posix_versionsort(const struct dirent **a, const struct dirent **b);
int px4_posix_alphasort(const struct dirent **a, const struct dirent **b);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int alphasort(const struct dirent **a, const struct dirent **b) { return px4_posix_alphasort(a, b); }
PX4_POSIX_INLINE int closedir(DIR *stream) { return px4_posix_closedir(stream); }
PX4_POSIX_INLINE int dirfd(DIR *stream) { return px4_posix_dirfd(stream); }
PX4_POSIX_INLINE DIR *fdopendir(int fd) { return px4_posix_fdopendir(fd); }
PX4_POSIX_INLINE DIR *opendir(const char *path) { return px4_posix_opendir(path); }

PX4_POSIX_INLINE ssize_t posix_getdents(int fd, void *buffer, size_t size, int flags)
{
	return px4_posix_getdents(fd, buffer, size, flags);
}

PX4_POSIX_INLINE struct dirent *readdir(DIR *stream) { return px4_posix_readdir(stream); }

PX4_POSIX_INLINE int readdir_r(DIR *stream, struct dirent *entry, struct dirent **result)
{
	return px4_posix_readdir_r(stream, entry, result);
}

PX4_POSIX_INLINE void rewinddir(DIR *stream) { px4_posix_rewinddir(stream); }

PX4_POSIX_INLINE int scandir(const char *path, struct dirent ***list, int (*filter)(const struct dirent *),
			     int (*compare)(const struct dirent **, const struct dirent **))
{
	return px4_posix_scandir(path, list, filter, compare);
}

PX4_POSIX_INLINE void seekdir(DIR *stream, long position) { px4_posix_seekdir(stream, position); }
PX4_POSIX_INLINE long telldir(DIR *stream) { return px4_posix_telldir(stream); }
PX4_POSIX_INLINE int versionsort(const struct dirent **a, const struct dirent **b) { return px4_posix_versionsort(a, b); } // GNU

PX4_POSIX_INLINE_END
