/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stat.h
 *
 * <sys/stat.h>. What Windows can tell about a file, and what it cannot:
 *
 *  - The type is one of all types but block devices. A junction is a symbolic link, and so is a
 *    link that was made in the Windows Subsystem for Linux.
 *  - The permissions are 0777, or 0555 for a file with the read-only attribute. Windows has access
 *    lists instead, see px4_posix/files.h.
 *  - st_uid and st_gid are the ids of the caller.
 *  - Times have steps of 100 ns.
 *
 * mkfifo() and mknod() do not exist, because the file systems of Windows have no such files.
 */

#pragma once

// The runtime's header has _stat() and its relatives, for code that is written for Windows. It has to
// come first, because its structures have members st_atime and so on, which are macros below
#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/sys/stat.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <sys/stat.h>
#endif

#include <px4_posix/linkage.h>

#include <sys/types.h>
#include <time.h>

struct stat {
	dev_t st_dev;
	ino_t st_ino;
	mode_t st_mode;
	nlink_t st_nlink;
	uid_t st_uid;
	gid_t st_gid;
	dev_t st_rdev;
	off_t st_size;
	struct timespec st_atim;
	struct timespec st_mtim;
	struct timespec st_ctim;
	blksize_t st_blksize;
	blkcnt_t st_blocks; // of 512 bytes
};

#define st_atime st_atim.tv_sec
#define st_mtime st_mtim.tv_sec
#define st_ctime st_ctim.tv_sec

#define S_IFMT   0170000
#define S_IFSOCK 0140000
#define S_IFLNK  0120000
#define S_IFREG  0100000
#define S_IFBLK  0060000
#define S_IFDIR  0040000
#define S_IFCHR  0020000
#define S_IFIFO  0010000

#define S_ISUID 04000
#define S_ISGID 02000
#define S_ISVTX 01000

#define S_IRWXU 0700
#define S_IRUSR 0400
#define S_IWUSR 0200
#define S_IXUSR 0100
#define S_IRWXG 0070
#define S_IRGRP 0040
#define S_IWGRP 0020
#define S_IXGRP 0010
#define S_IRWXO 0007
#define S_IROTH 0004
#define S_IWOTH 0002
#define S_IXOTH 0001

#define S_ISBLK(mode)  (((mode) & S_IFMT) == S_IFBLK)
#define S_ISCHR(mode)  (((mode) & S_IFMT) == S_IFCHR)
#define S_ISDIR(mode)  (((mode) & S_IFMT) == S_IFDIR)
#define S_ISFIFO(mode) (((mode) & S_IFMT) == S_IFIFO)
#define S_ISLNK(mode)  (((mode) & S_IFMT) == S_IFLNK)
#define S_ISREG(mode)  (((mode) & S_IFMT) == S_IFREG)
#define S_ISSOCK(mode) (((mode) & S_IFMT) == S_IFSOCK)

// None of these is a file type of its own
#define S_TYPEISMQ(status)  ((void)(status), 0)
#define S_TYPEISSEM(status) ((void)(status), 0)
#define S_TYPEISSHM(status) ((void)(status), 0)

#define UTIME_NOW  1073741823L
#define UTIME_OMIT 1073741822L

PX4_POSIX_C_BEGIN

int px4_posix_chmod(int directory, const char *path, mode_t mode, int flags);
int px4_posix_fchmod(int fd, mode_t mode);
int px4_posix_fstat(int fd, struct stat *status);
int px4_posix_futimens(int fd, const struct timespec times[2]);
int px4_posix_lstat(const char *path, struct stat *status);
int px4_posix_mkdir(int directory, const char *path, mode_t mode);
int px4_posix_stat(int directory, const char *path, struct stat *status, int flags);
mode_t px4_posix_umask(mode_t mask);
int px4_posix_utimensat(int directory, const char *path, const struct timespec times[2], int flags);

PX4_POSIX_C_END

#define PX4_POSIX_AT_FDCWD (-100) // AT_FDCWD belongs to <fcntl.h>

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int chmod(const char *path, mode_t mode) { return px4_posix_chmod(PX4_POSIX_AT_FDCWD, path, mode, 0); }
PX4_POSIX_INLINE int fchmod(int fd, mode_t mode) { return px4_posix_fchmod(fd, mode); }

PX4_POSIX_INLINE int fchmodat(int directory, const char *path, mode_t mode, int flags)
{
	return px4_posix_chmod(directory, path, mode, flags);
}

PX4_POSIX_INLINE int fstat(int fd, struct stat *status) { return px4_posix_fstat(fd, status); }

PX4_POSIX_INLINE int fstatat(int directory, const char *path, struct stat *status, int flags)
{
	return px4_posix_stat(directory, path, status, flags);
}

PX4_POSIX_INLINE int futimens(int fd, const struct timespec times[2]) { return px4_posix_futimens(fd, times); }
PX4_POSIX_INLINE int lstat(const char *path, struct stat *status) { return px4_posix_lstat(path, status); }
PX4_POSIX_INLINE int mkdir(const char *path, mode_t mode) { return px4_posix_mkdir(PX4_POSIX_AT_FDCWD, path, mode); }
PX4_POSIX_INLINE int mkdirat(int directory, const char *path, mode_t mode) { return px4_posix_mkdir(directory, path, mode); }
PX4_POSIX_INLINE int stat(const char *path, struct stat *status) { return px4_posix_stat(PX4_POSIX_AT_FDCWD, path, status, 0); }
PX4_POSIX_INLINE mode_t umask(mode_t mask) { return px4_posix_umask(mask); }

PX4_POSIX_INLINE int utimensat(int directory, const char *path, const struct timespec times[2], int flags)
{
	return px4_posix_utimensat(directory, path, times, flags);
}

PX4_POSIX_INLINE_END
