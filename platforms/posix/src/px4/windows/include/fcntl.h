/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file fcntl.h
 *
 * <fcntl.h>. The values that the C runtime has too are the same, so that a flag means the same in a
 * call that reaches the runtime. The others are above all flags of the runtime.
 *
 * Not declared: O_EXEC and O_SEARCH, because Windows has no such right for one open file, the flags
 * for fork(), and F_SETOWN, because no signal announces data on a socket.
 */

#pragma once

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/fcntl.h> // cl.exe has no #include_next
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <fcntl.h>
#endif

#include <px4_posix/descriptors.h>
#include <px4_posix/files.h>

#include <stdarg.h>
#include <stdio.h>    // SEEK_SET, SEEK_CUR and SEEK_END for l_whence
#include <sys/stat.h> // S_IRUSR and others for the mode of open()
#include <sys/types.h>

// Access mode
#define O_RDONLY    0x0000000
#define O_WRONLY    0x0000001
#define O_RDWR      0x0000002
#define O_ACCMODE   0x0000003

// Flags of the open file description
#define O_APPEND    0x0000008
#define O_NONBLOCK  0x0100000
#define O_DSYNC     0x0200000
#define O_SYNC      0x0600000 // implies O_DSYNC
#define O_RSYNC     O_SYNC

// Flags for open() itself
#define O_CREAT     0x0000100
#define O_TRUNC     0x0000200
#define O_EXCL      0x0000400
#define O_NOCTTY    0x0800000
#define O_CLOEXEC   0x1000000
#define O_DIRECTORY 0x2000000
#define O_NOFOLLOW  0x4000000

#define O_NDELAY    O_NONBLOCK

#define F_DUPFD         0
#define F_GETFD         1
#define F_SETFD         2
#define F_GETFL         3
#define F_SETFL         4
#define F_GETLK         5
#define F_SETLK         6
#define F_SETLKW        7
#define F_DUPFD_CLOEXEC 8

#define FD_CLOEXEC 1

#define F_RDLCK 0
#define F_WRLCK 1
#define F_UNLCK 2

struct flock {
	short l_type;
	short l_whence;
	off_t l_start;
	off_t l_len;
	pid_t l_pid;
};

#define AT_FDCWD            (-100)
#define AT_SYMLINK_NOFOLLOW 0x0100
#define AT_EACCESS          0x0200
#define AT_REMOVEDIR        0x0400
#define AT_SYMLINK_FOLLOW   0x0800

#define POSIX_FADV_NORMAL     0
#define POSIX_FADV_RANDOM     1
#define POSIX_FADV_SEQUENTIAL 2
#define POSIX_FADV_WILLNEED   3
#define POSIX_FADV_DONTNEED   4
#define POSIX_FADV_NOREUSE    5

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int open(const char *path, int flags, ...)
{
	int mode = 0;

	if (flags & O_CREAT) {
		va_list arguments;
		va_start(arguments, flags);
		mode = va_arg(arguments, int);
		va_end(arguments);
	}

	return px4_posix_open(AT_FDCWD, path, flags, (mode_t)mode);
}

PX4_POSIX_INLINE int openat(int directory, const char *path, int flags, ...)
{
	int mode = 0;

	if (flags & O_CREAT) {
		va_list arguments;
		va_start(arguments, flags);
		mode = va_arg(arguments, int);
		va_end(arguments);
	}

	return px4_posix_open(directory, path, flags, (mode_t)mode);
}

PX4_POSIX_INLINE int creat(const char *path, mode_t mode)
{
	return px4_posix_open(AT_FDCWD, path, O_WRONLY | O_CREAT | O_TRUNC, mode);
}

PX4_POSIX_INLINE int fcntl(int fd, int command, ...)
{
	va_list arguments;
	va_start(arguments, command);

	int result;

	switch (command) {
	case F_GETLK:
	case F_SETLK:
	case F_SETLKW:
		result = px4_posix_lock(fd, command, va_arg(arguments, struct flock *));
		break;

	case F_DUPFD:
	case F_DUPFD_CLOEXEC:
	case F_SETFD:
	case F_SETFL:
		result = px4_posix_fcntl(fd, command, va_arg(arguments, int));
		break;

	default:
		result = px4_posix_fcntl(fd, command, 0);
		break;
	}

	va_end(arguments);
	return result;
}

PX4_POSIX_INLINE int posix_fadvise(int fd, off_t offset, off_t length, int advice)
{
	return px4_posix_fadvise(fd, offset, length, advice);
}

PX4_POSIX_INLINE int posix_fallocate(int fd, off_t offset, off_t length)
{
	return px4_posix_fallocate(fd, offset, length);
}

PX4_POSIX_INLINE_END
