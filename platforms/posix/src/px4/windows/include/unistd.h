/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file unistd.h
 *
 * <unistd.h>. This file has the functions for descriptors. Those for files, processes and ids are in
 * px4_posix/files.h, and sleep(), usleep() and pause() in px4_posix/threads.h.
 *
 * Functions that Windows makes impossible are not declared: fork() and the exec family, because a
 * process cannot be copied or change its program; those that change user, group, process group or
 * session; alarm() and the foreground process group of a terminal, because nothing can interrupt a
 * running thread.
 */

#pragma once

#include <px4_posix/descriptors.h>
#include <px4_posix/files.h>
#include <px4_posix/threads.h>

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define STDIN_FILENO  0
#define STDOUT_FILENO 1
#define STDERR_FILENO 2

#define POSIX_CLOSE_RESTART 0 // close() is never interrupted

#define _POSIX_VDISABLE 0 // in termios::c_cc: no key has this function

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int close(int fd) { return px4_posix_close(fd); }
PX4_POSIX_INLINE int dup(int fd) { return px4_posix_dup(fd); }
PX4_POSIX_INLINE int dup2(int fd, int wanted) { return px4_posix_dup2(fd, wanted); }
PX4_POSIX_INLINE int dup3(int fd, int wanted, int flags) { return px4_posix_dup3(fd, wanted, flags); }
PX4_POSIX_INLINE int isatty(int fd) { return px4_posix_isatty(fd); }
PX4_POSIX_INLINE int posix_close(int fd, int flag) { (void)flag; return px4_posix_close(fd); }
PX4_POSIX_INLINE ssize_t read(int fd, void *buffer, size_t count) { return px4_posix_read(fd, buffer, count); }
PX4_POSIX_INLINE ssize_t write(int fd, const void *buffer, size_t count) { return px4_posix_write(fd, buffer, count); }

/** The name is valid until the next call. */
PX4_POSIX_INLINE char *ttyname(int fd) { return px4_posix_ttyname(fd); }
PX4_POSIX_INLINE int ttyname_r(int fd, char *name, size_t size) { return px4_posix_ttyname_r(fd, name, size); }

PX4_POSIX_INLINE_END
