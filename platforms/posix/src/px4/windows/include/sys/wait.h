/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file wait.h
 *
 * <sys/wait.h>: the end of a child process. Children are what posix_spawn(), popen() and system() have
 * started. There are no process groups, so 0 stands for any child, like -1.
 */

#pragma once

#include <px4_posix/linkage.h>
#include <px4_posix/status.h>

#include <signal.h>
#include <sys/types.h>

#define WEXITED  4
#define WSTOPPED WUNTRACED
#define WNOWAIT  0x01000000

typedef enum { P_ALL, P_PID, P_PGID } idtype_t;

PX4_POSIX_C_BEGIN

int px4_posix_waitid(int kind, id_t id, siginfo_t *information, int options);
pid_t px4_posix_waitpid(pid_t pid, int *status, int options);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE pid_t wait(int *status) { return px4_posix_waitpid(-1, status, 0); }

PX4_POSIX_INLINE int waitid(idtype_t kind, id_t id, siginfo_t *information, int options)
{
	return px4_posix_waitid(kind, id, information, options);
}

PX4_POSIX_INLINE pid_t waitpid(pid_t pid, int *status, int options) { return px4_posix_waitpid(pid, status, options); }

PX4_POSIX_INLINE_END
